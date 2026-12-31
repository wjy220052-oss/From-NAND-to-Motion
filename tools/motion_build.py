#!/usr/bin/env python3
"""Motion Language -> FPGA Hack program build (the V1.1 toolchain).

  program.mo (+ motion/std/*.mo)  --motionc (this project, independent compiler)-->  .vm
  --> user's VM Translator snapshot (unchanged, --bootstrap) --> .asm
  --> tools/hackasm.py --> .hack (must fit ROM32K)

Usage:
  python tools/motion_build.py programs/motion/hello.mo [--name N] [-O] [--trace]
Output: build/motion/<name>/ : vm/*.vm, <name>.asm, <name>.hack, build_report.txt
  --trace : also writes <name>.trace.json (tokens, AST, symbols, VM with source spans,
            asm and ROM addresses per VM command; see docs/COMPILE_TRACE_FORMAT.md)
No Jack source and no JackCompiler is involved anywhere in this chain.
"""
import argparse
import hashlib
import json
import os
import re
import shutil
import subprocess
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, "tools"))
sys.path.insert(0, ROOT)
import hackasm  # noqa: E402
import hackpeep  # noqa: E402
from motion.compiler import CompileError, compile_program  # noqa: E402
from motion.compiler import mast  # noqa: E402
from motion.compiler.symbols import table_to_json  # noqa: E402

SNAPSHOT = os.path.join(ROOT, "toolchain", "vm_translator", "VMTranslator.c")
TRANSLATOR = os.path.join(ROOT, "build", "tools", "vmtranslator.exe")
MARK = "TRACE__"


def translator():
    if not os.path.exists(SNAPSHOT):
        sys.exit(f"The VM translator is not here: {os.path.relpath(SNAPSHOT, ROOT)}. The VM code has been written; use --vm-only to stop there.")
    if not os.path.exists(TRANSLATOR):
        os.makedirs(os.path.dirname(TRANSLATOR), exist_ok=True)
        tmp = f"{TRANSLATOR[:-4]}.{os.getpid()}.exe"       # several test processes may get here at the same time: build privately, then rename
        subprocess.run(["gcc", "-std=c11", "-Wall", "-Wextra", "-Wpedantic", "-O2", SNAPSHOT, "-o", tmp], check=True)
        try:
            os.replace(tmp, TRANSLATOR)
        except OSError:                                    # another process was first and its copy is already in use
            if not os.path.exists(TRANSLATOR):
                raise
            os.remove(tmp)
    return TRANSLATOR


def translate(vmdir, asm_path):
    r = subprocess.run([translator(), "--bootstrap", vmdir, asm_path], capture_output=True, text=True)
    if r.returncode != 0:
        sys.exit("VM translator failed: " + r.stderr)
    with open(asm_path) as f:
        return f.read()


def assemble_fit(asm, force=False):
    """Assemble; only a program that does not fit into ROM32K goes through the peephole step first. -> words, symbols, new asm or None"""
    words, syms = hackasm.assemble(asm, max_rom=1 << 20)
    if len(words) <= 32768 and not force:
        return words, syms, None
    short = hackpeep.shrink(asm)
    words, syms = hackasm.assemble(short, max_rom=1 << 20)
    if len(words) > 32768:                          # still too large: one common copy of the call and return sequences
        short = hackpeep.share(short)
        words, syms = hackasm.assemble(short, max_rom=1 << 20)
    return words, syms, short


def write_vm(prog, vmdir, instrument=False):
    shutil.rmtree(vmdir, ignore_errors=True)
    os.makedirs(vmdir)
    index = []                                      # global VM command list (module, i, VMInstr)
    for mod, body in prog.vm.items():
        lines = []
        for i, ins in enumerate(body):
            k = len(index)
            index.append((mod, i, ins))
            if instrument and not ins.text.startswith("function"):
                lines.append(f"label {MARK}{k}")    # labels emit no machine instruction
            lines.append(ins.text)
            if instrument and ins.text.startswith("function"):
                lines.append(f"label {MARK}{k}")    # marker right after the function entry label
        with open(os.path.join(vmdir, mod + ".vm"), "w", newline="\n") as f:
            f.write("\n".join(lines) + "\n")
    return index


def span(s):
    return s.to_json() if s is not None else None


def build_trace(prog, index, asm_marked, words, syms_marked, name):
    """Map every VM command to its asm lines and ROM addresses using marker labels."""
    # ROM address of each marker = address of the first instruction of that VM command
    starts = {}
    for sym, addr in syms_marked.items():
        m = re.search(MARK + r"(\d+)$", sym)
        if m:
            starts[int(m.group(1))] = addr
    # function entry: the '(Mod.f)' label address
    for k, (mod, i, ins) in enumerate(index):
        if ins.text.startswith("function"):
            starts[k] = syms_marked[ins.text.split()[1]]
    # asm text per VM command: split the marked asm at the marker labels
    fn_index = {ins.text.split()[1]: k for k, (mod, i, ins) in enumerate(index) if ins.text.startswith("function")}
    asm_of, cur, boot = {}, None, []
    for line in asm_marked.splitlines():
        m = re.match(r"^\((?:[^)]*\$)?" + MARK + r"(\d+)\)$", line.strip())
        if m:
            cur = int(m.group(1))
            asm_of.setdefault(cur, [])
            continue
        fm = re.match(r"^\(([A-Za-z_][\w.]*)\)$", line.strip())
        if fm and fm.group(1) in fn_index:      # '(Mod.f)' starts that function's own command
            cur = fn_index[fm.group(1)]
            asm_of.setdefault(cur, [])
        (boot if cur is None else asm_of[cur]).append(line)
    order = sorted(starts.items(), key=lambda kv: (kv[1], kv[0]))
    ends = {}
    for j, (k, a) in enumerate(order):
        ends[k] = order[j + 1][1] if j + 1 < len(order) else len(words)
    vm = []
    for k, (mod, i, ins) in enumerate(index):
        a0, a1 = starts.get(k), ends.get(k)
        vm.append({"index": k, "module": mod, "line": i + 1, "text": ins.text, "function": ins.func,
                   "note": ins.note, "stmt": span(ins.stmt), "expr": span(ins.expr),
                   "asm": [l for l in asm_of.get(k, []) if l.strip()],
                   "rom": [a0, a1] if a0 is not None else None})
    rom_owner = [None] * len(words)
    for e in vm:
        if e["rom"]:
            for a in range(*e["rom"]):
                rom_owner[a] = e["index"]
    first = min((e["rom"][0] for e in vm if e["rom"]), default=len(words))
    rom = [{"addr": a, "word": w, "vm_index": rom_owner[a] if a >= first else None,
            "origin": "bootstrap (VM translator)" if a < first else "vm"} for a, w in enumerate(words)]
    return {
        "format": "ftnm-motion-trace/1", "program": name, "entry": prog.entry, "optimize": prog.optimize,
        "sources": prog.sources,
        "tokens": {f: [t.to_json() for t in toks] for f, toks in prog.tokens.items()},
        "ast": {m: mast.to_json(a) for m, a in prog.asts.items()},
        "symbols": table_to_json(prog.modules),
        "reachable_functions": prog.reachable,
        "vm": vm, "bootstrap_asm": [l for l in boot if l.strip()], "rom": rom,
        "limitations": [
            "ROM ranges come from marker labels inserted between VM commands in a separate build; "
            "labels emit no instruction and the marked build is checked to produce identical machine code.",
            "Instructions before the first VM command are the VM translator's bootstrap (SP=256, call Sys.init).",
            "A VM command's source span is the statement and innermost expression that generated it; "
            "compiler-generated commands (Sys.init, implicit returns, global initialisers) have no expression span.",
        ],
    }


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("sources", nargs="+", help="program .mo file first, then any extra modules")
    ap.add_argument("--name")
    ap.add_argument("-O", "--optimize", action="store_true", help="constant folding")
    ap.add_argument("--trace", action="store_true")
    ap.add_argument("--vm-only", action="store_true", help="stop after the compiler: Motion Language to VM code")
    ap.add_argument("--out", help="output directory (default build/motion/<name>)")
    a = ap.parse_args()
    name = a.name or os.path.splitext(os.path.basename(a.sources[0]))[0]
    out = a.out or os.path.join(ROOT, "build", "motion", name)
    os.makedirs(out, exist_ok=True)
    try:
        prog = compile_program(a.sources, optimize=a.optimize)
    except CompileError as e:
        print(str(e), file=sys.stderr)
        sys.exit(1)

    vmdir = os.path.join(out, "vm")
    index = write_vm(prog, vmdir)
    if a.vm_only:
        print(f"{len(index)} VM commands in {len(prog.vm)} modules -> {os.path.relpath(vmdir, ROOT)}")
        return
    asm_path = os.path.join(out, name + ".asm")
    asm = translate(vmdir, asm_path)
    full = len(hackasm.assemble(asm, max_rom=1 << 20)[0])
    words, syms, short = assemble_fit(asm)
    if short:                                       # the .asm beside the .hack is what was assembled; the translator's output is kept
        os.replace(asm_path, asm_path[:-4] + ".translator.asm")
        with open(asm_path, "w", newline="\n") as f:
            f.write(short)
    statics = {k: v for k, v in syms.items() if re.match(r"^[A-Za-z_]\w*\.\d+$", k)}
    top = max(statics.values(), default=15)
    vm_count = sum(len(b) for b in prog.vm.values())
    report = [f"program {name}  (Motion Language, motionc{' -O' if a.optimize else ''})",
              f"sources: {', '.join(a.sources)}",
              f"modules: {', '.join(prog.vm)}",
              f"reachable functions: {len(prog.reachable)}",
              f"VM commands: {vm_count}",
              f"ROM words: {len(words)} / 32768 ({100 * len(words) / 32768:.1f} %)",
              f"static variables: {len(statics)} (RAM 16..{top}, must stay < 256)"]
    if short:
        report.append(f"peephole step (tools/hackpeep.py): {full} -> {len(words)} words, needed to fit; no ROM trace for this build")
    if top >= 256:
        sys.exit("static variables overflow into the stack (RAM 256+)")
    if len(words) > 32768:
        sys.exit("TOO BIG for ROM32K")
    hack = os.path.join(out, name + ".hack")
    with open(hack, "w", newline="\n") as f:
        f.write("\n".join(words) + "\n")

    trace_file = os.path.join(out, name + ".trace.json")
    if short and os.path.exists(trace_file):
        os.remove(trace_file)
    if a.trace and not short:
        mdir = os.path.join(out, "vm_marked")
        index_m = write_vm(prog, mdir, instrument=True)
        asm_m = translate(mdir, os.path.join(out, name + ".marked.asm"))
        words_m, syms_m = hackasm.assemble(asm_m, max_rom=1 << 20)
        if words_m != words:
            sys.exit("trace build: marked machine code differs from the real build - mapping refused")
        tr = build_trace(prog, index_m, asm_m, words, syms_m, name)
        with open(os.path.join(out, name + ".trace.json"), "w", encoding="utf-8", newline="\n") as f:
            json.dump(tr, f, indent=1)
        report.append(f"trace: {name}.trace.json (marked build machine code identical: yes)")
    for f, text in prog.sources.items():                 # every source that went into this build
        report.append("source sha256 " + hashlib.sha256(text.encode("utf-8")).hexdigest() + f"  {f}")
    report.append("sha256 " + hashlib.sha256(open(hack, "rb").read()).hexdigest() + f"  {name}.hack")
    with open(os.path.join(out, "build_report.txt"), "w", newline="\n") as f:
        f.write("\n".join(report) + "\n")
    print("\n".join(report))
    print(f"OK -> {os.path.relpath(hack, ROOT)}")


if __name__ == "__main__":
    main()
