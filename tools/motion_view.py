#!/usr/bin/env python3
"""Minimal command-line viewer for the transparent-compiler data (no GUI).

  python tools/motion_view.py TRACE.json --line FILE:LINE      source line -> tokens, VM, asm, ROM words
  python tools/motion_view.py TRACE.json --function Move.turnTo  one function: locals, VM size, ROM range
  python tools/motion_view.py TRACE.json --rom ADDR             ROM address -> VM command -> source
  python tools/motion_view.py TRACE.json --symbols              symbol table summary
  python tools/motion_view.py TRACE.json --stats                ROM words per module / function
  python tools/motion_view.py --exec artifacts/trace/<case>/exec_trace.csv [--from N] [--count N]
TRACE.json is written by: python tools/motion_build.py program.mo --trace
Example: python tools/motion_view.py build/motion/turn/turn.trace.json --line programs/motion/turn.mo:12
"""
import argparse
import csv
import json
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import hackdis  # noqa: E402


def show_line(tr, spec):
    f, _, ln = spec.rpartition(":")
    ln = int(ln)
    f = f.replace("\\", "/")
    src = tr["sources"].get(f)
    if src is None:
        sys.exit(f"unknown file {f}; files: {', '.join(tr['sources'])}")
    print(f"== {f}:{ln}: {src.split(chr(10))[ln - 1].strip()}")
    toks = [t for t in tr["tokens"].get(f, []) if t["line"] == ln]
    print("tokens: " + "  ".join(f"{t['kind']}:{t['text']}" for t in toks))
    cmds = [e for e in tr["vm"] if e["stmt"] and e["stmt"]["file"] == f and e["stmt"]["line"] <= ln <= e["stmt"]["end_line"]
            and (e["stmt"]["line"] == ln or not any(x["stmt"] and x["stmt"]["line"] == ln for x in tr["vm"]))]
    if not cmds:
        print("(no code generated for this line, or the function is unreachable and was not emitted)")
        return
    words = {r["addr"]: r["word"] for r in tr["rom"]}
    total = 0
    for e in cmds:
        rng = e["rom"]
        n = (rng[1] - rng[0]) if rng else 0
        total += n
        ex = e["expr"]
        expr = f"  expr {ex['line']}:{ex['col']}-{ex['end_line']}:{ex['end_col']}" if ex else ""
        print(f"\n  VM #{e['index']:<5} {e['text']:<28} ({e['function']}){expr}"
              + (f"  [{e['note']}]" if e["note"] else ""))
        if rng:
            for a in range(rng[0], rng[1]):
                w = words[a]
                print(f"      ROM {a:5d}  {w}  {hackdis.dis(int(w, 2))}")
    print(f"\n{len(cmds)} VM commands -> {total} Hack instructions")


def show_function(tr, name):
    mod, _, fn = name.partition(".")
    m = tr["symbols"].get(mod)
    if not m:
        sys.exit(f"unknown module {mod}")
    f = next((x for x in m["functions"] if x["name"] == fn), None)
    if not f:
        sys.exit(f"unknown function {name}")
    cmds = [e for e in tr["vm"] if e["function"] == name]
    roms = [a for e in cmds if e["rom"] for a in range(*e["rom"])]
    print(f"{name}({', '.join(p['name'] + ': ' + p['type'] for p in f['params'])}) -> {f['return']}   "
          f"declared {m['file']}:{f['span']['line']}")
    for p in f["params"]:
        print(f"  param {p['name']:<12} {p['type']:<5} -> {p['vm']}")
    for v in f["locals"]:
        print(f"  local {v['name']:<12} {v['type']:<5} -> {v['vm']}   (line {v['span']['line']}, block depth {v['block_depth']})")
    print(f"  calls: {', '.join(f['calls']) or '-'}")
    if cmds:
        print(f"  {len(cmds)} VM commands, ROM {min(roms)}..{max(roms)} ({len(roms)} words)")
    else:
        print("  not reachable from main: not emitted")


def show_rom(tr, addr):
    r = tr["rom"][addr]
    print(f"ROM {addr}: {r['word']}  {hackdis.dis(int(r['word'], 2))}  ({r['origin']})")
    if r["vm_index"] is None:
        return
    e = tr["vm"][r["vm_index"]]
    print(f"VM #{e['index']} {e['text']}   in {e['function']}   (ROM {e['rom'][0]}..{e['rom'][1] - 1})")
    if e["stmt"]:
        st = e["stmt"]
        print(f"source {st['file']}:{st['line']}: {tr['sources'][st['file']].split(chr(10))[st['line'] - 1].strip()}")


def show_stats(tr):
    per_fn = {}
    for e in tr["vm"]:
        if e["rom"]:
            per_fn[e["function"]] = per_fn.get(e["function"], 0) + e["rom"][1] - e["rom"][0]
    boot = sum(1 for r in tr["rom"] if r["vm_index"] is None)
    print(f"program {tr['program']}: {len(tr['rom'])} ROM words, {len(tr['vm'])} VM commands, bootstrap {boot}")
    for fn, n in sorted(per_fn.items(), key=lambda kv: -kv[1]):
        print(f"  {n:6d}  {fn}")


def show_exec(path, start, count):
    rows = list(csv.DictReader(open(path)))
    print(f"{path}: {len(rows)} instructions (RTL SIMULATION)")
    last_src = None
    for r in rows[start:start + count]:
        if r["source"] != last_src:
            print(f"   -- {r['source']}")
            last_src = r["source"]
        extra = " ".join(x for x in (r["mem_write"], r["mmio"], r["uart"], "JUMP" if r["jump"] == "1" else "") if x)
        print(f"{r['cycle']:>10} {r['t_ms']:>5}ms pc={r['pc']:>5} {r['asm']:<12} A={r['A']} D={r['D']} "
              f"alu={r['alu_out']} {r['vm']:<22} {extra}")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("trace", nargs="?")
    ap.add_argument("--line")
    ap.add_argument("--function")
    ap.add_argument("--rom", type=int)
    ap.add_argument("--symbols", action="store_true")
    ap.add_argument("--stats", action="store_true")
    ap.add_argument("--exec")
    ap.add_argument("--from", dest="start", type=int, default=0)
    ap.add_argument("--count", type=int, default=60)
    a = ap.parse_args()
    if a.exec:
        show_exec(a.exec, a.start, a.count)
        return
    if not a.trace:
        ap.error("TRACE.json required")
    tr = json.load(open(a.trace, encoding="utf-8"))
    if a.line:
        show_line(tr, a.line)
    elif a.function:
        show_function(tr, a.function)
    elif a.rom is not None:
        show_rom(tr, a.rom)
    elif a.symbols:
        for mod, m in tr["symbols"].items():
            print(f"{mod} ({m['file']}): {len(m['constants'])} constants, {len(m['globals'])} globals, "
                  f"{len(m['functions'])} functions")
    else:
        show_stats(tr)


if __name__ == "__main__":
    main()
