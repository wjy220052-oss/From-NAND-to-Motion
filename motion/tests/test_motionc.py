#!/usr/bin/env python3
"""Motion Language compiler tests (lexer, parser/AST, symbol table, semantic errors, VM codegen,
16-bit semantics on the executing CPU model, calls/returns, examples, trace mapping).
  python motion/tests/test_motionc.py
"""
import glob
import json
import os
import random
import re
import subprocess
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, ROOT)
from motion import harness as H  # noqa: E402
from motion.compiler import CompileError, MotionError, compile_program, tokenize  # noqa: E402
from motion.compiler import mast as A  # noqa: E402
from motion.compiler.parser import parse  # noqa: E402
from motion.compiler.semantic import eval_binop, tdiv, tmod, wrap16  # noqa: E402

fails = 0
TMP = tempfile.mkdtemp(prefix="motest_", dir=os.path.join(ROOT, "build"))


def check(name, cond, detail=""):
    global fails
    print(("ok   " if cond else "FAIL ") + name + ("" if cond else f"   {detail}"))
    fails += 0 if cond else 1


def src(text, name="T"):
    p = os.path.join(TMP, name + ".mo")
    with open(p, "w", newline="\n") as f:
        f.write(text)
    return p


def errors_of(text):
    try:
        compile_program([src(text)])
    except CompileError as e:
        return [d.render() if isinstance(d, MotionError) else str(d) for d in e.diagnostics]
    return []


def has_error(text, fragment, line=None):
    errs = errors_of(text)
    hit = [e for e in errs if fragment in e and (line is None or re.search(rf"T\.mo:{line}:\d+:", e))]
    return bool(hit), errs


# ------------------------------------------------------------------ lexer
toks = tokenize("var x = 0x7FFF + 'A'; // c\n/* b */ print(\"HI\\n\");", "f")
check("lexer kinds", [t.kind for t in toks][:8] == ["kw", "ident", "sym", "hex", "sym", "char", "sym", "ident"])
check("lexer values", toks[3].value == 0x7FFF and toks[5].value == 65)
check("lexer positions (line/col)", (toks[7].line, toks[7].col) == (2, 9))
check("lexer string escape", toks[9].value == [72, 73, 10])
for bad, frag in (("var x = 32769;", "out of range"), ("var x = 0x10000;", "does not fit"),
                  ("var s = \"abc;", "unterminated string"), ("var x = 3 $ 4;", "unexpected character"),
                  ("/* open", "unterminated block comment"), ("var x = 12ab;", "after number")):
    try:
        tokenize(bad, "f")
        check(f"lexer rejects {bad!r}", False)
    except MotionError as e:
        check(f"lexer rejects {bad!r}: {e.msg}", frag in e.msg and e.kind == "syntax")


# ------------------------------------------------------------------ parser / AST
def expr_ast(e):
    m, _ = parse(f"fn f() {{ var r = {e}; }}", "f", "M")
    return m.decls[0].body.stmts[0].init


def shape(n):
    if isinstance(n, A.Binary):
        return f"({shape(n.left)} {n.op} {shape(n.right)})"
    if isinstance(n, A.Unary):
        return f"({n.op} {shape(n.operand)})"
    if isinstance(n, A.IntLit):
        return str(n.value)
    if isinstance(n, A.BoolLit):
        return str(n.value).lower()
    if isinstance(n, A.Name):
        return n.name
    if isinstance(n, A.Call):
        return f"{n.name}({','.join(shape(a) for a in n.args)})"
    return "?"


for e, want in (("1 + 2 * 3", "(1 + (2 * 3))"), ("1 - 2 - 3", "((1 - 2) - 3)"),
                ("a & 3 == 3", "((a & 3) == 3)"), ("a or b and c", "(a or (b and c))"),
                ("not a == b", "(not (a == b))"), ("-a * b", "((- a) * b)"),
                ("x | y & z", "(x | (y & z))"), ("-32768", "-32768"), ("0xFFFF", "-1"),
                ("f(1, g(2)) + 1", "(f(1,g(2)) + 1)"), ("(1 + 2) * 3", "((1 + 2) * 3)")):
    got = shape(expr_ast(e))
    check(f"precedence {e!r} -> {want}", got == want, got)
mod, _ = parse("const K = 3;\nvar g: int = 1;\nfn f(a: int, b: bool) -> int { return a; }", "f", "M")
check("AST declarations", [d.kind() for d in mod.decls] == ["ConstDecl", "GlobalDecl", "FnDecl"])
check("AST span", mod.decls[2].span.line == 3 and mod.decls[2].params[1].type == "bool")
check("AST to_json", A.to_json(mod)["decls"][2]["node"] == "FnDecl")
for bad, frag in (("fn f() { var x = 1 }", "expected ';'"), ("fn f() { if x { } }", "expected '(' after 'if'"),
                  ("fn f() { var x = 1 < 2 < 3; }", "cannot be chained"), ("fn f( { }", "parameter name"),
                  ("x = 1;", "module level"), ("fn f() { var x = ; }", "expected an expression"),
                  ("fn f() { var __x = 1; }", "reserved"), ("fn f() {", "missing '}'"),
                  ("fn main() { var x = 32768; }", "only -32768")):
    errs = errors_of(bad)
    check(f"syntax error {bad!r}", any(frag in e and "syntax error" in e for e in errs), errs)

# ------------------------------------------------------------------ semantic errors (+ line numbers)
SEM = [
    ("fn main() {\n  x = 1;\n}", "unknown variable 'x'", 2),
    ("fn main() {\n  var x = 1;\n  var y: bool = x;\n}", "declared bool but initialised with int", 3),
    ("fn main() {\n  if (1) { }\n}", "condition must be bool", 2),
    ("fn main() {\n  while (true) { }\n  break;\n}", "unreachable statement", 3),
    ("fn main() {\n  break;\n}", "outside a loop", 2),
    ("fn f(a: int) -> int {\n  if (a > 0) { return 1; }\n}\nfn main() { }", "must return a int value on every path", 1),
    ("fn main() {\n  var a = 1;\n  if (true) { var a = 2; }\n}", "already declared", 3),
    ("const K = 1;\nfn main() {\n  K = 2;\n}", "cannot assign to constant", 3),
    ("fn f(a: int) { }\nfn main() {\n  f(1, 2);\n}", "expects 1 argument(s), got 2", 3),
    ("fn f() { }\nfn main() {\n  var x = f();\n}", "has no return value", 3),
    ("fn main() {\n  var x = \"abc\";\n}", "string literals can only be used", 2),
    ("fn f() { }\nfn f() { }\nfn main() { }", "already declared", 2),
    ("const A = B;\nconst B = A;\nfn main() { }", "defined in terms of itself", 1),
    ("fn main() {\n  var x = 1 + true;\n}", "needs int operands", 2),
    ("fn main() {\n  var b = 1 and 2;\n}", "needs bool operands", 2),
    ("fn main() {\n  var n = Robot.yaw;\n}", "unknown name", 2),
    ("fn main() {\n  var x = Math.rem;\n}", "module variables are private", 2),
    ("fn main() {\n  var x = nothere(1);\n}", "unknown function 'nothere'", 2),
    ("fn main() {\n  Nope.f();\n}", "unknown module 'Nope'", 2),
    ("fn f() -> int { return true; }\nfn main() { }", "returns int, not bool", 1),
    ("fn f() { return 1; }\nfn main() { }", "has no return type", 1),
    ("var g = 1;\nfn main() {\n  var g = 2;\n}", "would hide the module-level", 3),
    ("fn main() {\n  1 + 2;\n}", "has no effect", 2),
    ("fn main() {\n  var x = -true;\n}", "needs an int operand", 2),
    ("fn main() {\n  var t = not 3;\n}", "'not' needs a bool operand", 2),
    ("var g = peek(1);\nfn main() { }", "constant expression is required", 1),
    ("fn main(a: int) { }", "needs 'fn main()'", None),
    ("fn peek(a: int) -> int { return a; }\nfn main() { }", "built-in function", 1),
]
for text, frag, line in SEM:
    ok, errs = has_error(text, frag, line)
    check(f"semantic: {frag} (line {line})", ok, errs)
errs = errors_of("fn main() {\n  x = 1;\n  var y: bool = 3;\n  if (2) { }\n}")
check("all semantic errors reported together (3)", len(errs) == 3, errs)
check("diagnostic shows source line and caret", "^" in errs[0] and "x = 1;" in errs[0])

# ------------------------------------------------------------------ symbol table + VM codegen
p = compile_program([src("var g = 5;\nfn add(a: int, b: int) -> int {\n  var s = a + b;\n  return s;\n}\n"
                         "fn main() {\n  g = add(g, 2);\n}")])
f = p.modules["T"].funcs["add"]
check("symbol table: params are argument 0/1", [(x.name, x.kind, x.index) for x in f.params] ==
      [("a", "argument", 0), ("b", "argument", 1)])
check("symbol table: local slot", [(x.name, x.kind, x.index) for x in f.locals] == [("s", "local", 0)])
check("symbol table: global static 0 with init 5", p.modules["T"].globals["g"].index == 0 and
      p.modules["T"].globals["g"].init == 5)
vm = [i.text for i in p.vm["T"]]
want = ["function T.__init 0", "push constant 5", "pop static 0", "push constant 0", "return",
        "function T.add 1", "push argument 0", "push argument 1", "add", "pop local 0", "push local 0", "return",
        "function T.main 0", "push static 0", "push constant 2", "call T.add 2", "pop static 0",
        "push constant 0", "return"]
check("VM code generation (exact)", vm == want, vm)
check("Sys.init generated: init, main, halt loop", [i.text for i in p.vm["Sys"]] ==
      ["function Sys.init 0", "call T.__init 0", "pop temp 0", "call T.main 0", "pop temp 0", "label HALT", "goto HALT"])
check("only reachable functions emitted (Math/Out/Robot absent)", set(p.vm) == {"Sys", "T"})
check("VM command source spans", all(i.stmt is not None for i in p.vm["T"][5:]))

# ------------------------------------------------------------------ 16-bit semantics on the CPU model
VALS = [-32768, -32767, -1000, -7, -2, -1, 0, 1, 2, 3, 7, 10, 255, 256, 1000, 16384, 32766, 32767]
OPS = ["+", "-", "*", "/", "%", "&", "|", "<", "<=", ">", ">=", "==", "!="]
rnd = random.Random(7)
cases = [(rnd.choice(VALS), op, rnd.choice(VALS)) for op in OPS for _ in range(10)]
cases += [(-32768, "/", -1), (-32768, "%", -1), (-32768, "/", 1), (-32768, "/", 2), (-32768, "/", -32768),
          (7, "/", -32768), (-32768, "%", 7), (32767, "*", 32767), (-32768, "*", -1), (5, "/", 0), (-5, "%", 0)]
body = []
for i, (a, op, b) in enumerate(cases):
    r = "int" if op in "+-*/%&|" else "bool"
    expr = f"x{i} {op} y{i}"
    body.append(f"    var x{i} = {a};\n    var y{i} = {b};\n    var r{i}: {r} = {expr};\n    poke({2000 + i}, "
                + (f"r{i}" if r == "int" else f"bool2int(r{i})") + ");")
prog_text = ("fn bool2int(b: bool) -> int {\n    if (b) { return -1; }\n    return 0;\n}\nfn main() {\n"
             + "\n".join(body) + "\n}\n")
for opt in (False, True):
    w, s, _ = H.build([src(prog_text, "Sem16")], optimize=opt)
    r = H.Run(w, s).until_halt()
    bad = []
    for i, (a, op, b) in enumerate(cases):
        got = wrap16(r.cpu.ram[2000 + i])
        want = eval_binop(op, a, b)
        if got != want:
            bad.append(f"{a} {op} {b}: cpu {got} expected {want}")
    check(f"16-bit semantics on executed machine code ({len(cases)} cases, -O={opt})", not bad, bad[:5])
check("reference semantics: trunc toward zero", tdiv(-7, 2) == -3 and tmod(-7, 2) == -1 and tdiv(7, -2) == -3)
check("reference semantics: wraps", wrap16(32767 + 1) == -32768 and tdiv(-32768, -1) == -32768)
# constants folded by the compiler follow the same rules as run time
w, s, _ = H.build([src("const C = 32767 + 1;\nconst D = -32768 / -1;\nconst E = 200 * 200;\nconst F = -7 % 2;\n"
                       "fn main() {\n    poke(3000, C);\n    poke(3001, D);\n    poke(3002, E);\n    poke(3003, F);\n}\n",
                       "Fold")])
r = H.Run(w, s).until_halt()
check("compile-time constants use run-time semantics", [wrap16(r.cpu.ram[3000 + i]) for i in range(4)] ==
      [-32768, -32768, -25536, -1])

# ------------------------------------------------------------------ calls, returns, evaluation order
w, s, _ = H.build([src("""var trace = 0;
fn note(d: int) -> int {
    trace = trace * 10 + d;
    return d;
}
fn three(a: int, b: int, c: int) -> int {
    return a * 100 + b * 10 + c;
}
fn depth(n: int) -> int {
    if (n == 0) {
        return 0;
    }
    return 1 + depth(n - 1);
}
fn sc(v: bool, d: int) -> bool {
    trace = trace * 10 + d;
    return v;
}
fn main() {
    poke(3100, three(note(1), note(2), note(3)));
    poke(3101, trace);
    poke(3102, depth(200));
    trace = 0;
    var x = sc(false, 1) and sc(true, 2);
    var y = sc(true, 3) or sc(true, 4);
    poke(3103, trace);
}
""", "Calls")])
r = H.Run(w, s).until_halt()
check("arguments evaluated left to right, passed by value", r.cpu.ram[3100] == 123 and r.cpu.ram[3101] == 123)
check("recursion depth 200 returns correctly", r.cpu.ram[3102] == 200)
check("and/or short-circuit (right side skipped)", r.cpu.ram[3103] == 13)

# ------------------------------------------------------------------ example programs (CPU model + OLED model)
for path in sorted(glob.glob(os.path.join(ROOT, "programs", "motion", "*.mo"))):
    scr, seg = H.expectations(path)
    if not scr:
        continue
    w, s, _ = H.build([path])
    r = H.Run(w, s).until_halt()
    lines = r.oled.lines()
    bad = [f"row {k}: {lines[k]!r} != {v!r}" for k, v in scr.items() if lines[k] != v]
    if seg is not None and r.cpu.seg != seg:
        bad.append(f"SEG {r.cpu.seg:#06x} != {seg:#06x}")
    check(f"example {os.path.basename(path)}: {len(w)} ROM words, screen + SEG as expected", not bad, bad)

# ------------------------------------------------------------------ std library compiles (runtime compatibility)
p = compile_program([src("fn main() {\n    Move.start();\n    Move.turnTo(900);\n    Move.finish();\n}\n", "UsesMove")])
check("a Move program does not link the Math library (2,700 ROM words)", {"Robot", "Move", "Board", "Out"} <= set(p.vm) and "Math" not in p.vm)
p = compile_program([src("fn main() {\n    Move.start();\n    Move.turnTo(Robot.age() / 2);\n    Move.finish();\n}\n", "UsesMove")])
check("std Robot/Move/Board/Out/Math compile together", {"Robot", "Move", "Board", "Out", "Math"} <= set(p.vm))
gen = subprocess.run([sys.executable, os.path.join(ROOT, "tools", "gen_motion_std.py"), "--check"],
                     capture_output=True, text=True)
check("std/Robot.mo matches spec/robot_link.json", gen.returncode == 0, gen.stdout + gen.stderr)

# ------------------------------------------------------------------ transparent-compiler trace mapping
out = os.path.join(TMP, "trace_hello")
r = subprocess.run([sys.executable, os.path.join(ROOT, "tools", "motion_build.py"),
                    os.path.join(ROOT, "programs", "motion", "hello.mo"), "--trace", "--out", out],
                   capture_output=True, text=True)
check("trace build succeeds (marked build == real machine code)", r.returncode == 0, r.stdout + r.stderr)
tr = json.load(open(os.path.join(out, "hello.trace.json")))
words = open(os.path.join(out, "hello.hack")).read().split()
cover = sorted(a for e in tr["vm"] if e["rom"] for a in range(*e["rom"]))
first = min(e["rom"][0] for e in tr["vm"] if e["rom"])
check("every ROM word after the bootstrap belongs to exactly one VM command",
      cover == list(range(first, len(words))), (len(cover), first, len(words)))
asm_ok = all(sum(1 for l in e["asm"] if not l.strip().startswith("(")) == (e["rom"][1] - e["rom"][0])
             for e in tr["vm"] if e["rom"])
check("asm lines per VM command == ROM words of that command", asm_ok)
hello_cmds = [e for e in tr["vm"] if e["function"] == "hello.main" and e["stmt"] and e["stmt"]["line"] == 7]
check("source line 7 (println HELLO) maps to VM + ROM", hello_cmds and all(e["rom"] for e in hello_cmds
                                                                          if not e["text"].startswith("label")))
check("trace has tokens, AST, symbols", tr["tokens"] and tr["ast"]["hello"]["node"] == "Module"
      and "main" in [f["name"] for f in tr["symbols"]["hello"]["functions"]])

print("RESULT:", "ALL PASS" if not fails else f"{fails} FAILURES")
sys.exit(1 if fails else 0)
