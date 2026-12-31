"""VM code generator: checked AST -> Nand2Tetris VM commands, one .vm text per module.

Every emitted VM command records the statement and the innermost expression it came
from (VMInstr.stmt / VMInstr.expr spans) for the transparent-compiler trace.

Calling convention (standard Hack VM): arguments pushed left to right, `call M.f n`;
every function returns exactly one value (void functions return 0, discarded by the caller).
Booleans: true = -1 (all ones), false = 0.  Strings exist only as print arguments.
"""
from dataclasses import dataclass
from . import mast as A
from .semantic import eval_binop, wrap16
from .symbols import GlobalSym

OUT_CHR = 0x6021        # one character (10 = newline)    spec/oled_mmio.json
OUT_CHR2 = 0x6024       # two characters: low byte, then high byte if non-zero
ARITH_CALLS = {"*": "Math.mul", "/": "Math.div", "%": "Math.mod"}
SIMPLE_OPS = {"+": "add", "-": "sub", "&": "and", "|": "or", "<": "lt", ">": "gt", "==": "eq"}
NEGATED_OPS = {"!=": "eq", "<=": "gt", ">=": "lt"}


@dataclass
class VMInstr:
    text: str
    func: str
    stmt: object = None     # Span
    expr: object = None     # Span
    note: str = ""


class FuncGen:
    def __init__(self, f, optimize):
        self.f, self.out, self.label_n = f, [], 0
        self.optimize = optimize
        self.cur_stmt, self.cur_expr = None, None
        self.loops = []

    def emit(self, text, note=""):
        self.out.append(VMInstr(text, self.f.vm_name, self.cur_stmt, self.cur_expr, note))

    def label(self, kind):
        self.label_n += 1
        return f"{kind}{self.label_n}"

    # ---------------- constants
    def push_const(self, v):
        v = wrap16(v)
        if 0 <= v <= 32767:
            self.emit(f"push constant {v}")
        elif v == -32768:
            self.emit("push constant 32767")
            self.emit("neg")
            self.emit("push constant 1")
            self.emit("sub")
        else:
            self.emit(f"push constant {-v}")
            self.emit("neg")

    def seg(self, sym):
        if isinstance(sym, GlobalSym):
            return f"static {sym.index}"
        return f"{sym.kind} {sym.index}"

    # ---------------- statements
    def function(self):
        f = self.f
        self.cur_stmt = f.decl.span
        self.emit(f"function {f.vm_name} {len(f.locals)}", note=f"fn {f.name}")
        self.block(f.decl.body)
        if f.ret == "void":                     # implicit 'return;' at the end
            self.cur_stmt, self.cur_expr = f.decl.body.span, None
            self.emit("push constant 0", note="implicit return")
            self.emit("return")
        return self.out

    def block(self, b):
        for s in b.stmts:
            self.stmt(s)

    def stmt(self, s):
        self.cur_stmt, self.cur_expr = s.span, None
        if isinstance(s, A.VarDecl):
            self.expr(s.init)
            self.cur_expr = None
            self.emit(f"pop {self.seg(s.sym)}", note=f"var {s.name}")
        elif isinstance(s, A.Assign):
            self.expr(s.value)
            self.cur_expr = None
            self.emit(f"pop {self.seg(s.sym)}", note=f"{s.name} =")
        elif isinstance(s, A.If):
            l_else, l_end = self.label("ELSE"), self.label("ENDIF")
            self.expr(s.cond)
            self.cur_stmt, self.cur_expr = s.span, None
            self.emit("not")
            self.emit(f"if-goto {l_else if s.other else l_end}")
            self.block(s.then)
            if s.other:
                self.cur_stmt, self.cur_expr = s.span, None
                self.emit(f"goto {l_end}")
                self.emit(f"label {l_else}")
                if isinstance(s.other, A.Block):
                    self.block(s.other)
                else:
                    self.stmt(s.other)
            self.cur_stmt, self.cur_expr = s.span, None
            self.emit(f"label {l_end}")
        elif isinstance(s, A.While):
            l_top, l_end = self.label("WHILE"), self.label("WEND")
            self.emit(f"label {l_top}")
            self.expr(s.cond)
            self.cur_stmt, self.cur_expr = s.span, None
            self.emit("not")
            self.emit(f"if-goto {l_end}")
            self.loops.append((l_top, l_end))
            self.block(s.body)
            self.loops.pop()
            self.cur_stmt, self.cur_expr = s.span, None
            self.emit(f"goto {l_top}")
            self.emit(f"label {l_end}")
        elif isinstance(s, A.Break):
            self.emit(f"goto {self.loops[-1][1]}", note="break")
        elif isinstance(s, A.Continue):
            self.emit(f"goto {self.loops[-1][0]}", note="continue")
        elif isinstance(s, A.Return):
            if s.value is None:
                self.emit("push constant 0", note="void return")
            else:
                self.expr(s.value)
                self.cur_expr = None
            self.emit("return")
        elif isinstance(s, A.ExprStmt):
            produced = self.expr(s.expr)
            if produced:
                self.cur_expr = None
                self.emit("pop temp 0", note="discard value")
        else:
            raise ValueError(s)

    # ---------------- expressions
    def folded(self, e):
        """Constant value of e when optimisation is on (pure expressions only), else None."""
        if not self.optimize:
            return None
        if isinstance(e, A.IntLit):
            return e.value
        if isinstance(e, A.BoolLit):
            return -1 if e.value else 0
        if isinstance(e, A.Name) and not hasattr(e.sym, "kind") and not isinstance(e.sym, GlobalSym):
            return e.sym.value                  # ConstSym
        if isinstance(e, A.Unary):
            v = self.folded(e.operand)
            if v is None:
                return None
            return {"-": wrap16(-v), "~": wrap16(~v), "not": 0 if v else -1}[e.op]
        if isinstance(e, A.Binary):
            l, r = self.folded(e.left), self.folded(e.right)
            if l is None or r is None:
                return None
            return eval_binop(e.op, l, r)
        return None

    def expr(self, e):
        """Generate code leaving the value on the stack. Returns False only for builtins that
        leave nothing (poke/print/println used as statements)."""
        outer = self.cur_expr
        self.cur_expr = e.span
        try:
            return self._expr(e)
        finally:
            self.cur_expr = outer

    def _expr(self, e):
        v = self.folded(e)
        if v is not None and not isinstance(e, (A.IntLit, A.BoolLit)):
            self.push_const(v)
            return True
        if isinstance(e, A.IntLit):
            self.push_const(e.value)
        elif isinstance(e, A.BoolLit):
            self.emit("push constant 0")
            if e.value:
                self.emit("not")
        elif isinstance(e, A.Name):
            if hasattr(e.sym, "kind") or isinstance(e.sym, GlobalSym):
                self.emit(f"push {self.seg(e.sym)}")
            else:                               # constant: always inlined (no storage)
                self.push_const(e.sym.value)
        elif isinstance(e, A.Unary):
            self.expr(e.operand)
            self.emit({"-": "neg", "~": "not", "not": "not"}[e.op])
        elif isinstance(e, A.Binary):
            if e.op in ("and", "or"):
                self.short_circuit(e)
            else:
                self.expr(e.left)
                self.expr(e.right)
                if e.op in ARITH_CALLS:
                    self.emit(f"call {ARITH_CALLS[e.op]} 2")
                elif e.op in SIMPLE_OPS:
                    self.emit(SIMPLE_OPS[e.op])
                else:
                    self.emit(NEGATED_OPS[e.op])
                    self.emit("not")
        elif isinstance(e, A.Call):
            return self.call(e)
        else:
            raise ValueError(e)
        return True

    def short_circuit(self, e):
        # a and b: if a is false the result is false and b is not evaluated
        # a or b : if a is true  the result is true  and b is not evaluated
        l_short, l_end = self.label("SC"), self.label("SCEND")
        self.expr(e.left)
        if e.op == "and":
            self.emit("not")
        self.emit(f"if-goto {l_short}")
        self.expr(e.right)
        self.emit(f"goto {l_end}")
        self.emit(f"label {l_short}")
        self.emit("push constant 0")
        if e.op == "or":
            self.emit("not")
        self.emit(f"label {l_end}")

    def call(self, e):
        if e.target == "peek":
            self.expr(e.args[0])
            self.emit("pop pointer 1", note="peek: THAT = address")
            self.emit("push that 0")
            return True
        if e.target == "poke":
            self.expr(e.args[0])
            self.expr(e.args[1])
            self.emit("pop temp 0", note="poke: value")
            self.emit("pop pointer 1", note="poke: THAT = address")
            self.emit("push temp 0")
            self.emit("pop that 0")
            return False
        if e.target in ("print", "println"):
            for a in e.args:
                self.cur_expr = a.span
                if isinstance(a, A.StrLit):
                    self.print_chars(a.chars)
                elif a.type == "int":
                    self.expr(a)
                    self.emit("call Out.num 1")
                    self.emit("pop temp 0")
                else:
                    self.expr(a)
                    self.emit("call Out.truth 1")
                    self.emit("pop temp 0")
            if e.target == "println":
                self.cur_expr = e.span
                self.print_chars([10])
            return False
        for a in e.args:
            self.expr(a)
        self.emit(f"call {e.target.vm_name} {len(e.args)}")
        return True

    def print_chars(self, chars):
        """String literal -> direct writes to the display character port, two chars per word."""
        if not chars:
            return
        if len(chars) == 1:
            self.emit(f"push constant {OUT_CHR}")
            self.emit("pop pointer 1")
            self.emit(f"push constant {chars[0]}")
            self.emit("pop that 0", note=f"char {chars[0]!r}")
            return
        self.emit(f"push constant {OUT_CHR2}")
        self.emit("pop pointer 1", note="THAT = display 2-char port")
        for i in range(0, len(chars), 2):
            lo = chars[i]
            hi = chars[i + 1] if i + 1 < len(chars) else 0
            self.emit(f"push constant {lo | (hi << 8)}")
            self.emit("pop that 0", note=repr(bytes([c for c in (lo, hi) if c]).decode()))


def gen_module_init(m):
    """M.__init: store the initial values of the module's global variables."""
    gl = [g for g in m.globals.values() if g.init != 0]
    if not gl:
        return []
    out = [VMInstr(f"function {m.name}.__init 0", f"{m.name}.__init", None, None, "global initialisers")]
    for g in gl:
        fg = FuncGen(None, False)
        fg.f = type("F", (), {"vm_name": f"{m.name}.__init"})()
        fg.cur_stmt = g.decl.span
        fg.push_const(g.init)
        fg.emit(f"pop static {g.index}", note=f"var {g.name}")
        out += fg.out
    out += [VMInstr("push constant 0", f"{m.name}.__init"), VMInstr("return", f"{m.name}.__init")]
    return out


def gen_sys(entry, init_modules):
    f = "Sys.init"
    out = [VMInstr("function Sys.init 0", f, None, None, "generated by motionc: start-up")]
    for m in init_modules:
        out += [VMInstr(f"call {m}.__init 0", f), VMInstr("pop temp 0", f)]
    out += [VMInstr(f"call {entry}.main 0", f, None, None, "run the program"), VMInstr("pop temp 0", f),
            VMInstr("label HALT", f, None, None, "program finished: stop here forever"),
            VMInstr("goto HALT", f)]
    return out
