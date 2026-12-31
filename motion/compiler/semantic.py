"""Semantic analysis: name resolution, scopes, types, constant evaluation, control-flow checks.

All errors are collected (one per offending construct) and raised together as SemanticErrors.
"""
from . import mast as A
from .lexer import MotionError
from .symbols import (BUILTINS, RESERVED_MODULES, ConstSym, FuncSym, GlobalSym, LocalSym, ModuleSym)


def wrap16(v):
    return ((v + 32768) & 0xFFFF) - 32768


def tdiv(a, b):
    """Motion '/' : truncation toward zero, x / 0 = 0, wraps (-32768 / -1 = -32768)."""
    if b == 0:
        return 0
    q = abs(a) // abs(b)
    return wrap16(q if (a < 0) == (b < 0) else -q)


def tmod(a, b):
    """Motion '%' : x % 0 = x, otherwise a - (a / b) * b (sign follows the dividend)."""
    if b == 0:
        return a
    return wrap16(a - tdiv(a, b) * b)


def eval_binop(op, a, b):
    """Constant evaluation with exactly the run-time semantics (16-bit two's complement)."""
    if op == "+":
        return wrap16(a + b)
    if op == "-":
        return wrap16(a - b)
    if op == "*":
        return wrap16(a * b)
    if op == "/":
        return tdiv(a, b)
    if op == "%":
        return tmod(a, b)
    if op == "&":
        return wrap16((a & 0xFFFF) & (b & 0xFFFF))
    if op == "|":
        return wrap16((a & 0xFFFF) | (b & 0xFFFF))
    t = {"==": a == b, "!=": a != b, "<": a < b, "<=": a <= b, ">": a > b, ">=": a >= b}
    if op in t:
        return -1 if t[op] else 0
    if op == "and":
        return -1 if (a and b) else 0
    if op == "or":
        return -1 if (a or b) else 0
    raise ValueError(op)


class SemanticErrors(Exception):
    def __init__(self, errors):
        self.errors = errors
        super().__init__("\n".join(e.render() for e in errors))


class Analyzer:
    def __init__(self, sources):
        self.sources = sources          # file -> text
        self.errors = []
        self.modules = {}

    def error(self, node, msg):
        f = node.span.file
        lines = self.sources.get(f, "").split("\n")
        src = lines[node.span.line - 1] if 0 < node.span.line <= len(lines) else None
        self.errors.append(MotionError("semantic", msg, f, node.span.line, node.span.col, src))

    # ------------------------------------------------------------ declarations
    def declare(self, mod_ast, file, is_std):
        if mod_ast.name in RESERVED_MODULES:
            self.error(mod_ast, f"module name '{mod_ast.name}' is reserved")
        if mod_ast.name in self.modules:
            self.error(mod_ast, f"duplicate module '{mod_ast.name}'")
            return
        m = ModuleSym(mod_ast.name, file, mod_ast, is_std=is_std)
        self.modules[m.name] = m
        names = {}
        for d in mod_ast.decls:
            if d.name in names:
                self.error(d, f"'{d.name}' is already declared in module {m.name} "
                              f"(line {names[d.name].span.line})")
                continue
            names[d.name] = d
            if isinstance(d, A.FnDecl):
                if d.name in BUILTINS:
                    self.error(d, f"'{d.name}' is a built-in function and cannot be redefined")
                params = []
                for i, p in enumerate(d.params):
                    if any(q.name == p.name for q in params):
                        self.error(p, f"duplicate parameter '{p.name}'")
                    params.append(LocalSym(p.name, p.type, "argument", i, p))
                d.sym = m.funcs[d.name] = FuncSym(m.name, d.name, params, d.ret, d)
            elif isinstance(d, A.ConstDecl):
                m.consts[d.name] = ConstSym(m.name, d.name, d)
            elif isinstance(d, A.GlobalDecl):
                m.globals[d.name] = GlobalSym(m.name, d.name, d.decl_type or "?", len(m.globals), 0, d)

    # ------------------------------------------------------------ constants
    def const_value(self, c):
        if c.state == "done":
            return c.type, c.value
        if c.state == "busy":
            self.error(c.decl, f"constant '{c.name}' is defined in terms of itself")
            c.state, c.type, c.value = "done", "int", 0
            return c.type, c.value
        c.state = "busy"
        r = self.fold(c.decl.value, self.modules[c.module], strict=True)
        c.type, c.value = r if r else ("int", 0)
        if c.type == "str":
            self.error(c.decl, "constants must be int or bool, not a string")
        c.state = "done"
        return c.type, c.value

    def fold(self, e, mod, strict):
        """Return (type, value) if e is a compile-time constant, else None.
        strict=True reports an error when it is not."""
        if isinstance(e, A.IntLit):
            return "int", e.value
        if isinstance(e, A.BoolLit):
            return "bool", -1 if e.value else 0
        if isinstance(e, A.Name):
            c = self.lookup_const(e, mod, report=strict)
            if c is None:
                if strict:
                    self.error(e, f"'{e.name}' is not a constant (only constants may appear here)")
                return None
            return self.const_value(c)
        if isinstance(e, A.Unary):
            r = self.fold(e.operand, mod, strict)
            if r is None:
                return None
            t, v = r
            if e.op == "-" and t == "int":
                return "int", wrap16(-v)
            if e.op == "~" and t == "int":
                return "int", wrap16(~v)
            if e.op == "not" and t == "bool":
                return "bool", 0 if v else -1
            if strict:
                self.error(e, f"operator '{e.op}' cannot be applied to {t}")
            return None
        if isinstance(e, A.Binary):
            l = self.fold(e.left, mod, strict)
            r = self.fold(e.right, mod, strict)
            if l is None or r is None:
                return None
            t = self.binary_type(e, l[0], r[0], report=strict)
            if t is None:
                return None
            return t, eval_binop(e.op, l[1], r[1])
        if strict:
            self.error(e, "a constant expression is required here (no calls, variables or strings)")
        return None

    def lookup_const(self, e, mod, report):
        if e.module is not None:
            m = self.modules.get(e.module)
            if m is None:
                if report:
                    self.error(e, f"unknown module '{e.module}'")
                return None
            return m.consts.get(e.name)
        return mod.consts.get(e.name)

    # ------------------------------------------------------------ types
    def binary_type(self, e, lt, rt, report=True):
        op = e.op
        if lt == "str" or rt == "str":
            if report:
                self.error(e, "string literals can only be used as arguments of print/println")
            return None
        if op in ("+", "-", "*", "/", "%", "&", "|"):
            if lt == rt == "int":
                return "int"
            if report:
                self.error(e, f"operator '{op}' needs int operands, got {lt} and {rt}")
            return None
        if op in ("<", "<=", ">", ">="):
            if lt == rt == "int":
                return "bool"
            if report:
                self.error(e, f"comparison '{op}' needs int operands, got {lt} and {rt}")
            return None
        if op in ("==", "!="):
            if lt == rt and lt in ("int", "bool"):
                return "bool"
            if report:
                self.error(e, f"'{op}' needs two operands of the same type, got {lt} and {rt}")
            return None
        if op in ("and", "or"):
            if lt == rt == "bool":
                return "bool"
            if report:
                self.error(e, f"'{op}' needs bool operands, got {lt} and {rt} (use & | for int bit operations)")
            return None
        raise ValueError(op)

    # ------------------------------------------------------------ functions
    def check_all(self):
        for m in self.modules.values():
            for c in m.consts.values():
                self.const_value(c)
            for g in m.globals.values():
                r = self.fold(g.decl.init, m, strict=True)
                if r:
                    t, v = r
                    if g.decl.decl_type and g.decl.decl_type != t:
                        self.error(g.decl, f"global '{g.name}' is declared {g.decl.decl_type} but initialised with {t}")
                    g.type, g.init = g.decl.decl_type or t, v
                else:
                    g.type = g.decl.decl_type or "int"
        for m in self.modules.values():
            for f in m.funcs.values():
                self.check_function(m, f)
        if self.errors:
            raise SemanticErrors(self.errors)

    def check_function(self, m, f):
        self.mod, self.fn = m, f
        self.scopes = [{p.name: p for p in f.params}]
        self.loop_depth = 0
        for p in f.params:
            self.check_not_module_name(p, p.name)
        falls = self.block(f.decl.body, new_scope=False)
        if f.ret != "void" and falls:
            self.error(f.decl, f"function '{f.name}' must return a {f.ret} value on every path")

    def check_not_module_name(self, node, name):
        if name in self.mod.globals or name in self.mod.consts:
            self.error(node, f"'{name}' would hide the module-level {'constant' if name in self.mod.consts else 'variable'}"
                             f" of the same name; choose another name")

    def find_local(self, name):
        for s in reversed(self.scopes):
            if name in s:
                return s[name]
        return None

    def block(self, b, new_scope=True):
        """Check a block; return True if control can fall off its end."""
        if new_scope:
            self.scopes.append({})
        falls, reported = True, False
        for s in b.stmts:
            if not falls and not reported:
                self.error(s, "unreachable statement (after return/break/continue)")
                reported = True
            falls = self.stmt(s) and falls
        if new_scope:
            self.scopes.pop()
        return falls

    def stmt(self, s):
        if isinstance(s, A.VarDecl):
            t = self.expr(s.init)
            if t == "void":
                self.error(s.init, "this call has no value")
            elif t == "str":
                self.error(s.init, "string literals can only be used as arguments of print/println")
                t = None
            if s.decl_type and t not in (None, s.decl_type):
                self.error(s, f"variable '{s.name}' is declared {s.decl_type} but initialised with {t}")
            if self.find_local(s.name):
                self.error(s, f"'{s.name}' is already declared in this function (no shadowing)")
            self.check_not_module_name(s, s.name)
            sym = LocalSym(s.name, s.decl_type or (t if t in ("int", "bool") else "int"), "local",
                           len(self.fn.locals), s, len(self.scopes) - 1)
            self.fn.locals.append(sym)
            self.scopes[-1][s.name] = sym
            s.sym = sym
            return True
        if isinstance(s, A.Assign):
            t = self.expr(s.value)
            sym = self.find_local(s.name) or self.mod.globals.get(s.name)
            if sym is None:
                if s.name in self.mod.consts:
                    self.error(s, f"cannot assign to constant '{s.name}'")
                else:
                    self.error(s, f"unknown variable '{s.name}' (declare it with 'var')")
                return True
            s.sym = sym
            if t not in (None, sym.type):
                self.error(s, f"cannot assign {t} to '{s.name}' of type {sym.type}")
            return True
        if isinstance(s, A.If):
            self.cond(s.cond, "if")
            f1 = self.block(s.then)
            if s.other is None:
                return True
            f2 = self.block(s.other) if isinstance(s.other, A.Block) else self.stmt(s.other)
            return f1 or f2
        if isinstance(s, A.While):
            self.cond(s.cond, "while")
            self.loop_depth += 1
            self.has_break = getattr(self, "has_break", [])
            self.has_break.append(False)
            self.block(s.body)
            broke = self.has_break.pop()
            self.loop_depth -= 1
            infinite = isinstance(s.cond, A.BoolLit) and s.cond.value
            return not infinite or broke
        if isinstance(s, (A.Break, A.Continue)):
            if self.loop_depth == 0:
                self.error(s, f"'{'break' if isinstance(s, A.Break) else 'continue'}' outside a loop")
            elif isinstance(s, A.Break):
                self.has_break[-1] = True
            return False
        if isinstance(s, A.Return):
            if s.value is None:
                if self.fn.ret != "void":
                    self.error(s, f"function '{self.fn.name}' must return a {self.fn.ret} value")
            else:
                t = self.expr(s.value)
                if self.fn.ret == "void":
                    self.error(s, f"function '{self.fn.name}' has no return type; remove the value "
                                  f"or declare '-> {t}'")
                elif t not in (None, self.fn.ret):
                    self.error(s, f"function '{self.fn.name}' returns {self.fn.ret}, not {t}")
            return False
        if isinstance(s, A.ExprStmt):
            if not isinstance(s.expr, A.Call):
                self.error(s, "this expression has no effect (only calls may stand alone)")
            self.expr(s.expr, stmt=True)
            return True
        raise ValueError(s)

    def cond(self, e, what):
        t = self.expr(e)
        if t not in (None, "bool"):
            self.error(e, f"'{what}' condition must be bool, got {t} (compare explicitly, e.g. x != 0)")

    def expr(self, e, stmt=False):
        t = self._expr(e, stmt)
        e.type = t
        return t

    def _expr(self, e, stmt):
        if isinstance(e, A.IntLit):
            return "int"
        if isinstance(e, A.BoolLit):
            return "bool"
        if isinstance(e, A.StrLit):
            return "str"
        if isinstance(e, A.Name):
            if e.module is None:
                sym = self.find_local(e.name) or self.mod.globals.get(e.name)
                if sym is not None:
                    e.sym = sym
                    return sym.type
                c = self.mod.consts.get(e.name)
            else:
                if e.module not in self.modules:
                    self.error(e, f"unknown module '{e.module}'")
                    return None
                om = self.modules[e.module]
                if e.name in om.globals:
                    self.error(e, f"'{e.module}.{e.name}' is a variable; module variables are private "
                                  f"(use a function to access it)")
                    return None
                c = om.consts.get(e.name)
            if c is None:
                self.error(e, f"unknown name '{e.name if e.module is None else e.module + '.' + e.name}'")
                return None
            e.sym = c
            return self.const_value(c)[0]
        if isinstance(e, A.Unary):
            t = self.expr(e.operand)
            if t is None:
                return None
            if e.op in ("-", "~"):
                if t != "int":
                    self.error(e, f"operator '{e.op}' needs an int operand, got {t}")
                    return None
                return "int"
            if t != "bool":
                self.error(e, f"'not' needs a bool operand, got {t} (use ~ for int bit inversion)")
                return None
            return "bool"
        if isinstance(e, A.Binary):
            lt, rt = self.expr(e.left), self.expr(e.right)
            if lt is None or rt is None:
                return None
            return self.binary_type(e, lt, rt)
        if isinstance(e, A.Call):
            return self.call(e, stmt)
        raise ValueError(e)

    def call(self, e, stmt):
        arg_types = [self.expr(a) for a in e.args]
        if e.module is None and e.name in BUILTINS:
            params, ret = BUILTINS[e.name]
            e.target = e.name
            if params is None:          # print / println: any int, bool or string literal
                for a, t in zip(e.args, arg_types):
                    if t == "void":
                        self.error(a, "this call has no value to print")
                    elif t in ("int", "bool"):
                        helper = "num" if t == "int" else "truth"
                        out = self.modules.get("Out")
                        if out is None or helper not in out.funcs:
                            self.error(a, f"printing {t} values needs the standard module Out (Out.{helper})")
                        else:
                            self.fn.callees.add(f"Out.{helper}")
            else:
                self.check_args(e, params, arg_types)
            if ret == "void" and not stmt:
                self.error(e, f"'{e.name}' has no value")
            return ret
        mod = self.modules.get(e.module) if e.module else self.mod
        if mod is None:
            self.error(e, f"unknown module '{e.module}'")
            return None
        f = mod.funcs.get(e.name)
        if f is None:
            where = f"module {mod.name}" if e.module else f"module {mod.name} (use Module.{e.name} for other modules)"
            self.error(e, f"unknown function '{e.name}' in {where}")
            return None
        e.target = f
        self.fn.callees.add(f.vm_name)
        self.check_args(e, [p.type for p in f.params], arg_types)
        if f.ret == "void" and not stmt:
            self.error(e, f"function '{f.name}' has no return value")
        return f.ret

    def check_args(self, e, params, types):
        if len(params) != len(types):
            self.error(e, f"'{e.name}' expects {len(params)} argument(s), got {len(types)}")
            return
        for i, (p, t) in enumerate(zip(params, types)):
            if t == "str":
                self.error(e.args[i], "string literals can only be used as arguments of print/println")
            elif t not in (None, p):
                self.error(e.args[i], f"argument {i + 1} of '{e.name}' must be {p}, got {t}")


def analyse(parsed, sources):
    """parsed: list of (module_ast, file, is_std). Returns dict of ModuleSym."""
    an = Analyzer(sources)
    for mod_ast, file, is_std in parsed:
        an.declare(mod_ast, file, is_std)
    if an.errors:
        raise SemanticErrors(an.errors)
    an.check_all()
    return an.modules
