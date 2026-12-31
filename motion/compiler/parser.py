"""Motion Language recursive-descent parser: tokens -> AST (motion/compiler/mast.py).

Precedence (lowest first):  or  <  and  <  not  <  comparison (non-associative)
                            <  |  <  &  <  + -  <  * / %  <  unary - ~  <  call/primary
"""
from .lexer import MotionError, tokenize
from . import mast as A

COMPARE = ("==", "!=", "<", "<=", ">", ">=")


class Parser:
    def __init__(self, tokens, text, file):
        self.t, self.k, self.file = tokens, 0, file
        self.lines = text.split("\n")

    # ---------------- helpers
    def peek(self, o=0):
        return self.t[min(self.k + o, len(self.t) - 1)]

    def err(self, msg, tok=None):
        tok = tok or self.peek()
        src = self.lines[tok.line - 1] if 0 < tok.line <= len(self.lines) else None
        raise MotionError("syntax", msg, self.file, tok.line, tok.col, src)

    def at(self, kind, text=None):
        tk = self.peek()
        return tk.kind == kind and (text is None or tk.text == text)

    def accept(self, kind, text=None):
        if self.at(kind, text):
            self.k += 1
            return self.t[self.k - 1]
        return None

    def expect(self, kind, text=None, what=None):
        tk = self.accept(kind, text)
        if tk is None:
            got = self.peek()
            desc = repr(got.text) if got.kind != "eof" else "end of file"
            self.err(f"expected {what or repr(text or kind)}, found {desc}")
        return tk

    def span(self, a, b=None):
        b = b or self.t[self.k - 1]
        return A.Span(self.file, a.line, a.col, b.end_line, b.end_col)

    def nspan(self, a_node, b_node):
        return A.Span(self.file, a_node.span.line, a_node.span.col, b_node.span.end_line, b_node.span.end_col)

    # ---------------- declarations
    def module(self, name):
        first = self.peek()
        decls = []
        while not self.at("eof"):
            if self.at("kw", "fn"):
                decls.append(self.fn_decl())
            elif self.at("kw", "const"):
                decls.append(self.const_decl())
            elif self.at("kw", "var"):
                decls.append(self.global_decl())
            else:
                self.err("expected 'fn', 'const' or 'var' at module level")
        return A.Module(self.span(first, self.peek()), name, decls)

    def type_name(self):
        tk = self.peek()
        if tk.kind == "kw" and tk.text in ("int", "bool"):
            self.k += 1
            return tk.text
        self.err("expected a type ('int' or 'bool')")

    def ident(self, what="a name"):
        tk = self.expect("ident", what=what)
        if tk.text.startswith("__"):
            self.err("names starting with '__' are reserved for the compiler", tk)
        return tk

    def fn_decl(self):
        start = self.expect("kw", "fn")
        name = self.ident("function name").text
        self.expect("sym", "(")
        params = []
        if not self.at("sym", ")"):
            while True:
                p = self.ident("parameter name")
                self.expect("sym", ":", what="':' and a parameter type")
                params.append(A.Param(self.span(p), p.text, self.type_name()))
                if not self.accept("sym", ","):
                    break
        self.expect("sym", ")")
        ret = "void"
        if self.accept("sym", "->"):
            ret = self.type_name()
        body = self.block()
        return A.FnDecl(self.span(start), name, params, ret, body)

    def const_decl(self):
        start = self.expect("kw", "const")
        name = self.ident("constant name").text
        self.expect("sym", "=")
        v = self.expr()
        self.expect("sym", ";", what="';'")
        return A.ConstDecl(self.span(start), name, v)

    def global_decl(self):
        start = self.expect("kw", "var")
        name = self.ident("variable name").text
        t = self.type_name() if self.accept("sym", ":") else None
        self.expect("sym", "=", what="'=' and an initial value (variables are always initialised)")
        v = self.expr()
        self.expect("sym", ";", what="';'")
        return A.GlobalDecl(self.span(start), name, t, v)

    # ---------------- statements
    def block(self):
        start = self.expect("sym", "{", what="'{'")
        stmts = []
        while not self.at("sym", "}"):
            if self.at("eof"):
                self.err("missing '}'")
            stmts.append(self.statement())
        self.expect("sym", "}")
        return A.Block(self.span(start), stmts)

    def statement(self):
        tk = self.peek()
        if self.at("kw", "var"):
            self.k += 1
            name = self.ident("variable name").text
            t = self.type_name() if self.accept("sym", ":") else None
            self.expect("sym", "=", what="'=' and an initial value (variables are always initialised)")
            v = self.expr()
            self.expect("sym", ";", what="';'")
            return A.VarDecl(self.span(tk), name, t, v)
        if self.at("kw", "if"):
            return self.if_stmt()
        if self.at("kw", "while"):
            self.k += 1
            self.expect("sym", "(", what="'(' after 'while'")
            c = self.expr()
            self.expect("sym", ")")
            body = self.block()
            return A.While(self.span(tk), c, body)
        if self.at("kw", "break"):
            self.k += 1
            self.expect("sym", ";", what="';'")
            return A.Break(self.span(tk))
        if self.at("kw", "continue"):
            self.k += 1
            self.expect("sym", ";", what="';'")
            return A.Continue(self.span(tk))
        if self.at("kw", "return"):
            self.k += 1
            v = None if self.at("sym", ";") else self.expr()
            self.expect("sym", ";", what="';'")
            return A.Return(self.span(tk), v)
        if self.at("ident") and self.peek(1).kind == "sym" and self.peek(1).text == "=":
            name = self.ident().text
            self.k += 1
            v = self.expr()
            self.expect("sym", ";", what="';'")
            return A.Assign(self.span(tk), name, v)
        e = self.expr()
        self.expect("sym", ";", what="';'")
        return A.ExprStmt(self.span(tk), e)

    def if_stmt(self):
        tk = self.expect("kw", "if")
        self.expect("sym", "(", what="'(' after 'if'")
        c = self.expr()
        self.expect("sym", ")")
        then = self.block()
        other = None
        if self.accept("kw", "else"):
            other = self.if_stmt() if self.at("kw", "if") else self.block()
        return A.If(self.span(tk), c, then, other)

    # ---------------- expressions
    def expr(self):
        return self.or_expr()

    def or_expr(self):
        left = self.and_expr()
        while self.at("kw", "or"):
            self.k += 1
            right = self.and_expr()
            left = A.Binary(self.nspan(left, right), "or", left, right)
        return left

    def and_expr(self):
        left = self.not_expr()
        while self.at("kw", "and"):
            self.k += 1
            right = self.not_expr()
            left = A.Binary(self.nspan(left, right), "and", left, right)
        return left

    def not_expr(self):
        if self.at("kw", "not"):
            tk = self.peek()
            self.k += 1
            e = self.not_expr()
            return A.Unary(A.Span(self.file, tk.line, tk.col, e.span.end_line, e.span.end_col), "not", e)
        return self.compare()

    def compare(self):
        left = self.bit_or()
        if self.peek().kind == "sym" and self.peek().text in COMPARE:
            op = self.peek().text
            self.k += 1
            right = self.bit_or()
            left = A.Binary(self.nspan(left, right), op, left, right)
            if self.peek().kind == "sym" and self.peek().text in COMPARE:
                self.err("comparisons cannot be chained; use 'and' (e.g. a < b and b < c)")
        return left

    def _left_assoc(self, ops, sub):
        left = sub()
        while self.peek().kind == "sym" and self.peek().text in ops:
            op = self.peek().text
            self.k += 1
            right = sub()
            left = A.Binary(self.nspan(left, right), op, left, right)
        return left

    def bit_or(self):
        return self._left_assoc(("|",), self.bit_and)

    def bit_and(self):
        return self._left_assoc(("&",), self.additive)

    def additive(self):
        return self._left_assoc(("+", "-"), self.multiplicative)

    def multiplicative(self):
        return self._left_assoc(("*", "/", "%"), self.unary)

    def unary(self):
        tk = self.peek()
        if tk.kind == "sym" and tk.text in ("-", "~"):
            self.k += 1
            # -32768: the only place where the literal 32768 is legal
            if tk.text == "-" and self.at("int") and self.peek().value == 32768:
                lit = self.peek()
                self.k += 1
                return A.IntLit(self.span(tk), -32768)
            e = self.unary()
            return A.Unary(A.Span(self.file, tk.line, tk.col, e.span.end_line, e.span.end_col), tk.text, e)
        return self.primary()

    def primary(self):
        tk = self.peek()
        if tk.kind == "int":
            if tk.value == 32768:
                self.err("integer literal 32768 is out of range (only -32768 is allowed)")
            self.k += 1
            return A.IntLit(self.span(tk), tk.value)
        if tk.kind == "hex":
            self.k += 1
            v = tk.value - 0x10000 if tk.value & 0x8000 else tk.value
            return A.IntLit(self.span(tk), v)
        if tk.kind == "char":
            self.k += 1
            return A.IntLit(self.span(tk), tk.value)
        if tk.kind == "str":
            self.k += 1
            return A.StrLit(self.span(tk), tk.value)
        if tk.kind == "kw" and tk.text in ("true", "false"):
            self.k += 1
            return A.BoolLit(self.span(tk), tk.text == "true")
        if tk.kind == "sym" and tk.text == "(":
            self.k += 1
            e = self.expr()
            self.expect("sym", ")")
            return e
        if tk.kind == "ident":
            self.k += 1
            module, name = None, tk.text
            if self.accept("sym", "."):
                module, name = name, self.expect("ident", what="a name after '.'").text
            if self.accept("sym", "("):
                args = []
                if not self.at("sym", ")"):
                    while True:
                        args.append(self.expr())
                        if not self.accept("sym", ","):
                            break
                self.expect("sym", ")", what="')' or ','")
                return A.Call(self.span(tk), module, name, args)
            return A.Name(self.span(tk), module, name)
        desc = repr(tk.text) if tk.kind != "eof" else "end of file"
        self.err(f"expected an expression, found {desc}")


def parse(text, file, module_name):
    toks = tokenize(text, file)
    return Parser(toks, text, file).module(module_name), toks
