"""Motion Language abstract syntax tree. Every node carries a source span."""
from dataclasses import dataclass, field
from typing import List, Optional


@dataclass
class Span:
    file: str
    line: int
    col: int
    end_line: int
    end_col: int

    def to_json(self):
        return {"file": self.file, "line": self.line, "col": self.col, "end_line": self.end_line,
                "end_col": self.end_col}


@dataclass
class Node:
    span: Span

    def kind(self):
        return type(self).__name__


# ---------------- expressions (sema fills .type: 'int' | 'bool' | 'str' | 'void')
@dataclass
class IntLit(Node):
    value: int                      # signed 16-bit value after folding the literal
    type: Optional[str] = None


@dataclass
class BoolLit(Node):
    value: bool
    type: Optional[str] = None


@dataclass
class StrLit(Node):
    chars: List[int]
    type: Optional[str] = None


@dataclass
class Name(Node):
    module: Optional[str]           # qualified constant Mod.NAME
    name: str
    type: Optional[str] = None
    sym: object = None              # resolved symbol (sema)


@dataclass
class Unary(Node):
    op: str                         # '-', '~', 'not'
    operand: Node
    type: Optional[str] = None


@dataclass
class Binary(Node):
    op: str
    left: Node
    right: Node
    type: Optional[str] = None


@dataclass
class Call(Node):
    module: Optional[str]
    name: str
    args: List[Node]
    type: Optional[str] = None
    target: object = None           # FuncSym or builtin name (sema)


# ---------------- statements
@dataclass
class VarDecl(Node):
    name: str
    decl_type: Optional[str]
    init: Node
    sym: object = None


@dataclass
class Assign(Node):
    name: str
    value: Node
    sym: object = None


@dataclass
class If(Node):
    cond: Node
    then: "Block"
    other: Optional[Node]           # Block or If or None


@dataclass
class While(Node):
    cond: Node
    body: "Block"


@dataclass
class Break(Node):
    pass


@dataclass
class Continue(Node):
    pass


@dataclass
class Return(Node):
    value: Optional[Node]


@dataclass
class ExprStmt(Node):
    expr: Node


@dataclass
class Block(Node):
    stmts: List[Node]


# ---------------- declarations
@dataclass
class Param(Node):
    name: str
    type: str


@dataclass
class FnDecl(Node):
    name: str
    params: List[Param]
    ret: str                        # 'void' if no '->'
    body: Block
    sym: object = None


@dataclass
class ConstDecl(Node):
    name: str
    value: Node


@dataclass
class GlobalDecl(Node):
    name: str
    decl_type: Optional[str]
    init: Node


@dataclass
class Module(Node):
    name: str
    decls: List[Node] = field(default_factory=list)


def to_json(node):
    """Generic JSON view of the AST (for the transparent-compiler trace)."""
    if isinstance(node, list):
        return [to_json(x) for x in node]
    if not isinstance(node, Node):
        return node
    d = {"node": node.kind(), "span": node.span.to_json()}
    for k, v in node.__dict__.items():
        if k in ("span", "sym", "target"):
            continue
        if isinstance(v, (Node, list)):
            d[k] = to_json(v)
        elif v is None or isinstance(v, (int, str, bool)):
            d[k] = v
    return d
