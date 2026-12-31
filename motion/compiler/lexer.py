"""Motion Language lexer: source text -> list of Token (with file/line/column spans)."""
from dataclasses import dataclass

KEYWORDS = {"fn", "var", "const", "if", "else", "while", "break", "continue", "return",
            "true", "false", "and", "or", "not", "int", "bool"}
# longest first
SYMBOLS = ["->", "==", "!=", "<=", ">=", "(", ")", "{", "}", ",", ";", ":", ".", "=", "<", ">",
           "+", "-", "*", "/", "%", "&", "|", "~"]
ESCAPES = {"n": 10, "t": 32, "\\": 92, "'": 39, '"': 34, "0": 0}


class MotionError(Exception):
    """A diagnostic with a source position. `kind` is 'syntax' or 'semantic'."""

    def __init__(self, kind, msg, file, line, col, source_line=None):
        self.kind, self.msg, self.file, self.line, self.col = kind, msg, file, line, col
        self.source_line = source_line
        super().__init__(self.render())

    def render(self):
        s = f"{self.file}:{self.line}:{self.col}: {self.kind} error: {self.msg}"
        if self.source_line is not None:
            s += "\n    " + self.source_line.rstrip("\n") + "\n    " + " " * (self.col - 1) + "^"
        return s


@dataclass
class Token:
    kind: str      # 'int', 'char', 'str', 'ident', 'kw', 'sym', 'eof'
    text: str      # exact source text
    value: object  # int value / decoded string / text
    file: str
    line: int
    col: int
    end_line: int
    end_col: int   # exclusive

    def to_json(self):
        return {"kind": self.kind, "text": self.text, "line": self.line, "col": self.col,
                "end_line": self.end_line, "end_col": self.end_col}


def tokenize(text, file="<src>"):
    lines = text.split("\n")
    toks = []
    i, line, col = 0, 1, 1
    n = len(text)

    def err(msg, l=None, c=None):
        l, c = l or line, c or col
        raise MotionError("syntax", msg, file, l, c, lines[l - 1] if 0 < l <= len(lines) else None)

    def adv(k):
        nonlocal i, line, col
        for _ in range(k):
            if text[i] == "\n":
                line, col = line + 1, 1
            else:
                col += 1
            i += 1

    while i < n:
        c = text[i]
        if c in " \t\r\n":
            adv(1)
            continue
        if text.startswith("//", i):
            while i < n and text[i] != "\n":
                adv(1)
            continue
        if text.startswith("/*", i):
            sl, sc = line, col
            j = text.find("*/", i + 2)
            if j < 0:
                err("unterminated block comment", sl, sc)
            adv(j + 2 - i)
            continue
        sl, sc, si = line, col, i
        if c.isdigit():
            if text.startswith(("0x", "0X"), i):
                j = i + 2
                while j < n and text[j] in "0123456789abcdefABCDEF_":
                    j += 1
                raw = text[i:j]
                digits = raw[2:].replace("_", "")
                if not digits:
                    err("hexadecimal literal needs digits")
                v = int(digits, 16)
                if v > 0xFFFF:
                    err(f"hexadecimal literal {raw} does not fit in 16 bits")
                kind = "hex"
            else:
                j = i
                while j < n and (text[j].isdigit() or text[j] == "_"):
                    j += 1
                raw = text[i:j]
                v = int(raw.replace("_", ""))
                if v > 32768:
                    err(f"integer literal {raw} is out of range (max 32767; -32768 is allowed)")
                kind = "int"
            if j < n and (text[j].isalpha() or text[j] == "_"):
                err(f"invalid character '{text[j]}' after number", sl, sc + (j - i))
            adv(j - i)
            toks.append(Token(kind, raw, v, file, sl, sc, line, col))
            continue
        if c.isalpha() or c == "_":
            j = i
            while j < n and (text[j].isalnum() or text[j] == "_"):
                j += 1
            word = text[i:j]
            adv(j - i)
            toks.append(Token("kw" if word in KEYWORDS else "ident", word, word, file, sl, sc, line, col))
            continue
        if c in "'\"":
            q = c
            j = i + 1
            out = []
            while True:
                if j >= n or text[j] == "\n":
                    err("unterminated string literal" if q == '"' else "unterminated character literal", sl, sc)
                ch = text[j]
                if ch == q:
                    break
                if ch == "\\":
                    if j + 1 >= n or text[j + 1] not in ESCAPES:
                        err(f"unknown escape sequence '\\{text[j + 1] if j + 1 < n else ''}'", sl, sc + (j - i))
                    out.append(ESCAPES[text[j + 1]])
                    j += 2
                    continue
                if not (32 <= ord(ch) < 127):
                    err(f"character {ch!r} is not printable ASCII", sl, sc + (j - i))
                out.append(ord(ch))
                j += 1
            raw = text[i:j + 1]
            adv(j + 1 - i)
            if q == "'":
                if len(out) != 1:
                    err("character literal must contain exactly one character", sl, sc)
                toks.append(Token("char", raw, out[0], file, sl, sc, line, col))
            else:
                toks.append(Token("str", raw, out, file, sl, sc, line, col))
            continue
        for s in SYMBOLS:
            if text.startswith(s, i):
                adv(len(s))
                toks.append(Token("sym", s, s, file, sl, sc, line, col))
                break
        else:
            err(f"unexpected character {c!r}")
    toks.append(Token("eof", "", None, file, line, col, line, col))
    return toks
