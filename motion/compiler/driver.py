"""motionc driver: source files -> checked AST -> VM (only functions reachable from main)."""
import glob
import os
import re
from dataclasses import dataclass, field

from . import mast as A
from .codegen import FuncGen, gen_module_init, gen_sys
from .lexer import MotionError
from .parser import parse
from .semantic import SemanticErrors, analyse

STD_DIR = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "std")
REPO = os.path.dirname(os.path.dirname(STD_DIR))
MODULE_RE = re.compile(r"^[A-Za-z][A-Za-z0-9_]*$")


class CompileError(Exception):
    def __init__(self, diagnostics):
        self.diagnostics = diagnostics          # list of MotionError (or plain strings for link errors)
        super().__init__("\n".join(d.render() if isinstance(d, MotionError) else str(d) for d in diagnostics))


@dataclass
class Program:
    entry: str
    sources: dict                               # file -> text
    tokens: dict                                # file -> [Token]
    asts: dict                                  # module -> Module AST
    modules: dict                               # module -> ModuleSym
    vm: dict = field(default_factory=dict)      # module (incl. Sys) -> [VMInstr], reachable code only
    reachable: list = field(default_factory=list)
    optimize: bool = False

    def vm_text(self, module):
        return "\n".join(i.text for i in self.vm[module]) + "\n"


def module_name(path):
    name = os.path.splitext(os.path.basename(path))[0]
    if not MODULE_RE.match(name):
        raise CompileError([f"{path}: file name must be a valid module name (letters, digits, _), got '{name}'"])
    return name


def compile_program(paths, optimize=False, std_dir=STD_DIR, use_std=True):
    files = [(p, False) for p in paths]
    if use_std:
        user_mods = {module_name(p) for p in paths}
        files += [(p, True) for p in sorted(glob.glob(os.path.join(std_dir, "*.mo")))
                  if module_name(p) not in user_mods]
    sources, tokens, parsed, asts, diags = {}, {}, [], {}, []
    for p, is_std in files:
        with open(p, encoding="utf-8") as f:
            text = f.read()
        if is_std:
            rel = "std/" + os.path.basename(p)
        else:
            ap = os.path.abspath(p)
            rel = os.path.relpath(ap, REPO).replace("\\", "/") if ap.startswith(REPO) else p
        sources[rel] = text
        try:
            mod, toks = parse(text, rel, module_name(p))
        except MotionError as e:
            diags.append(e)
            continue
        tokens[rel] = toks
        parsed.append((mod, rel, is_std))
        asts[mod.name] = mod
    if diags:
        raise CompileError(diags)
    try:
        modules = analyse(parsed, sources)
    except SemanticErrors as e:
        raise CompileError(e.errors)

    entry = module_name(paths[0])
    main = modules[entry].funcs.get("main")
    if main is None or main.params or main.ret != "void":
        raise CompileError([f"{paths[0]}: the program module '{entry}' needs 'fn main()' "
                            f"(no parameters, no return value)"])

    # ---- generate every function, then keep only what is reachable from Sys.init
    code = {}
    for m in modules.values():
        for f in m.funcs.values():
            code[f.vm_name] = FuncGen(f, optimize).function()
    inits = {m.name: gen_module_init(m) for m in modules.values()}
    graph = {name: {i.text.split()[1] for i in body if i.text.startswith("call ")} for name, body in code.items()}
    reach, todo = set(), [f"{entry}.main"]
    while todo:
        n = todo.pop()
        if n in reach:
            continue
        reach.add(n)
        for c in graph.get(n, ()):
            if c not in code:
                raise CompileError([f"link error: {n} calls {c}, which is not defined "
                                    f"(is the standard library module missing?)"])
            todo.append(c)
    order = [f"{m.name}.{f.name}" for m in modules.values() for f in m.funcs.values()]
    reachable = [n for n in order if n in reach]
    init_mods = [m for m in modules if inits[m] and any(n.startswith(m + ".") for n in reachable)]
    vm = {"Sys": gen_sys(entry, init_mods)}
    for m in modules:
        body = (inits[m] if m in init_mods else []) + [i for n in reachable if n.startswith(m + ".") for i in code[n]]
        if body:
            vm[m] = body
    return Program(entry, sources, tokens, asts, modules, vm, reachable, optimize)
