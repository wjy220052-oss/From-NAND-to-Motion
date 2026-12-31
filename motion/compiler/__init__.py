"""motionc: the Motion Language compiler (independent implementation, see docs/MOTION_LANGUAGE.md).

Pipeline: lexer -> parser (AST) -> semantic analysis (symbol table, types) -> VM code generator.
The VM output is translated by the project's existing VM translator and assembler.
"""
from .driver import CompileError, Program, compile_program  # noqa: F401
from .lexer import MotionError, tokenize  # noqa: F401
