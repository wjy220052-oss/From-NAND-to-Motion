# Motion Language — specification v1.1

Motion Language is the project's own small, general-purpose programming language for the FPGA Hack computer.
**The VM translator and the assembler named below are not in this repository**, see [COURSE_PARTS.md](COURSE_PARTS.md).
It is compiled by **motionc**, an independent compiler written for this project (`motion/compiler/`), to the
Nand2Tetris VM; from there the existing V1.0 chain (the user's VM translator → `tools/hackasm.py`) produces
Hack machine code for the FPGA CPU.

```
program.mo + motion/std/*.mo
   │ motionc: lexer → parser (AST) → semantic analysis (symbol table, types) → VM code generator
   ▼
*.vm  ──► user's VM Translator (toolchain/vm_translator/VMTranslator.c, unchanged)
   ▼
*.asm ──► tools/hackasm.py ──► *.hack ──► ROM of the Hack computer (RTL) ──► EGo1 FPGA
```
No Jack source and no JackCompiler is involved: motionc emits VM directly. Its runtime library (`motion/std`)
is itself written in Motion Language. The V1.0 Jack programs and libraries remain unchanged as a comparison and
fallback.

## 1. Lexical structure
- Comments: `// to end of line`, `/* block */`.
- Identifiers: letter or `_`, then letters/digits/`_`. Names starting with `__` are reserved.
- Keywords: `fn var const if else while break continue return true false and or not int bool`.
- Integer literals: decimal `0..32767` (`-32768` is accepted only written as `-32768`), hexadecimal
  `0x0000..0xFFFF` (bit pattern, e.g. `0xFFFF` = -1), `_` may separate digits.
- Character literals: `'A'` → its ASCII code (int). String literals: `"TEXT"`. Escapes: `\n \\ \' \" \0`,
  `\t` (shown as a space). Only printable ASCII.

## 2. Program structure
A program is one or more `.mo` files; each file is a **module** named after the file (`turn.mo` → `turn`).
The first file is the program; it must define `fn main()` (no parameters, no result). The standard modules
(`Math`, `Out`, `Board`, `Robot`, `Move`) are always available.

```
const NAME = <constant expression>;          // compile-time int/bool constant, public: Mod.NAME
var name[: type] = <constant expression>;    // module variable (VM static), private to its module
fn name(p: type, ...) [-> type] { ... }      // function; public: Mod.name(...)
```
Inside a module, its own functions and constants are used unqualified; others as `Module.name`.

## 3. Types and values
| type | values | representation |
|---|---|---|
| `int` | -32768 .. 32767 | 16-bit two's complement |
| `bool` | `true`, `false` | true = -1 (all ones), false = 0 |
| string literal | only as an argument of `print`/`println` | not stored |

There are no implicit conversions. `if`/`while` conditions must be `bool` (write `x != 0`).

## 4. Integer semantics (normative; the compiler's constant folding uses the same rules)
- `+ - *` and unary `-` wrap modulo 65536: `32767 + 1 == -32768`, `200 * 200 == -25536`, `-(-32768) == -32768`.
- `/` truncates toward zero: `-7 / 2 == -3`. `x / 0 == 0`. `-32768 / -1 == -32768`.
- `%` is `x - (x / y) * y` (sign of the dividend): `-7 % 2 == -1`. `x % 0 == x`.
- `&`, `|`, `~` are bitwise on the 16-bit pattern.
- Comparisons `< <= > >=` are mathematically correct for all values (no overflow; the VM translator's
  `lt`/`gt` compare signs first).
- `*`, `/`, `%` call `Math.mul/div/mod` (motion/std/Math.mo); the CPU has no multiply/divide instruction.

## 5. Operators (lowest to highest precedence)
| level | operators | operand → result |
|---|---|---|
| 1 | `or` | bool → bool, short-circuit (right side not evaluated if left is true) |
| 2 | `and` | bool → bool, short-circuit |
| 3 | `not` (prefix) | bool → bool |
| 4 | `== !=` / `< <= > >=` | same type / int → bool; **not chainable** (`a < b < c` is an error) |
| 5 | `|` | int → int |
| 6 | `&` | int → int |
| 7 | `+ -` | int → int (left associative) |
| 8 | `* / %` | int → int (left associative) |
| 9 | unary `-` `~` | int → int |
| 10 | call `f(...)`, `M.f(...)`, parentheses | |

So `flags & 3 == 3` means `(flags & 3) == 3`, and `not a == b` means `not (a == b)`.

## 6. Statements
**Module variables and restart.** Initial values other than 0 are written at every program start. A variable declared with 0 or `false` is *not* written: it is 0
after the FPGA has been configured, but the CPU reset (button S4) does not clear the RAM, so it then keeps its last value. A program that may be started
again with S4 must assign such variables itself (see `clearRun()` in `programs/motion/final_demo2.mo`; D96).

```
var x[: type] = expr;     // local; must be initialised; type inferred if omitted
x = expr;                 // local, parameter or module variable of the same type
if (cond) { ... } else if (cond) { ... } else { ... }
while (cond) { ... }      // break; continue;
return expr; / return;
f(args);                  // call statement (a returned value is discarded)
```
**Scope**: a local is visible from its declaration to the end of its block `{}`. A name may not be declared
again while visible (no shadowing of parameters/locals), and may not hide a module-level variable or
constant. Different blocks may reuse a name.
**Evaluation order**: left to right, including call arguments.
**Parameters** are passed by value (assigning to a parameter changes only the local copy).
**Return**: a function with `-> type` must return a value on every path (checked); a function without a result
type returns nothing (the VM returns 0, which the caller discards). Recursion is allowed (stack in RAM 256..).

## 7. Built-in functions
| built-in | meaning |
|---|---|
| `peek(addr) -> int` | read memory / MMIO word |
| `poke(addr, value)` | write memory / MMIO word |
| `print(a, b, ...)` / `println(...)` | int, bool or string literal to the OLED text console; `println` adds a new line |

## 8. Standard library (all written in Motion Language)
| module | contents |
|---|---|
| `Math` | `mul`, `div`, `mod`, `abs` (16-bit semantics above) |
| `Out` | OLED text console: `at(row, col)`, `clear()`, `clearRow(r)`, `chr(c)`, `num(n)`, `dec1(tenths)`, `truth(b)`, `spaces(n)` |
| `Board` | `setLed`, `led`, `switches`, `setSeg`, `buttons`, `millis`, `wait(ms)` |
| `Robot` | **generated** from `spec/robot_link.json` (`tools/gen_motion_std.py`): link registers, `stop/drive/turn/forward/zero/arm`, `refresh`, `fresh`, `ready`, `yaw`, `gz`, `sample`, `fault`, `age`, … |
| `Move` | closed-loop moves with all V1.0 safety checks + OLED status monitor: `start`, `turnTo`, `pause`, `forward`, `backward`, `finish` |

The robot's normal decisions (when to turn, when the target is reached, when to stop) are made by the
program on the FPGA CPU. The ESP32 keeps its own independent safety limits (lease, 2 s motion, 30 s session,
latched faults, BOOT authorisation).

## 9. Diagnostics
Syntax errors stop at the first error; semantic errors are all collected. Every diagnostic has the form
`file:line:col: syntax|semantic error: message`, followed by the source line and a caret. Examples of checked
errors: unknown names/modules/functions, type mismatches, non-bool conditions, wrong argument counts or types,
missing return, `break` outside a loop, unreachable statements, shadowing, assignment to a constant, using a
string outside `print`, constants defined in terms of themselves, non-constant module initialisers.

## 10. Compiler and tools
| command | purpose |
|---|---|
| `python tools/motion_build.py programs/motion/turn.mo` | build `build/motion/turn/turn.hack` |
| `... --trace` | also write `turn.trace.json` (docs/COMPILE_TRACE_FORMAT.md) |
| `... -O` | constant folding (optional; never touches calls, peek/poke or variables) |
| `python tools/motion_view.py build/motion/turn/turn.trace.json --line programs/motion/turn.mo:12` | source line → VM → asm → ROM |
| `python tools/build_bit.py build/motion/turn/turn.hack --name v11_motion_turn --top ego1_top_v11` | bitstream |

## 11. Example programs (`programs/motion/`)
| file | shows |
|---|---|
| `arith.mo` | arithmetic incl. overflow and division edge cases |
| `scope.mo` | constants, module variables, block scope |
| `control.mo` | if/else-if/else, while, break, continue |
| `functions.mo` | parameters, return values, recursion, pass-by-value |
| `hello.mo` | Hello World on the OLED |
| `angle_observe.mo` | live BMI160 yaw while the robot is turned by hand (no motion commands) |
| `turn.mo` | one closed-loop turn |
| `robot_demo.mo` | **V1.1 final demo** (same sequence as the V1.0 Jack RobotDemo) |
| `trace_demo.mo`, `fold_demo.mo` | execution-trace and constant-folding experiments |

## 12. Limits (deliberate)
No arrays, heap, objects, floating point, strings as values, exceptions or modules with private functions.
Programs must fit ROM32K (the final demo uses about 25.4 k words) and module variables RAM 16..255.
