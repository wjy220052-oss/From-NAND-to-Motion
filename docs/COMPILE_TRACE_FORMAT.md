# Transparent compiler: trace formats (V1.1)

## 1. Compile trace — `build/motion/<name>/<name>.trace.json`
Written by `python tools/motion_build.py <program.mo> --trace`. Format id `ftnm-motion-trace/1`.

| key | content |
|---|---|
| `sources` | `{file: full source text}` for the program and every standard module used |
| `tokens` | `{file: [{kind, text, line, col, end_line, end_col}]}` (kind: int, hex, char, str, ident, kw, sym, eof) |
| `ast` | `{module: node}`; each node `{node: type, span: {file,line,col,end_line,end_col}, ...fields}` |
| `symbols` | per module: constants (value), globals (`static k`, initial value), functions (params → `argument k`, locals → `local k` with block depth and declaration span, called functions) |
| `reachable_functions` | functions emitted (reachable from `main`; others are not compiled into the ROM) |
| `vm` | every VM command: `index`, `module`, `line` (in its .vm file), `text`, `function`, `note`, `stmt` span, `expr` span (innermost expression), `asm` (the translator's lines for it), `rom` `[first, end)` |
| `bootstrap_asm` | translator bootstrap (SP=256, call Sys.init) |
| `rom` | every ROM word: `addr`, `word` (16-bit binary), `vm_index`, `origin` |
| `limitations` | the statements below |

### How the mapping is obtained (and why it is exact)
The user's VM translator does not emit comments or source positions, and it is **not modified**. `motion_build`
therefore makes a second, *marked* build in which a `label TRACE__k` command is inserted before VM command k.
Labels generate no machine instruction, so the marked build must assemble to the **identical machine code**;
this is checked on every `--trace` build (otherwise the trace is refused). The ROM address of each marker label
is then the first address of VM command k, and the asm lines between two markers are that command's code.
Function entry labels `(Mod.f)` are attributed to the `function` command.

### Limitations (stated, not hidden)
- Source spans are per VM command: the statement and the innermost expression being generated. Commands that
  the compiler adds (Sys.init, implicit `return`, module initialisers) have no expression span.
- Instructions before the first VM command belong to the translator bootstrap.
- One VM command often becomes 5–60 Hack instructions; the mapping is many-to-one, not per operator inside
  a VM command.

## 2. Execution trace — `artifacts/trace/<case>/exec_trace.csv`
Written by `python tools/export_exec_trace.py` from **RTL simulation** (`sim/tb_closed_loop.v` compiled with
`-d TRACE`; the testbench reads the CPU's own registers). One row per committed instruction:

| column | meaning |
|---|---|
| `cycle`, `t_ms` | clock cycle, simulated ms (time-compressed: 1 ms = 5000 clocks) |
| `pc`, `instr`, `asm` | program counter, instruction word, disassembly (`tools/hackdis.py`) |
| `A`, `D` | registers before the instruction |
| `alu_x`, `alu_y`, `alu_out`, `zr`, `ng` | ALU inputs (x = D, y = A or M), result, flags |
| `jump` | 1 if the jump was taken |
| `mem_write` | `RAM[addr]=value` for every data write |
| `mmio` | named MMIO access, e.g. `read ROBOT_YAW=0338`, `write ROBOT_SEND=0001`, `write OLED_CHR2=...` |
| `uart` | `TX_FRAME` (command frame started) / `RX_FRAME` (valid telemetry frame) during this instruction |
| `watch0`, `watch1` | two RAM words (turn case: `Move.reason`, `Move.nSent`) |
| `led`, `seg` | MMIO outputs |
| `vm_index`, `vm`, `function`, `source` | from the compile trace: VM command, function, `file:line: source text` |

Cases: `arith_trace_demo` (programs/motion/trace_demo.mo from reset to halt) and `turn_stop_decision`
(programs/motion/turn.mo against the behavioural Romeo, 7 ms around the STOP decision).
`summary.md` per case counts jumps, writes, MMIO accesses, UART events and instructions per source line.
No row is hand-written; hardware traces (if ever captured) must be stored separately and labelled as such.

## 3. Viewer
`python tools/motion_view.py <trace.json> --line FILE:LINE | --function Mod.f | --rom ADDR | --stats | --symbols`
and `python tools/motion_view.py --exec artifacts/trace/<case>/exec_trace.csv --from N --count M`.
