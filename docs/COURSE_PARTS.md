# Parts that are not in this repository

Some parts of this project correspond to exercises of *Nand to Tetris*. The authors of the course [ask not to publish solutions](https://www.nand2tetris.org/license), so these files are left out. They are implementations of this project and not files of the course. The VM translator dates from the time when the author followed the course; the other files were made during this project, with AI assistance (see [AUTHORS.md](../AUTHORS.md)).

| File | Course project | What it has to do |
|---|---|---|
| `rtl/hack_alu.v` | 2 | Hack ALU, combinational |
| `rtl/hack_cpu.v` | 5 | Hack CPU, three clock cycles per instruction, because program and data memory answer one cycle later. A signal `commit` marks a finished instruction |
| `rtl/hack_memory.v` | 5 | program memory 32K x 16 (`$readmemb` of `ROM_FILE`), data memory 16K x 16, screen memory 8K x 16, and the devices at 0x6001 to 0x601D as in [ROBOT_LINK_SPEC.md](ROBOT_LINK_SPEC.md) and [ARCHITECTURE.md](ARCHITECTURE.md); contains `robot_link.v` |
| `rtl/hack_computer.v` | 5 | connects CPU and memory. The ports are visible in `board/ego1_top.v` and `sim/tb_hack.v` |
| `tools/hackasm.py` | 6 | assembler: `assemble(text, max_rom)` returns the words (strings of 16 characters) and the symbol table |
| `toolchain/vm_translator/VMTranslator.c` | 7, 8 | VM code to assembly: `vmtranslator --bootstrap FOLDER OUTPUT.asm` |
| `tools/hackpeep.py` | (7, 8) | makes the output of the translator shorter; contains its instruction sequences. `shrink(text)` and `share(text)` return assembly text. Without it, `final_demo` needs 45,125 words and does not fit into the 32K program memory |
| `tools/hackdis.py`, `tools/test_hackpeep.py`, `programs/t01` to `t03` | 4, 6, 7, 8 | disassembler, test and small programs that belong to the files above |
| assembly text of the programs | (7, 8) | output of the translator |

`tools/hackasm.py` and `tools/hackpeep.py` exist here as empty placeholders that say so when they are called.

What works without these files, and what does not: [README](../README.md#what-can-be-reproduced). The finished machine code of both versions is in `prebuilt/`. It can be read back into assembly text by a program, like any machine code, but it contains no source text, comments or names of the missing tools. The same holds for the FPGA configuration of the release: it contains the finished circuit, not its Verilog.
