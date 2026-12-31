// Handoff stage-2/3 check: RAM[100]=11 (variant of t08), then show RAM[100] on SEG and 0x00FF on LED.
// Rebuilding with a different constant (e.g. 11) on the same RTL proves the
// display comes from the executed program, not from hard-wired logic.
// RUN 40
// EXPECT RAM[100]=11
// EXPECT SEG=11
// EXPECT LED=0x00ff
@11
D=A
@100
M=D
@100
D=M
@24579
M=D
@255
D=A
@24577
M=D
(END)
@END
0;JMP
