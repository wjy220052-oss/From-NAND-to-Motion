// E01-E03 board demo (first bitstream program)
//   SEG  (0x6003 = 24579) = SW[7:4] * SW[3:0]   computed in Hack: divide by 16 via
//                            repeated subtraction, multiply via repeated addition
//   LED  (0x6001 = 24577) = running light, one step every 200 ms of TICK (0x6005 = 24581)
//   reads SW (0x6002 = 24578)
// In simulation SW=0x1234 and TICK is frozen at 0, so SEG = 3*4 = 12 and LED stays 0.
// RUN 300
// EXPECT SEG=0x000c
// EXPECT LED=0
@1
D=A
@pat
M=D
@24581
D=M
@last
M=D
(LOOP)
@24578
D=M
@15
D=D&A
@lo
M=D
@24578
D=M
@240
D=D&A
@t
M=D
@hi
M=0
(DIV)
@t
D=M
@DIVDONE
D;JEQ
@16
D=A
@t
M=M-D
@hi
M=M+1
@DIV
0;JMP
(DIVDONE)
@prod
M=0
(MUL)
@hi
D=M
@MULDONE
D;JEQ
@lo
D=M
@prod
M=D+M
@hi
M=M-1
@MUL
0;JMP
(MULDONE)
@prod
D=M
@24579
M=D
// LED chaser: if (TICK - last) < 200 skip
@24581
D=M
@last
D=D-M
@200
D=D-A
@LOOP
D;JLT
@24581
D=M
@last
M=D
@pat
MD=M
MD=D+M
@LEDOUT
D;JNE
@pat
M=1
D=1
(LEDOUT)
@24577
M=D
@LOOP
0;JMP
