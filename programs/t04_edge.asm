// CPU edge cases (expected values derived by hand from the Hack ISA, not from any simulator)
// RUN 200
// EXPECT RAM[100]=4
// EXPECT RAM[101]=1
// EXPECT RAM[20]=-32768
// EXPECT RAM[21]=1
// EXPECT RAM[22]=5
// EXPECT RAM[23]=-1
// EXPECT RAM[24]=127
// EXPECT RAM[30]=111
// EXPECT RAM[50]=9
// EXPECT RAM[51]=9
// EXPECT LED=0x00a5
// EXPECT SEG=0x1234
// EXPECT RAM[40]=0
// EXPECT RAM[41]=0
// EXPECT RAM[16]=0
// --- AM=M-1 must write to the OLD A ---
@5
D=A
@100
M=D          // RAM[100]=5
@101
M=1          // RAM[101]=1
@100
AM=M-1       // RAM[100]=4 (old A=100), A=4
// A is now 4; RAM[4] was 0. check RAM[101] untouched=1
// --- 32767+1 wraps to -32768 ---
@32767
D=A
D=D+1
@20
M=D
// --- D&A, D|A, !D ---
@3
D=A
@5
D=D&A        // 1
@21
M=D
@4
D=D|A        // 5
@22
M=D
D=0
D=!D         // -1
@23
M=D
// --- all jump conditions; each taken jump adds to RAM[30] via weights ---
@30
M=0
// D = -1: JLT taken (+1), JLE taken (+2), JNE taken (+4), JGT not, JEQ not, JGE not
D=-1
@J1
D;JLT
@30
M=M-1        // must not execute
(J1)
@30
M=M+1        // +1
D=-1
@J2
D;JLE
@30
M=M-1
(J2)
@30
D=M
D=D+1
D=D+1
M=D          // +2 -> 3
D=-1
@J3
D;JGT
@30
M=M+1        // +1 -> 4 (JGT not taken, falls through)
(J3)
D=0
@J4
D;JEQ
@30
M=-1
(J4)
@30
D=M
@6
D=D+A
@30
M=D          // 10
D=0
@J5
D;JGE
@30
M=-1
(J5)
D=0
@J6
D;JNE
@100
D=A
@30
M=M+D        // 110 (JNE not taken on zero)
(J6)
D=1
@J7
D;JGT
@30
M=-1
(J7)
@30
M=M+1        // 111
// --- A=...;JMP must jump to OLD A ---
@TARGET
D=A
@TARGET
AM=D+1;JMP   // jump uses old A (=TARGET); A becomes TARGET+1
@50
M=-1         // skipped
(TARGET)
@9
D=A
@50
M=D          // landed at TARGET -> 9
// --- AMD=... writes all three, M at old A ---
@51
AMD=D        // RAM[51]=9, A=9, D=9
// --- MMIO ---
@165
D=A
@24577       // LED
M=D
@24578       // SW = 0x1234 in TB
D=M
@24579       // SEG
M=D
// --- KBD and unmapped addresses read 0, writes ignored ---
@24576
M=-1
D=M
@40
M=D
@32000
M=-1
D=M
@41
M=D
@24
D=A
@24
D=D+A        // 48
@79
D=D+A        // 127
@24
M=D
(END)
@END
0;JMP
