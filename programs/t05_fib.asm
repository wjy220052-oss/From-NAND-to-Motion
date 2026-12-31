// Loop + pointer: Fibonacci F(0..23) into RAM[200..223], F(23)=28657
// RUN 600
// EXPECT RAM[200]=0
// EXPECT RAM[201]=1
// EXPECT RAM[210]=55
// EXPECT RAM[223]=28657
@200
D=A
@ptr
M=D
@ptr
A=M
M=0
@ptr
A=M+1
M=1
@22
D=A
@cnt
M=D
(LOOP)
@ptr
A=M
D=M
A=A+1
D=D+M
A=A+1
M=D
@ptr
M=M+1
@cnt
MD=M-1
@LOOP
D;JGT
(END)
@END
0;JMP
