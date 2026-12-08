LOAD R2, 0(R0)
LOAD R3, 1(R0)
loop: SUB R2, R2, R3
BEQ R2, R0, done
BEQ R0, R0, loop
done: STORE R2, 2(R0)
