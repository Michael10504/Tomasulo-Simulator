LOAD R2, 0(R0)
CALL double_value
STORE R3, 1(R0)
BEQ R0, R0, done
double_value:
ADD R3, R2, R2
RET
done: LOAD R4, 1(R0)
