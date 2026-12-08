# Tomasulo Simulator

Build with a C++17 compiler. From PowerShell, run the countdown example with its
starting word address and initial memory file.

```powershell
g++ -std=c++17 -Wall -Wextra -pedantic Simulator.cpp -o simulator.exe
.\simulator.exe Test/countdown.asm 200 Test/countdown.data
```

The example commits 12 instructions in 30 cycles, with an IPC of 0.40 and four
mispredictions across six committed conditional branches (66.67%).

For **Bonus 5**, run `.\simulator.exe tests/call_return.asm` to load a labeled
assembly file at the default start address of 0. You can also run
`.\simulator.exe` without arguments and enter the file path when prompted.

For manual entry, enter a decimal start address at that same prompt, followed
by one assembly instruction per line. A blank line ends the program.
Next enter one decimal `address value` pair per line. Another blank line runs
the simulation and prints the timing table and metrics.

In file mode, omit the memory file to start with zeroed memory, or use `-` as
the memory file to read address/value pairs from standard input. Addresses
range from 0 to 65535. Values range from -32768 to 65535 and are stored as
16-bit words. Console input files accept blank lines and comments starting with `#` or `;`. Use uppercase
mnemonics. Define a label on its own line or before an instruction, as in
`loop: SUB R2, R2, R3`. Label names are case-sensitive and can contain letters,
digits and underscores, starting with a letter or underscore. `BEQ R2, R0, done`
encodes the offset from the following instruction. `CALL double_value` encodes
the absolute address of the label, which must fit the signed 7-bit operand
(word addresses 0–63 or 65472–65535). Numeric operands also work. Timing
tables show the resolved instructions.
