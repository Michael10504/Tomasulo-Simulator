# Tomasulo Simulator GUI

From the project directory, build the C++17 engine and launch the GUI with Python 3.9 or newer and Tkinter.

**Windows (PowerShell)**

```powershell
g++ -std=c++17 -O2 Simulator.cpp -o femtomas.exe
python femtomas_gui.py
```

**macOS and Linux**

```sh
g++ -std=c++17 -O2 Simulator.cpp -o femtomas
python3 femtomas_gui.py
```

The GUI automatically uses the executable beside the Python script. **Select engine** in the status bar lets you use a different build. The GUI remembers that build in `~/.femtomas.json` and falls back to the project executable if the saved path is missing or points to an assembly file.

## Run a program

1. Choose **Examples → Countdown** for a labeled loop, or **Examples → Call Return** for a labeled function call. For your own program, type in the editor, use **Add instruction**, or select **File → Open program**. Use uppercase mnemonics and omit comments. Define labels with a trailing colon, such as `loop:`, then use their names in `BEQ` and `CALL` operands. The timing table shows their numeric encodings.
2. Set the start address and initial memory as needed. **File → Load data file** accepts one `address value` pair per line. Addresses range from 0 to 65535 and values from -32768 to 65535. Both fields and the start address accept decimal or `0x` hex.
3. Press **F5** or **Run simulation**. Each committed instruction instance gets its own timing row. In Countdown, `SUB R2, R2, R3` commits three times. Select **#** to reverse row order. Syntax errors highlight the corresponding editor line, and runs exceeding 100000 cycles report an error.
4. Choose **File → Export results** to save the timing rows and metrics as CSV or plain text. **File → Save program** saves the editor contents as assembly.

