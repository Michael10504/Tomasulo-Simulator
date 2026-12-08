"""Tk front end for Tomasulo Simulator."""

import csv
import json
import math
import os
import re
import subprocess
import tempfile
import tkinter as tk
from concurrent.futures import Future, ThreadPoolExecutor
from dataclasses import dataclass
from pathlib import Path
from tkinter import filedialog, messagebox, simpledialog, ttk
from typing import Optional


HERE = Path(__file__).resolve().parent
APP_NAME = "Tomasulo Simulator"
ENGINE_NAME = "femtomas.exe" if os.name == "nt" else "femtomas"
BUILD = f"g++ -std=c++17 -O2 Simulator.cpp -o {ENGINE_NAME}"
CONFIG = Path.home() / ".femtomas.json"
HEADINGS = ("#", "Instruction", "Issue", "Exec Start", "Exec End", "Write", "Commit")
STAGES = ("issue", "execStart", "execEnd", "write", "commit")
METRICS = {
    "totalCycles": "Total cycles", "committed": "Instructions committed", "ipc": "IPC",
    "branches": "Conditional branches committed", "mispredictions": "Mispredictions",
    "mispredictionPct": "Misprediction percentage",
}
REGISTERS = tuple(f"R{i}" for i in range(8))
OPERANDS = {
    "LOAD": ("Register", "Offset", "Base"), "STORE": ("Register", "Offset", "Base"),
    "BEQ": ("Register A", "Register B", "Offset"), "CALL": ("Target",), "RET": (),
    **{op: ("Destination", "Source A", "Source B") for op in ("ADD", "SUB", "NOR", "MUL")},
}
ASM_FILES = [("Assembly programs", "*.asm"), ("All files", "*")]
DATA_FILES = [("Memory data", "*.data"), ("All files", "*")]


def number(text: str, label: str, low: int, high: int, allow_hex: bool = True) -> int:
    """Parse a bounded integer, treating leading zeroes as decimal."""
    text = text.strip()
    pattern = r"[+-]?(?:[0-9]+|0[xX][0-9a-fA-F]+)" if allow_hex else r"[+-]?[0-9]+"
    if re.fullmatch(pattern, text):
        base = 16 if text.lstrip("+-").lower().startswith("0x") else 10
        try:
            value = int(text, base)
            if low <= value <= high:
                return value
        except ValueError:
            pass
    raise ValueError(f"{label} must be an integer in {low}..{high}.")


def memory_pair(address: str, value: str) -> tuple[int, int]:
    return number(address, "Address", 0, 65535), number(value, "Value", -32768, 65535)


def read_memory(path: Path) -> list[tuple[int, int]]:
    """Read a complete data file before replacing the current memory table."""
    rows = []
    for lineno, line in enumerate(path.read_text(encoding="utf-8-sig").splitlines(), 1):
        fields = line.split()
        if not fields:
            continue
        try:
            if len(fields) != 2:
                raise ValueError("Expected an address and a value.")
            rows.append(memory_pair(*fields))
        except ValueError as exc:
            raise ValueError(f"{path.name}, line {lineno}: {exc}") from exc
    return rows


@dataclass
class Report:
    """Committed timing rows and formatted metrics shared by the view and export."""

    rows: list[tuple]
    metrics: dict[str, str]

    @classmethod
    def from_json(cls, output: str) -> "Report":
        try:
            data = json.loads(output)
        except ValueError as exc:
            raise ValueError("The executable did not return valid JSON. Check the executable path.") from exc
        if isinstance(data, dict) and data.get("ok") is False and isinstance(data.get("error"), str):
            raise ValueError(data["error"])
        try:
            if data["ok"] is not True or not isinstance(data["timing"], list):
                raise TypeError
            rows = []
            for item in data["timing"]:
                stages = [item[k] for k in STAGES]
                if (type(item["idx"]) is not int or not isinstance(item["text"], str)
                        or any(s is not None and type(s) is not int for s in stages)):
                    raise TypeError
                rows.append((item["idx"], item["text"], *("-" if s is None else s for s in stages)))
            metrics = {}
            for key in METRICS:
                value = data[key]
                if key in ("ipc", "mispredictionPct"):
                    if type(value) not in (float, int) or not math.isfinite(value):
                        raise TypeError
                    metrics[key] = f"{value:.2f}" + ("%" if key == "mispredictionPct" else "")
                else:
                    if type(value) is not int:
                        raise TypeError
                    metrics[key] = str(value)
            return cls(rows, metrics)
        except (KeyError, TypeError, OverflowError) as exc:
            raise ValueError(f"The executable returned an invalid {APP_NAME} report. Check its version.") from exc


def is_engine_file(path: Path) -> bool:
    """Check whether a saved or selected engine path is an executable file."""
    if not path.is_file() or path.suffix.lower() in (".asm", ".data"):
        return False
    return path.suffix.lower() == ".exe" if os.name == "nt" else os.access(path, os.X_OK)


class SimulatorBackend:
    """Run one engine process per input snapshot and decode its JSON report."""

    def __init__(self, executable: Path) -> None:
        self.executable = executable.expanduser().resolve()

    def run(self, start: int, program: str, memory: list[tuple[int, int]]) -> Report:
        if not program.strip():
            raise ValueError("Enter at least one instruction before running.")
        if not self.executable.is_file():
            raise ValueError(f"Executable not found:\n{self.executable}\n\n"
                             f"Build it in the project folder:\n{BUILD}\n\n"
                             "Use Select engine to choose a different build.")
        with tempfile.TemporaryDirectory() as directory:
            input_file = Path(directory) / "simulation.txt"
            with input_file.open("w", encoding="utf-8", newline="\n") as stream:
                stream.write(f"START {start}\n")
                for address, value in memory:
                    stream.write(f"DATA {address} {value}\n")
                stream.write("PROGRAM\n" + program + "\n")
            try:
                process = subprocess.run(
                    [str(self.executable), "--json", input_file.name], cwd=directory,
                    stdin=subprocess.DEVNULL, capture_output=True, text=True, encoding="utf-8",
                    timeout=30, creationflags=getattr(subprocess, "CREATE_NO_WINDOW", 0),
                )
            except subprocess.TimeoutExpired as exc:
                raise ValueError("The simulation timed out after 30 seconds.") from exc
            except UnicodeError as exc:
                raise ValueError("The executable returned invalid UTF-8 output.") from exc
            if process.returncode:
                detail = process.stderr.strip() or f"Exit code {process.returncode}"
                raise ValueError(f"The simulator failed:\n{detail}")
            return Report.from_json(process.stdout)


class MemoryDialog(simpledialog.Dialog):
    """Validate both fields before closing the memory editor."""

    def __init__(self, parent: tk.Misc, initial: tuple, title: str) -> None:
        self.initial = initial
        super().__init__(parent, title)

    def body(self, master: tk.Frame) -> ttk.Entry:
        self.entries = []
        for row, (label, value) in enumerate(zip(("Address", "Value"), self.initial)):
            ttk.Label(master, text=label).grid(row=row, column=0, padx=5, pady=4, sticky="w")
            entry = ttk.Entry(master, width=18)
            entry.grid(row=row, column=1)
            entry.insert(0, str(value))
            self.entries.append(entry)
        return self.entries[0]

    def validate(self) -> bool:
        try:
            self.result = memory_pair(*(e.get() for e in self.entries))
        except ValueError as exc:
            messagebox.showerror("Invalid memory entry", str(exc), parent=self)
            return False
        return True


class InputPanel(ttk.Frame):
    """Program editor, instruction builder and initial memory table."""

    def __init__(self, parent: tk.Misc) -> None:
        super().__init__(parent, padding=(10, 6))
        self.columnconfigure(0, weight=3)
        self.columnconfigure(1, weight=1)
        self.rowconfigure(1, weight=1)
        title = ttk.Frame(self)
        title.grid(row=0, column=0, sticky="ew", pady=(0, 4))
        ttk.Label(title, text="Assembly program").pack(side="left")
        self.start = tk.StringVar(value="0")
        ttk.Entry(title, textvariable=self.start, width=10).pack(side="right", padx=(6, 8))
        ttk.Label(title, text="Start address").pack(side="right")
        editor = ttk.Frame(self)
        editor.grid(row=1, column=0, sticky="nsew", padx=(0, 8))
        self.editor = tk.Text(editor, wrap="none", undo=True, width=56, height=9, font="TkFixedFont")
        self.editor.grid(row=0, column=0, sticky="nsew")
        self.editor.tag_configure("error", background="#ffcccc", foreground="#8b111b")
        add_scrollbars(editor, self.editor)

        ttk.Label(self, text="Initial memory").grid(row=0, column=1, sticky="w")
        mem = ttk.Frame(self)
        mem.grid(row=1, column=1, sticky="nsew")
        self.memory = ttk.Treeview(mem, columns=("Address", "Value"), show="headings", height=7)
        for col in self.memory["columns"]:
            self.memory.heading(col, text=col)
            self.memory.column(col, width=85, anchor="center")
        self.memory.grid(row=0, column=0, sticky="nsew")
        add_scrollbars(mem, self.memory)
        self.memory.bind("<Double-1>", lambda e: self.edit_memory(True) if self.memory.identify_row(e.y) else None)
        buttons = ttk.Frame(self)
        buttons.grid(row=2, column=1, sticky="nw", pady=6)
        for label, action in (("Add", self.edit_memory), ("Edit", lambda: self.edit_memory(True)),
                              ("Remove", self.remove_memory)):
            ttk.Button(buttons, text=label, width=7, command=action).pack(side="left", padx=(0, 3))

        builder = ttk.Frame(self)
        builder.grid(row=2, column=0, sticky="sw", pady=6)
        self.op = tk.StringVar(value="LOAD")
        selector = ttk.Combobox(builder, textvariable=self.op, values=tuple(OPERANDS), width=7, state="readonly")
        selector.pack(side="left", anchor="s")
        self.fields = ttk.Frame(builder)
        self.fields.pack(side="left", padx=6)
        selector.bind("<<ComboboxSelected>>", lambda _: self.build_operands())
        self.build_operands()
        ttk.Button(builder, text="Add instruction", command=self.append).pack(side="left", anchor="s")

    def build_operands(self) -> None:
        for widget in self.fields.winfo_children():
            widget.destroy()
        self.operands = []
        for col, label in enumerate(OPERANDS[self.op.get()]):
            ttk.Label(self.fields, text=label).grid(row=0, column=col, sticky="w")
            if label in ("Offset", "Target"):
                entry = ttk.Entry(self.fields, width=9)
                entry.insert(0, "0")
            else:
                entry = ttk.Combobox(self.fields, values=REGISTERS, width=8, state="readonly")
                entry.current(0)
            entry.grid(row=1, column=col, padx=(0, 4))
            self.operands.append(entry)

    def append(self) -> None:
        op = self.op.get()
        args = [field.get() for field in self.operands]
        try:
            if op in ("LOAD", "STORE"):
                offset = number(args[1], "Offset", -16, 15, False)
                args = [args[0], f"{offset}({args[2]})"]
            elif op in ("CALL", "BEQ"):
                target = args[-1].strip()
                if re.fullmatch(r"[A-Za-z_][A-Za-z_0-9]*", target):
                    args[-1] = target
                else:
                    low, high = (-64, 63) if op == "CALL" else (-32768, 32767)
                    args[-1] = str(number(target, "Numeric target", low, high, False))
        except ValueError as exc:
            messagebox.showerror("Invalid operand", str(exc), parent=self)
            return
        separator = "\n" if self.editor.get("end-2c", "end-1c") not in ("", "\n") else ""
        self.editor.insert("end-1c", separator + (op + " " + ", ".join(args)).rstrip() + "\n")
        self.editor.see("end")

    def edit_memory(self, edit: bool = False) -> None:
        selected = self.memory.selection()
        if edit and len(selected) != 1:
            messagebox.showinfo("Edit memory", "Select one memory row to edit.", parent=self)
            return
        initial = self.memory.item(selected[0], "values") if edit else ("", "")
        row = MemoryDialog(self, initial, "Edit memory" if edit else "Add memory").result
        if row is not None:
            if edit:
                self.memory.item(selected[0], values=row)
            else:
                self.memory.insert("", "end", values=row)

    def remove_memory(self) -> None:
        self.memory.delete(*self.memory.selection())

    def memory_rows(self) -> list[tuple[int, int]]:
        return [memory_pair(*self.memory.item(i, "values")) for i in self.memory.get_children()]

    def set_memory(self, rows: list[tuple[int, int]]) -> None:
        self.memory.delete(*self.memory.get_children())
        for row in rows:
            self.memory.insert("", "end", values=row)

    def program(self) -> str:
        return self.editor.get("1.0", "end-1c")

    def set_program(self, program: str) -> None:
        self.editor.delete("1.0", "end")
        self.editor.insert("1.0", program)
        self.editor.edit_reset()
        self.editor.yview_moveto(0)

    def highlight(self, line: int) -> None:
        index = f"{line}.0"
        self.editor.tag_add("error", index, f"{index} lineend")
        self.editor.mark_set("insert", index)
        self.editor.see(index)
        self.editor.focus_set()


def add_scrollbars(frame: ttk.Frame, widget: tk.Widget) -> None:
    """Attach both scrollbars to the widget in grid cell (0, 0)."""
    frame.rowconfigure(0, weight=1)
    frame.columnconfigure(0, weight=1)
    ybar = ttk.Scrollbar(frame, orient="vertical", command=widget.yview)
    xbar = ttk.Scrollbar(frame, orient="horizontal", command=widget.xview)
    widget.configure(yscrollcommand=ybar.set, xscrollcommand=xbar.set)
    ybar.grid(row=0, column=1, sticky="ns")
    xbar.grid(row=1, column=0, sticky="ew")


class ResultsPanel(ttk.Frame):
    """Display and export the last successful run in the selected row order."""

    def __init__(self, parent: tk.Misc) -> None:
        super().__init__(parent, padding=(10, 6))
        self.report: Optional[Report] = None
        self.descending = False
        self.pending_draw: Optional[str] = None
        self.rowconfigure(1, weight=1)
        self.columnconfigure(0, weight=1)
        ttk.Label(self, text="Committed instruction timing").grid(row=0, column=0, sticky="w", pady=(0, 4))
        frame = ttk.Frame(self)
        frame.grid(row=1, column=0, sticky="nsew")
        self.table = ttk.Treeview(frame, columns=HEADINGS, show="headings", height=8)
        for column, width in zip(HEADINGS, (50, 220, 68, 90, 90, 68, 68)):
            self.table.heading(column, text=column)
            self.table.column(column, width=width, minwidth=width, anchor="w" if column == "Instruction" else "center")
        self.table.heading("#", command=self.sort)
        self.table.grid(row=0, column=0, sticky="nsew")
        add_scrollbars(frame, self.table)
        metrics = ttk.Frame(self)
        metrics.grid(row=2, column=0, sticky="ew", pady=(6, 0))
        self.values = {}
        for index, (key, label) in enumerate(METRICS.items()):
            row, col = divmod(index, 3)
            value = tk.StringVar(value="–")
            self.values[key] = value
            metrics.columnconfigure(2 * col + 1, weight=1)
            ttk.Label(metrics, text=label).grid(row=row, column=2 * col, sticky="w")
            ttk.Label(metrics, textvariable=value).grid(row=row, column=2 * col + 1, sticky="w", padx=(6, 12))

    def sort(self) -> None:
        if self.report:
            self.descending = not self.descending
            self.report.rows.sort(key=lambda row: row[0], reverse=self.descending)
            self.draw()

    def show(self, report: Optional[Report]) -> None:
        self.report = report
        self.descending = False
        for key, value in self.values.items():
            value.set(report.metrics[key] if report else "–")
        self.draw()

    def draw(self) -> None:
        if self.pending_draw:
            self.after_cancel(self.pending_draw)
            self.pending_draw = None
        self.table.heading("#", text="# ↓" if self.descending else "# ↑")
        self.table.delete(*self.table.get_children())
        if self.report:
            self.draw_batch(0)

    def draw_batch(self, start: int) -> None:
        """Yield to Tk between batches of a long timing table."""
        self.pending_draw = None
        rows = self.report.rows
        end = start + 300
        for row in rows[start:end]:
            self.table.insert("", "end", values=row)
        if end < len(rows):
            self.pending_draw = self.after(1, self.draw_batch, end)

    def export(self, path: Path) -> None:
        if self.report is None:
            raise ValueError("Run a simulation before exporting results.")
        with path.open("w", encoding="utf-8", newline="") as stream:
            if path.suffix.lower() == ".csv":
                writer = csv.writer(stream)
                writer.writerow(HEADINGS)
                writer.writerows(self.report.rows)
                writer.writerow([])
                writer.writerow(("Metric", "Value"))
                writer.writerows((label, self.report.metrics[key]) for key, label in METRICS.items())
            else:
                widths = [max(len(label), max((len(str(row[i])) for row in self.report.rows), default=0))
                          for i, label in enumerate(HEADINGS)]
                for row in (HEADINGS, *self.report.rows):
                    stream.write("  ".join(str(cell).ljust(w) for cell, w in zip(row, widths)).rstrip() + "\n")
                stream.write("\n")
                for key, label in METRICS.items():
                    stream.write(f"{label}: {self.report.metrics[key]}\n")


class App(tk.Tk):
    """Own file actions, executable preferences and asynchronous simulation runs."""

    def __init__(self) -> None:
        super().__init__()
        self.title(APP_NAME)
        self.geometry("980x720")
        self.minsize(760, 520)
        executable = HERE / ENGINE_NAME
        try:
            saved = json.loads(CONFIG.read_text(encoding="utf-8"))
            if isinstance(saved, dict) and isinstance(saved.get("executable"), str):
                candidate = Path(saved["executable"])
                if is_engine_file(candidate):
                    executable = candidate
        except (OSError, ValueError):
            pass
        self.executable = tk.StringVar(value=str(executable))
        self.status = tk.StringVar(value="Ready")
        self.pool = ThreadPoolExecutor(max_workers=1)
        self.pending: Optional[Future] = None
        self.make_menu()
        statusbar = ttk.Frame(self, padding=(10, 4))
        statusbar.pack(side="bottom", fill="x")
        ttk.Label(statusbar, textvariable=self.status).pack(side="left")
        ttk.Button(statusbar, text="Select engine…", command=self.browse).pack(side="right")
        ttk.Label(statusbar, textvariable=self.executable, anchor="e").pack(side="right", fill="x", expand=True, padx=6)
        toolbar = ttk.Frame(self, padding=(10, 6))
        toolbar.pack(fill="x")
        ttk.Label(toolbar, text=APP_NAME, font="TkHeadingFont").pack(side="left")
        self.run_button = ttk.Button(toolbar, text="Run simulation  (F5)", command=self.run)
        self.run_button.pack(side="right")
        panes = ttk.PanedWindow(self, orient="vertical")
        panes.pack(fill="both", expand=True)
        self.inputs = InputPanel(panes)
        self.results = ResultsPanel(panes)
        panes.add(self.inputs, weight=1)
        panes.add(self.results, weight=1)
        self.bind("<F5>", lambda _: self.run())
        self.protocol("WM_DELETE_WINDOW", self.close)

    def make_menu(self) -> None:
        menu = tk.Menu(self)
        self.configure(menu=menu)
        files = tk.Menu(menu, tearoff=False)
        for name, action in (("Open program…", self.open_program), ("Save program…", self.save_program),
                             ("Load data file…", self.load_data), ("Export results…", self.export)):
            files.add_command(label=name, command=action)
        menu.add_cascade(label="File", menu=files)
        examples = tk.Menu(menu, tearoff=False)
        for path in sorted((HERE / "tests").glob("*.asm")):
            examples.add_command(label=path.stem.replace("_", " ").title(),
                                 command=lambda path=path: self.open_program(path))
        menu.add_cascade(label="Examples", menu=examples)
        self.menu_bar = menu

    def browse(self) -> None:
        types = [("Windows executable", "*.exe")] if os.name == "nt" else [("All files", "*")]
        filename = filedialog.askopenfilename(parent=self, title=f"Select the {APP_NAME} executable",
                                              initialdir=HERE, filetypes=types)
        if filename:
            if not is_engine_file(Path(filename)):
                messagebox.showerror("Invalid engine", f"Select the compiled simulator ({ENGINE_NAME}).\n"
                                     "To load assembly, use File → Open program or Examples.", parent=self)
                return
            self.executable.set(filename)
            try:
                CONFIG.write_text(json.dumps({"executable": filename}), encoding="utf-8")
            except OSError as exc:
                messagebox.showwarning("Could not save executable preference", str(exc), parent=self)

    def open_program(self, example: Optional[Path] = None) -> None:
        filename = example or filedialog.askopenfilename(parent=self, title="Open program", filetypes=ASM_FILES)
        if not filename:
            return
        path = Path(filename)
        try:
            program = path.read_text(encoding="utf-8-sig")
            if example:
                data = path.with_suffix(".data")
                self.inputs.set_memory(read_memory(data) if data.exists() else [])
                self.inputs.start.set("0")
            self.inputs.set_program(program)
            self.results.show(None)
            self.status.set(f"Loaded {path.name}")
        except (OSError, ValueError) as exc:
            messagebox.showerror("Could not open program", str(exc), parent=self)

    def save_program(self) -> None:
        filename = filedialog.asksaveasfilename(parent=self, title="Save program", defaultextension=".asm",
                                                filetypes=ASM_FILES)
        if filename:
            try:
                Path(filename).write_text(self.inputs.program(), encoding="utf-8")
                self.status.set(f"Saved {Path(filename).name}")
            except (OSError, ValueError) as exc:
                messagebox.showerror("Could not save program", str(exc), parent=self)

    def load_data(self) -> None:
        filename = filedialog.askopenfilename(parent=self, title="Load initial memory", filetypes=DATA_FILES)
        if filename:
            try:
                self.inputs.set_memory(read_memory(Path(filename)))
                self.status.set(f"Loaded {Path(filename).name}")
            except (OSError, ValueError) as exc:
                messagebox.showerror("Could not load data", str(exc), parent=self)

    def export(self) -> None:
        if self.results.report is None:
            messagebox.showinfo("Export results", "Run a simulation before exporting results.", parent=self)
            return
        filename = filedialog.asksaveasfilename(parent=self, title="Export results", defaultextension=".csv",
                                                filetypes=[("CSV table", "*.csv"), ("Text report", "*.txt")])
        if filename:
            try:
                self.results.export(Path(filename))
                self.status.set(f"Exported {Path(filename).name}")
            except OSError as exc:
                messagebox.showerror("Could not export results", str(exc), parent=self)

    def run(self) -> None:
        if self.pending is not None:
            return
        self.inputs.editor.tag_remove("error", "1.0", "end")
        program = self.inputs.program()
        try:
            start = number(self.inputs.start.get(), "Start address", 0, 65535)
            memory = self.inputs.memory_rows()
            if not program.strip():
                raise ValueError("Enter at least one instruction before running.")
            backend = SimulatorBackend(Path(self.executable.get()))
        except (ValueError, OSError) as exc:
            messagebox.showerror("Invalid input", str(exc), parent=self)
            return
        self.results.show(None)
        self.run_button.state(["disabled"])
        self.menu_bar.entryconfigure("File", state="disabled")
        self.menu_bar.entryconfigure("Examples", state="disabled")
        self.configure(cursor="watch")
        self.status.set("Running simulation…")
        self.pending = self.pool.submit(backend.run, start, program, memory)
        self.after(25, self.finish_run, program)

    def finish_run(self, program: str) -> None:
        if not self.pending.done():
            self.after(25, self.finish_run, program)
            return
        finished, self.pending = self.pending, None
        self.configure(cursor="")
        self.run_button.state(["!disabled"])
        self.menu_bar.entryconfigure("File", state="normal")
        self.menu_bar.entryconfigure("Examples", state="normal")
        try:
            report = finished.result()
        except (ValueError, OSError) as exc:
            line = re.match(r"Line (\d+):", str(exc))
            if line and self.inputs.program() == program:
                self.inputs.highlight(int(line[1]))
            self.status.set("Simulation failed")
            messagebox.showerror("Simulation failed", str(exc), parent=self)
            return
        self.results.show(report)
        self.status.set(f"Simulation finished in {report.metrics['totalCycles']} cycles")

    def close(self) -> None:
        self.pool.shutdown(wait=False)
        self.destroy()


if __name__ == "__main__":
    App().mainloop()
