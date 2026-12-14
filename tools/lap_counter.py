import tkinter as tk
import re
import time
import csv
from pathlib import Path

BASE = Path.home() / "track2_submission"
LOG = BASE / "pid_race.log"
CSV_FILE = BASE / "lap_times.csv"
SUMMARY = BASE / "race_summary.txt"

TOTAL_LAPS = 10

PATTERN = re.compile(
    r"Lap\s+(\d+)\s+completed\s*\|\s*time:\s*([\d.]+)\s*s"
)

BG = "#101418"
WHITE = "#FFFFFF"
GREEN = "#46E891"
YELLOW = "#FFD54F"
GRAY = "#84919E"
BLUE = "#54BFFF"

laps = {}
offset = 0
start_time = None
last_lap_end = None

root = tk.Tk()
root.title("AutoDRIVE - Track 2")
root.geometry("340x540")
root.configure(bg=BG)
root.resizable(False, False)
root.attributes("-topmost", True)


def label(text, size=12, color=WHITE, bold=False):
    widget = tk.Label(
        root,
        text=text,
        bg=BG,
        fg=color,
        font=("DejaVu Sans", size,
              "bold" if bold else "normal")
    )
    widget.pack()
    return widget


label("AUTODRIVE TRACK 2", 17, BLUE, True)
label("RACING LINE V5", 11, GRAY)

counter = label("LAP 00 / 10", 31, WHITE, True)

current = label("Current ~ 00:00.0", 12, YELLOW)
total = label("Total ~ 00:00.0", 12)

label("────────────────────────────", 10, GRAY)

rows = []

for i in range(1, TOTAL_LAPS + 1):
    row = tk.Label(
        root,
        text=f"LAP {i:02d}          --",
        bg=BG,
        fg=GRAY,
        font=("DejaVu Sans Mono", 13),
        width=29,
        anchor="w"
    )
    row.pack(pady=1)
    rows.append(row)

label("────────────────────────────", 10, GRAY)

best_label = label("BEST LAP: --", 13, GREEN, True)
average_label = label("AVERAGE: --", 12)
status = label("WAITING FOR START", 14, YELLOW, True)


def fmt(seconds):
    seconds = max(0.0, seconds)
    minutes = int(seconds // 60)
    remain = seconds % 60
    return f"{minutes:02d}:{remain:04.1f}"


def save_results():
    values = list(laps.values())

    with CSV_FILE.open("w", newline="") as f:
        writer = csv.writer(f)
        writer.writerow([
            "lap",
            "lap_time_s",
            "cumulative_time_s"
        ])

        cumulative = 0.0

        for lap, seconds in sorted(laps.items()):
            cumulative += seconds
            writer.writerow([
                lap,
                f"{seconds:.3f}",
                f"{cumulative:.3f}"
            ])

    best_lap = min(laps, key=laps.get)

    with SUMMARY.open("w") as f:
        f.write("AutoDRIVE Track 2 - Racing Line V5\n")
        f.write("=" * 40 + "\n")

        for lap, seconds in sorted(laps.items()):
            f.write(f"Lap {lap:02d}: {seconds:.3f} s\n")

        f.write("\n")
        f.write(f"Completed laps: {len(laps)}/10\n")
        f.write(f"Total time: {sum(values):.3f} s\n")
        f.write(
            f"Average: {sum(values)/len(values):.3f} s\n"
        )
        f.write(
            f"Best lap: {best_lap} "
            f"({laps[best_lap]:.3f} s)\n"
        )


def refresh_rows():
    completed = len(laps)
    counter.config(
        text=f"LAP {completed:02d} / 10"
    )

    best_lap = min(laps, key=laps.get) if laps else None

    for i, row in enumerate(rows, start=1):

        if i in laps:
            marker = " BEST" if i == best_lap else ""
            row.config(
                text=f"LAP {i:02d}   {laps[i]:8.3f} s{marker}",
                fg=GREEN if i == best_lap else WHITE
            )

        elif i == completed + 1 and start_time is not None:
            row.config(
                text=f"LAP {i:02d}   RUNNING...",
                fg=YELLOW
            )

        else:
            row.config(
                text=f"LAP {i:02d}          --",
                fg=GRAY
            )

    if laps:
        best_label.config(
            text=f"BEST LAP: {laps[best_lap]:.3f} s"
        )

        average_label.config(
            text=f"AVERAGE: {sum(laps.values())/completed:.3f} s"
        )

    if completed >= TOTAL_LAPS:
        counter.config(fg=GREEN)
        status.config(
            text="COMPLETED - 10/10",
            fg=GREEN
        )

    elif start_time is not None:
        status.config(
            text="RUNNING",
            fg=YELLOW
        )


def read_log():
    global offset, start_time, last_lap_end

    if not LOG.exists():
        return

    if LOG.stat().st_size < offset:
        status.config(
            text="LOG RESET - RESTART GUI",
            fg=YELLOW
        )
        return

    with LOG.open("r", encoding="utf-8", errors="replace") as f:
        f.seek(offset)

        while True:
            position = f.tell()
            line = f.readline()

            if not line:
                break

            if not line.endswith("\n"):
                f.seek(position)
                break

            if start_time is None:
                if "[SPEED PROFILE]" in line:
                    start_time = time.monotonic()
                    last_lap_end = start_time

            match = PATTERN.search(line)

            if match:
                lap = int(match.group(1))
                seconds = float(match.group(2))

                if 1 <= lap <= TOTAL_LAPS and lap not in laps:
                    laps[lap] = seconds
                    last_lap_end = time.monotonic()

                    if start_time is None:
                        start_time = last_lap_end - sum(laps.values())

                    save_results()

        offset = f.tell()


def update():
    read_log()
    refresh_rows()

    if len(laps) >= TOTAL_LAPS:
        current.config(text="Current: FINISHED")
        total.config(
            text=f"Total: {fmt(sum(laps.values()))}"
        )

    elif start_time is not None and last_lap_end is not None:
        elapsed = time.monotonic() - last_lap_end

        current.config(
            text=f"Current ~ {fmt(elapsed)}"
        )

        total.config(
            text=f"Total ~ {fmt(sum(laps.values()) + elapsed)}"
        )

    root.after(1000, update)


update()
root.mainloop()
