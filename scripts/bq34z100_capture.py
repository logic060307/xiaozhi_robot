"""Collect BQLOG records from the ESP32 or package synchronized cell measurements."""
import argparse
import csv
from pathlib import Path
import time
import zipfile

CONFIG = """ProcessingType=2
NumCellSeries=3
ElapsedTimeColumn=0
VoltageColumn=1
CurrentColumn=2
TemperatureColumn=3
"""
HEADER = ["elapsed_s", "pack_mV", "current_mA", "die_C"]


def check(t, mv, ma, prev):
    if not (0 <= t and 7500 <= mv <= 12900 and -32768 < ma < 32767):
        raise ValueError("Invalid sample")
    if prev is not None and not 0.5 <= t - prev <= 1.5:
        raise ValueError(f"Gap or reset at {t}s. Keep separate tests separate.")


def capture(port, path):
    import serial

    path.parent.mkdir(parents=True, exist_ok=True)
    with serial.Serial(port, 115200, timeout=2) as dev, path.open("x", newline="") as out:
        writer = csv.writer(out)
        writer.writerow(HEADER)
        prev = None
        deadline = time.monotonic() + 15
        print(f"Recording {path}, Ctrl+C to stop")
        while True:
            line = dev.readline().decode("ascii", errors="replace").strip()
            if time.monotonic() > deadline:
                raise TimeoutError("No BQLOG data. Check mode 3 and serial console.")
            if not line.startswith("BQLOG,"):
                if "BQ34Z100" in line:
                    print(line)
                continue
            ms, mv, ma, die = map(int, line.split(",")[1:])
            t = ms / 1000
            check(t, mv, ma, prev)
            if prev is None:
                start = t
            row = [f"{t-start:.3f}", mv, ma, f"{die/10:.1f}"]
            writer.writerow(row)
            out.flush()
            print(*row, flush=True)
            deadline = time.monotonic() + 4
            prev = t


def package(log, surface, dest):
    # The board measures die temperature. Only use a separate cell surface sensor.
    with log.open(encoding="utf-8-sig") as f, surface.open(encoding="utf-8-sig") as g:
        samples, temps = csv.reader(f), csv.reader(g)
        if next(samples, []) != HEADER or next(temps, []) != ["elapsed_s", "cell_C"]:
            raise ValueError("Expected capture file and elapsed_s,cell_C surface log")
        lines = []
        prev = None
        charging = discharging = False
        for sec, voltage, current, _ in samples:
            t, mv, ma = float(sec), int(voltage), int(current)
            check(t, mv, ma, prev)
            ts, temp = map(float, next(temps, ("nan", "nan")))
            if not (abs(ts - t) <= 0.5 and -40 <= temp <= 85):
                raise ValueError(f"Missing or misaligned surface measurement at {t}s")
            charging |= ma > 0
            discharging |= charging and ma < 0
            lines.append(f"{t:.3f},{mv},{ma},{temp:.1f}\n")
            prev = t
        if next(temps, None) is not None or not discharging or prev < 7 * 3600:
            raise ValueError("Check record counts, charge/discharge direction and test duration")
    with zipfile.ZipFile(dest, "x", zipfile.ZIP_DEFLATED) as z:
        z.writestr("config.txt", CONFIG)
        z.writestr("roomtemp_rel_dis_rel.csv", "".join(lines))
    print("Review actual test stages and limits before submission:", dest)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest="action", required=True)
    collect = sub.add_parser("capture")
    collect.add_argument("port")
    collect.add_argument("log", type=Path)
    pack = sub.add_parser("pack")
    pack.add_argument("log", type=Path)
    pack.add_argument("surface", type=Path)
    pack.add_argument("dest", type=Path)
    args = parser.parse_args()
    if args.action == "capture":
        try:
            capture(args.port, args.log)
        except KeyboardInterrupt:
            print("Stopped")
    else:
        package(args.log, args.surface, args.dest)
