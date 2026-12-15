"""Compare every stage's latest local MATLAB run with the published tables."""
from pathlib import Path
import csv
import math

ROOT = Path(__file__).resolve().parent


def table(path):
    with path.open(encoding="utf-8-sig", newline="") as data:
        return list(csv.reader(data))


def check(version):
    folder = ROOT / "stages" / version
    logs = list(folder.glob("*/run.log"))
    if not logs:
        raise RuntimeError(f"{version}: no output. Run the MATLAB suite first.")
    log = max(logs, key=lambda p: p.stat().st_mtime_ns)
    marker = b"Simulink suite passed" if version == "V11" else b"PASS"
    if marker not in log.read_bytes():
        raise RuntimeError(f"{version}: incomplete run at {log.parent}")
    expected = table(ROOT / "results" / (version + ".csv"))
    actual = table(log.parent / "metrics.csv")
    if len(actual) != len(expected) or actual[0] != expected[0]:
        raise ValueError(f"{version}: table dimensions or headers changed")
    maximum = 0.0
    for row, ref in zip(actual[1:], expected[1:]):
        if len(row) != len(ref) or row[0] != ref[0]:
            raise ValueError(f"{version}: unexpected row {row}")
        for field, value, target in zip(expected[0][1:], row[1:], ref[1:]):
            if value == target:
                continue
            x, y = float(value), float(target)
            if not math.isclose(x, y, rel_tol=1e-7, abs_tol=1e-10):
                raise ValueError(f"{version}/{row[0]}/{field}: {x} vs {y}")
            maximum = max(maximum, abs(x - y))
    print(f"{version}: {len(actual)-1} cases, max absolute difference {maximum:.6g}")
    return len(actual) - 1


if __name__ == "__main__":
    total = sum(check(v) for v in ("V30", "V11", "V12", "V13", "V14"))
    print(f"PASS: {total} cases")
