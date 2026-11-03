"""Replay the offline fish_robot fusion benchmark with Python's standard library."""
import argparse
import csv
import json
import math
from pathlib import Path
from statistics import median

FIELDS = ("event_id", "time_after_command_s", "mpu", "pressure_heldout", "fused")
GRAVITY_PRESSURE_FACTOR = 200.0 / (997.0 * 1.9)
WINDOW_S = 1.0
FIXTURE = Path(__file__).with_name("fusion_replay_fixture.json")


def window_integrals(samples, end, width=WINDOW_S):
    """Exact integrals of v and v² for piecewise-linear samples."""
    start = end - width
    if start < samples[0][0] - 1e-8 or end > samples[-1][0] + 1e-8:
        raise ValueError(f"Incomplete {width:g}s window ending at {end:g}s")
    signed, square = [], []
    for (left, a), (right, b) in zip(samples, samples[1:]):
        lo, hi = max(start, left), min(end, right)
        if hi <= lo:
            continue
        slope = (b - a) / (right - left)
        x = a + slope * (lo - left)
        y = a + slope * (hi - left)
        signed.append((hi - lo) * (x + y) / 2.0)
        square.append((hi - lo) * (x * x + x * y + y * y) / 3.0)
    return math.fsum(signed), math.fsum(square)


def sign(value):
    return (value > 0.0) - (value < 0.0)


def replay(fixture):
    coeff = fixture["pressure_coefficients"]
    tau = fixture["tau_s"]
    for case in fixture["cases"]:
        event = case["event_id"]
        expected = case["reference"]
        times = [row[0] for row in expected]
        nominal_dt = median(b - a for a, b in zip(times, times[1:]))
        native_pressure = {
            str(group): [
                [t, d0 + sum(c * x for c, x in zip(coeff, (x0, x1, x2)))]
                for t, d0, x0, x1, x2 in rows
            ]
            for group, rows in case["pressure_groups"].items()
        }
        correction = 0.0
        previous_t = times[0] - nominal_dt
        for t, group, expected_imu, expected_pressure, expected_fused in expected:
            integral, squared = window_integrals(case["imu_curve"], t)
            imu = sign(integral) * math.sqrt(max(0.0, squared / WINDOW_S))
            integral_d, _ = window_integrals(native_pressure[str(group)], t)
            d = integral_d / WINDOW_S
            pressure = sign(d) * math.sqrt(GRAVITY_PRESSURE_FACTOR * abs(d))
            dt = min(2.0 * nominal_dt, max(0.0, t - previous_t))
            if pressure >= 0.0:
                alpha = -math.expm1(-dt / tau)
                correction += alpha * (pressure - imu - correction)
            fused = imu + correction
            previous_t = t
            for name, actual, wanted in zip(
                FIELDS[2:], (imu, pressure, fused),
                (expected_imu, expected_pressure, expected_fused)
            ):
                if not math.isclose(actual, wanted, rel_tol=0.0, abs_tol=1e-9):
                    raise ValueError(f"{event} {t:.6f}s {name}: {actual:.12f} != {wanted:.12f}")
            yield dict(zip(FIELDS, (event, t, imu, pressure, fused)))


def compare_candidate(path, reference, tolerance):
    def key(row):
        return row["event_id"], round(float(row["time_after_command_s"]) * 1_000_000)

    with path.open(encoding="utf-8-sig", newline="") as file:
        reader = csv.DictReader(file)
        required = {"event_id", "time_after_command_s", "fused"}
        if not required.issubset(reader.fieldnames or ()):
            raise ValueError("Candidate CSV requires event_id,time_after_command_s,fused")
        columns = [name for name in FIELDS[2:] if name in reader.fieldnames]
        candidate = {}
        for row in reader:
            k = key(row)
            if k in candidate:
                raise ValueError(f"Duplicate candidate timestamp: {k}")
            candidate[k] = row

    failures = []
    maximum = {name: 0.0 for name in columns}
    for row in reference:
        match = candidate.get(key(row))
        if match is None:
            failures.append(f"{row['event_id']} {row['time_after_command_s']:.6f}s missing")
            continue
        for name in columns:
            actual = float(match[name])
            error = abs(actual - row[name]) if math.isfinite(actual) else math.inf
            maximum[name] = max(maximum[name], error)
            if error > tolerance:
                failures.append(
                    f"{row['event_id']} {row['time_after_command_s']:.6f}s "
                    f"{name} {actual:.9f} != {row[name]:.9f}"
                )
    print("Candidate max abs error [m/s]:", ", ".join(f"{name}={error:.3g}" for name,error in maximum.items()))
    if failures:
        raise ValueError(f"{len(failures)} mismatches\n" + "\n".join(failures[:12]))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--candidate", type=Path, help="CSV exported by the implementation being verified")
    parser.add_argument("--write-reference", type=Path, help="Write the verified reference columns to CSV")
    parser.add_argument("--tol", type=float, default=1e-6, help="Absolute candidate tolerance in m/s")
    parser.add_argument('--fixture', type=Path, default=FIXTURE, help='Reference or rebuilt fixture JSON')
    options = parser.parse_args()
    if not math.isfinite(options.tol) or options.tol <= 0:
        parser.error("--tol must be positive and finite")
    try:
        rows = list(replay(json.loads(options.fixture.read_text(encoding="utf-8"))))
        if options.write_reference:
            with options.write_reference.open("w", encoding="utf-8", newline="") as file:
                writer = csv.DictWriter(file, fieldnames=FIELDS)
                writer.writeheader()
                writer.writerows(rows)
        if options.candidate:
            compare_candidate(options.candidate, rows, options.tol)
    except (ValueError, OSError, KeyError) as error:
        parser.exit(1, f"FAIL: {error}\n")
    target = next(row for row in rows if row["event_id"] == "L09_E023" and abs(row["time_after_command_s"] - 1.17) < 1e-8)
    print(f"PASS: {len(rows)} reference points, {len({row['event_id'] for row in rows})} drives")
    print(f"Run 25 at 1.17 s: {target['fused']:.10f} m/s")


if __name__ == "__main__":
    main()
