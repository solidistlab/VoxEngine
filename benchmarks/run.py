"""Measure each workload in fresh processes, optionally alternating two binaries."""

import argparse
import json
import math
import platform
import statistics
import subprocess
from pathlib import Path


FULL = {
    "grid": (32, 64, 102), "porous": (48, 96, 192),
    "disk": (64, 192), "stripes": (64, 192), "angles": (32, 128),
    "boolean": (48, 112), "resample": (24, 64), "redistance": (16, 40),
    "mesh": (12, 28), "raw": (32, 128), "rle": (32, 128),
    "motion": (32, 112), "motion_gpu": (32, 112),
    "motion_resident": (32, 112), "edt": (32, 128), "measure": (32, 80),
    "pyramid": (32, 80), "morphology": (24, 56), "band": (32, 112),
    "filter": (16, 48), "incremental": (16, 48),
}


def sample(exe, case, side):
    output = subprocess.check_output([str(exe.resolve()), case, str(side)], text=True)
    row = json.loads(output)
    if (row["case"], row["side"]) != (case, side) or not (
            row["ms"] > 0 and row["peak_bytes"] > 0 and row["items"] > 0
            and math.isfinite(row["checksum"]) and math.isfinite(row["error"])):
        raise ValueError(f"invalid sample for {case} {side}")
    return row


def verify(a, b):
    for key in ("case", "side", "items", "iterations", "checksum", "error", "encoded_bytes"):
        if a[key] != b[key]:
            raise ValueError(f"{a['case']} {a['side']} {key}: {a[key]} != {b[key]}")


def summary(samples):
    row = samples[0].copy()
    for other in samples[1:]:
        verify(row, other)
    row["ms"] = statistics.median(s["ms"] for s in samples)
    row["peak_bytes"] = max(s["peak_bytes"] for s in samples)
    row["samples"] = [{k: s[k] for k in ("ms", "peak_bytes")} for s in samples]
    return row


def run(args):
    cases = args.cases or [c for c in FULL if args.gpu or c not in ("motion_gpu", "motion_resident")]
    old = {}
    if args.baseline:
        old = {(r["case"], r["side"]): r for r in
               json.loads(args.baseline.read_text(encoding="utf-8"))["results"]}
    rows = []
    for case in cases:
        for side in (FULL[case] if args.profile == "full" else (12,)):
            candidates, references = [], []
            order = [(args.executable, candidates)]
            if args.reference_exe:
                order.append((args.reference_exe, references))
            for i in range(args.repeats):
                for exe, dest in order:
                    dest.append(sample(exe, case, side))
                order.reverse()
            row = summary(candidates)
            message = f"{case:12} {side:3} {row['ms']:9.3f} ms {row['peak_bytes']/2**20:8.2f} MiB"
            if references or args.baseline:
                ref = summary(references) if references else old[(case, side)]
                verify(row, ref)
                row["reference"] = {k: ref[k] for k in ("ms", "peak_bytes", "samples")}
                for k in ("ms", "peak_bytes"):
                    row[k + "_change_pct"] = 100 * (row[k] / ref[k] - 1)
                message += f"  time {row['ms_change_pct']:+.2f}%  peak {row['peak_bytes_change_pct']:+.2f}%"
            rows.append(row)
            print(message, flush=True)
    return {"platform": platform.platform(), "processor": platform.processor(),
            "profile": args.profile, "repeats": args.repeats, "results": rows}


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("executable", type=Path)
    cli.add_argument("--profile", choices=("smoke", "full"), default="smoke")
    cli.add_argument("--repeats", type=int, default=3)
    cli.add_argument("--cases", nargs="+", choices=FULL)
    cli.add_argument("--gpu", action="store_true", help="include D3D11 motion benchmarks")
    cli.add_argument("--output", type=Path, required=True)
    group = cli.add_mutually_exclusive_group()
    group.add_argument("--baseline", type=Path, help="previous JSON for the selected workloads")
    group.add_argument("--reference-exe", type=Path, help="alternate runs with this binary")
    args = cli.parse_args()
    if args.repeats < 1:
        cli.error("repeats must be positive")
    if args.baseline and args.baseline.resolve() == args.output.resolve():
        cli.error("output would overwrite the baseline")
    report = run(args)
    args.output.write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")


if __name__ == "__main__":
    main()
