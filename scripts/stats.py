#!/usr/bin/env python3
"""Print jitter statistics (microseconds) for each results/*.csv: mean, p50, p99, p99.9, max, and spread (p99.9 - p50)."""
import csv, glob, sys
for f in sorted(glob.glob(sys.argv[1] if len(sys.argv) > 1 else "results/*.csv")):
    j = sorted(int(r["jitter_ns"]) / 1000 for r in csv.DictReader(open(f)))
    n = len(j); q = lambda p: j[min(n - 1, int(n * p))]
    print(f"{f:34s} n={n} mean={sum(j)/n:8.1f} p50={q(.5):8.1f} p99={q(.99):8.1f} p99.9={q(.999):8.1f} max={j[-1]:8.1f} spread={q(.999)-q(.5):6.1f}")
