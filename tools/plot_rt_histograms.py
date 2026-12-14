#!/usr/bin/env python3
"""
plot_rt_histograms.py — visualize and evaluate Tether realtime latency
histograms exported via Master::rtHistograms().writeCsv().

The CSV is long-format:
    metric,bucket_index,bucket_lower_ns,bucket_upper_ns,count
plus per-metric summary rows (metric name suffixed with ``_summary``).

Usage:
    python3 plot_rt_histograms.py rt_histograms.csv [--out rt_histograms.png]
    python3 plot_rt_histograms.py a.csv b.csv --labels baseline stressng

Metrics:
  tx_thread_jitter — cyclic-thread wake lateness per cycle (ns).  This is
      the dominant component of TX timing jitter.
  tx_to_rx_delay — same-packet send→kernel-RX round trip per cyclic LRW
      datagram.  EtherCAT slaves forward frames in hardware, so this is an
      imperfect proxy for host kernel+NIC+RX-path latency.

The script prints a quantitative evaluation (percentiles, tail shares at
human-meaningful thresholds, and a diagnosis hint comparing the two
metrics) and writes a PNG (or shows interactively when no --out given).
"""

import argparse
import sys

import matplotlib
matplotlib.use("Agg")  # headless-safe; --show re-enables interactive below
import matplotlib.pyplot as plt
import numpy as np
import csv


def load_csv(path):
    """Return {metric: {'buckets': (lo[], hi[], count[]), 'summary': str}}."""
    metrics = {}
    with open(path, newline="") as f:
        for row in csv.DictReader(f):
            metric = row["metric"]
            if metric.endswith("_summary"):
                base = metric[: -len("_summary")]
                metrics.setdefault(base, {})["summary"] = row.get("count", "")
                continue
            m = metrics.setdefault(metric, {})
            m.setdefault("rows", []).append(
                (int(row["bucket_lower_ns"] or 0),
                 int(row["bucket_upper_ns"] or 0),
                 int(row["count"] or 0))
            )
    for m in metrics.values():
        rows = sorted(m.get("rows", []))
        if rows:
            m["lo"] = np.array([r[0] for r in rows], dtype=float)
            m["hi"] = np.array([r[1] for r in rows], dtype=float)
            m["count"] = np.array([r[2] for r in rows], dtype=float)
            # log-bucket representative value: geometric mean of edges
            hi_capped = np.where(np.isfinite(m["hi"]) & (m["hi"] > 0),
                                 m["hi"], m["lo"] * 2 + 1)
            m["mid"] = np.sqrt(np.maximum(m["lo"], 1) * hi_capped)
    return metrics


def percentiles(lo, mid, count, pcts=(50, 90, 99, 99.9, 99.99)):
    total = count.sum()
    if total == 0:
        return {}
    cdf = np.cumsum(count) / total * 100.0
    out = {}
    for p in pcts:
        idx = np.searchsorted(cdf, p)
        idx = min(idx, len(mid) - 1)
        out[p] = mid[idx]
    return out


def tail_share(mid, count, threshold_ns):
    total = count.sum()
    if total == 0:
        return 0.0
    return count[mid >= threshold_ns].sum() / total


def fmt_ns(ns):
    if ns < 1e3:
        return f"{ns:.0f} ns"
    if ns < 1e6:
        return f"{ns/1e3:.2f} µs"
    if ns < 1e9:
        return f"{ns/1e6:.3f} ms"
    return f"{ns/1e9:.3f} s"


def evaluate(metrics, label):
    lines = [f"=== {label} ==="]
    jitter = metrics.get("tx_thread_jitter")
    rtt = metrics.get("tx_to_rx_delay")
    for name, m, unit_hint in (("tx_thread_jitter", jitter, "wake lateness"),
                               ("tx_to_rx_delay", rtt, "TX→RX round trip")):
        if not m or "count" not in m or m["count"].sum() == 0:
            lines.append(f"  {name}: no samples recorded")
            continue
        total = int(m["count"].sum())
        p = percentiles(m["lo"], m["mid"], m["count"])
        mx = m["mid"][-1] if len(m["mid"]) else 0
        lines.append(
            f"  {name} ({unit_hint}): n={total}  "
            + "  ".join(f"p{pct}={fmt_ns(v)}" for pct, v in p.items())
            + f"  max≈{fmt_ns(mx)}"
        )
        for thr_us in (100, 1000, 10_000, 50_000):
            share = tail_share(m["mid"], m["count"], thr_us * 1000)
            if share > 0:
                lines.append(
                    f"    tail ≥ {fmt_ns(thr_us*1000)}: {share*100:.4f}% "
                    f"({int(round(share*total))} samples)"
                )
    # Diagnosis hints: compare the two distributions.
    if jitter and rtt and "count" in jitter and "count" in rtt \
            and jitter["count"].sum() and rtt["count"].sum():
        pj = percentiles(jitter["lo"], jitter["mid"], jitter["count"]).get(99, 0)
        pr = percentiles(rtt["lo"], rtt["mid"], rtt["count"]).get(99, 0)
        lines.append("  interpretation:")
        if pj > 1e6 and pr < 200e3:
            lines.append(
                "    TX-thread jitter dominates and TX→RX stays low — the"
                " stall is host-side scheduling/wake latency (CPU isolation,"
                " RT throttle, page faults), NOT the wire/NIC round trip.")
        elif pr > 500e3 and pj < 100e3:
            lines.append(
                "    TX→RX round trip dominates while the thread wakes on"
                " time — latency lives in the kernel TX/NIC/IRQ-RX path"
                " (driver, USB bus, softirq starvation), not thread scheduling.")
        elif pj > 1e6 and pr > 500e3:
            lines.append(
                "    BOTH tails are heavy — consistent with a systemic host"
                " stall (memory reclaim, driver-level block, or whole-CPU"
                " preemption) stalling both wake and packet processing.")
        else:
            lines.append(
                "    tails look moderate; check the tail-share lines above"
                " against your cycle budget.")
    return lines


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("csv", nargs="+", help="histogram CSV file(s)")
    ap.add_argument("--labels", nargs="*", default=None,
                    help="legend labels, one per CSV")
    ap.add_argument("--out", default=None,
                    help="output PNG path (default: <first-csv>.png)")
    ap.add_argument("--show", action="store_true",
                    help="show interactively instead of only writing PNG")
    args = ap.parse_args()

    labels = args.labels or [c.rsplit("/", 1)[-1] for c in args.csv]
    if len(labels) != len(args.csv):
        ap.error("--labels count must match CSV count")

    datasets = [(lab, load_csv(path)) for lab, path in zip(labels, args.csv)]

    all_lines = []
    for lab, metrics in datasets:
        for line in evaluate(metrics, lab):
            print(line)
            all_lines.append(line)
        print()

    metric_titles = {
        "tx_thread_jitter": "TX thread jitter (wake lateness)",
        "tx_to_rx_delay": "TX→RX same-packet delay",
    }
    fig, axes = plt.subplots(2, 1, figsize=(11, 8), sharex=True)
    colors = plt.rcParams["axes.prop_cycle"].by_key()["color"]

    for row, (metric, title) in enumerate(metric_titles.items()):
        ax = axes[row]
        for di, (lab, metrics) in enumerate(datasets):
            m = metrics.get(metric)
            if not m or "count" not in m or m["count"].sum() == 0:
                continue
            x = m["mid"] / 1000.0  # µs
            width = 0.8 / len(datasets)
            # bar positions offset per dataset for side-by-side comparison
            offsets = (np.arange(len(x)) - 0.5 + 0.5 / len(datasets) + di * width)
            ax.bar(x * (1.0 + 0.05 * (di - (len(datasets)-1)/2)), m["count"],
                   width=x * 0.08, alpha=0.75, label=lab,
                   color=colors[di % len(colors)])
        ax.set_xscale("log")
        ax.set_yscale("log")
        ax.set_ylabel("samples")
        ax.set_title(title)
        ax.grid(True, which="both", alpha=0.3)
        ax.legend()
        # Reference lines at human-meaningful thresholds
        for thr, txt in ((1, "1 µs"), (100, "100 µs"), (1000, "1 ms"),
                         (10_000, "10 ms"), (50_000, "50 ms")):
            ax.axvline(thr, color="gray", ls=":", lw=0.8, alpha=0.6)
            ax.text(thr, ax.get_ylim()[1], f" {txt}", rotation=90,
                    va="top", ha="right", fontsize=7, color="gray")

    axes[-1].set_xlabel("latency (µs, log scale)")
    fig.suptitle("Tether cyclic realtime latency histograms")
    fig.tight_layout()

    out = args.out or (args.csv[0].rsplit(".", 1)[0] + ".png")
    fig.savefig(out, dpi=140)
    print(f"plot written to {out}")
    if args.show:
        matplotlib.use("TkAgg", force=False)
        plt.show()
    return 0


if __name__ == "__main__":
    sys.exit(main())
