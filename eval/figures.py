#!/usr/bin/env python3
"""Draws Figure 10 (performance normalized to native) and Figure 11 (local memory hit rate) of the PIPM paper from results.csv, as fig10.pdf and
fig11.pdf, and prints the averages. Needs numpy and matplotlib. PIPM is the scheme `pipm` of inc/dsm.h, with copies and early requests.

results.csv has a row for each program, scheme (inc/dsm.h) and detailed window of 500,000 instructions per core. Its numbers are those of the
simulator's JSON output (src/dsm_run.cc):

  mean_cycles               `mean_cycles`, the time of a core for these instructions, mean of all cores
  local, cxl, peer, remote  `detail.shared`, requests for shared data that missed the LLC, by who served them: the host's local DRAM, CXL DRAM, the
                            cache of another host, the memory of another host
"""
import csv
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

matplotlib.hatch.Stars.filled = False
HERE = Path(__file__).resolve().parent
SCHEMES = {  # name in the legend, colour, hatch
    "native": ("Native CXL-DSM", "#3f495e", "\\\\\\"),
    "nomad": ("Nomad", "#a72819", "|||"),
    "memtis": ("Memtis", "#f47200", "---"),
    "hemem": ("HeMem", "#f38b11", "+++"),
    "osskew": ("OS-skew", "#87829a", "**"),
    "hwstatic": ("HW-static", "#ffffff", "+++"),
    "pipm": ("PIPM", "#21cf19", "///"),
    "local": ("Local-only", "#b6ac1e", "xxx"),
}


def load():
    """Sums over the windows of a program: {scheme: {program: [mean_cycles, local, cxl, peer, remote]}}."""
    total = {}
    with open(HERE / "results.csv", newline="") as f:
        for row in csv.DictReader(f):
            values = np.array([float(row[k]) for k in ("mean_cycles", "local", "cxl", "peer", "remote")])
            programs = total.setdefault(row["scheme"], {})
            programs[row["program"]] = programs.get(row["program"], 0) + values
    return total


def draw(name, bars, group_width, ylabel, top, ticks, tick_format):
    """bars: {scheme: {program: value}}. The last group is the arithmetic mean of the programs."""
    programs = list(next(iter(bars.values())))
    fig, ax = plt.subplots(figsize=(7.16, 1.46))
    width = group_width / len(bars)
    for i, (scheme, values) in enumerate(bars.items()):
        label, color, hatch = SCHEMES[scheme]
        heights = [values[p] for p in programs]
        heights.append(np.mean(heights))
        x = np.arange(len(heights)) + (i - (len(bars) - 1) / 2) * width
        ax.bar(x, heights, width, label=label, color=color, hatch=hatch, edgecolor="black", linewidth=0.4, zorder=3)
        print(f"{name} {label}: {heights[-1]:.3f}")
    ax.set_xlim(-0.6, len(programs) + 0.6)
    ax.set_xticks(range(len(programs) + 1), [*programs, "Avg."], rotation=22.5, ha="right", va="top", rotation_mode="anchor")
    ax.set_ylim(0, top)
    ax.set_yticks(ticks, [format(t, tick_format) for t in ticks])
    ax.set_ylabel(ylabel)
    ax.grid(axis="y", linestyle="--", linewidth=0.45, color="#b0b0b0")
    fig.subplots_adjust(left=0.062, right=0.994, bottom=0.25, top=0.872)
    fig.legend(loc="upper center", bbox_to_anchor=(0.5, 0.995), ncol=len(bars), borderaxespad=0, borderpad=0.3, columnspacing=1.4, handletextpad=0.5)
    fig.savefig(HERE / f"{name}.pdf", metadata={"CreationDate": None})


def main():
    plt.rcParams.update({
        "font.family": "sans-serif", "font.sans-serif": ["Arial", "Arimo", "Liberation Sans", "DejaVu Sans"], "pdf.fonttype": 42, "font.size": 6.5,
        "axes.labelsize": 6.8, "xtick.labelsize": 6.8, "legend.fontsize": 6.4, "axes.linewidth": 0.5, "hatch.linewidth": 0.35, "axes.labelpad": 1.5,
        "xtick.major.width": 0.5, "ytick.major.width": 0.5, "xtick.major.size": 2, "ytick.major.size": 2, "xtick.major.pad": 0.8, "ytick.major.pad": 1,
        "patch.linewidth": 0.5,
    })
    total = load()
    speed = {s: {p: total["native"][p][0] / total[s][p][0] for p in total["native"]} for s in SCHEMES}
    hits = {s: {p: 100 * v[1] / v[1:].sum() for p, v in total[s].items()} for s in SCHEMES if s not in ("native", "local")}
    draw("fig10", speed, 0.9, "Norm. Performance", 3.8, [1, 2, 3, 3.5], ".1f")
    draw("fig11", hits, 0.8, "Local Memory\nHit Rates (%)", 100, [0, 20, 40, 60, 80, 100], "d")


if __name__ == "__main__":
    main()
