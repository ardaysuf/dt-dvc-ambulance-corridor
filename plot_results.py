"""Deney sonuçlarından makale şekillerini (PNG, 300 dpi) üretir.

Hata çubukları tohum ortalamaları üzerinden %95 güven aralığıdır.

Örnek kullanım:
    python plot_results.py --input results/experiment_results_full.csv
"""

from __future__ import annotations

import argparse
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
import pandas as pd  # noqa: E402

from src.analysis import (  # noqa: E402
    DENSITY_ORDER,
    METHOD_ORDER,
    METHOD_SHORT,
    grouped_ci,
    load_results,
    main_matrix,
    mode_shares,
    paired_cell_tests,
)

# B0 bağlam olarak gri; diğerleri renk körlüğü denetiminden geçmiş sıra
COLORS = {"B0_natural": "#9a9a9a", "B1_static_zip": "#f47230", "B2_bluelight": "#00b894", "DT_DVC": "#257de0"}
HATCH = {"B0_natural": "", "B1_static_zip": "//", "B2_bluelight": "..", "DT_DVC": ""}
DENSITY_TR = {"low": "Düşük", "medium": "Orta", "high": "Yüksek", "congested": "Sıkışık"}
SHOULDER_TR = {"none": "Emniyet şeridi yok", "open": "Açık", "partially_blocked": "Kısmen engelli"}
TEXT = "#191919"
MUTED = "#666666"

COL_W = 3.5  # IEEE tek sütun genişliği (inç)
DBL_W = 7.16


def _style() -> None:
    plt.rcParams.update({
        "font.family": "Times New Roman",
        "font.size": 8,
        "axes.edgecolor": MUTED,
        "axes.labelcolor": TEXT,
        "xtick.color": MUTED,
        "ytick.color": MUTED,
        "axes.spines.top": False,
        "axes.spines.right": False,
        "axes.grid": True,
        "axes.grid.axis": "y",
        "grid.color": "#e6e6e6",
        "grid.linewidth": 0.6,
        "legend.frameon": False,
        "savefig.dpi": 300,
        "savefig.bbox": "tight",
    })


def _bars(ax, table: pd.DataFrame, x_key: str, x_order: list, methods: list) -> None:
    width = 0.8 / len(methods)
    x = np.arange(len(x_order))
    for i, m in enumerate(methods):
        sub = table[table["method"] == m].set_index(x_key).reindex(x_order)
        err = np.vstack([sub["mean"] - sub["lo"], sub["hi"] - sub["mean"]])
        ax.bar(x + (i - (len(methods) - 1) / 2) * width, sub["mean"], width * 0.92,
               color=COLORS[m], hatch=HATCH[m], edgecolor="white", linewidth=0.4,
               yerr=err, error_kw={"elinewidth": 0.7, "capsize": 1.5, "ecolor": TEXT},
               label=METHOD_SHORT[m])
    ax.set_xticks(x)


def fig_time_by_density(df: pd.DataFrame, out: Path) -> None:
    table = grouped_ci(df, ["shoulder_state", "density_level"])
    fig, axes = plt.subplots(3, 1, figsize=(COL_W, 4.4), sharex=True)
    for ax, sh in zip(axes, ["none", "partially_blocked", "open"]):
        _bars(ax, table[table["shoulder_state"] == sh], "density_level", DENSITY_ORDER, METHOD_ORDER)
        ax.set_title(f"({'abc'[list(axes).index(ax)]}) {SHOULDER_TR[sh]}", fontsize=8, color=TEXT, loc="left")
        ax.set_ylabel("Süre (s)")
    axes[-1].set_xticklabels([DENSITY_TR[d] for d in DENSITY_ORDER])
    axes[0].legend(ncol=4, loc="lower left", bbox_to_anchor=(0.0, 1.12))
    fig.tight_layout(h_pad=0.6)
    fig.savefig(out / "fig2_time_by_density.png")
    plt.close(fig)


def fig_heatmap(df: pd.DataFrame, out: Path, control: str, name: str) -> None:
    # Holm düzeltmesi tablodaki gibi 48 hücrenin tamamında yapılır, sonra şeritsiz hücreler seçilir
    t = paired_cell_tests(df, "DT_DVC", control)
    t = t[t["shoulder_state"] == "none"]
    lanes = sorted(t["num_main_lanes"].unique())
    grid = np.full((len(lanes), len(DENSITY_ORDER)), np.nan)
    sig = np.zeros_like(grid, dtype=bool)
    for _, r in t.iterrows():
        i, j = lanes.index(r["num_main_lanes"]), DENSITY_ORDER.index(r["density_level"])
        grid[i, j] = r["rel_change_pct"]
        sig[i, j] = r["p_holm"] < 0.05
    lim = max(10.0, np.nanmax(np.abs(grid)))
    fig, ax = plt.subplots(figsize=(COL_W, 2.0))
    im = ax.imshow(grid, cmap="RdBu_r", vmin=-lim, vmax=lim, aspect="auto")  # negatif (mavi) = DT-DVC daha hızlı
    for i in range(len(lanes)):
        for j in range(len(DENSITY_ORDER)):
            dark = abs(grid[i, j]) > 0.55 * lim
            ax.text(j, i, f"{grid[i, j]:+.1f}{'*' if sig[i, j] else ''}".replace(".", ","), ha="center",
                    va="center", fontsize=7.5, color="white" if dark else TEXT)
    ax.set_xticks(range(len(DENSITY_ORDER)), [DENSITY_TR[d] for d in DENSITY_ORDER])
    ax.set_yticks(range(len(lanes)), [f"{l} şerit" for l in lanes])
    ax.grid(False)
    cb = fig.colorbar(im, ax=ax, fraction=0.05, pad=0.03)
    cb.set_label(f"Süre farkı, DT-DVC − {METHOD_SHORT[control]} (%)")
    fig.savefig(out / name)
    plt.close(fig)


def fig_compliance(raw: pd.DataFrame, out: Path) -> None:
    comp = raw[(raw["num_main_lanes"] == 3) & (raw["shoulder_state"] == "none")
               & (raw["method"] == "DT_DVC")]
    table = grouped_ci(comp, ["density_level", "compliance_rate"])
    fig, ax = plt.subplots(figsize=(COL_W, 2.0))
    for dens, marker, color in (("high", "o", "#257de0"), ("congested", "s", "#f47230")):
        s = table[table["density_level"] == dens].sort_values("compliance_rate")
        x = s["compliance_rate"] * 100
        ax.fill_between(x, s["lo"], s["hi"], color=color, alpha=0.15, linewidth=0)
        ax.plot(x, s["mean"], color=color, marker=marker, markersize=4, linewidth=1.5)
        ax.text(x.iloc[-1] + 2, s["mean"].iloc[-1], DENSITY_TR[dens], va="center", color=TEXT)
    ax.set_xlabel("Uyum oranı (%)")
    ax.set_ylabel("Seyahat süresi (s)")
    ax.set_xlim(15, 112)
    fig.savefig(out / "fig4_compliance.png")
    plt.close(fig)


def fig_hard_brakes(df: pd.DataFrame, out: Path) -> None:
    table = grouped_ci(df, ["shoulder_state"], "hard_brakes_per_veh_h")
    order = ["none", "partially_blocked", "open"]
    fig, ax = plt.subplots(figsize=(COL_W, 2.0))
    _bars(ax, table, "shoulder_state", order, METHOD_ORDER)
    ax.set_xticklabels([SHOULDER_TR[s] for s in order])
    ax.set_ylabel("Ani fren (olay / araç·saat)")
    ax.legend(ncol=4, loc="upper left", bbox_to_anchor=(0.0, 1.2))
    fig.savefig(out / "fig5_hard_brakes.png")
    plt.close(fig)


def fig_mode_shares(df: pd.DataFrame, out: Path) -> None:
    shares = mode_shares(df, ["shoulder_state", "density_level"])
    cols = ["share_M1", "share_M2", "share_M2c", "share_M3", "share_M4"]
    labels = ["M1", "M2", "M2-Coop", "M3", "M4"]
    colors = ["#257de0", "#f47230", "#00b894", "#f2a600", "#ee7fac"]
    order = [(s, d) for s in ["none", "partially_blocked"] for d in DENSITY_ORDER]
    fig, ax = plt.subplots(figsize=(COL_W, 2.1))
    bottom = np.zeros(len(order))
    for col, lab, colr in zip(cols, labels, colors):
        vals = np.array([
            shares[(shares["shoulder_state"] == s) & (shares["density_level"] == d)][col].mean()
            for s, d in order
        ]) * 100
        ax.bar(range(len(order)), vals, 0.75, bottom=bottom, color=colr, edgecolor="white",
               linewidth=0.8, label=lab)
        bottom += vals
    ax.set_xticks(range(len(order)), [DENSITY_TR[d][:3] + "." for _, d in order])
    ax.text(1.5, -24, "Emniyet şeridi yok", ha="center", color=MUTED)
    ax.text(5.5, -24, "Kısmen engelli", ha="center", color=MUTED)
    ax.set_ylabel("Karar adımı payı (%)")
    ax.set_ylim(0, 100)
    ax.legend(ncol=5, loc="upper left", bbox_to_anchor=(0.0, 1.2), handlelength=1.0)
    fig.savefig(out / "fig6_mode_shares.png")
    plt.close(fig)


def main() -> None:
    parser = argparse.ArgumentParser(description="Makale şekilleri.")
    parser.add_argument("--input", default="results/experiment_results_full.csv")
    parser.add_argument("--output-dir", default="results/figures")
    args = parser.parse_args()

    out = Path(args.output_dir)
    out.mkdir(parents=True, exist_ok=True)
    _style()
    raw = load_results(args.input)
    df = main_matrix(raw)

    fig_time_by_density(df, out)
    fig_heatmap(df, out, "B0_natural", "fig3a_heatmap_vs_b0.png")
    fig_heatmap(df, out, "B1_static_zip", "fig3b_heatmap_vs_b1.png")
    fig_compliance(raw, out)
    fig_hard_brakes(df, out)
    fig_mode_shares(df, out)
    print(f"Şekiller: {out}")


if __name__ == "__main__":
    main()
