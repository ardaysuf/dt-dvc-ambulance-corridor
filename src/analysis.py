"""Deney sonuçlarının istatistiksel özeti.

Bağımsız birim tohumdur: aynı tohum tüm yöntemlerde aynı talebi üretir.
Bir grup (ör. "emniyet şeridi yok, sıkışık") için önce her tohumda grubun
hücre ortalaması alınır, güven aralığı bu tohum ortalamaları üzerinden
t dağılımıyla hesaplanır. Yöntem karşılaştırmaları hücre bazında, tohumlara
göre eşleştirilmiş Wilcoxon işaretli sıra testiyle yapılır ve Holm
yöntemiyle çoklu karşılaştırma düzeltmesi uygulanır.
"""

from __future__ import annotations

from typing import Dict, Iterable, List, Sequence

import numpy as np
import pandas as pd
from scipy import stats

CELL = ["num_main_lanes", "shoulder_state", "density_level"]
METHOD_ORDER = ["B0_natural", "B1_static_zip", "B2_bluelight", "DT_DVC"]
METHOD_SHORT = {
    "B0_natural": "B0",
    "B1_static_zip": "B1",
    "B2_bluelight": "B2",
    "DT_DVC": "DT-DVC",
    "DT_DVC_noHyst": "DT-DVC (histerezissiz)",
}
DENSITY_ORDER = ["low", "medium", "high", "congested"]
SHOULDER_ORDER = ["none", "open", "partially_blocked"]


def load_results(path: str) -> pd.DataFrame:
    df = pd.read_csv(path, encoding="utf-8-sig")
    df["variant"] = df["variant"].fillna("").astype(str)
    df["method"] = np.where(
        df["variant"] == "", df["control_method"], df["control_method"] + "_" + df["variant"]
    )
    return df


def main_matrix(df: pd.DataFrame) -> pd.DataFrame:
    """%100 uyumlu, ablasyon dışı koşular."""
    return df[(df["variant"] == "") & (df["compliance_rate"] == 1.0)].copy()


def mean_ci(values: Sequence[float], level: float = 0.95) -> Dict[str, float]:
    x = np.asarray(values, dtype=float)
    n = len(x)
    m = float(x.mean())
    if n < 2:
        return {"mean": m, "lo": m, "hi": m, "n": n}
    half = stats.t.ppf(0.5 + level / 2, n - 1) * x.std(ddof=1) / np.sqrt(n)
    return {"mean": m, "lo": m - half, "hi": m + half, "n": n}


def grouped_ci(
    df: pd.DataFrame,
    by: List[str],
    metric: str = "ambulance_travel_time_s",
) -> pd.DataFrame:
    """Her grup ve yöntem için tohum ortalamaları üzerinden ortalama ve %95 GA."""
    per_seed = df.groupby(by + ["method", "random_seed"])[metric].mean().reset_index()
    rows = []
    for key, g in per_seed.groupby(by + ["method"]):
        key = key if isinstance(key, tuple) else (key,)
        rows.append({**dict(zip(by + ["method"], key)), **mean_ci(g[metric])})
    return pd.DataFrame(rows)


def holm(pvalues: Iterable[float]) -> np.ndarray:
    p = np.asarray(list(pvalues), dtype=float)
    order = np.argsort(p)
    adj = np.empty_like(p)
    running = 0.0
    m = len(p)
    for rank, idx in enumerate(order):
        running = max(running, (m - rank) * p[idx])
        adj[idx] = min(1.0, running)
    return adj


def paired_cell_tests(
    df: pd.DataFrame,
    treatment: str,
    control: str,
    metric: str = "ambulance_travel_time_s",
    alpha: float = 0.05,
) -> pd.DataFrame:
    """Hücre bazında treatment - control farkı, Wilcoxon p ve Holm düzeltmesi."""
    rows = []
    for key, g in df[df["method"].isin([treatment, control])].groupby(CELL):
        wide = g.pivot_table(index="random_seed", columns="method", values=metric).dropna()
        if treatment not in wide or control not in wide or len(wide) < 2:
            continue
        diff = wide[treatment] - wide[control]
        if np.allclose(diff, 0):
            p = 1.0
        else:
            p = float(stats.wilcoxon(wide[treatment], wide[control], zero_method="zsplit").pvalue)
        rows.append({
            **dict(zip(CELL, key)),
            "n": len(wide),
            "mean_treat": wide[treatment].mean(),
            "mean_ctrl": wide[control].mean(),
            "rel_change_pct": 100.0 * diff.mean() / wide[control].mean(),
            "p": p,
        })
    out = pd.DataFrame(rows)
    if out.empty:
        return pd.DataFrame(columns=CELL + ["n", "mean_treat", "mean_ctrl", "rel_change_pct", "p", "p_holm", "verdict"])
    out["p_holm"] = holm(out["p"])
    out["verdict"] = np.select(
        [(out["p_holm"] < alpha) & (out["rel_change_pct"] < 0),
         (out["p_holm"] < alpha) & (out["rel_change_pct"] > 0)],
        ["daha iyi", "daha kötü"],
        default="fark yok",
    )
    return out


def mode_shares(df: pd.DataFrame, by: List[str]) -> pd.DataFrame:
    cols = [c for c in df.columns if c.startswith("share_")]
    sub = df[df["method"] == "DT_DVC"]
    return sub.groupby(by)[cols].mean().reset_index()
