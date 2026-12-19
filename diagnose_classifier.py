"""Yoğunluk sınıflandırıcılarının tanısı (tasarım tohumları).

DT-DVC koşularında her karar adımındaki gözlem kaydedilir ve aynı gözleme
iki sınıflandırıcı uygulanır: ilk sürümün hız + yoğunluk eşikleri ("v1") ve
HCM hizmet düzeyi yoğunluk sınırları ("los"). Çıktı, talep düzeyine göre
her sınıfın karar adımlarındaki payıdır.

Örnek kullanım:
    python diagnose_classifier.py --seeds 1-5
"""

from __future__ import annotations

import argparse
from pathlib import Path

import pandas as pd

import src.corridor_controller as cc
from src.config import ControlMethod, ScenarioConfig, ShoulderState, TrafficDensityLevel
from src.decision_table import classify_los_density, classify_observed_density
from src.simulation_runner import run_single_simulation


def collect(seeds: list[int]) -> pd.DataFrame:
    records = []
    original = cc.CorridorController._observe_traffic_ahead

    def recording(self, amb, others):
        obs = original(self, amb, others)
        records.append({
            "demand": self.scenario.density_level.value,
            "lanes": self.scenario.num_main_lanes,
            "seed": self.scenario.random_seed,
            "speed_mps": obs.avg_speed_mps,
            "density_veh": obs.vehicle_density_per_km_lane,
            "density_pce": obs.pce_density_per_km_lane,
        })
        return obs

    cc.CorridorController._observe_traffic_ahead = recording
    try:
        for seed in seeds:
            for lanes in (2, 3, 4, 5):
                for level in TrafficDensityLevel:
                    run_single_simulation(
                        ScenarioConfig(lanes, ShoulderState.NONE, level, ControlMethod.PROPOSED_DYNAMIC,
                                       random_seed=seed),
                        use_gui=False,
                    )
    finally:
        cc.CorridorController._observe_traffic_ahead = original

    df = pd.DataFrame(records)
    df["class_v1"] = [classify_observed_density(v, k).value for v, k in zip(df["speed_mps"], df["density_veh"])]
    df["class_los"] = [classify_los_density(k).value for k in df["density_pce"]]
    return df


def main() -> None:
    parser = argparse.ArgumentParser(description="Sınıflandırıcı tanısı.")
    parser.add_argument("--seeds", default="1-5", help="Tohum aralığı, ör. 1-5")
    parser.add_argument("--output-dir", default="results/tables")
    args = parser.parse_args()
    a, b = (int(x) for x in args.seeds.split("-"))
    df = collect(list(range(a, b + 1)))

    out = Path(args.output_dir)
    out.mkdir(parents=True, exist_ok=True)
    rows = []
    for name in ("class_v1", "class_los"):
        share = pd.crosstab(df["demand"], df[name], normalize="index")
        for demand, r in share.iterrows():
            rows.append({"classifier": name.split("_")[1], "demand": demand,
                         **{lvl.value: float(r.get(lvl.value, 0.0)) for lvl in TrafficDensityLevel}})
    pd.DataFrame(rows).to_csv(out / "classifier_diagnosis.csv", index=False)
    df.groupby("demand")[["speed_mps", "density_veh", "density_pce"]].quantile([0.1, 0.5, 0.9]).to_csv(
        out / "classifier_observations.csv")
    print(pd.DataFrame(rows).round(2).to_string(index=False))


if __name__ == "__main__":
    main()
