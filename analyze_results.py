"""Ham deney sonuçlarından makale tablolarını (CSV) ve kısa bir özet üretir.

Örnek kullanım:
    python analyze_results.py

Girdiler: results/experiment_results_full.csv (değerlendirme tohumları),
results/experiment_results_sensitivity.csv ve results/design/ (tasarım
tohumları); bulunmayan dosyanın tabloları atlanır.
"""

from __future__ import annotations

import argparse
from pathlib import Path

import pandas as pd

from src.analysis import (
    grouped_ci,
    load_results,
    main_matrix,
    mode_shares,
    paired_cell_tests,
)


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Deney sonuçlarının istatistiksel özeti.")
    parser.add_argument("--input", default="results/experiment_results_full.csv")
    parser.add_argument("--sensitivity", default="results/experiment_results_sensitivity.csv")
    parser.add_argument("--design-dir", default="results/design")
    parser.add_argument("--output-dir", default="results/tables")
    return parser.parse_args()


def main() -> None:
    args = parse_args()
    out = Path(args.output_dir)
    out.mkdir(parents=True, exist_ok=True)

    df = load_results(args.input)
    main_df = main_matrix(df)

    # 1. Emniyet şeridi durumu ve yoğunluğa göre süre (tabakalı)
    grouped_ci(main_df, ["shoulder_state"]).to_csv(out / "time_by_shoulder.csv", index=False)
    grouped_ci(main_df, ["shoulder_state", "density_level"]).to_csv(
        out / "time_by_shoulder_density.csv", index=False
    )
    grouped_ci(main_df, ["shoulder_state", "num_main_lanes"]).to_csv(
        out / "time_by_shoulder_lanes.csv", index=False
    )

    # 2. Güvenlik ve yan etki ölçütleri
    safety = (
        main_df.groupby(["shoulder_state", "method"])
        .agg(
            completed=("ambulance_completed", "mean"),
            collisions=("collision_count", "sum"),
            amb_collisions=("ambulance_collisions", "sum"),
            hard_brakes_per_veh_h=("hard_brakes_per_veh_h", "mean"),
            low_ttc_per_veh_h=("low_ttc_per_veh_h", "mean"),
            other_speed_kmh=("other_avg_speed_kmh", "mean"),
            other_lane_changes=("other_total_lane_changes", "mean"),
            guided=("guided_vehicle_count", "mean"),
            runs=("scenario_id", "count"),
        )
        .reset_index()
    )
    safety.to_csv(out / "safety_by_shoulder.csv", index=False)
    for metric in ("hard_brakes_per_veh_h", "low_ttc_per_veh_h"):
        grouped_ci(main_df, ["shoulder_state"], metric).to_csv(out / f"{metric}_ci.csv", index=False)

    # 3. Hücre bazında eşleştirilmiş testler
    tests = []
    for control in ("B0_natural", "B1_static_zip", "B2_bluelight"):
        t = paired_cell_tests(main_df, "DT_DVC", control)
        t["control"] = control
        tests.append(t)
    tests_df = pd.concat(tests, ignore_index=True)
    tests_df.to_csv(out / "paired_tests_dtdvc.csv", index=False)
    verdicts = (
        tests_df.groupby(["control", "shoulder_state", "verdict"]).size()
        .unstack(fill_value=0).reset_index()
    )
    verdicts.to_csv(out / "paired_verdicts.csv", index=False)

    # 4. Ablasyon (kısmen engelli emniyet şeridi)
    pb = df[(df["shoulder_state"] == "partially_blocked") & (df["compliance_rate"] == 1.0)
            & df["method"].isin(["DT_DVC", "DT_DVC_noHyst"])]
    abl = (
        pb.groupby(["method", "density_level"])
        .agg(time_s=("ambulance_travel_time_s", "mean"),
             completed=("ambulance_completed", "mean"),
             mode_switches=("mode_switches", "mean"),
             collisions=("collision_count", "sum"),
             share_M1=("share_M1", "mean"))
        .reset_index()
    )
    abl.to_csv(out / "ablation_hysteresis.csv", index=False)
    abl_test = paired_cell_tests(pb, "DT_DVC", "DT_DVC_noHyst")
    abl_test.to_csv(out / "ablation_paired_tests.csv", index=False)
    grouped_ci(pb, ["density_level"]).to_csv(out / "ablation_ci.csv", index=False)

    # 4b. Politika ablasyonu: seçilen politika ile ilk politika (açık olmayan emniyet şeridi)
    not_open = df[df["shoulder_state"].isin(["none", "partially_blocked"]) & (df["compliance_rate"] == 1.0)
                  & df["method"].isin(["DT_DVC", "DT_DVC_polV1"])]
    if (not_open["method"] == "DT_DVC_polV1").any():
        grouped_ci(not_open, ["shoulder_state", "density_level"]).to_csv(out / "ablation_policy_ci.csv", index=False)
        for metric in ("hard_brakes_per_veh_h", "low_ttc_per_veh_h"):
            grouped_ci(not_open, ["shoulder_state"], metric).to_csv(
                out / f"ablation_policy_{metric}_ci.csv", index=False)
        paired_cell_tests(not_open, "DT_DVC", "DT_DVC_polV1").to_csv(
            out / "ablation_policy_tests.csv", index=False)

    # 5. Uyum oranı
    comp = df[(df["num_main_lanes"] == 3) & (df["shoulder_state"] == "none")
              & (df["method"] == "DT_DVC") & df["density_level"].isin(["high", "congested"])]
    grouped_ci(comp, ["density_level", "compliance_rate"]).to_csv(out / "compliance.csv", index=False)
    comp.groupby(["density_level", "compliance_rate"])["guided_vehicle_count"].mean().reset_index().to_csv(
        out / "compliance_guided.csv", index=False
    )

    # 6. Mod kullanım payları
    mode_shares(main_df, ["shoulder_state", "density_level"]).to_csv(out / "mode_shares.csv", index=False)

    # 7. Eşik ve ufuk duyarlılığı (emniyet şeridi yok)
    sens_path = Path(args.sensitivity)
    if sens_path.exists():
        sens = pd.concat([
            load_results(str(sens_path)),
            main_df[(main_df["shoulder_state"] == "none") & (main_df["method"] == "DT_DVC")],
        ], ignore_index=True)
        grouped_ci(sens, ["density_level"]).to_csv(out / "sensitivity_ci.csv", index=False)
        grouped_ci(sens, []).to_csv(out / "sensitivity_overall_ci.csv", index=False)
        rows = []
        for name in sorted(sens["method"].unique()):
            if name == "DT_DVC":
                continue
            t = paired_cell_tests(sens, name, "DT_DVC")
            rows.append({"method": name, "cells": len(t),
                         "better": int((t["verdict"] == "daha iyi").sum()),
                         "worse": int((t["verdict"] == "daha kötü").sum())})
        pd.DataFrame(rows).to_csv(out / "sensitivity_verdicts.csv", index=False)

    # 8. Tasarım aşaması (tohum 1..20): aday politikalar ve ilk sürüm
    design_dir = Path(args.design_dir)
    design_files = sorted(design_dir.glob("*.csv")) if design_dir.exists() else []
    if design_files:
        des = pd.concat([load_results(str(p)) for p in design_files], ignore_index=True)
        des = des[des["shoulder_state"].isin(["none", "partially_blocked"]) & (des["compliance_rate"] == 1.0)
                  & ((des["variant"] == "") | des["variant"].str.startswith("pol"))]
        des.loc[des["method"] == "DT_DVC", "method"] = "DT_DVC_polV1"
        for metric, name in (("ambulance_travel_time_s", "time"), ("hard_brakes_per_veh_h", "hard_brakes")):
            grouped_ci(des, ["density_level"], metric).to_csv(out / f"design_{name}_by_density.csv", index=False)
            grouped_ci(des, [], metric).to_csv(out / f"design_{name}_overall.csv", index=False)

    # Kısa konsol özeti
    pd.set_option("display.width", 200)
    print(grouped_ci(main_df, ["shoulder_state"]).round(2).to_string(index=False))
    print()
    print(verdicts.to_string(index=False))
    print(f"\nKoşu sayısı: {len(df)} (ana matris {len(main_df)}), tohum: {df['random_seed'].nunique()}")
    print(f"Tablolar: {out}")


if __name__ == "__main__":
    main()
