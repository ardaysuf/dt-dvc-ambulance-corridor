"""Deney matrisini çok tohumlu ve paralel olarak çalıştırır.

Aynı tohum, tüm yöntemlerde aynı araç talebini (rota dosyasını) üretir; bu
nedenle yöntemler tohum bazında eşleştirilmiş olarak karşılaştırılabilir.

Tasarım ve değerlendirme tohumları ayrıdır: ana şerit politikası 1..20
tohumlarıyla (--mode design) seçilir, makaledeki sonuçlar 101..120
tohumlarıyla (--mode full --seed-start 101) üretilir.

Örnek kullanım:
    python run_experiments.py --mode quick
    python run_experiments.py --mode design --n-seeds 20 --workers 10
    python run_experiments.py --mode full --seed-start 101 --n-seeds 20 --workers 10
    python run_experiments.py --mode sensitivity --seed-start 101 --n-seeds 20 --workers 10

Çıktı (results/experiment_results_<mod>.csv) her koşudan sonra güncellenir;
yarıda kalan bir koşu aynı komutla kaldığı yerden sürdürülür.
"""

from __future__ import annotations

import argparse
import csv
import time
from concurrent.futures import ProcessPoolExecutor, as_completed
from pathlib import Path
from typing import Dict, List

from src.config import (
    ControlMethod,
    ControllerParams,
    ScenarioConfig,
    ShoulderState,
    TrafficDensityLevel,
)

LANES = [2, 3, 4, 5]
SHOULDERS = list(ShoulderState)
DENSITIES = list(TrafficDensityLevel)
METHODS = [
    ControlMethod.BASELINE_NATURAL,
    ControlMethod.BASELINE_STATIC_ZIP,
    ControlMethod.BASELINE_BLUELIGHT,
    ControlMethod.PROPOSED_DYNAMIC,
]
COMPLIANCE_LEVELS = [0.2, 0.4, 0.6, 0.8]

NOT_OPEN = [ShoulderState.NONE, ShoulderState.PARTIALLY_BLOCKED]

# İlk sürüm: hız + yoğunluk sınıflandırıcısı, yüksek yoğunlukta işbirlikçi şerit boşaltma
V1 = ControllerParams(main_lane_policy=("M2", "M2", "M2c", "M4"), classifier="v1")

# Tasarım aşamasında denenen sürümler (düşük, orta, yüksek, sıkışık politikası; sınıflandırıcı)
DESIGN_VARIANTS: Dict[str, ControllerParams] = {
    "polA": ControllerParams(main_lane_policy=("M2", "M4", "M4", "M4"), classifier="v1"),
    "polB": ControllerParams(main_lane_policy=("M2", "M2", "M4", "M4"), classifier="v1"),
    "polC": ControllerParams(main_lane_policy=("M4", "M4", "M4", "M4"), classifier="v1"),
    "polD": ControllerParams(main_lane_policy=("M2", "M4", "M4", "M4"), classifier="los"),
    "polE": ControllerParams(main_lane_policy=("M2c", "M4", "M4", "M4"), classifier="los"),
}

# Ablasyon: (i) emniyet şeridine giriş koşulu ve en kısa mod süresi kapatılır,
# (ii) ilk politika
VARIANTS: Dict[str, ControllerParams] = {
    "noHyst": ControllerParams(shoulder_reentry_clear_m=0.0, mode_min_dwell_s=0.0),
    "polV1": V1,
}

# Duyarlılık: sınıflandırıcı eşikleri ve algılama ufku
SENSITIVITY: Dict[str, ControllerParams] = {
    "cls0.8": ControllerParams(classifier_scale=0.8),
    "cls1.25": ControllerParams(classifier_scale=1.25),
    "L250": ControllerParams(lookahead_distance_m=250.0),
    "L450": ControllerParams(lookahead_distance_m=450.0),
}


def build_main_matrix(seeds: List[int]) -> List[ScenarioConfig]:
    """Şerit x emniyet şeridi x yoğunluk x yöntem x tohum."""
    return [
        ScenarioConfig(lanes, shoulder, density, method, random_seed=seed)
        for seed in seeds
        for lanes in LANES
        for shoulder in SHOULDERS
        for density in DENSITIES
        for method in METHODS
    ]


def _dtdvc_variants(
    seeds: List[int], variants: Dict[str, ControllerParams], shoulders: List[ShoulderState]
) -> List[ScenarioConfig]:
    return [
        ScenarioConfig(
            lanes, shoulder, density, ControlMethod.PROPOSED_DYNAMIC,
            random_seed=seed, variant=name, controller=params,
        )
        for name, params in variants.items()
        for seed in seeds
        for lanes in LANES
        for shoulder in shoulders
        for density in DENSITIES
    ]


def build_ablation_matrix(seeds: List[int]) -> List[ScenarioConfig]:
    """noHyst yalnızca kısmen engelli emniyet şeridinde, polV1 açık olmayan iki durumda."""
    return (
        _dtdvc_variants(seeds, {"noHyst": VARIANTS["noHyst"]}, [ShoulderState.PARTIALLY_BLOCKED])
        + _dtdvc_variants(seeds, {"polV1": VARIANTS["polV1"]}, NOT_OPEN)
    )


def build_design_matrix(seeds: List[int]) -> List[ScenarioConfig]:
    """Aday ana şerit politikaları (tasarım tohumları)."""
    return _dtdvc_variants(seeds, DESIGN_VARIANTS, NOT_OPEN)


def build_sensitivity_matrix(seeds: List[int]) -> List[ScenarioConfig]:
    """Eşik ve ufuk duyarlılığı; emniyet şeridi yok."""
    return _dtdvc_variants(seeds, SENSITIVITY, [ShoulderState.NONE])


def build_compliance_matrix(seeds: List[int]) -> List[ScenarioConfig]:
    """Uyum oranı duyarlılığı: 3 şerit, emniyet şeridi yok, yüksek ve sıkışık."""
    return [
        ScenarioConfig(
            3, ShoulderState.NONE, density, ControlMethod.PROPOSED_DYNAMIC,
            compliance_rate=rate, random_seed=seed,
        )
        for rate in COMPLIANCE_LEVELS
        for density in (TrafficDensityLevel.HIGH, TrafficDensityLevel.CONGESTED)
        for seed in seeds
    ]


def build_quick_matrix() -> List[ScenarioConfig]:
    cells = [
        (2, ShoulderState.NONE, TrafficDensityLevel.CONGESTED),
        (3, ShoulderState.NONE, TrafficDensityLevel.HIGH),
        (3, ShoulderState.OPEN, TrafficDensityLevel.HIGH),
        (4, ShoulderState.PARTIALLY_BLOCKED, TrafficDensityLevel.HIGH),
    ]
    return [
        ScenarioConfig(lanes, shoulder, density, method, random_seed=seed)
        for seed in (1, 2)
        for lanes, shoulder, density in cells
        for method in METHODS
    ]


def _run_one(scenario: ScenarioConfig) -> Dict[str, object]:
    # Her süreç kendi libsumo örneğini kullanır; içe aktarma süreç içinde yapılır.
    from src.simulation_runner import run_single_simulation

    row = run_single_simulation(scenario, use_gui=False).to_dict()
    row["variant"] = scenario.variant
    return row


def _load_done(csv_path: Path) -> set:
    if not csv_path.exists():
        return set()
    with csv_path.open(encoding="utf-8-sig", newline="") as f:
        return {row["scenario_id"] for row in csv.DictReader(f)}


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Toplu deney yürütücüsü.")
    parser.add_argument("--mode", choices=["quick", "full", "design", "sensitivity"], default="quick")
    parser.add_argument("--n-seeds", type=int, default=20, help="Tohum sayısı.")
    parser.add_argument("--seed-start", type=int, default=1, help="İlk tohum (tasarım 1, değerlendirme 101).")
    parser.add_argument("--workers", type=int, default=4, help="Paralel süreç sayısı.")
    parser.add_argument("--output-dir", default="results")
    return parser.parse_args()


def main() -> None:
    args = parse_args()
    out_dir = Path(args.output_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    csv_path = out_dir / f"experiment_results_{args.mode}.csv"

    seeds = list(range(args.seed_start, args.seed_start + args.n_seeds))
    if args.mode == "quick":
        scenarios = build_quick_matrix()
    elif args.mode == "design":
        scenarios = build_design_matrix(seeds)
    elif args.mode == "sensitivity":
        scenarios = build_sensitivity_matrix(seeds)
    else:
        scenarios = (
            build_main_matrix(seeds)
            + build_ablation_matrix(seeds)
            + build_compliance_matrix(seeds)
        )

    done = _load_done(csv_path)
    todo = [s for s in scenarios if s.scenario_id not in done]
    print(f"Toplam {len(scenarios)} koşu, kalan {len(todo)} (mod={args.mode}, süreç={args.workers})")

    t0 = time.perf_counter()
    writer = None
    with csv_path.open("a", encoding="utf-8-sig", newline="") as f, ProcessPoolExecutor(args.workers) as pool:
        futures = {pool.submit(_run_one, s): s for s in todo}
        for i, fut in enumerate(as_completed(futures), start=1):
            try:
                row = fut.result()
            except Exception as exc:  # Bir koşunun hatası diğerlerini durdurmaz; yeniden çalıştırınca tekrar denenir
                print(f"HATA {futures[fut].scenario_id}: {exc!r}")
                continue
            if writer is None:
                writer = csv.DictWriter(f, fieldnames=list(row.keys()))
                if not done and f.tell() == 0:
                    writer.writeheader()
            writer.writerow(row)
            f.flush()
            if i % 25 == 0 or i == len(todo):
                rate = i / (time.perf_counter() - t0)
                print(f"[{i}/{len(todo)}] {row['scenario_id']}  ~{(len(todo) - i) / rate / 60:.1f} dk kaldı")

    print(f"Bitti. Ham sonuçlar: {csv_path}")


if __name__ == "__main__":
    main()
