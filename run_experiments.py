"""Deney matrisini çok tohumlu ve paralel olarak çalıştırır.

Aynı tohum, tüm yöntemlerde aynı araç talebini (rota dosyasını) üretir; bu
nedenle yöntemler tohum bazında eşleştirilmiş olarak karşılaştırılabilir.

Örnek kullanım:
    python run_experiments.py --mode quick
    python run_experiments.py --mode full --n-seeds 20 --workers 10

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

# Ablasyon: emniyet şeridine giriş koşulu ve en kısa mod süresi kapatılır
VARIANTS: Dict[str, ControllerParams] = {
    "noHyst": ControllerParams(shoulder_reentry_clear_m=0.0, mode_min_dwell_s=0.0),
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


def build_ablation_matrix(seeds: List[int]) -> List[ScenarioConfig]:
    """Histerezissiz DT-DVC; yalnızca kısmen engelli emniyet şeridinde anlamlıdır."""
    return [
        ScenarioConfig(
            lanes, ShoulderState.PARTIALLY_BLOCKED, density, ControlMethod.PROPOSED_DYNAMIC,
            random_seed=seed, variant=name, controller=params,
        )
        for name, params in VARIANTS.items()
        for seed in seeds
        for lanes in LANES
        for density in DENSITIES
    ]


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
    parser.add_argument("--mode", choices=["quick", "full"], default="quick")
    parser.add_argument("--n-seeds", type=int, default=20, help="Tohum sayısı (1..n).")
    parser.add_argument("--workers", type=int, default=4, help="Paralel süreç sayısı.")
    parser.add_argument("--output-dir", default="results")
    return parser.parse_args()


def main() -> None:
    args = parse_args()
    out_dir = Path(args.output_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    csv_path = out_dir / f"experiment_results_{args.mode}.csv"

    if args.mode == "quick":
        scenarios = build_quick_matrix()
    else:
        seeds = list(range(1, args.n_seeds + 1))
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
