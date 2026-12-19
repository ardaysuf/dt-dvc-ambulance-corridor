"""Tek bir otoyol senaryosunu (headless veya sumo-gui ile) çalıştırmak için CLI aracı.

Örnek kullanım:
    python run_single.py --lanes 3 --shoulder none --density congested --method DT_DVC --gui
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path

from src.config import (
    ControlMethod,
    ScenarioConfig,
    ShoulderState,
    TrafficDensityLevel,
)
from src.simulation_runner import run_single_simulation


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Türkiye otoyolu dinamik ambulans koridor simülasyonu (tek koşu)."
    )
    parser.add_argument(
        "--lanes",
        type=int,
        choices=[2, 3, 4, 5],
        default=3,
        help="Ana şerit sayısı (2, 3, 4 veya 5). Varsayılan: 3",
    )
    parser.add_argument(
        "--shoulder",
        type=str,
        choices=[s.value for s in ShoulderState],
        default=ShoulderState.NONE.value,
        help="Emniyet şeridi durumu: none | open | partially_blocked",
    )
    parser.add_argument(
        "--density",
        type=str,
        choices=[d.value for d in TrafficDensityLevel],
        default=TrafficDensityLevel.HIGH.value,
        help="Trafik yoğunluğu: low | medium | high | congested",
    )
    parser.add_argument(
        "--method",
        type=str,
        choices=[m.value for m in ControlMethod],
        default=ControlMethod.PROPOSED_DYNAMIC.value,
        help="Kontrol yöntemi: B0_natural | B1_static_zip | B2_bluelight | DT_DVC",
    )
    parser.add_argument(
        "--compliance",
        type=float,
        default=1.0,
        help="Bağlı araç / sürücü uyum oranı (0.0 - 1.0). Varsayılan: 1.0",
    )
    parser.add_argument(
        "--seed",
        type=int,
        default=42,
        help="Rastgele sayı üreteci tohumu. Varsayılan: 42",
    )
    parser.add_argument(
        "--gui",
        action="store_true",
        help="Simülasyonu sumo-gui ile görsel olarak çalıştırır.",
    )
    parser.add_argument(
        "--warmup",
        type=float,
        default=None,
        help="Ambulans girmeden önceki trafik ısınma süresi (s). Varsayılan: GUI'de 15s, headless'ta 50s.",
    )
    parser.add_argument(
        "--keep-files",
        type=str,
        default=None,
        help="Üretilen SUMO XML dosyalarının saklanacağı klasör (opsiyonel).",
    )
    return parser.parse_args()


def main() -> None:
    args = parse_args()
    warmup_s = args.warmup if args.warmup is not None else (15.0 if args.gui else 50.0)
    scenario = ScenarioConfig(
        num_main_lanes=args.lanes,
        shoulder_state=ShoulderState(args.shoulder),
        density_level=TrafficDensityLevel(args.density),
        control_method=ControlMethod(args.method),
        compliance_rate=args.compliance,
        random_seed=args.seed,
        warmup_duration_s=warmup_s,
    )

    keep_dir = Path(args.keep_files) if args.keep_files else None
    print(f"[Başlatılıyor] Senaryo: {scenario.scenario_id}")
    metrics = run_single_simulation(scenario, use_gui=args.gui, keep_files_dir=keep_dir)
    print("\n--- Simülasyon Sonuç Özeti ---")
    print(json.dumps(metrics.to_dict(), indent=2, ensure_ascii=False))


if __name__ == "__main__":
    main()
