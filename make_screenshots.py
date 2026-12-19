"""Makaledeki SUMO-GUI görüntülerini (Şekil 1) üretir.

Ambulans kesitin belirli bir noktasını geçtikten sonra, istenen mod etkinken
kamera ambulansın üzerinde tutularak ekran görüntüsü alınır ve koşu durdurulur.

Örnek kullanım:
    python make_screenshots.py
"""

from __future__ import annotations

import argparse
import threading
from pathlib import Path

from src.config import ControlMethod, ScenarioConfig, ShoulderState, TrafficDensityLevel
from src.simulation_runner import run_single_simulation

# (dosya adı, şerit, yoğunluk, tohum, beklenen mod, en erken ambulans konumu m, ekranda aranan renk,
#  modun en az kaç karar adımı sürmesi gerektiği)
YELLOW = (255, 220, 0)   # Şerit değiştirme komutu (corridor_controller ile aynı)
GREEN = (40, 215, 95)    # Şerit içinde yanaşma
SHOTS = [
    ("sumo_free_flow_m2c", 4, TrafficDensityLevel.LOW, 104, "M2_cooperative_clearing", 300.0, YELLOW, 2),
    ("sumo_dense_m4", 4, TrafficDensityLevel.HIGH, 101, "M4_sublane_zipping", 900.0, GREEN, 8),
]
VIEW_AHEAD_M = 55.0      # Kamera merkezi ambulansın bu kadar önünde
VIEW_HALF_M = 75.0       # Renk aranan bölgenin yarı uzunluğu


def _color_in_view(traci, center_x: float, color: tuple) -> bool:
    for vid in traci.edge.getLastStepVehicleIDs("e_main"):
        x, _ = traci.vehicle.getPosition(vid)
        if abs(x - center_x) <= VIEW_HALF_M and tuple(traci.vehicle.getColor(vid)[:3]) == color:
            return True
    return False


def take(name: str, lanes: int, density: TrafficDensityLevel, seed: int, mode: str, min_pos: float,
         color: tuple, settle_steps: int, out_dir: Path, size: tuple[int, int], zoom: float,
         max_pos: float = 2700.0) -> bool:
    import traci  # GUI koşusunda simulation_runner traci kullanır

    scenario = ScenarioConfig(lanes, ShoulderState.NONE, density, ControlMethod.PROPOSED_DYNAMIC,
                              random_seed=seed)
    stop = threading.Event()
    state = {"in_mode": 0, "shot": False}
    target = out_dir / f"{name}.png"

    def on_step(info: dict) -> None:
        if state["shot"] or info.get("phase") != "active":
            return
        if not (min_pos <= info["amb_pos_m"] <= max_pos) or info["strategy"] != mode:
            state["in_mode"] = 0
            return
        state["in_mode"] += 1
        if state["in_mode"] < settle_steps:  # Komutların etkisini göstermek için mod bir süre sürsün
            return
        x, y = traci.vehicle.getPosition("ambulance_0")
        if not _color_in_view(traci, x + VIEW_AHEAD_M, color):
            return
        view = traci.gui.getIDList()[0]
        traci.gui.trackVehicle(view, "")
        traci.gui.setSchema(view, "real world")
        traci.gui.setZoom(view, zoom)
        traci.gui.setOffset(view, x + VIEW_AHEAD_M, y)
        traci.gui.screenshot(view, str(target), *size)
        state["shot"] = True

    def on_step_then_stop(info: dict) -> None:
        if state["shot"]:
            stop.set()  # Görüntü bir sonraki adımda yazılır; ardından koşu durur
            return
        on_step(info)

    run_single_simulation(scenario, use_gui=True, gui_delay_ms=0, stop_event=stop,
                          on_step_callback=on_step_then_stop)
    return target.exists()


def _crop_road(path: Path, pad_px: int = 18):
    """Görüntüyü asfalt bandına (siyaha yakın satırlar) göre dikeyde kırpar."""
    import numpy as np
    from PIL import Image

    img = np.asarray(Image.open(path).convert("RGB"))
    dark = (img.max(axis=2) < 40).mean(axis=1) > 0.5
    rows = np.where(dark)[0]
    top, bottom = max(0, rows.min() - pad_px), min(img.shape[0], rows.max() + pad_px)
    return img[top:bottom]


def compose(out_dir: Path, name: str = "fig1_sumo_views.png") -> Path:
    """İki görüntüyü (a)/(b) etiketleriyle tek şekilde birleştirir."""
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    plt.rcParams.update({"font.family": "Times New Roman", "font.size": 8})
    panels = [
        (out_dir / "sumo_free_flow_m2c.png", "(a) Serbest akış, M2-Coop"),
        (out_dir / "sumo_dense_m4.png", "(b) Yüksek talep, M4 (Fermuar)"),
    ]
    imgs = [_crop_road(p) for p, _ in panels]
    width_in = 3.5
    heights = [width_in * im.shape[0] / im.shape[1] for im in imgs]
    fig, axes = plt.subplots(2, 1, figsize=(width_in, sum(heights) + 0.35),
                             gridspec_kw={"height_ratios": heights})
    for ax, im, (_, title) in zip(axes, imgs, panels):
        ax.imshow(im)
        ax.set_axis_off()
        ax.set_title(title, loc="left", fontsize=8, pad=2)
    fig.subplots_adjust(left=0, right=1, top=0.93, bottom=0, hspace=0.22)
    target = out_dir / name
    fig.savefig(target, dpi=600)
    plt.close(fig)
    return target


def main() -> None:
    parser = argparse.ArgumentParser(description="Makale için SUMO-GUI ekran görüntüleri.")
    parser.add_argument("--output-dir", default="results/screenshots")
    parser.add_argument("--zoom", type=float, default=2000.0)
    parser.add_argument("--width", type=int, default=2400)
    parser.add_argument("--height", type=int, default=640)
    parser.add_argument("--compose-only", action="store_true", help="Yalnızca mevcut görüntüleri birleştir.")
    args = parser.parse_args()
    out = Path(args.output_dir)
    out.mkdir(parents=True, exist_ok=True)
    for shot in ([] if args.compose_only else SHOTS):
        ok = take(*shot, out_dir=out, size=(args.width, args.height), zoom=args.zoom)
        print(f"{shot[0]}: {'yazıldı' if ok else 'BULUNAMADI (mod koşulu oluşmadı)'}")
    print(f"Şekil: {compose(out)}")


if __name__ == "__main__":
    main()
