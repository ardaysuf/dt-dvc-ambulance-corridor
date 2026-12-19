"""Tek bir senaryoyu SUMO (headless veya sumo-gui) üzerinde çalıştıran yürütücü."""

from __future__ import annotations

import os
import shutil
import tempfile
import threading
from pathlib import Path
from typing import Any, Callable, Dict, List, Optional

from src.config import ControlMethod, ScenarioConfig
from src.corridor_controller import CorridorController
from src.metrics import MetricsCollector, SimulationMetrics
from src.network_generator import generate_scenario_files
from src.safety_shield import SafetyShield, VehicleSnapshot
from src.sumo_backend import get_sumo_api


def _find_sumo_binary(use_gui: bool) -> str:
    binary_name = "sumo-gui" if use_gui else "sumo"
    found = shutil.which(binary_name)
    if found:
        return found

    try:
        import sumo  # type: ignore

        sumo_home = Path(sumo.SUMO_HOME)
        exe = f"{binary_name}.exe" if os.name == "nt" else binary_name
        candidate = sumo_home / "bin" / exe
        if candidate.exists():
            return str(candidate)
    except ImportError:
        pass

    env_home = os.environ.get("SUMO_HOME")
    if env_home:
        exe = f"{binary_name}.exe" if os.name == "nt" else binary_name
        candidate = Path(env_home) / "bin" / exe
        if candidate.exists():
            return str(candidate)

    raise FileNotFoundError(
        f"SUMO '{binary_name}' bulunamadı. Lütfen 'pip install eclipse-sumo' ile kurulum yapın."
    )


def run_single_simulation(
    scenario: ScenarioConfig,
    use_gui: bool = False,
    keep_files_dir: Optional[Path] = None,
    gui_delay_ms: int = 80,
    stop_event: Optional[threading.Event] = None,
    on_step_callback: Optional[Callable[[Dict[str, Any]], None]] = None,
) -> SimulationMetrics:
    """Verilen senaryoyu SUMO üzerinde çalıştırır ve metrikleri döndürür."""
    temp_dir_obj: Optional[tempfile.TemporaryDirectory[str]] = None
    if keep_files_dir is not None:
        work_dir = keep_files_dir / scenario.scenario_id
    else:
        temp_dir_obj = tempfile.TemporaryDirectory(prefix="sumo_amb_")
        work_dir = Path(temp_dir_obj.name)

    try:
        cfg_path = generate_scenario_files(scenario, work_dir)
        sumo_bin = _find_sumo_binary(use_gui=use_gui)

        sumo_cmd = [
            sumo_bin,
            "-c",
            str(cfg_path),
            "--seed",
            str(scenario.random_seed),
            "--no-warnings",
            "true",
        ]
        if scenario.control_method == ControlMethod.BASELINE_BLUELIGHT:
            sumo_cmd.extend([
                "--device.bluelight.explicit", "ambulance_0",
                "--device.bluelight.reactiondist",
                f"{scenario.controller.bluelight_reaction_dist_m:.1f}",
            ])
        if use_gui:
            sumo_cmd.extend(["--start", "--quit-on-end", "--delay", str(int(gui_delay_ms))])

        sumo_api = get_sumo_api(use_gui=use_gui)
        metrics = MetricsCollector(scenario)
        controller = CorridorController(
            scenario, metrics, sumo_api=sumo_api, highlight_gui=use_gui
        )
        step_s = scenario.controller.simulation_step_s
        control_every_n = max(1, int(round(scenario.controller.control_step_s / step_s)))

        sumo_api.start(sumo_cmd)
        step_index = 0
        amb_seen = False
        amb_tracked = False
        amb_finished = False
        sim_time = 0.0
        last_mode_str = "Bekleniyor (Isınma)"

        try:
            while sim_time < scenario.max_simulation_s:
                if stop_event is not None and stop_event.is_set():
                    break

                sumo_api.simulationStep()
                sim_time = sumo_api.simulation.getTime()
                step_index += 1

                # Çarpışma sayımı
                if sumo_api.simulation.getCollidingVehiclesNumber() > 0:
                    metrics.record_collisions(
                        (c.collider, c.victim) for c in sumo_api.simulation.getCollisions()
                    )

                vehicle_ids = sumo_api.vehicle.getIDList()
                amb_in_net = "ambulance_0" in vehicle_ids

                if amb_in_net:
                    amb_seen = True
                    if use_gui and not amb_tracked:
                        try:
                            view_id = sumo_api.gui.getIDList()[0]
                            sumo_api.gui.trackVehicle(view_id, "ambulance_0")
                            sumo_api.gui.setZoom(view_id, 900)
                            amb_tracked = True
                            print(
                                f"[GUI] Ambulans t={sim_time:.1f}s anında girdi — kamera ambulansa kilitlendi."
                            )
                        except Exception:
                            pass

                    amb_road = sumo_api.vehicle.getRoadID("ambulance_0")
                    if amb_road == "e_main":
                        amb_pos = sumo_api.vehicle.getLanePosition("ambulance_0")
                        amb_speed = sumo_api.vehicle.getSpeed("ambulance_0")
                        amb_lane = sumo_api.vehicle.getLaneIndex("ambulance_0")
                        metrics.record_ambulance_step(sim_time, amb_speed, amb_lane, amb_pos)

                        # Diğer araç metriklerini ve güvenlik (TTC) ölçümlerini kaydet
                        _record_other_vehicles_metrics(sumo_api, vehicle_ids, metrics, step_s)

                        if step_index % control_every_n == 0:
                            active_mode = controller.step(sim_time)
                            if active_mode is not None:
                                last_mode_str = active_mode.value
                            elif scenario.control_method.value == "B0_natural":
                                last_mode_str = "Doğal Trafik (B0)"

                            if on_step_callback is not None:
                                on_step_callback(
                                    {
                                        "phase": "active",
                                        "sim_time_s": sim_time,
                                        "amb_pos_m": amb_pos,
                                        "highway_length_m": scenario.standards.highway_length_m,
                                        "amb_speed_kmh": amb_speed * 3.6,
                                        "amb_lane": amb_lane,
                                        "strategy": last_mode_str,
                                    }
                                )
                            if use_gui and active_mode is not None and step_index % (control_every_n * 6) == 0:
                                print(
                                    f"[t={sim_time:5.1f}s] Konum: {amb_pos:6.1f}m | "
                                    f"Hız: {amb_speed * 3.6:5.1f} km/s | Strateji: {active_mode.value}"
                                )
                    elif amb_road == "e_exit":
                        metrics.record_ambulance_finished(sim_time)
                        amb_finished = True
                        break
                elif amb_seen:
                    # Ambulans ağdan çıktı
                    metrics.record_ambulance_finished(sim_time)
                    amb_finished = True
                    break
                else:
                    if on_step_callback is not None and step_index % 2 == 0:
                        on_step_callback(
                            {
                                "phase": "warmup",
                                "sim_time_s": sim_time,
                                "warmup_s": scenario.warmup_duration_s,
                                "amb_pos_m": 0.0,
                                "highway_length_m": scenario.standards.highway_length_m,
                                "amb_speed_kmh": 0.0,
                                "amb_lane": -1,
                                "strategy": f"Trafik ısınıyor ({sim_time:.0f}/{scenario.warmup_duration_s:.0f} s)",
                            }
                        )

                if sumo_api.simulation.getMinExpectedNumber() <= 0:
                    break
        finally:
            try:
                sumo_api.close()
            except Exception:
                pass

        return metrics.finalize(sim_time)
    finally:
        if temp_dir_obj is not None:
            temp_dir_obj.cleanup()


def _record_other_vehicles_metrics(
    sumo_api: Any,
    vehicle_ids: tuple[str, ...],
    metrics: MetricsCollector,
    step_s: float,
) -> None:
    """Ana otoyoldaki diğer araçların hız, şerit değişimi ve TTC metriklerini toplar."""
    by_lane: Dict[int, List[VehicleSnapshot]] = {}
    for vid in sumo_api.edge.getLastStepVehicleIDs("e_main"):
        if vid == "ambulance_0":
            continue
        vtype = sumo_api.vehicle.getTypeID(vid)
        if vtype == "obstacle_tr":
            continue
        lane_idx = sumo_api.vehicle.getLaneIndex(vid)
        snap = VehicleSnapshot(
            vehicle_id=vid,
            lane_index=lane_idx,
            position_m=sumo_api.vehicle.getLanePosition(vid),
            speed_mps=sumo_api.vehicle.getSpeed(vid),
            length_m=sumo_api.vehicle.getLength(vid),
            width_m=sumo_api.vehicle.getWidth(vid),
            lateral_pos_m=0.0,
            is_heavy=(vtype == "heavy_tr"),
            is_compliant=True,
        )
        by_lane.setdefault(lane_idx, []).append(snap)

    for lane_vehs in by_lane.values():
        ttcs = SafetyShield.lane_leader_ttcs(lane_vehs)
        for snap, min_ttc in zip(lane_vehs, ttcs):
            metrics.record_other_vehicle_step(
                vehicle_id=snap.vehicle_id,
                lane_index=snap.lane_index,
                speed_mps=snap.speed_mps,
                step_s=step_s,
                min_ttc_s=min_ttc,
            )
