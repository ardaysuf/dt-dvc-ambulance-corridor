"""SUMO yol ağı (.net.xml), trafik rotası (.rou.xml) ve konfigürasyon (.sumocfg) üretici.

2, 3, 4 ve 5 şeritli, emniyet şeridi olan veya olmayan Türkiye otoyolu
senaryolarını otomatik olarak üretir.
"""

from __future__ import annotations

import os
import random
import shutil
import subprocess
import tempfile
from pathlib import Path
from typing import List, Tuple

from src.config import DENSITY_FLOW_CONFIG, ScenarioConfig, ShoulderState


def _find_netconvert_binary() -> str:
    """SUMO netconvert çalıştırılabilir dosyasını bulur."""
    # 1. PATH üzerinde ara
    found = shutil.which("netconvert")
    if found:
        return found

    # 2. eclipse-sumo paketi içinde ara
    try:
        import sumo  # type: ignore

        sumo_home = Path(sumo.SUMO_HOME)
        candidate = sumo_home / "bin" / ("netconvert.exe" if os.name == "nt" else "netconvert")
        if candidate.exists():
            return str(candidate)
    except ImportError:
        pass

    # 3. SUMO_HOME ortam değişkeninde ara
    env_home = os.environ.get("SUMO_HOME")
    if env_home:
        candidate = Path(env_home) / "bin" / ("netconvert.exe" if os.name == "nt" else "netconvert")
        if candidate.exists():
            return str(candidate)

    raise FileNotFoundError(
        "SUMO 'netconvert' bulunamadı. Lütfen 'pip install eclipse-sumo' ile kurulum yapın."
    )


def generate_scenario_files(scenario: ScenarioConfig, output_dir: Path) -> Path:
    """Verilen senaryo için SUMO ağ, rota ve sumocfg dosyalarını üretir.

    Returns:
        Üretilen `.sumocfg` dosyasının yolu.
    """
    output_dir.mkdir(parents=True, exist_ok=True)
    std = scenario.standards

    nodes_path = output_dir / "highway.nod.xml"
    edges_path = output_dir / "highway.edg.xml"
    net_path = output_dir / "highway.net.xml"
    routes_path = output_dir / "highway.rou.xml"
    gui_settings_path = output_dir / "gui-settings.xml"
    cfg_path = output_dir / "highway.sumocfg"

    _write_nodes_file(nodes_path, std.highway_length_m)
    _write_edges_file(edges_path, scenario)
    _get_cached_network(nodes_path, edges_path, net_path, scenario)
    _write_routes_file(routes_path, scenario)
    _write_gui_settings_file(gui_settings_path)
    _write_sumocfg_file(cfg_path, net_path.name, routes_path.name, gui_settings_path.name, scenario)

    return cfg_path


def _write_nodes_file(nodes_path: Path, highway_length_m: float) -> None:
    exit_end_x = highway_length_m + 350.0
    xml_content = f"""<?xml version="1.0" encoding="UTF-8"?>
<nodes>
    <node id="n_start" x="0.0" y="0.0" type="priority"/>
    <node id="n_main_end" x="{highway_length_m:.1f}" y="0.0" type="priority"/>
    <node id="n_exit" x="{exit_end_x:.1f}" y="0.0" type="priority"/>
</nodes>
"""
    nodes_path.write_text(xml_content, encoding="utf-8")


def _write_edges_file(edges_path: Path, scenario: ScenarioConfig) -> None:
    std = scenario.standards
    flow_cfg = DENSITY_FLOW_CONFIG[scenario.density_level]
    downstream_speed = flow_cfg["downstream_speed_mps"]

    def build_lane_elements(speed_mps: float) -> str:
        lines: List[str] = []
        if scenario.has_shoulder:
            # Şerit 0: Emniyet şeridi (sadece acil durum araçlarına açık, otoyol hızında)
            lines.append(
                f'        <lane index="0" width="{std.shoulder_lane_width_m:.2f}" '
                f'speed="{speed_mps:.2f}" allow="emergency"/>'
            )
        for lane_idx in scenario.main_lane_indices:
            lines.append(
                f'        <lane index="{lane_idx}" width="{std.main_lane_width_m:.2f}" '
                f'speed="{speed_mps:.2f}"/>'
            )
        return "\n".join(lines)

    main_lanes_xml = build_lane_elements(std.main_speed_limit_mps)
    exit_lanes_xml = build_lane_elements(downstream_speed)

    xml_content = f"""<?xml version="1.0" encoding="UTF-8"?>
<edges>
    <edge id="e_main" from="n_start" to="n_main_end" numLanes="{scenario.total_lanes}" speed="{std.main_speed_limit_mps:.2f}">
{main_lanes_xml}
    </edge>
    <edge id="e_exit" from="n_main_end" to="n_exit" numLanes="{scenario.total_lanes}" speed="{downstream_speed:.2f}">
{exit_lanes_xml}
    </edge>
</edges>
"""
    edges_path.write_text(xml_content, encoding="utf-8")


NET_CACHE_DIR = Path(tempfile.gettempdir()) / "sumo_amb_net_cache"


def _get_cached_network(nodes_path: Path, edges_path: Path, net_path: Path, scenario: ScenarioConfig) -> None:
    """Ağ yalnızca şerit sayısı, emniyet şeridi ve yoğunluğa bağlıdır; bir kez üretilip kopyalanır.

    Önbellek anahtarı kenar dosyasının içeriğidir, böylece parametre değişirse ağ yeniden üretilir.
    """
    import hashlib

    key = hashlib.md5(
        (nodes_path.read_text(encoding="utf-8") + edges_path.read_text(encoding="utf-8")).encode("utf-8")
    ).hexdigest()
    NET_CACHE_DIR.mkdir(parents=True, exist_ok=True)
    cached = NET_CACHE_DIR / f"{key}.net.xml"
    if not cached.exists():
        tmp = NET_CACHE_DIR / f"{key}.{os.getpid()}.tmp.xml"
        _build_network(nodes_path, edges_path, tmp)
        try:
            os.replace(tmp, cached)  # Paralel süreçlerde atomik yazım
        except PermissionError:
            # Windows: başka bir süreç aynı ağı yazmış ve okuyor; kendi kopyamızı kullanırız
            shutil.copyfile(tmp, net_path)
            tmp.unlink(missing_ok=True)
            return
    shutil.copyfile(cached, net_path)


def _build_network(nodes_path: Path, edges_path: Path, net_path: Path) -> None:
    netconvert_bin = _find_netconvert_binary()
    cmd = [
        netconvert_bin,
        "--node-files",
        str(nodes_path),
        "--edge-files",
        str(edges_path),
        "--output-file",
        str(net_path),
        "--no-turnarounds",
        "true",
        "--no-warnings",
        "true",
    ]
    result = subprocess.run(cmd, capture_output=True, text=True, check=False)
    if result.returncode != 0:
        raise RuntimeError(f"netconvert hatası:\n{result.stderr}\n{result.stdout}")


def _write_routes_file(routes_path: Path, scenario: ScenarioConfig) -> None:
    std = scenario.standards
    flow_cfg = DENSITY_FLOW_CONFIG[scenario.density_level]
    rng = random.Random(scenario.random_seed)

    # Sıkışık trafikte hızı gerçekçi tutmak için araçların başlangıç hızı sınırlanır
    depart_speed = flow_cfg["depart_speed_mps"]
    veh_per_hour_per_lane = flow_cfg["veh_per_hour_per_lane"]
    total_veh_per_sec = (veh_per_hour_per_lane * scenario.num_main_lanes) / 3600.0

    # Emniyet şeridi engelleri + arka plan araçları + ambulans tek listede depart zamanına göre sıralanır
    vehicle_entries: List[Tuple[float, str]] = []

    # 1. Kısmen engelli emniyet şeridi için arızalı/park etmiş araçlar
    if scenario.shoulder_state == ShoulderState.PARTIALLY_BLOCKED:
        for idx, pos_m in enumerate(scenario.blocked_shoulder_positions_m):
            if 50.0 < pos_m < std.highway_length_m - 100.0:
                entry = (
                    f'    <vehicle id="obstacle_{idx}" type="obstacle_tr" route="r_highway" '
                    f'depart="0.00" departLane="0" departPos="{pos_m:.1f}" departSpeed="0.00">\n'
                    f'        <stop lane="e_main_0" endPos="{pos_m + 1.0:.1f}" duration="9999.0"/>\n'
                    f'    </vehicle>'
                )
                vehicle_entries.append((0.0, entry))

    # 2. Arka plan trafiği (Poisson varış süreci ile gerçekçi otoyol akışı)
    current_time = 0.5
    veh_counter = 0
    generation_end_s = scenario.max_simulation_s
    main_lanes = scenario.main_lane_indices
    # Ağır vasıtalar Türkiye'de sağ 1-2 şeritte yoğunlaşır
    heavy_lanes = main_lanes[: min(2, len(main_lanes))]

    while current_time < generation_end_s:
        inter_arrival = rng.expovariate(total_veh_per_sec)
        current_time += max(0.15, inter_arrival)
        if current_time >= generation_end_s:
            break

        is_heavy = rng.random() < std.heavy_ratio
        vtype = "heavy_tr" if is_heavy else "car_tr"
        depart_lane = rng.choice(heavy_lanes) if is_heavy else rng.choice(main_lanes)
        max_depart = std.heavy_max_speed_mps if is_heavy else std.car_max_speed_mps
        veh_depart_speed = min(depart_speed, max_depart)

        entry = (
            f'    <vehicle id="veh_{veh_counter}" type="{vtype}" route="r_highway" '
            f'depart="{current_time:.2f}" departLane="{depart_lane}" '
            f'departPos="free" departSpeed="{veh_depart_speed:.2f}"/>'
        )
        vehicle_entries.append((current_time, entry))
        veh_counter += 1

    # 3. Ambulans girişi (ısınma süresi sonunda)
    if scenario.shoulder_state == ShoulderState.OPEN:
        amb_depart_lane = 0
    else:
        # Türkiye'de emniyet şeridi yoksa ambulans genellikle sol şeritten yaklaşır
        amb_depart_lane = scenario.leftmost_main_lane

    amb_entry = (
        f'    <vehicle id="ambulance_0" type="ambulance_tr" route="r_highway" '
        f'depart="{scenario.warmup_duration_s:.2f}" departLane="{amb_depart_lane}" '
        f'departPos="base" departSpeed="max"/>'
    )
    vehicle_entries.append((scenario.warmup_duration_s, amb_entry))

    # SUMO depart zamanına göre artan sıralama ister
    vehicle_entries.sort(key=lambda item: item[0])
    vehicles_xml = "\n".join(entry for _, entry in vehicle_entries)

    xml_content = f"""<?xml version="1.0" encoding="UTF-8"?>
<routes>
    <vType id="car_tr" vClass="passenger" guiShape="passenger" color="0.25,0.55,0.85"
           carFollowModel="IDM" laneChangeModel="SL2015"
           length="{std.car_length_m:.2f}" width="{std.car_width_m:.2f}"
           maxSpeed="{std.car_max_speed_mps:.2f}" accel="2.6" decel="4.5" emergencyDecel="7.5"
           sigma="0.3" tau="1.1" minGap="2.5" speedDev="0.08"
           lcKeepRight="2.0" lcStrategic="1.0" lcCooperative="0.8"
           latAlignment="center" minGapLat="0.35" maxSpeedLat="1.5"/>

    <vType id="heavy_tr" vClass="truck" guiShape="truck" color="0.55,0.55,0.55"
           carFollowModel="IDM" laneChangeModel="SL2015"
           length="{std.heavy_length_m:.2f}" width="{std.heavy_width_m:.2f}"
           maxSpeed="{std.heavy_max_speed_mps:.2f}" accel="1.2" decel="3.5" emergencyDecel="6.0"
           sigma="0.2" tau="1.5" minGap="3.5" speedDev="0.05"
           lcKeepRight="5.0" lcStrategic="1.0" lcCooperative="0.6"
           latAlignment="center" minGapLat="0.45" maxSpeedLat="1.0"/>

    <vType id="obstacle_tr" vClass="emergency" guiShape="passenger" color="0.95,0.55,0.10"
           length="4.80" width="1.90" maxSpeed="0.10"/>

    <vType id="ambulance_tr" vClass="emergency" guiShape="emergency" color="0.95,0.10,0.10"
           carFollowModel="IDM" laneChangeModel="SL2015"
           length="{std.ambulance_length_m:.2f}" width="{std.ambulance_width_m:.2f}"
           maxSpeed="{std.ambulance_max_speed_mps:.2f}" accel="3.5" decel="5.5" emergencyDecel="8.5"
           sigma="0.0" tau="0.7" minGap="2.0" speedFactor="1.25"
           lcAssertive="2.5" lcPushy="0.9" lcCooperative="0.0" lcSpeedGain="3.0"
           latAlignment="arbitrary" minGapLat="0.20" maxSpeedLat="2.2"/>

    <route id="r_highway" edges="e_main e_exit"/>

{vehicles_xml}
</routes>
"""
    routes_path.write_text(xml_content, encoding="utf-8")


def _write_gui_settings_file(gui_settings_path: Path) -> None:
    """sumo-gui için gerçekçi araç şekilleri ve yüksek kontrastlı görünüm ayarları."""
    xml_content = """<?xml version="1.0" encoding="UTF-8"?>
<viewsettings>
    <scheme name="real world"/>
    <vehicles vehicleQuality="2" minSize="4.0" showBlinker="true"/>
    <background backgroundColor="34,42,50"/>
</viewsettings>
"""
    gui_settings_path.write_text(xml_content, encoding="utf-8")


def _write_sumocfg_file(
    cfg_path: Path,
    net_filename: str,
    routes_filename: str,
    gui_settings_filename: str,
    scenario: ScenarioConfig,
) -> None:
    step_s = scenario.controller.simulation_step_s
    lat_res = scenario.standards.lateral_resolution_m
    xml_content = f"""<?xml version="1.0" encoding="UTF-8"?>
<configuration>
    <input>
        <net-file value="{net_filename}"/>
        <route-files value="{routes_filename}"/>
    </input>
    <gui_only>
        <gui-settings-file value="{gui_settings_filename}"/>
    </gui_only>
    <time>
        <begin value="0"/>
        <end value="{int(scenario.max_simulation_s)}"/>
        <step-length value="{step_s:.2f}"/>
    </time>
    <processing>
        <lateral-resolution value="{lat_res:.2f}"/>
        <collision.action value="warn"/>
        <collision.check-junctions value="true"/>
        <time-to-teleport value="-1"/>
    </processing>
    <report>
        <no-step-log value="true"/>
        <no-warnings value="true"/>
    </report>
</configuration>
"""
    cfg_path.write_text(xml_content, encoding="utf-8")
