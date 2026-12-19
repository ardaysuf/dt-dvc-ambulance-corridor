"""Simülasyon performans ve güvenlik metriklerini toplayan modül."""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import Dict, Iterable, List, Optional, Set, Tuple

from src.config import ScenarioConfig
from src.decision_table import StrategyMode


@dataclass
class SimulationMetrics:
    """Tek bir senaryo koşusunun makale düzeyinde özet metrikleri."""

    scenario_id: str
    num_main_lanes: int
    shoulder_state: str
    density_level: str
    control_method: str
    compliance_rate: float
    random_seed: int

    # Ambulans performans metrikleri
    ambulance_completed: bool
    ambulance_travel_time_s: float
    ambulance_avg_speed_kmh: float
    ambulance_min_speed_kmh: float
    ambulance_lane_changes: int

    # Diğer araçlara etki (yan etki) metrikleri
    other_avg_speed_kmh: float
    other_total_lane_changes: int
    guided_vehicle_count: int

    # Güvenlik metrikleri
    hard_braking_events: int
    low_ttc_events: int
    collision_count: int                 # Tekil çarpışan araç çifti sayısı
    ambulance_collisions: int            # Ambulansın taraf olduğu çarpışma sayısı
    exposure_veh_h: float                # Ambulans kesitteyken ana yoldaki toplam araç·saat
    hard_brakes_per_veh_h: float
    low_ttc_per_veh_h: float

    # Strateji dağılımı
    dominant_strategy: str
    mode_switches: int = 0
    mode_shares: Dict[str, float] = field(default_factory=dict)

    def to_dict(self) -> Dict[str, object]:
        return {
            "scenario_id": self.scenario_id,
            "num_main_lanes": self.num_main_lanes,
            "shoulder_state": self.shoulder_state,
            "density_level": self.density_level,
            "control_method": self.control_method,
            "compliance_rate": self.compliance_rate,
            "random_seed": self.random_seed,
            "ambulance_completed": self.ambulance_completed,
            "ambulance_travel_time_s": round(self.ambulance_travel_time_s, 2),
            "ambulance_avg_speed_kmh": round(self.ambulance_avg_speed_kmh, 2),
            "ambulance_min_speed_kmh": round(self.ambulance_min_speed_kmh, 2),
            "ambulance_lane_changes": self.ambulance_lane_changes,
            "other_avg_speed_kmh": round(self.other_avg_speed_kmh, 2),
            "other_total_lane_changes": self.other_total_lane_changes,
            "guided_vehicle_count": self.guided_vehicle_count,
            "hard_braking_events": self.hard_braking_events,
            "low_ttc_events": self.low_ttc_events,
            "collision_count": self.collision_count,
            "ambulance_collisions": self.ambulance_collisions,
            "exposure_veh_h": round(self.exposure_veh_h, 4),
            "hard_brakes_per_veh_h": round(self.hard_brakes_per_veh_h, 3),
            "low_ttc_per_veh_h": round(self.low_ttc_per_veh_h, 3),
            "dominant_strategy": self.dominant_strategy,
            "mode_switches": self.mode_switches,
            **{f"share_{k.split('_')[0]}{'c' if 'cooperative' in k else ''}": round(v, 3)
               for k, v in self.mode_shares.items()},
        }


class MetricsCollector:
    """Adım adım simülasyon verilerini biriktirir ve SimulationMetrics üretir."""

    def __init__(self, scenario: ScenarioConfig) -> None:
        self.scenario = scenario
        self._amb_enter_time: Optional[float] = None
        self._amb_exit_time: Optional[float] = None
        self._amb_speeds_mps: List[float] = []
        self._amb_last_lane: Optional[int] = None
        self._amb_lane_changes: int = 0

        self._other_speeds_mps: List[float] = []
        self._veh_last_lane: Dict[str, int] = {}
        self._veh_last_speed: Dict[str, float] = {}
        self._other_lane_changes: int = 0
        self._guided_vehicles: Set[str] = set()

        self._hard_braking_events: int = 0
        self._low_ttc_events: int = 0
        self._collision_pairs: Set[Tuple[str, str]] = set()
        self._exposure_s: float = 0.0
        self._strategy_counts: Dict[str, int] = {}
        self._mode_switches: int = 0

    def record_ambulance_step(
        self,
        sim_time_s: float,
        speed_mps: float,
        lane_index: int,
        position_m: float,
    ) -> None:
        if self._amb_enter_time is None:
            self._amb_enter_time = sim_time_s
        self._amb_speeds_mps.append(speed_mps)
        if self._amb_last_lane is not None and lane_index != self._amb_last_lane:
            self._amb_lane_changes += 1
        self._amb_last_lane = lane_index

        if position_m >= self.scenario.standards.highway_length_m and self._amb_exit_time is None:
            self._amb_exit_time = sim_time_s

    def record_ambulance_finished(self, sim_time_s: float) -> None:
        if self._amb_exit_time is None:
            self._amb_exit_time = sim_time_s

    def record_other_vehicle_step(
        self,
        vehicle_id: str,
        lane_index: int,
        speed_mps: float,
        step_s: float,
        min_ttc_s: Optional[float] = None,
    ) -> None:
        self._other_speeds_mps.append(speed_mps)
        self._exposure_s += step_s

        prev_lane = self._veh_last_lane.get(vehicle_id)
        if prev_lane is not None and prev_lane != lane_index:
            self._other_lane_changes += 1
        self._veh_last_lane[vehicle_id] = lane_index

        prev_speed = self._veh_last_speed.get(vehicle_id)
        if prev_speed is not None and step_s > 0.0:
            accel = (speed_mps - prev_speed) / step_s
            if accel <= self.scenario.controller.emergency_decel_threshold_mps2:
                self._hard_braking_events += 1
        self._veh_last_speed[vehicle_id] = speed_mps

        if min_ttc_s is not None and min_ttc_s < self.scenario.controller.low_ttc_threshold_s:
            self._low_ttc_events += 1

    def record_guided_vehicle(self, vehicle_id: str) -> None:
        self._guided_vehicles.add(vehicle_id)

    def record_collisions(self, pairs: Iterable[Tuple[str, str]]) -> None:
        """Çarpışan araç çiftlerini kaydeder; aynı çift birden çok adımda sayılmaz."""
        for a, b in pairs:
            self._collision_pairs.add(tuple(sorted((a, b))))

    def set_mode_switches(self, count: int) -> None:
        self._mode_switches = count

    def record_strategy(self, mode: StrategyMode) -> None:
        key = mode.value
        self._strategy_counts[key] = self._strategy_counts.get(key, 0) + 1

    def finalize(self, end_time_s: float) -> SimulationMetrics:
        completed = self._amb_enter_time is not None and self._amb_exit_time is not None
        if self._amb_enter_time is None:
            travel_time = self.scenario.max_simulation_s
        elif self._amb_exit_time is not None:
            travel_time = max(0.5, self._amb_exit_time - self._amb_enter_time)
        else:
            travel_time = max(0.5, end_time_s - self._amb_enter_time)

        amb_avg_kmh = (
            (sum(self._amb_speeds_mps) / len(self._amb_speeds_mps)) * 3.6
            if self._amb_speeds_mps
            else 0.0
        )
        amb_min_kmh = min(self._amb_speeds_mps) * 3.6 if self._amb_speeds_mps else 0.0
        other_avg_kmh = (
            (sum(self._other_speeds_mps) / len(self._other_speeds_mps)) * 3.6
            if self._other_speeds_mps
            else 0.0
        )

        if self._strategy_counts:
            dominant = max(self._strategy_counts.items(), key=lambda kv: kv[1])[0]
        else:
            dominant = "none"
        n_dec = sum(self._strategy_counts.values())
        shares = {m.value: (self._strategy_counts.get(m.value, 0) / n_dec if n_dec else 0.0)
                  for m in StrategyMode}
        exposure_h = self._exposure_s / 3600.0
        per_h = (lambda n: n / exposure_h) if exposure_h > 0 else (lambda n: 0.0)
        amb_coll = sum(1 for pair in self._collision_pairs if "ambulance_0" in pair)

        return SimulationMetrics(
            scenario_id=self.scenario.scenario_id,
            num_main_lanes=self.scenario.num_main_lanes,
            shoulder_state=self.scenario.shoulder_state.value,
            density_level=self.scenario.density_level.value,
            control_method=self.scenario.control_method.value,
            compliance_rate=self.scenario.compliance_rate,
            random_seed=self.scenario.random_seed,
            ambulance_completed=completed,
            ambulance_travel_time_s=travel_time,
            ambulance_avg_speed_kmh=amb_avg_kmh,
            ambulance_min_speed_kmh=amb_min_kmh,
            ambulance_lane_changes=self._amb_lane_changes,
            other_avg_speed_kmh=other_avg_kmh,
            other_total_lane_changes=self._other_lane_changes,
            guided_vehicle_count=len(self._guided_vehicles),
            hard_braking_events=self._hard_braking_events,
            low_ttc_events=self._low_ttc_events,
            collision_count=len(self._collision_pairs),
            ambulance_collisions=amb_coll,
            exposure_veh_h=exposure_h,
            hard_brakes_per_veh_h=per_h(self._hard_braking_events),
            low_ttc_per_veh_h=per_h(self._low_ttc_events),
            dominant_strategy=dominant,
            mode_switches=self._mode_switches,
            mode_shares=shares,
        )
