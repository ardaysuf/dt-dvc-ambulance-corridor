"""İki Katmanlı Dinamik Acil Durum Koridor Kontrolcüsü.

Üst Katman:
    - Karar Tablosu (CorridorDecisionTable) ile strateji modu seçimi
    - Maliyet fonksiyonu ile en uygun hedef koridor/şerit seçimi

Alt Katman:
    - Güvenlik Kalkanı (SafetyShield) doğrulamalı araç bazlı yönlendirme:
      tam şerit değiştirme, emniyet şeridine yanaşma, Fermuar Sistemi (SL2015
      sublane yanal kaydırma), işbirlikçi boşluk açma ve hızlanarak açılma.
"""

from __future__ import annotations

import hashlib
from typing import Any, Dict, List, Optional, Set, Tuple

from src.config import ControlMethod, ScenarioConfig
from src.decision_table import (
    CorridorDecisionTable,
    ModeSupervisor,
    StrategyMode,
    TrafficObservation,
    classify_los_density,
    classify_observed_density,
)
from src.metrics import MetricsCollector
from src.safety_shield import SafetyShield, VehicleSnapshot


class CorridorController:
    """SUMO TraCI üzerinden ambulans ve çevre araçları koordine eden kontrolcü."""

    def __init__(
        self,
        scenario: ScenarioConfig,
        metrics: MetricsCollector,
        sumo_api: Any,
        highlight_gui: bool = False,
    ) -> None:
        self.scenario = scenario
        self.metrics = metrics
        self.api = sumo_api
        self.highlight_gui = highlight_gui
        ctrl = scenario.controller
        self.decision_table = CorridorDecisionTable(ctrl.shoulder_reentry_clear_m, ctrl.main_lane_policy)
        self.supervisor = ModeSupervisor(ctrl.mode_min_dwell_s)
        self.safety_shield = SafetyShield(
            min_safe_gap_m=scenario.controller.min_safe_gap_m,
            min_safe_ttc_s=scenario.controller.min_safe_ttc_s,
        )

        self._active_target_lane: Optional[int] = None
        self._active_strategy: Optional[StrategyMode] = None
        self._controlled_vehicles: Set[str] = set()
        self._compliance_cache: Dict[str, bool] = {}
        self._shoulder_access: bool = True

    def step(self, sim_time_s: float) -> Optional[StrategyMode]:
        """Her kontrol adımında tüm yönlendirme kararlarını hesaplar ve uygular."""
        vehicle_ids = self.api.vehicle.getIDList()
        if "ambulance_0" not in vehicle_ids:
            return None

        amb_edge = self.api.vehicle.getRoadID("ambulance_0")
        if amb_edge != "e_main":
            return None

        amb_snap, other_snaps = self._collect_snapshots(vehicle_ids)
        if amb_snap is None:
            return None

        # Ambulans arkasında kalan kontrol edilmiş araçları serbest bırak
        self._release_passed_vehicles(amb_snap, other_snaps)

        # B0 ve B2: denetleyici komut vermez (B2'de tepkiyi SUMO'nun bluelight cihazı üretir)
        if self.scenario.control_method in (
            ControlMethod.BASELINE_NATURAL,
            ControlMethod.BASELINE_BLUELIGHT,
        ):
            return None

        # Yöntem B1: Sabit Kural (Her zaman Türkiye Fermuar Sistemi)
        if self.scenario.control_method == ControlMethod.BASELINE_STATIC_ZIP:
            self.metrics.record_strategy(StrategyMode.M4_SUBLANE_ZIPPING)
            self._apply_sublane_zipping(amb_snap, other_snaps)
            return StrategyMode.M4_SUBLANE_ZIPPING

        # Yöntem DT-DVC: Önerilen Karar Tablolu Dinamik Araç Bazlı Yönlendirme
        observation = self._observe_traffic_ahead(amb_snap, other_snaps)
        proposed = self.decision_table.select_strategy(self.scenario, observation)
        # Engel algılanınca emniyet şeridinden çıkış beklemeden uygulanır
        forced = observation.shoulder_obstacle_ahead and observation.ambulance_on_shoulder
        strategy = self.supervisor.update(proposed, sim_time_s, forced=forced)
        self.metrics.set_mode_switches(self.supervisor.switch_count)
        self._active_strategy = strategy
        self.metrics.record_strategy(strategy)
        self._update_shoulder_access(amb_snap, strategy)

        if strategy == StrategyMode.M1_DIRECT_SHOULDER:
            self._apply_direct_shoulder(amb_snap, other_snaps)
        elif strategy == StrategyMode.M2_DYNAMIC_LANE_CLEARING:
            self._apply_dynamic_lane_clearing(amb_snap, other_snaps, cooperative=False)
        elif strategy == StrategyMode.M2_COOPERATIVE_CLEARING:
            self._apply_dynamic_lane_clearing(amb_snap, other_snaps, cooperative=True)
        elif strategy == StrategyMode.M3_SHOULDER_ASSISTED_DOMINO:
            self._apply_shoulder_assisted_domino(amb_snap, other_snaps)
        elif strategy == StrategyMode.M4_SUBLANE_ZIPPING:
            self._apply_sublane_zipping(amb_snap, other_snaps)

        return strategy

    def _update_shoulder_access(self, amb: VehicleSnapshot, strategy: StrategyMode) -> None:
        """Emniyet şeridine erişimi denetleyicinin kararına bağlar.

        Emniyet şeridi yalnızca 'emergency' sınıfına açıktır. Kısmen engelli
        durumda ambulans, denetleyici M1 ya da M3 seçmediği sürece sınıfı
        'authority' yapılarak emniyet şeridine kendiliğinden girmekten alıkonur.
        """
        if self.scenario.shoulder_state.value != "partially_blocked":
            return
        on_shoulder = amb.lane_index == self.scenario.shoulder_lane_index
        allow = on_shoulder or strategy in (
            StrategyMode.M1_DIRECT_SHOULDER,
            StrategyMode.M3_SHOULDER_ASSISTED_DOMINO,
        )
        if allow != self._shoulder_access:
            self.api.vehicle.setVehicleClass("ambulance_0", "emergency" if allow else "authority")
            self._shoulder_access = allow

    # ------------------------------------------------------------------
    # Durum Toplama ve Trafik Gözlemi
    # ------------------------------------------------------------------

    def _is_vehicle_compliant(self, vehicle_id: str) -> bool:
        """Deterministik hash ile aracın bağlı/uyumlu olup olmadığını belirler."""
        if vehicle_id not in self._compliance_cache:
            digest = hashlib.md5(
                f"{vehicle_id}_{self.scenario.random_seed}".encode("utf-8")
            ).hexdigest()
            ratio = int(digest[:8], 16) / 0xFFFFFFFF
            self._compliance_cache[vehicle_id] = ratio <= self.scenario.compliance_rate
        return self._compliance_cache[vehicle_id]

    def _collect_snapshots(
        self,
        vehicle_ids: Tuple[str, ...],
    ) -> Tuple[Optional[VehicleSnapshot], List[VehicleSnapshot]]:
        amb_snap: Optional[VehicleSnapshot] = None
        others: List[VehicleSnapshot] = []

        for vid in self.api.edge.getLastStepVehicleIDs("e_main"):
            vtype = self.api.vehicle.getTypeID(vid)
            snap = VehicleSnapshot(
                vehicle_id=vid,
                lane_index=self.api.vehicle.getLaneIndex(vid),
                position_m=self.api.vehicle.getLanePosition(vid),
                speed_mps=self.api.vehicle.getSpeed(vid),
                length_m=self.api.vehicle.getLength(vid),
                width_m=self.api.vehicle.getWidth(vid),
                lateral_pos_m=self.api.vehicle.getLateralLanePosition(vid),
                is_heavy=(vtype == "heavy_tr"),
                is_compliant=self._is_vehicle_compliant(vid),
                is_obstacle=(vtype == "obstacle_tr"),
            )
            if vid == "ambulance_0":
                amb_snap = snap
            else:
                others.append(snap)

        return amb_snap, others

    def _observe_traffic_ahead(
        self,
        amb: VehicleSnapshot,
        others: List[VehicleSnapshot],
    ) -> TrafficObservation:
        lookahead = self.scenario.controller.lookahead_distance_m
        ahead_main = [
            v
            for v in others
            if not v.is_obstacle
            and v.lane_index in self.scenario.main_lane_indices
            and amb.position_m < v.position_m <= amb.position_m + lookahead
        ]

        if ahead_main:
            avg_speed = sum(v.speed_mps for v in ahead_main) / len(ahead_main)
        else:
            avg_speed = self.scenario.standards.main_speed_limit_mps

        ctrl = self.scenario.controller
        lane_km = (lookahead / 1000.0) * self.scenario.num_main_lanes
        density_per_km_lane = len(ahead_main) / lane_km
        pce = sum(ctrl.heavy_pce if v.is_heavy else 1.0 for v in ahead_main)
        pce_density = pce / lane_km

        shoulder_obstacle_ahead = False
        # Kullanılabilir engelsiz uzunluk kesit sonuyla sınırlıdır
        shoulder_free_ahead = max(0.0, self.scenario.standards.highway_length_m - amb.position_m)
        if self.scenario.has_shoulder:
            shoulder_idx = self.scenario.shoulder_lane_index
            # Engel penceresi: engelin obstacle_detect_m öncesinden pass_margin sonrasına kadar
            for v in others:
                if v.lane_index != shoulder_idx or not (v.is_obstacle or v.speed_mps < 2.0):
                    continue
                rel = v.position_m - amb.position_m
                if -ctrl.obstacle_pass_margin_m <= rel:
                    shoulder_free_ahead = min(shoulder_free_ahead, max(0.0, rel))
                if -ctrl.obstacle_pass_margin_m <= rel <= ctrl.obstacle_detect_m:
                    shoulder_obstacle_ahead = True

        if ctrl.classifier == "v1":
            detected_level = classify_observed_density(avg_speed, density_per_km_lane, ctrl.classifier_scale)
        else:
            detected_level = classify_los_density(pce_density, ctrl.classifier_scale)
        return TrafficObservation(
            avg_speed_mps=avg_speed,
            vehicle_density_per_km_lane=density_per_km_lane,
            pce_density_per_km_lane=pce_density,
            shoulder_obstacle_ahead=shoulder_obstacle_ahead,
            detected_density_level=detected_level,
            ambulance_on_shoulder=(amb.lane_index == self.scenario.shoulder_lane_index),
            shoulder_free_ahead_m=shoulder_free_ahead,
        )

    # ------------------------------------------------------------------
    # Maliyet Fonksiyonu ile Dinamik Koridor Seçimi
    # ------------------------------------------------------------------

    def _select_optimal_main_lane(
        self,
        amb: VehicleSnapshot,
        others: List[VehicleSnapshot],
    ) -> int:
        """Her ana şerit için temizleme maliyetini hesaplar ve en düşük maliyetli şeridi seçer."""
        weights = self.scenario.controller.cost_weights
        lookahead = self.scenario.controller.lookahead_distance_m
        v_max = self.scenario.standards.main_speed_limit_mps
        main_lanes = self.scenario.main_lane_indices

        ahead_by_lane: Dict[int, List[VehicleSnapshot]] = {l: [] for l in main_lanes}
        for v in others:
            if (
                v.lane_index in ahead_by_lane
                and amb.position_m < v.position_m <= amb.position_m + lookahead
            ):
                ahead_by_lane[v.lane_index].append(v)

        best_lane = main_lanes[-1]
        best_cost = float("inf")

        for lane_idx in main_lanes:
            lane_vehs = ahead_by_lane[lane_idx]
            n_total = len(lane_vehs)
            n_heavy = sum(1 for v in lane_vehs if v.is_heavy)
            avg_v = (sum(v.speed_mps for v in lane_vehs) / n_total) if n_total > 0 else v_max
            slow_term = max(0.0, 1.0 - (avg_v / v_max))

            # Komşu şeritlerin doluluk oranı (öndeki araçların kaçabileceği yer var mı?)
            adj_lanes = [l for l in (lane_idx - 1, lane_idx + 1) if l in ahead_by_lane]
            if adj_lanes:
                adj_counts = sum(len(ahead_by_lane[l]) for l in adj_lanes) / len(adj_lanes)
                adj_density = adj_counts / max(1.0, (lookahead / 25.0))
            else:
                adj_density = 0.0

            # Histerezis: ambulansın mevcut hedef şeridini gereksiz yere sık değiştirmesini engelle
            ref_lane = self._active_target_lane if self._active_target_lane is not None else amb.lane_index
            switch_penalty = 1.0 if lane_idx != ref_lane else 0.0

            cost = (
                weights.vehicle_count_weight * n_total
                + weights.heavy_vehicle_weight * n_heavy
                + weights.slow_speed_weight * slow_term
                + weights.adjacent_density_weight * adj_density
                + weights.lane_switch_hysteresis * switch_penalty
            )

            if cost < best_cost:
                best_cost = cost
                best_lane = lane_idx

        self._active_target_lane = best_lane
        return best_lane

    # ------------------------------------------------------------------
    # Strateji Uygulamaları (M1, M2, M3, M4)
    # ------------------------------------------------------------------

    def _apply_direct_shoulder(
        self,
        amb: VehicleSnapshot,
        others: List[VehicleSnapshot],
    ) -> None:
        """M1: Ambulansı emniyet şeridine yönlendirir; sağ şerit araçlarını hafif sola çekerek güvenlik payı açar."""
        shoulder_idx = self.scenario.shoulder_lane_index
        if shoulder_idx is None:
            return

        self.api.vehicle.setSpeedMode("ambulance_0", 0b011111)
        self.api.vehicle.setMaxSpeed("ambulance_0", self.scenario.standards.ambulance_max_speed_mps)
        self.api.vehicle.setSpeed("ambulance_0", -1.0)
        if amb.lane_index != shoulder_idx:
            self._move_ambulance(amb, others, shoulder_idx)

        # Emniyet şeridine komşu en sağ ana şeritteki araçları hafif sola (+0.45m) kaydır (güvenlik tamponu)
        lookahead = self.scenario.controller.lookahead_distance_m
        right_main = self.scenario.rightmost_main_lane
        for v in others:
            if (
                v.lane_index == right_main
                and not v.is_obstacle
                and v.is_compliant
                and amb.position_m < v.position_m <= amb.position_m + lookahead
            ):
                delta_lat = 0.45 - v.lateral_pos_m
                if abs(delta_lat) > 0.15:
                    self._command_sublane(v.vehicle_id, delta_lat)

    def _apply_dynamic_lane_clearing(
        self,
        amb: VehicleSnapshot,
        others: List[VehicleSnapshot],
        cooperative: bool,
    ) -> None:
        """M2: Maliyet fonksiyonuyla en ucuz şeridi seçer; güvenli şerit değiştirme + Fermuar koridoru açar."""
        self.api.vehicle.setSpeedMode("ambulance_0", 0b011111)
        self.api.vehicle.setSpeed("ambulance_0", -1.0)
        target_lane = self._select_optimal_main_lane(amb, others)

        # Ambulans emniyet şeridindeyse ana şeride çıkmasına izin ver; ana şeritlerde SL2015 serbest geçişini engelleme
        if amb.lane_index == self.scenario.shoulder_lane_index:
            self._move_ambulance(amb, others, self.scenario.rightmost_main_lane)
        elif target_lane != amb.lane_index:
            # Ambulans seçilen koridora yönlendirilir (güvenliyse)
            self._move_ambulance(amb, others, target_lane)
        else:
            # Ambulans koridor şeridinde tutulur; kendiliğinden şerit değiştirmez
            self.api.vehicle.changeLane("ambulance_0", amb.lane_index, 2.0)

        lookahead = self.scenario.controller.lookahead_distance_m
        duration = self.scenario.controller.lane_change_duration_s
        offset = self.scenario.controller.sublane_lateral_offset_m
        leftmost = self.scenario.leftmost_main_lane
        all_vehs = others + [amb]

        # Aktif temizlenecek koridor: ambulansın şeridi ve maliyetçe en ucuz şerit
        active_lanes = {target_lane}
        if amb.lane_index in self.scenario.main_lane_indices:
            active_lanes.add(amb.lane_index)

        for v in others:
            if v.is_obstacle or not v.is_compliant:
                continue
            dist_ahead = v.position_m - amb.position_m
            if not (0.0 < dist_ahead <= lookahead):
                continue

            if v.lane_index in active_lanes:
                # 1. Öncelik: güvenli tam şerit değiştirme (koridoru fiziksel olarak boşalt)
                moved = False
                candidate_lanes = self._get_escape_lanes(v.lane_index, v.is_heavy)
                for esc_lane in candidate_lanes:
                    if esc_lane not in active_lanes and self.safety_shield.is_lane_change_safe(v, esc_lane, all_vehs):
                        self._command_lane_change(v.vehicle_id, esc_lane, duration)
                        moved = True
                        break

                # M2-Coop: kaçış şeridinde arkadan gelen araç yavaşlayarak boşluk açar
                if not moved and cooperative:
                    self._request_cooperative_gap(v, candidate_lanes, active_lanes, others)

                # 2. Öncelik: şerit değiştiremiyorsa anında Fermuar kenarına yaslan
                if not moved:
                    lat_target = offset if v.lane_index == leftmost else -offset
                    delta_lat = lat_target - v.lateral_pos_m
                    if abs(delta_lat) > 0.08:
                        self._command_sublane(v.vehicle_id, delta_lat)

            elif v.lane_index in self.scenario.main_lane_indices:
                # Tüm diğer ana şerit araçları da Fermuar hizasında koridordan uzağa yaslanır
                lat_target = offset if v.lane_index == leftmost else -offset
                delta_lat = lat_target - v.lateral_pos_m
                if abs(delta_lat) > 0.08:
                    self._command_sublane(v.vehicle_id, delta_lat)

    def _apply_shoulder_assisted_domino(
        self,
        amb: VehicleSnapshot,
        others: List[VehicleSnapshot],
    ) -> None:
        """M3: Kısmen engelli emniyet şeridi + yoğun trafikte engel kaçınma & Fermuar koridoru."""
        self.api.vehicle.setSpeedMode("ambulance_0", 0b011111)
        self.api.vehicle.setSpeed("ambulance_0", -1.0)
        right_main = self.scenario.rightmost_main_lane
        leftmost = self.scenario.leftmost_main_lane
        offset = self.scenario.controller.sublane_lateral_offset_m

        if amb.lane_index == self.scenario.shoulder_lane_index:
            self._move_ambulance(amb, others, right_main)

        lookahead = self.scenario.controller.lookahead_distance_m
        all_vehs = others + [amb]

        on_shoulder = amb.lane_index == self.scenario.shoulder_lane_index
        # Ambulansın yanına geçebilmesi için sağ şeritte yanındaki ve hemen arkasındaki
        # araçlar da (exit_window_m) boşaltılır.
        exit_window_m = 20.0 if on_shoulder else 0.0
        factor = self.scenario.controller.cooperative_yield_factor

        for v in others:
            if v.is_obstacle or not v.is_compliant:
                continue
            dist_ahead = v.position_m - amb.position_m
            lower = -exit_window_m if v.lane_index == right_main else 0.0
            if not (lower < dist_ahead <= lookahead):
                continue

            if on_shoulder and v.lane_index == right_main and -exit_window_m < dist_ahead <= 0.0:
                # Ambulansın yanındaki/arkasındaki araç yavaşlayarak çıkış boşluğu açar
                self._command_speed(v.vehicle_id, min(v.speed_mps, amb.speed_mps * factor))
                continue

            if v.lane_index == right_main:
                left_lane = right_main + 1
                if (
                    left_lane in self.scenario.main_lane_indices
                    and self.safety_shield.is_lane_change_safe(v, left_lane, all_vehs)
                ):
                    self._command_lane_change(v.vehicle_id, left_lane)
                else:
                    delta_lat = offset - v.lateral_pos_m
                    if abs(delta_lat) > 0.08:
                        self._command_sublane(v.vehicle_id, delta_lat)
            elif v.lane_index in self.scenario.main_lane_indices:
                lat_target = offset if v.lane_index == leftmost else -offset
                delta_lat = lat_target - v.lateral_pos_m
                if abs(delta_lat) > 0.08:
                    self._command_sublane(v.vehicle_id, delta_lat)

    def _apply_sublane_zipping(
        self,
        amb: VehicleSnapshot,
        others: List[VehicleSnapshot],
    ) -> None:
        """M4: Türkiye Fermuar Sistemi (SL2015 Sublane / Lane Straddling).

        En sol ana şeritteki araçlar sola, diğer tüm ana şeritlerdeki araçlar sağa
        yanaşır. Ambulans açılan boşluktan SL2015'in serbest yanal geçişiyle ilerler.
        """
        self.api.vehicle.setSpeedMode("ambulance_0", 0b001111)
        self.api.vehicle.setSpeed("ambulance_0", -1.0)
        leftmost = self.scenario.leftmost_main_lane
        # Fermuar koridoru en sol iki şerit arasında açılır; ambulans oraya yönlendirilir
        if amb.lane_index != leftmost and amb.lane_index != self.scenario.shoulder_lane_index:
            self._move_ambulance(amb, others, min(leftmost, amb.lane_index + 1))
        offset = self.scenario.controller.sublane_lateral_offset_m
        lookahead = self.scenario.controller.lookahead_distance_m

        for v in others:
            if v.is_obstacle or not v.is_compliant:
                continue
            dist_ahead = v.position_m - amb.position_m
            if not (0.0 < dist_ahead <= lookahead):
                continue

            if v.lane_index == leftmost:
                # En sol şeritteki araçlar SOLA (+offset) yaslanır
                delta_lat = offset - v.lateral_pos_m
                if abs(delta_lat) > 0.10:
                    self._command_sublane(v.vehicle_id, delta_lat)
            elif v.lane_index in self.scenario.main_lane_indices:
                # Diğer şeritlerdeki araçlar SAĞA (-offset) yaslanır
                delta_lat = -offset - v.lateral_pos_m
                if abs(delta_lat) > 0.10:
                    self._command_sublane(v.vehicle_id, delta_lat)

    # ------------------------------------------------------------------
    # Yardımcı Komutlar ve Serbest Bırakma
    # ------------------------------------------------------------------

    def _get_escape_lanes(self, current_lane: int, is_heavy: bool) -> List[int]:
        """Türkiye'de sağa çekilme öncelikli kaçış şeritlerini döndürür."""
        candidates: List[int] = []
        # Önce sağ şerit (daha düşük indeks — sadece ana şeritler)
        right_lane = current_lane - 1
        if right_lane in self.scenario.main_lane_indices:
            candidates.append(right_lane)

        # Sonra sol şerit (daha yüksek indeks)
        left_lane = current_lane + 1
        if left_lane in self.scenario.main_lane_indices:
            candidates.append(left_lane)

        return candidates

    def _move_ambulance(
        self,
        amb: VehicleSnapshot,
        others: List[VehicleSnapshot],
        target_lane: int,
    ) -> None:
        """Ambulansın şerit değişimini, açıksa güvenlik kalkanından geçirerek uygular.

        Değişim güvenli değilse ambulans bulunduğu şeritte tutulur; böylece
        SUMO'nun kendi kararıyla koridordan uzaklaşması önlenir.
        """
        if self.scenario.controller.ambulance_shield and not self.safety_shield.is_lane_change_safe(
            amb, target_lane, others
        ):
            self.api.vehicle.changeLane("ambulance_0", amb.lane_index, 2.0)
            return
        self.api.vehicle.changeLane("ambulance_0", target_lane, 2.0)

    def _request_cooperative_gap(
        self,
        ego: VehicleSnapshot,
        candidate_lanes: List[int],
        active_lanes: Set[int],
        others: List[VehicleSnapshot],
    ) -> None:
        """Kaçış şeridinde ego'nun hemen arkasındaki aracı yavaşlatır (boşluk açma)."""
        factor = self.scenario.controller.cooperative_yield_factor
        for lane in candidate_lanes:
            if lane in active_lanes:
                continue
            behind = [
                o for o in others
                if o.lane_index == lane and not o.is_obstacle and o.is_compliant
                and 0.0 < ego.position_m - o.position_m <= 30.0
            ]
            if behind:
                follower = max(behind, key=lambda o: o.position_m)
                # Hedef hız ego hızına bağlanır; adım adım katlanarak düşmez
                self._command_speed(follower.vehicle_id, min(follower.speed_mps, ego.speed_mps * factor))
                return

    def _command_lane_change(self, vehicle_id: str, target_lane: int, duration_s: Optional[float] = None) -> None:
        dur = duration_s if duration_s is not None else self.scenario.controller.lane_change_duration_s
        self.api.vehicle.changeLane(vehicle_id, target_lane, dur)
        if self.highlight_gui:
            self.api.vehicle.setColor(vehicle_id, (255, 220, 0, 255))  # Sarı: şerit değiştirme komutu
        self._controlled_vehicles.add(vehicle_id)
        self.metrics.record_guided_vehicle(vehicle_id)

    def _command_sublane(self, vehicle_id: str, delta_lat_m: float) -> None:
        self.api.vehicle.changeSublane(vehicle_id, delta_lat_m)
        if self.highlight_gui:
            self.api.vehicle.setColor(vehicle_id, (40, 215, 95, 255))  # Yeşil: Fermuar / kenara yanaşma
        self._controlled_vehicles.add(vehicle_id)
        self.metrics.record_guided_vehicle(vehicle_id)

    def _command_speed(self, vehicle_id: str, target_speed_mps: float) -> None:
        self.api.vehicle.setSpeed(vehicle_id, target_speed_mps)
        if self.highlight_gui:
            self.api.vehicle.setColor(vehicle_id, (0, 200, 255, 255))  # Turkuaz: hız/boşluk işbirliği
        self._controlled_vehicles.add(vehicle_id)
        self.metrics.record_guided_vehicle(vehicle_id)

    def _release_passed_vehicles(
        self,
        amb: VehicleSnapshot,
        others: List[VehicleSnapshot],
    ) -> None:
        """Ambulans geçtikten sonra yönlendirilen araçları normal sürüşe döndürür."""
        release_dist = self.scenario.controller.behind_release_distance_m
        active_map = {v.vehicle_id: v for v in others}

        to_release: List[str] = []
        for vid in self._controlled_vehicles:
            snap = active_map.get(vid)
            if snap is None:
                to_release.append(vid)
                continue
            if amb.position_m - snap.position_m >= release_dist:
                self.api.vehicle.setSpeed(vid, -1.0)  # Hız kontrolünü SUMO'ya geri ver
                if abs(snap.lateral_pos_m) > 0.15:
                    self.api.vehicle.changeSublane(vid, -snap.lateral_pos_m)
                if self.highlight_gui:
                    orig_color = (140, 140, 140, 255) if snap.is_heavy else (64, 140, 217, 255)
                    self.api.vehicle.setColor(vid, orig_color)
                to_release.append(vid)

        for vid in to_release:
            self._controlled_vehicles.discard(vid)
