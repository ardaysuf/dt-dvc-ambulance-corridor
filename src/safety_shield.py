"""Güvenlik Kalkanı (Safety Shield) modülü.

Araçlara yönlendirme komutu verilmeden önce komşu şeritteki lider ve takipçi
araçlarla çarpışma süresi (TTC) ve minimum güvenlik mesafesini doğrular.
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import List, Optional


@dataclass(frozen=True)
class VehicleSnapshot:
    """Bir aracın simülasyon adımındaki anlık fiziksel durumu."""

    vehicle_id: str
    lane_index: int
    position_m: float
    speed_mps: float
    length_m: float
    width_m: float
    lateral_pos_m: float
    is_heavy: bool
    is_compliant: bool
    is_obstacle: bool = False


class SafetyShield:
    """Şerit değiştirme ve yanaşma manevraları için güvenlik doğrulayıcısı."""

    def __init__(self, min_safe_gap_m: float = 8.0, min_safe_ttc_s: float = 2.0) -> None:
        self.min_safe_gap_m = min_safe_gap_m
        self.min_safe_ttc_s = min_safe_ttc_s

    def is_lane_change_safe(
        self,
        ego: VehicleSnapshot,
        target_lane_index: int,
        all_vehicles: List[VehicleSnapshot],
    ) -> bool:
        """Ego aracın hedef şeride geçmesinin güvenli olup olmadığını kontrol eder."""
        leader: Optional[VehicleSnapshot] = None
        follower: Optional[VehicleSnapshot] = None
        min_leader_dist = float("inf")
        min_follower_dist = float("inf")

        for other in all_vehicles:
            if other.vehicle_id == ego.vehicle_id or other.lane_index != target_lane_index:
                continue

            if other.position_m >= ego.position_m:
                # Öndeki araç (bumper-to-bumper mesafe)
                gap = (other.position_m - other.length_m) - ego.position_m
                if gap < min_leader_dist:
                    min_leader_dist = gap
                    leader = other
            else:
                # Arkadaki araç (bumper-to-bumper mesafe)
                gap = (ego.position_m - ego.length_m) - other.position_m
                if gap < min_follower_dist:
                    min_follower_dist = gap
                    follower = other

        # Öndeki araçla güvenlik kontrolü
        if leader is not None:
            if min_leader_dist < self.min_safe_gap_m:
                return False
            closing_speed = ego.speed_mps - leader.speed_mps
            if closing_speed > 0.1:
                ttc = min_leader_dist / closing_speed
                if ttc < self.min_safe_ttc_s:
                    return False

        # Arkadaki araçla güvenlik kontrolü
        if follower is not None:
            if min_follower_dist < self.min_safe_gap_m:
                return False
            closing_speed = follower.speed_mps - ego.speed_mps
            if closing_speed > 0.1:
                ttc = min_follower_dist / closing_speed
                if ttc < self.min_safe_ttc_s:
                    return False

        return True

    @staticmethod
    def compute_min_ttc_with_leader(
        ego: VehicleSnapshot,
        same_lane_vehicles: List[VehicleSnapshot],
    ) -> Optional[float]:
        """Aynı şeritteki en yakın ön araçla anlık TTC değerini (saniye) hesaplar."""
        min_gap = float("inf")
        leader: Optional[VehicleSnapshot] = None

        for other in same_lane_vehicles:
            if other.vehicle_id == ego.vehicle_id or other.position_m <= ego.position_m:
                continue
            gap = (other.position_m - other.length_m) - ego.position_m
            if gap < min_gap:
                min_gap = gap
                leader = other

        if leader is None or min_gap <= 0.0:
            return 0.0 if leader is not None else None

        closing_speed = ego.speed_mps - leader.speed_mps
        if closing_speed <= 0.1:
            return None
        return min_gap / closing_speed

    @staticmethod
    def lane_leader_ttcs(lane_vehicles: List[VehicleSnapshot]) -> List[Optional[float]]:
        """compute_min_ttc_with_leader ile aynı sonucu O(n log n) sürede verir.

        Lider, öndeki araçlar arasında arka tamponu (konum - uzunluk) en geride
        olan araçtır. Araçlar konuma göre sıralanır ve bu değerin son ek
        minimumu tutulur. Dönüş sırası girdi sırasıdır.
        """
        n = len(lane_vehicles)
        order = sorted(range(n), key=lambda i: lane_vehicles[i].position_m)
        result: List[Optional[float]] = [None] * n
        best: Optional[VehicleSnapshot] = None   # Şu ana kadarki (daha öndeki) en küçük arka tampon
        best_key = (0.0, 0)
        group: List[int] = []                     # Aynı konumdaki araçlar birbirinin lideri sayılmaz
        for rank in range(n - 1, -1, -1):
            idx = order[rank]
            ego = lane_vehicles[idx]
            group.append(idx)
            nxt_same = rank > 0 and lane_vehicles[order[rank - 1]].position_m == ego.position_m
            if nxt_same:
                continue
            for gidx in group:
                g = lane_vehicles[gidx]
                if best is None:
                    continue
                gap = (best.position_m - best.length_m) - g.position_m
                if gap <= 0.0:
                    result[gidx] = 0.0
                    continue
                closing = g.speed_mps - best.speed_mps
                result[gidx] = gap / closing if closing > 0.1 else None
            for gidx in group:
                g = lane_vehicles[gidx]
                key = (g.position_m - g.length_m, gidx)  # Eşitlikte girdi sırası (orijinal davranış)
                if best is None or key < best_key:
                    best, best_key = g, key
            group = []
        return result
