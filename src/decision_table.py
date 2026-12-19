"""Karar tablosu: yol geometrisi, emniyet şeridi durumu ve ambulansın önündeki
anlık trafiğe göre koridor stratejisi seçer.

Tablo durumsuzdur (aynı gözlem her zaman aynı modu verir). Mod geçişlerindeki
salınımı sınırlamak için ayrı bir ModeSupervisor en kısa kalma süresi uygular.
"""

from __future__ import annotations

from dataclasses import dataclass
from enum import Enum
from typing import Optional

from src.config import ScenarioConfig, ShoulderState, TrafficDensityLevel


class StrategyMode(str, Enum):
    """Karar tablosunun seçebildiği koridor stratejileri."""

    M1_DIRECT_SHOULDER = "M1_direct_shoulder"
    """Ambulans emniyet şeridini kullanır; sağ şerit araçları biraz sola kayar."""

    M2_DYNAMIC_LANE_CLEARING = "M2_dynamic_lane_clearing"
    """Maliyeti en düşük ana şerit seçilir; öndeki araçlar güvenliyse şerit değiştirir."""

    M2_COOPERATIVE_CLEARING = "M2_cooperative_clearing"
    """M2'ye ek olarak kaçış şeridindeki arkadan gelen araç yavaşlayıp boşluk açar."""

    M3_SHOULDER_ASSISTED_DOMINO = "M3_shoulder_assisted_domino"
    """Emniyet şeridi engelli ve trafik yoğun: sağ ana şerit sola boşaltılır."""

    M4_SUBLANE_ZIPPING = "M4_sublane_zipping"
    """Fermuar: en sol şerit sola, diğer şeritler sağa yanaşır."""


@dataclass(frozen=True)
class TrafficObservation:
    """Ambulansın önündeki algılama penceresinin özeti."""

    avg_speed_mps: float
    vehicle_density_per_km_lane: float
    shoulder_obstacle_ahead: bool          # obstacle_detect_m içinde engel var mı
    detected_density_level: TrafficDensityLevel
    ambulance_on_shoulder: bool = False
    shoulder_free_ahead_m: float = float("inf")  # Bir sonraki engele kadar olan mesafe


def classify_observed_density(
    avg_speed_mps: float,
    density_per_km_lane: float,
) -> TrafficDensityLevel:
    """Anlık hız ve yoğunluktan trafik durumunu sınıflandırır.

    Eşikler: sıkışık v < 18 m/s veya k >= 32 araç/km/şerit; yüksek v < 26 veya
    k >= 20; orta v < 32 veya k >= 11; aksi hâlde düşük.
    """
    if avg_speed_mps < 18.0 or density_per_km_lane >= 32.0:
        return TrafficDensityLevel.CONGESTED
    if avg_speed_mps < 26.0 or density_per_km_lane >= 20.0:
        return TrafficDensityLevel.HIGH
    if avg_speed_mps < 32.0 or density_per_km_lane >= 11.0:
        return TrafficDensityLevel.MEDIUM
    return TrafficDensityLevel.LOW


def _main_lane_mode(density: TrafficDensityLevel) -> StrategyMode:
    """Ambulans ana şeritlerdeyken yoğunluğa göre mod."""
    if density == TrafficDensityLevel.CONGESTED:
        return StrategyMode.M4_SUBLANE_ZIPPING
    if density == TrafficDensityLevel.HIGH:
        return StrategyMode.M2_COOPERATIVE_CLEARING
    return StrategyMode.M2_DYNAMIC_LANE_CLEARING


class CorridorDecisionTable:
    """Kural tabanlı strateji seçici.

    1. Emniyet şeridi açık -> M1.
    2. Emniyet şeridi kısmen engelli:
       a. Ambulans emniyet şeridinde, engel obstacle_detect_m içinde -> M3
          (sağ ana şerit boşaltılır, ambulans ana şeride çıkar).
       b. Ambulans emniyet şeridinde, engel yok -> M1.
       c. Ambulans ana şeritte: önündeki engelsiz emniyet şeridi uzunluğu
          (kesit sonuna kadar) en az shoulder_reentry_clear_m ise M1,
          değilse ana şerit modu (kural 3).
    3. Ambulans ana şeritte (emniyet şeridi yok ya da kullanılmıyor):
       düşük/orta: M2, yüksek: M2-Coop, sıkışık: M4.

    2c kuralı, kısa engelsiz aralıklarda ambulansın emniyet şeridine girip
    hemen çıkmasını (M1 <-> M3 salınımı) önler.
    """

    def __init__(self, shoulder_reentry_clear_m: float = 1000.0) -> None:
        self.shoulder_reentry_clear_m = shoulder_reentry_clear_m

    def select_strategy(
        self,
        scenario: ScenarioConfig,
        observation: TrafficObservation,
    ) -> StrategyMode:
        shoulder = scenario.shoulder_state
        density = observation.detected_density_level

        if shoulder == ShoulderState.OPEN:
            return StrategyMode.M1_DIRECT_SHOULDER

        if shoulder == ShoulderState.PARTIALLY_BLOCKED:
            if observation.ambulance_on_shoulder:
                if observation.shoulder_obstacle_ahead:
                    return StrategyMode.M3_SHOULDER_ASSISTED_DOMINO
                return StrategyMode.M1_DIRECT_SHOULDER
            if (
                not observation.shoulder_obstacle_ahead
                and observation.shoulder_free_ahead_m >= self.shoulder_reentry_clear_m
            ):
                return StrategyMode.M1_DIRECT_SHOULDER

        return _main_lane_mode(density)


class ModeSupervisor:
    """Seçilen modu en az min_dwell_s süre korur.

    Güvenlik gerekçesiyle zorunlu geçişler (ör. engel algılandığında emniyet
    şeridinden çıkış) bu süreyi beklemez.
    """

    def __init__(self, min_dwell_s: float) -> None:
        self.min_dwell_s = min_dwell_s
        self.current: Optional[StrategyMode] = None
        self._since_s: float = 0.0
        self.switch_count: int = 0

    def update(self, proposed: StrategyMode, now_s: float, forced: bool = False) -> StrategyMode:
        if self.current is None:
            self.current, self._since_s = proposed, now_s
            return proposed
        if proposed != self.current and (forced or now_s - self._since_s >= self.min_dwell_s):
            self.current, self._since_s = proposed, now_s
            self.switch_count += 1
        return self.current
