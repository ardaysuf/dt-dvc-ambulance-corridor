"""Karar tablosu: yol geometrisi, emniyet şeridi durumu ve ambulansın önündeki
anlık trafiğe göre koridor stratejisi seçer.

Tablo durumsuzdur (aynı gözlem her zaman aynı modu verir). Mod geçişlerindeki
salınımı sınırlamak için ayrı bir ModeSupervisor en kısa kalma süresi uygular.
"""

from __future__ import annotations

from dataclasses import dataclass
from enum import Enum
from typing import Optional, Tuple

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
    pce_density_per_km_lane: float         # Ağır taşıt = 2 binek otomobil eşdeğeri
    shoulder_obstacle_ahead: bool          # obstacle_detect_m içinde engel var mı
    detected_density_level: TrafficDensityLevel
    ambulance_on_shoulder: bool = False
    shoulder_free_ahead_m: float = float("inf")  # Bir sonraki engele kadar olan mesafe


LEVELS = (
    TrafficDensityLevel.LOW,
    TrafficDensityLevel.MEDIUM,
    TrafficDensityLevel.HIGH,
    TrafficDensityLevel.CONGESTED,
)
POLICY_CODES = {
    "M2": StrategyMode.M2_DYNAMIC_LANE_CLEARING,
    "M2c": StrategyMode.M2_COOPERATIVE_CLEARING,
    "M4": StrategyMode.M4_SUBLANE_ZIPPING,
}


# HCM 7. baskı otoyol hizmet düzeyi yoğunluk sınırları: A <= 11, C <= 26,
# E <= 45 bo/mil/şerit; km'ye çevrilmiş hâlleri (bo/km/şerit)
LOS_A_MAX = 11.0 / 1.609
LOS_C_MAX = 26.0 / 1.609
LOS_E_MAX = 45.0 / 1.609


def classify_los_density(pce_density_per_km_lane: float, scale: float = 1.0) -> TrafficDensityLevel:
    """Binek otomobil eşdeğeri yoğunluğa göre sınıflandırma.

    Düşük: hizmet düzeyi A, orta: B-C, yüksek: D-E, sıkışık: F.
    Eşikler scale'e bölünür (scale > 1 trafiği daha yoğun sınıflar).
    """
    k = pce_density_per_km_lane * scale
    if k <= LOS_A_MAX:
        return TrafficDensityLevel.LOW
    if k <= LOS_C_MAX:
        return TrafficDensityLevel.MEDIUM
    if k <= LOS_E_MAX:
        return TrafficDensityLevel.HIGH
    return TrafficDensityLevel.CONGESTED


def classify_observed_density(
    avg_speed_mps: float,
    density_per_km_lane: float,
    scale: float = 1.0,
) -> TrafficDensityLevel:
    """İlk sürümün hız + yoğunluk sınıflandırıcısı (ablasyon için korunur).

    Eşikler (scale = 1): sıkışık v < 18 m/s veya k >= 32 araç/km/şerit;
    yüksek v < 26 veya k >= 20; orta v < 32 veya k >= 11; aksi hâlde düşük.
    Ağır taşıtların 25 m/s hız sınırı ortalama hızı düşürdüğü için bu
    sınıflandırıcı serbest akışı çoğu zaman 'orta' ya da üstü sayar.
    """
    v, k = avg_speed_mps, density_per_km_lane
    if v < 18.0 * scale or k >= 32.0 / scale:
        return TrafficDensityLevel.CONGESTED
    if v < 26.0 * scale or k >= 20.0 / scale:
        return TrafficDensityLevel.HIGH
    if v < 32.0 * scale or k >= 11.0 / scale:
        return TrafficDensityLevel.MEDIUM
    return TrafficDensityLevel.LOW


def _main_lane_mode(density: TrafficDensityLevel, policy: Tuple[str, ...]) -> StrategyMode:
    """Ambulans ana şeritlerdeyken algılanan düzeye karşılık gelen mod."""
    return POLICY_CODES[policy[LEVELS.index(density)]]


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
       algılanan düzeye göre main_lane_policy (ör. düşük: M2, diğerleri: M4).

    2c kuralı, kısa engelsiz aralıklarda ambulansın emniyet şeridine girip
    hemen çıkmasını (M1 <-> M3 salınımı) önler.
    """

    def __init__(
        self,
        shoulder_reentry_clear_m: float = 1000.0,
        main_lane_policy: Tuple[str, ...] = ("M2", "M2", "M2c", "M4"),
    ) -> None:
        self.shoulder_reentry_clear_m = shoulder_reentry_clear_m
        self.main_lane_policy = tuple(main_lane_policy)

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

        return _main_lane_mode(density, self.main_lane_policy)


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
