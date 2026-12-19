"""Türkiye otoyol standartları, araç parametreleri ve senaryo konfigürasyonları."""

from __future__ import annotations

from dataclasses import dataclass, field
from enum import Enum
from typing import Dict, List, Optional, Tuple


class ShoulderState(str, Enum):
    """Emniyet şeridi durumu."""

    NONE = "none"                          # Emniyet şeridi yok
    OPEN = "open"                          # Emniyet şeridi var ve açık
    PARTIALLY_BLOCKED = "partially_blocked"  # Emniyet şeridi var ama arızalı/ihlal araçları mevcut


class TrafficDensityLevel(str, Enum):
    """Trafik yoğunluğu seviyesi (Level of Service - LOS)."""

    LOW = "low"              # Serbest akış
    MEDIUM = "medium"        # Orta yoğunluk
    HIGH = "high"            # Yüksek yoğunluk
    CONGESTED = "congested"  # Sıkışık (dur-kalk / düşük hız)


class ControlMethod(str, Enum):
    """Karşılaştırılacak yönlendirme yöntemleri."""

    BASELINE_NATURAL = "B0_natural"        # Yönlendirmesiz doğal trafik
    BASELINE_STATIC_ZIP = "B1_static_zip"  # Sabit kural (her zaman Fermuar Sistemi)
    BASELINE_BLUELIGHT = "B2_bluelight"    # SUMO'nun yerleşik mavi ışık cihazı (device.bluelight)
    PROPOSED_DYNAMIC = "DT_DVC"            # Önerilen Karar Tablolu Dinamik Araç Bazlı Yönlendirme


@dataclass(frozen=True)
class HighwayStandardsTR:
    """Türkiye (KGM) otoyol geometrisi ve trafik parametreleri."""

    highway_length_m: float = 3000.0        # Otoyol uzunluğu (m)
    main_lane_width_m: float = 3.75         # KGM standart otoyol şerit genişliği (m)
    shoulder_lane_width_m: float = 3.00     # KGM standart emniyet şeridi genişliği (m)
    main_speed_limit_mps: float = 36.11     # 130 km/s (devlet otoyolu hız sınırı)
    shoulder_normal_speed_mps: float = 11.11  # Normal araçların emniyet şeridine gönüllü girmemesi için düşük hız limiti (40 km/s)

    # Araç tipleri (Türkiye otoyol karması)
    car_ratio: float = 0.80                 # %80 otomobil
    heavy_ratio: float = 0.20               # %20 ağır vasıta (kamyon / otobüs)

    car_length_m: float = 4.5
    car_width_m: float = 1.80
    car_max_speed_mps: float = 36.11        # 130 km/s

    heavy_length_m: float = 12.0
    heavy_width_m: float = 2.50
    heavy_max_speed_mps: float = 25.00      # 90 km/s

    ambulance_length_m: float = 6.2
    ambulance_width_m: float = 2.10
    ambulance_max_speed_mps: float = 41.67  # 150 km/s hedef acil geçiş hızı
    ambulance_min_corridor_width_m: float = 2.60  # Güvenlik payı dahil minimum koridor genişliği

    # SUMO sublane çözünürlüğü (SL2015)
    lateral_resolution_m: float = 0.50


@dataclass(frozen=True)
class CostFunctionWeights:
    """Dinamik koridor seçiminde kullanılan maliyet fonksiyonu ağırlıkları."""

    vehicle_count_weight: float = 1.0        # w1: Şeritteki toplam araç sayısı
    heavy_vehicle_weight: float = 2.5        # w2: Ağır vasıta (kamyon/otobüs) ek cezası
    slow_speed_weight: float = 3.0           # w3: Şerit ortalama hızının düşüklüğü
    adjacent_density_weight: float = 1.5     # w4: Komşu şeritlerin doluluk oranı
    lane_switch_hysteresis: float = 1.2      # w5: Ambulansın gereksiz şerit değiştirmesini önleme cezası


@dataclass(frozen=True)
class ControllerParams:
    """Araç bazlı yönlendirme ve güvenlik kalkanı parametreleri."""

    lookahead_distance_m: float = 350.0      # Ambulans ön algılama/iletişim ufku (m)
    behind_release_distance_m: float = 40.0  # Ambulans geçtikten sonra aracın normale dönme mesafesi (m)
    control_step_s: float = 0.5              # Kontrol karar aralığı (s)
    simulation_step_s: float = 0.5           # SUMO adım süresi (s)
    min_safe_ttc_s: float = 2.0              # Güvenlik kalkanı: minimum çarpışma süresi (s)
    min_safe_gap_m: float = 8.0              # Güvenlik kalkanı: komşu şeritte minimum boşluk (m)
    lane_change_duration_s: float = 4.0      # TraCI şerit değiştirme tutma süresi (s)
    sublane_lateral_offset_m: float = 0.90   # Fermuar sisteminde şerit içi yanal kayma miktarı (m)
    cooperative_yield_factor: float = 0.85   # Komşu şerit işbirlikçi yavaşlama katsayısı
    accel_clear_factor: float = 1.10         # Öndeki aracın hızlanarak boşluk açma katsayısı
    emergency_decel_threshold_mps2: float = -4.5  # Ani fren olayı eşiği (m/s^2)
    low_ttc_threshold_s: float = 1.5         # Düşük TTC olayı eşiği (s)

    # Emniyet şeridi engel algılama ve mod histerezisi
    obstacle_detect_m: float = 260.0         # Engel bu mesafe içindeyse emniyet şeridinden çık
    obstacle_pass_margin_m: float = 25.0     # Engel geçildikten sonra bırakılan pay (m)
    shoulder_reentry_clear_m: float = 1000.0  # Emniyet şeridine girmek için gereken engelsiz uzunluk (m)
    mode_min_dwell_s: float = 3.0            # Bir moddan çıkmadan önce kalınacak en kısa süre (s)
    ambulance_shield: bool = True            # Ambulansın kendi şerit değişimini de kalkandan geçir

    # Ana şerit politikası: algılanan düzey (düşük, orta, yüksek, sıkışık) -> mod
    # ("M2": şerit boşaltma, "M2c": işbirlikçi şerit boşaltma, "M4": Fermuar).
    # Serbest akışta (hizmet düzeyi A) işbirlikçi şerit boşaltma, diğer bütün
    # düzeylerde Fermuar; tasarım tohumlarında (1..20) seçilmiştir.
    main_lane_policy: Tuple[str, str, str, str] = ("M2c", "M4", "M4", "M4")
    # "los": HCM hizmet düzeyi yoğunluk sınırları (binek otomobil eşdeğeri);
    # "v1": ilk sürümün hız + yoğunluk eşikleri (ablasyon)
    classifier: str = "los"
    heavy_pce: float = 2.0                   # Düz arazide ağır taşıt eşdeğeri (HCM)
    # Sınıflandırıcı ölçeği: > 1 trafiği daha yoğun sınıflar (duyarlılık analizi)
    classifier_scale: float = 1.0

    # B2: SUMO bluelight cihazının tepki mesafesi (karşılaştırma için L ile eşit tutulur)
    bluelight_reaction_dist_m: float = 350.0
    cost_weights: CostFunctionWeights = field(default_factory=CostFunctionWeights)


# Trafik yoğunluğu seviyelerine göre şerit başına saatlik araç akışı (veh/hour/lane)
# ve sıkışık trafikte uygulanacak darboğaz hızı (m/s)
DENSITY_FLOW_CONFIG: Dict[TrafficDensityLevel, Dict[str, float]] = {
    TrafficDensityLevel.LOW: {
        "veh_per_hour_per_lane": 550.0,
        "downstream_speed_mps": 36.11,   # Serbest akış (~130 km/s)
        "depart_speed_mps": 32.0,
    },
    TrafficDensityLevel.MEDIUM: {
        "veh_per_hour_per_lane": 1150.0,
        "downstream_speed_mps": 30.56,   # ~110 km/s
        "depart_speed_mps": 27.0,
    },
    TrafficDensityLevel.HIGH: {
        "veh_per_hour_per_lane": 1750.0,
        "downstream_speed_mps": 20.83,   # ~75 km/s
        "depart_speed_mps": 19.0,
    },
    TrafficDensityLevel.CONGESTED: {
        "veh_per_hour_per_lane": 2100.0,
        "downstream_speed_mps": 6.50,    # ~23 km/s dur-kalk / ağır sıkışıklık
        "depart_speed_mps": 7.0,
    },
}


@dataclass(frozen=True)
class ScenarioConfig:
    """Tek bir simülasyon senaryosunun tüm parametreleri."""

    num_main_lanes: int                                  # 2, 3, 4 veya 5 ana şerit
    shoulder_state: ShoulderState                        # Yok / Açık / Kısmen Engelli
    density_level: TrafficDensityLevel                   # Düşük / Orta / Yüksek / Sıkışık
    control_method: ControlMethod = ControlMethod.PROPOSED_DYNAMIC
    compliance_rate: float = 1.0                         # Bağlı araç / sürücü uyum oranı (0.0 - 1.0)
    random_seed: int = 42
    variant: str = ""                                    # Ablasyon etiketi (örn. "noHyst")
    warmup_duration_s: float = 50.0                      # Ambulans girmeden önce trafiğin oturma süresi
    max_simulation_s: float = 420.0                      # Maksimum simülasyon süresi
    blocked_shoulder_positions_m: Tuple[float, ...] = (900.0, 1750.0, 2400.0)
    standards: HighwayStandardsTR = field(default_factory=HighwayStandardsTR)
    controller: ControllerParams = field(default_factory=ControllerParams)

    @property
    def has_shoulder(self) -> bool:
        return self.shoulder_state != ShoulderState.NONE

    @property
    def total_lanes(self) -> int:
        return self.num_main_lanes + (1 if self.has_shoulder else 0)

    @property
    def shoulder_lane_index(self) -> Optional[int]:
        """SUMO'da şerit 0 en sağdaki şerittir."""
        return 0 if self.has_shoulder else None

    @property
    def main_lane_indices(self) -> List[int]:
        """Ana trafik şeritlerinin sağdan sola indeks listesi."""
        start = 1 if self.has_shoulder else 0
        return list(range(start, start + self.num_main_lanes))

    @property
    def rightmost_main_lane(self) -> int:
        return self.main_lane_indices[0]

    @property
    def leftmost_main_lane(self) -> int:
        return self.main_lane_indices[-1]

    @property
    def scenario_id(self) -> str:
        comp_pct = int(round(self.compliance_rate * 100))
        return (
            f"L{self.num_main_lanes}_{self.shoulder_state.value}_"
            f"{self.density_level.value}_{self.control_method.value}_"
            f"C{comp_pct}_S{self.random_seed}"
            + (f"_{self.variant}" if self.variant else "")
        )
