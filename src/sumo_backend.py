"""SUMO Python arayüzü seçici: Headless koşularda hızlı libsumo, GUI koşularında traci."""

from __future__ import annotations

from typing import Any


def get_sumo_api(use_gui: bool) -> Any:
    """GUI gerekmiyorsa soketsiz ve çok hızlı `libsumo`, GUI gerekiyorsa `traci` döndürür."""
    if not use_gui:
        try:
            import libsumo  # type: ignore

            return libsumo
        except ImportError:
            pass

    import traci  # type: ignore

    return traci
