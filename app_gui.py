"""Türkiye Otoyol Ambulans Koridor Simülasyonu — Etkileşimli Kontrol Paneli (GUI).

Terminal komutu yazmadan tüm senaryo parametrelerini seçme, SUMO-GUI ile canlı
izleme, durdurma, yeniden başlatma ve geçmiş koşuları yan yana karşılaştırma
olanağı sunar.
"""

from __future__ import annotations

import os
import threading
import tkinter as tk
from pathlib import Path
from tkinter import messagebox, ttk
from typing import Any, Dict, Optional

from src.config import (
    ControlMethod,
    ScenarioConfig,
    ShoulderState,
    TrafficDensityLevel,
)
from src.metrics import SimulationMetrics
from src.simulation_runner import run_single_simulation

SHOULDER_DISPLAY = {
    "Yok (Emniyet Şeritsiz)": ShoulderState.NONE,
    "Açık Emniyet Şeridi": ShoulderState.OPEN,
    "Kısmen Engelli (Arızalı Araçlı)": ShoulderState.PARTIALLY_BLOCKED,
}

DENSITY_DISPLAY = {
    "Düşük (Serbest Akış)": TrafficDensityLevel.LOW,
    "Orta Yoğunluk": TrafficDensityLevel.MEDIUM,
    "Yüksek Yoğunluk": TrafficDensityLevel.HIGH,
    "Sıkışık (Dur-Kalk)": TrafficDensityLevel.CONGESTED,
}

METHOD_DISPLAY = {
    "Önerilen: Karar Tablolu Dinamik (DT-DVC)": ControlMethod.PROPOSED_DYNAMIC,
    "Sabit Kural: Türkiye Fermuar Sistemi (B1)": ControlMethod.BASELINE_STATIC_ZIP,
    "Doğal Trafik: Yönlendirmesiz (B0)": ControlMethod.BASELINE_NATURAL,
    "SUMO Mavi Işık Cihazı (B2)": ControlMethod.BASELINE_BLUELIGHT,
}


class AmbulanceSimApp(tk.Tk):
    """Ana masaüstü simülasyon kontrol paneli."""

    def __init__(self) -> None:
        super().__init__()
        self.title("Ambulans Koridor Simülasyonu — Türkiye Otoyol Kontrol Paneli")
        self.geometry("1120x700")
        self.minsize(1000, 640)
        self.configure(bg="#181c24")

        self._worker_thread: Optional[threading.Thread] = None
        self._stop_event = threading.Event()
        self._restart_pending = False
        self._is_running = False
        self._run_counter = 0

        self._setup_styles()
        self._init_variables()
        self._build_layout()
        self.protocol("WM_DELETE_WINDOW", self._on_close)

    def _setup_styles(self) -> None:
        style = ttk.Style(self)
        try:
            style.theme_use("clam")
        except tk.TclError:
            pass

        style.configure("TFrame", background="#181c24")
        style.configure("Card.TFrame", background="#222834", relief="flat")
        style.configure("TLabel", background="#222834", foreground="#e6edf3", font=("Segoe UI", 10))
        style.configure("Title.TLabel", background="#181c24", foreground="#ffffff", font=("Segoe UI", 14, "bold"))
        style.configure("Subtitle.TLabel", background="#181c24", foreground="#9aa4b2", font=("Segoe UI", 9))
        style.configure("CardHeader.TLabel", background="#222834", foreground="#58a6ff", font=("Segoe UI", 11, "bold"))
        style.configure("MetricVal.TLabel", background="#2b3342", foreground="#ffffff", font=("Segoe UI", 13, "bold"))
        style.configure("MetricKey.TLabel", background="#2b3342", foreground="#9aa4b2", font=("Segoe UI", 8))

        style.configure("TCheckbutton", background="#222834", foreground="#e6edf3", font=("Segoe UI", 10))
        style.map("TCheckbutton", background=[("active", "#222834")])

        style.configure("Start.TButton", font=("Segoe UI", 10, "bold"), padding=8, background="#238636", foreground="#ffffff")
        style.map("Start.TButton", background=[("active", "#2ea043"), ("disabled", "#3b4252")])

        style.configure("Stop.TButton", font=("Segoe UI", 10, "bold"), padding=8, background="#da3633", foreground="#ffffff")
        style.map("Stop.TButton", background=[("active", "#f85149"), ("disabled", "#3b4252")])

        style.configure("Restart.TButton", font=("Segoe UI", 10, "bold"), padding=8, background="#1f6feb", foreground="#ffffff")
        style.map("Restart.TButton", background=[("active", "#388bfd"), ("disabled", "#3b4252")])

        style.configure("Preset.TButton", font=("Segoe UI", 9), padding=5, background="#30363d", foreground="#e6edf3")
        style.map("Preset.TButton", background=[("active", "#484f58")])

        style.configure(
            "Treeview",
            background="#1e2430",
            foreground="#e6edf3",
            fieldbackground="#1e2430",
            rowheight=26,
            font=("Segoe UI", 9),
        )
        style.configure("Treeview.Heading", background="#2b3342", foreground="#58a6ff", font=("Segoe UI", 9, "bold"))
        style.map("Treeview", background=[("selected", "#1f6feb")])

    def _init_variables(self) -> None:
        self.var_lanes = tk.IntVar(value=3)
        self.var_shoulder = tk.StringVar(value="Yok (Emniyet Şeritsiz)")
        self.var_density = tk.StringVar(value="Yüksek Yoğunluk")
        self.var_method = tk.StringVar(value="Önerilen: Karar Tablolu Dinamik (DT-DVC)")
        self.var_compliance = tk.IntVar(value=100)
        self.var_use_gui = tk.BooleanVar(value=True)
        self.var_delay_ms = tk.IntVar(value=75)
        self.var_warmup_s = tk.IntVar(value=15)
        self.var_seed = tk.IntVar(value=42)

        # Canlı telemetri değişkenleri
        self.var_status = tk.StringVar(value="Hazır — Parametreleri seçip Başlat'a tıklayın.")
        self.var_live_speed = tk.StringVar(value="-- km/s")
        self.var_live_pos = tk.StringVar(value="0 / 3000 m")
        self.var_live_strategy = tk.StringVar(value="--")
        self.var_live_time = tk.StringVar(value="0.0 s")
        self.var_progress = tk.DoubleVar(value=0.0)

    def _build_layout(self) -> None:
        # Üst Başlık
        header = ttk.Frame(self, padding=(16, 12, 16, 6))
        header.pack(fill="x")
        ttk.Label(
            header,
            text="🚑 Türkiye Otoyolu Dinamik Ambulans Koridor Simülasyonu (SUMO)",
            style="Title.TLabel",
        ).pack(anchor="w")
        ttk.Label(
            header,
            text="2–5 şerit · Emniyet şeridi (Yok / Açık / Engelli) · Karar Tablolu Yönlendirme (DT-DVC) & Fermuar Sistemi",
            style="Subtitle.TLabel",
        ).pack(anchor="w", pady=(2, 0))

        # Ana 2 Sütunlu Gövde
        body = ttk.Frame(self, padding=(16, 6, 16, 14))
        body.pack(fill="both", expand=True)

        left_card = ttk.Frame(body, style="Card.TFrame", padding=14, width=360)
        left_card.pack(side="left", fill="y", padx=(0, 12))
        left_card.pack_propagate(False)

        right_col = ttk.Frame(body)
        right_col.pack(side="left", fill="both", expand=True)

        self._build_controls_panel(left_card)
        self._build_telemetry_and_history(right_col)

    def _build_controls_panel(self, parent: ttk.Frame) -> None:
        ttk.Label(parent, text="Senaryo Parametreleri", style="CardHeader.TLabel").pack(anchor="w", pady=(0, 10))

        # Ana Şerit Sayısı
        ttk.Label(parent, text="Ana Şerit Sayısı:").pack(anchor="w")
        lane_row = ttk.Frame(parent, style="Card.TFrame")
        lane_row.pack(fill="x", pady=(2, 8))
        for n in (2, 3, 4, 5):
            rb = tk.Radiobutton(
                lane_row,
                text=f"{n} Şerit",
                variable=self.var_lanes,
                value=n,
                bg="#222834",
                fg="#e6edf3",
                selectcolor="#1f6feb",
                activebackground="#222834",
                activeforeground="#ffffff",
                font=("Segoe UI", 9, "bold"),
            )
            rb.pack(side="left", expand=True)

        # Emniyet Şeridi
        ttk.Label(parent, text="Emniyet Şeridi Durumu:").pack(anchor="w")
        cb_shoulder = ttk.Combobox(
            parent, textvariable=self.var_shoulder, values=list(SHOULDER_DISPLAY.keys()), state="readonly"
        )
        cb_shoulder.pack(fill="x", pady=(2, 8))

        # Trafik Yoğunluğu
        ttk.Label(parent, text="Trafik Yoğunluğu (LOS):").pack(anchor="w")
        cb_density = ttk.Combobox(
            parent, textvariable=self.var_density, values=list(DENSITY_DISPLAY.keys()), state="readonly"
        )
        cb_density.pack(fill="x", pady=(2, 8))

        # Kontrol Yöntemi
        ttk.Label(parent, text="Yönlendirme Yöntemi:").pack(anchor="w")
        cb_method = ttk.Combobox(
            parent, textvariable=self.var_method, values=list(METHOD_DISPLAY.keys()), state="readonly"
        )
        cb_method.pack(fill="x", pady=(2, 8))

        # Uyum Oranı Slider
        comp_row = ttk.Frame(parent, style="Card.TFrame")
        comp_row.pack(fill="x")
        ttk.Label(comp_row, text="Bağlı Araç Uyum Oranı:").pack(side="left")
        self.lbl_comp_val = ttk.Label(comp_row, text="%100")
        self.lbl_comp_val.pack(side="right")
        tk.Scale(
            parent,
            from_=0,
            to=100,
            resolution=10,
            orient="horizontal",
            variable=self.var_compliance,
            bg="#222834",
            fg="#e6edf3",
            troughcolor="#30363d",
            highlightthickness=0,
            showvalue=False,
            command=lambda v: self.lbl_comp_val.config(text=f"%{int(float(v))}"),
        ).pack(fill="x", pady=(0, 8))

        # GUI Seçeneği ve Gecikme
        ttk.Checkbutton(
            parent,
            text="SUMO-GUI ile Canlı Görsel İzle",
            variable=self.var_use_gui,
        ).pack(anchor="w", pady=(2, 4))

        delay_row = ttk.Frame(parent, style="Card.TFrame")
        delay_row.pack(fill="x")
        ttk.Label(delay_row, text="GUI İzleme Gecikmesi (ms):").pack(side="left")
        self.lbl_delay_val = ttk.Label(delay_row, text="75 ms")
        self.lbl_delay_val.pack(side="right")
        tk.Scale(
            parent,
            from_=10,
            to=200,
            resolution=5,
            orient="horizontal",
            variable=self.var_delay_ms,
            bg="#222834",
            fg="#e6edf3",
            troughcolor="#30363d",
            highlightthickness=0,
            showvalue=False,
            command=lambda v: self.lbl_delay_val.config(text=f"{int(float(v))} ms"),
        ).pack(fill="x", pady=(0, 8))

        # Isınma ve Seed
        small_row = ttk.Frame(parent, style="Card.TFrame")
        small_row.pack(fill="x", pady=(0, 10))
        ttk.Label(small_row, text="Isınma (s):").pack(side="left")
        ttk.Spinbox(small_row, from_=5, to=60, width=5, textvariable=self.var_warmup_s).pack(side="left", padx=(4, 14))
        ttk.Label(small_row, text="Seed:").pack(side="left")
        ttk.Spinbox(small_row, from_=1, to=999, width=5, textvariable=self.var_seed).pack(side="left", padx=(4, 0))

        # Ana Kontrol Butonları
        btn_row = ttk.Frame(parent, style="Card.TFrame")
        btn_row.pack(fill="x", pady=(4, 12))
        self.btn_start = ttk.Button(btn_row, text="▶ Başlat", style="Start.TButton", command=self.start_simulation)
        self.btn_start.pack(side="left", fill="x", expand=True, padx=(0, 4))
        self.btn_stop = ttk.Button(
            btn_row, text="⏹ Durdur", style="Stop.TButton", command=self.stop_simulation, state="disabled"
        )
        self.btn_stop.pack(side="left", fill="x", expand=True, padx=4)
        self.btn_restart = ttk.Button(
            btn_row, text="↻ Yeniden", style="Restart.TButton", command=self.restart_simulation
        )
        self.btn_restart.pack(side="left", fill="x", expand=True, padx=(4, 0))

        # Hazır Demo Senaryoları
        ttk.Label(parent, text="Hızlı Hazır Senaryolar", style="CardHeader.TLabel").pack(anchor="w", pady=(6, 6))
        presets = [
            ("2 Şerit · Sıkışık · Emniyet Yok (DT-DVC)", 2, "Yok (Emniyet Şeritsiz)", "Sıkışık (Dur-Kalk)", "Önerilen: Karar Tablolu Dinamik (DT-DVC)"),
            ("3 Şerit · Kısmen Engelli Emniyet (DT-DVC)", 3, "Kısmen Engelli (Arızalı Araçlı)", "Yüksek Yoğunluk", "Önerilen: Karar Tablolu Dinamik (DT-DVC)"),
            ("4 Şerit · Yüksek · Fermuar (B1)", 4, "Yok (Emniyet Şeritsiz)", "Yüksek Yoğunluk", "Sabit Kural: Türkiye Fermuar Sistemi (B1)"),
            ("5 Şerit · Açık Emniyet Şeridi (M1)", 5, "Açık Emniyet Şeridi", "Sıkışık (Dur-Kalk)", "Önerilen: Karar Tablolu Dinamik (DT-DVC)"),
        ]
        for label, lanes, sh, den, meth in presets:
            ttk.Button(
                parent,
                text=label,
                style="Preset.TButton",
                command=lambda l=lanes, s=sh, d=den, m=meth: self._apply_preset(l, s, d, m),
            ).pack(fill="x", pady=2)

    def _build_telemetry_and_history(self, parent: ttk.Frame) -> None:
        # Üst Kart: Canlı Telemetri
        tele_card = ttk.Frame(parent, style="Card.TFrame", padding=14)
        tele_card.pack(fill="x", pady=(0, 12))

        ttk.Label(tele_card, text="Canlı Simülasyon Telemetrisi", style="CardHeader.TLabel").pack(anchor="w")
        ttk.Label(tele_card, textvariable=self.var_status).pack(anchor="w", pady=(4, 8))

        # 4 Metrik Kutusu
        grid = ttk.Frame(tele_card, style="Card.TFrame")
        grid.pack(fill="x", pady=(0, 8))
        cards = [
            ("AMBULANS HIZI", self.var_live_speed),
            ("OTOYOL KONUMU", self.var_live_pos),
            ("SİMÜLASYON SÜRESİ", self.var_live_time),
            ("AKTİF STRATEJİ", self.var_live_strategy),
        ]
        for title, var in cards:
            box = tk.Frame(grid, bg="#2b3342", padx=10, pady=8)
            box.pack(side="left", fill="x", expand=True, padx=4)
            ttk.Label(box, text=title, style="MetricKey.TLabel").pack(anchor="w")
            ttk.Label(box, textvariable=var, style="MetricVal.TLabel").pack(anchor="w", pady=(2, 0))

        self.progress = ttk.Progressbar(tele_card, variable=self.var_progress, maximum=100.0)
        self.progress.pack(fill="x", pady=(4, 6))

        # Renk Efsanesi
        legend = tk.Frame(tele_card, bg="#222834")
        legend.pack(fill="x")
        legend_items = [
            ("#e74c3c", "Ambulans"),
            ("#f39c12", "Emniyet Engeli"),
            ("#f1c40f", "Şerit Değiştir"),
            ("#2ecc71", "Fermuar (Yanaş)"),
            ("#00c8ff", "İşbirlikçi"),
        ]
        for color, text in legend_items:
            tk.Label(legend, text="●", fg=color, bg="#222834", font=("Segoe UI", 11)).pack(side="left")
            tk.Label(legend, text=f"{text}   ", fg="#9aa4b2", bg="#222834", font=("Segoe UI", 8)).pack(side="left")

        # Alt Kart: Koşu Geçmişi Karşılaştırma Tablosu
        hist_card = ttk.Frame(parent, style="Card.TFrame", padding=14)
        hist_card.pack(fill="both", expand=True)

        top_bar = ttk.Frame(hist_card, style="Card.TFrame")
        top_bar.pack(fill="x", pady=(0, 8))
        ttk.Label(top_bar, text="Koşu Geçmişi & Yan Yana Karşılaştırma", style="CardHeader.TLabel").pack(side="left")
        ttk.Button(top_bar, text="Grafikler Klasörünü Aç", style="Preset.TButton", command=self._open_figures_dir).pack(side="right", padx=(6, 0))
        ttk.Button(top_bar, text="Tabloyu Temizle", style="Preset.TButton", command=self._clear_history).pack(side="right")

        cols = ("no", "senaryo", "yontem", "sure", "amb_hiz", "diger_hiz", "ani_fren", "carpisma", "strateji")
        self.tree = ttk.Treeview(hist_card, columns=cols, show="headings")
        headers = {
            "no": ("#", 32),
            "senaryo": ("Senaryo (Şerit / Emniyet / Yoğunluk)", 215),
            "yontem": ("Yöntem", 90),
            "sure": ("Süre (s)", 65),
            "amb_hiz": ("Amb. Hız", 75),
            "diger_hiz": ("Trafik Hız", 75),
            "ani_fren": ("Ani Fren", 65),
            "carpisma": ("Çarpışma", 65),
            "strateji": ("Baskın Strateji", 145),
        }
        for col, (text, width) in headers.items():
            self.tree.heading(col, text=text)
            self.tree.column(col, width=width, anchor="center")

        scroll = ttk.Scrollbar(hist_card, orient="vertical", command=self.tree.yview)
        self.tree.configure(yscrollcommand=scroll.set)
        self.tree.pack(side="left", fill="both", expand=True)
        scroll.pack(side="right", fill="y")

    def _apply_preset(self, lanes: int, shoulder: str, density: str, method: str) -> None:
        self.var_lanes.set(lanes)
        self.var_shoulder.set(shoulder)
        self.var_density.set(density)
        self.var_method.set(method)
        self.var_compliance.set(100)
        self.lbl_comp_val.config(text="%100")
        self.var_status.set(f"Hazır senaryo yüklendi: {lanes} Şerit · {shoulder} · {density}")

    def _build_scenario_config(self) -> ScenarioConfig:
        return ScenarioConfig(
            num_main_lanes=int(self.var_lanes.get()),
            shoulder_state=SHOULDER_DISPLAY[self.var_shoulder.get()],
            density_level=DENSITY_DISPLAY[self.var_density.get()],
            control_method=METHOD_DISPLAY[self.var_method.get()],
            compliance_rate=float(self.var_compliance.get()) / 100.0,
            random_seed=int(self.var_seed.get()),
            warmup_duration_s=float(self.var_warmup_s.get()),
        )

    def start_simulation(self) -> None:
        if self._is_running:
            return
        scenario = self._build_scenario_config()
        use_gui = bool(self.var_use_gui.get())
        delay_ms = int(self.var_delay_ms.get())

        self._stop_event.clear()
        self._is_running = True
        self.btn_start.config(state="disabled")
        self.btn_stop.config(state="normal")
        self.var_progress.set(0.0)
        self.var_live_speed.set("-- km/s")
        self.var_live_pos.set("0 / 3000 m")
        self.var_live_strategy.set("Başlatılıyor...")
        self.var_status.set(f"Çalışıyor: {scenario.scenario_id} ({'SUMO-GUI' if use_gui else 'Headless'})")

        self._worker_thread = threading.Thread(
            target=self._run_worker,
            args=(scenario, use_gui, delay_ms),
            daemon=True,
        )
        self._worker_thread.start()

    def stop_simulation(self) -> None:
        if self._is_running:
            self.var_status.set("Durduruluyor — SUMO kapatılıyor...")
            self._stop_event.set()

    def restart_simulation(self) -> None:
        if self._is_running:
            self._restart_pending = True
            self.stop_simulation()
        else:
            self.start_simulation()

    def _run_worker(self, scenario: ScenarioConfig, use_gui: bool, delay_ms: int) -> None:
        try:
            metrics = run_single_simulation(
                scenario=scenario,
                use_gui=use_gui,
                gui_delay_ms=delay_ms,
                stop_event=self._stop_event,
                on_step_callback=lambda info: self.after(0, self._on_step_update, info),
            )
            was_stopped = self._stop_event.is_set()
            self.after(0, self._on_run_finished, scenario, metrics, was_stopped, None)
        except Exception as exc:
            self.after(0, self._on_run_finished, scenario, None, False, str(exc))

    def _on_step_update(self, info: Dict[str, Any]) -> None:
        if info.get("phase") == "warmup":
            self.var_live_time.set(f"{info['sim_time_s']:.1f} s")
            self.var_live_strategy.set(str(info["strategy"]))
            self.var_live_pos.set("Trafik ısınıyor...")
            return

        pos = float(info["amb_pos_m"])
        total = float(info["highway_length_m"])
        pct = min(100.0, (pos / total) * 100.0) if total > 0 else 0.0
        self.var_progress.set(pct)
        self.var_live_speed.set(f"{info['amb_speed_kmh']:.1f} km/s")
        self.var_live_pos.set(f"{pos:.0f} / {total:.0f} m")
        self.var_live_time.set(f"{info['sim_time_s']:.1f} s")
        self.var_live_strategy.set(str(info["strategy"]))

    def _on_run_finished(
        self,
        scenario: ScenarioConfig,
        metrics: Optional[SimulationMetrics],
        was_stopped: bool,
        error_msg: Optional[str],
    ) -> None:
        self._is_running = False
        self.btn_start.config(state="normal")
        self.btn_stop.config(state="disabled")

        if error_msg:
            self.var_status.set(f"Hata oluştu: {error_msg}")
            messagebox.showerror("Simülasyon Hatası", error_msg)
        elif was_stopped:
            self.var_status.set("Simülasyon kullanıcı tarafından durduruldu.")
        elif metrics is not None:
            self.var_progress.set(100.0)
            self._run_counter += 1
            desc = f"{scenario.num_main_lanes}Ş / {scenario.shoulder_state.value} / {scenario.density_level.value} (%{int(scenario.compliance_rate*100)})"
            self.tree.insert(
                "",
                0,
                values=(
                    self._run_counter,
                    desc,
                    scenario.control_method.value,
                    f"{metrics.ambulance_travel_time_s:.1f}",
                    f"{metrics.ambulance_avg_speed_kmh:.1f} km/s",
                    f"{metrics.other_avg_speed_kmh:.1f} km/s",
                    metrics.hard_braking_events,
                    metrics.collision_count,
                    metrics.dominant_strategy,
                ),
            )
            self.var_status.set(
                f"Tamamlandı! Süre: {metrics.ambulance_travel_time_s:.1f} s | "
                f"Ort. Hız: {metrics.ambulance_avg_speed_kmh:.1f} km/s | "
                f"Çarpışma: {metrics.collision_count}"
            )

        if self._restart_pending:
            self._restart_pending = False
            self.after(200, self.start_simulation)

    def _clear_history(self) -> None:
        for item in self.tree.get_children():
            self.tree.delete(item)
        self._run_counter = 0

    def _open_figures_dir(self) -> None:
        fig_dir = Path("results/figures").resolve()
        if fig_dir.exists():
            os.startfile(str(fig_dir))
        else:
            messagebox.showinfo("Bilgi", "Henüz grafik klasörü oluşmamış.")

    def _on_close(self) -> None:
        if self._is_running:
            self._stop_event.set()
        self.destroy()


def main() -> None:
    app = AmbulanceSimApp()
    app.mainloop()


if __name__ == "__main__":
    main()
