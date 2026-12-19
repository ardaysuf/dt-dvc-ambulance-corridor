# Otoyollarda Ambulans İçin Karar Tablolu Dinamik Koridor (SUMO + Python)

2–5 şeritli düz otoyol kesitlerinde, emniyet şeridinin üç durumu (yok, açık, kısmen engelli) ve dört yoğunluk düzeyi için ambulansa koridor açan karar tablolu denetleyiciyi (DT-DVC) SUMO üzerinde üç baz çizgiyle karşılaştırır.

| Kod | Yöntem |
|---|---|
| `B0_natural` | Yönlendirme yok; çevre araçlar ambulansa tepki vermez |
| `B1_static_zip` | Sabit Fermuar kuralı (en sol şerit sola, diğerleri sağa 0,90 m) |
| `B2_bluelight` | SUMO'nun yerleşik mavi ışık cihazı (tepki mesafesi 350 m) |
| `DT_DVC` | Önerilen karar tablolu denetleyici (M1–M4 modları) |

## Proje yapısı

- `src/config.py`: yol geometrisi, araç tipleri, talep düzeyleri, denetleyici parametreleri.
- `src/network_generator.py`: SUMO ağ/rota/yapılandırma dosyaları (ağlar önbelleğe alınır).
- `src/decision_table.py`: HCM hizmet düzeyi yoğunluk sınıflandırıcısı, durumsuz karar tablosu ve en kısa mod süresini uygulayan `ModeSupervisor`.
- `src/safety_shield.py`: boşluk ve TTC denetimi (çevre araçlar ve ambulans için).
- `src/corridor_controller.py`: modların uygulanması (şerit değiştirme, Fermuar, işbirlikçi yavaşlama).
- `src/metrics.py`: süre, maruziyete bölünmüş ani fren / düşük TTC oranları, tekil çarpışmalar, mod payları.
- `src/simulation_runner.py`: tek senaryo koşucu (libsumo, isteğe bağlı `sumo-gui`).
- `src/analysis.py`: tohum düzeyinde %95 GA, eşleştirilmiş Wilcoxon + Holm.
- `run_single.py`, `run_experiments.py`, `analyze_results.py`, `plot_results.py`: komut satırı betikleri.
- `make_screenshots.py`: makaledeki Şekil 1 için SUMO-GUI görüntüleri (tekrar üretilebilir).
- `diagnose_classifier.py`: ilk sürümün hız eşikli sınıflandırıcısı ile HCM sınıflandırıcısının aynı gözlemlerdeki çıktıları.
- `paper/`: IEEE biçimli makaleyi sonuçlardan üreten kod (`build_paper.py`, `results_text.py`, `references.py`).
- `results/v1_single_seed/`: en eski sürümün tek tohumlu sonuçları (yalnızca karşılaştırma için).

## Kurulum

Python 3.10+ gerekir. SUMO, `eclipse-sumo` paketiyle birlikte kurulur; ayrıca SUMO kurmak gerekmez.

```powershell
python -m venv .venv
.\.venv\Scripts\python.exe -m pip install -r requirements.txt
```

Linux/macOS'ta `.\.venv\Scripts\python.exe` yerine `.venv/bin/python` kullanın.

## Veri

Kurallar tasarım tohumlarında (1–20) seçilmiş, makaledeki sonuçlar tasarımda kullanılmamış tohumlarla (101–120) üretilmiştir.

- `results/experiment_results_full.csv`: değerlendirme tohumlarındaki 4960 koşu (ana deney, ablasyonlar, uyum oranı).
- `results/experiment_results_sensitivity.csv`: eşik ve algılama ufku duyarlılığı (1280 koşu).
- `results/design/`: tasarım tohumlarındaki koşular (ilk sürüm ve aday politikalar).
- `results/tables/`: `analyze_results.py` çıktısı özet tablolar ve istatistik testleri.
- `results/figures/`: `plot_results.py` çıktısı şekiller.

## Kullanım

```powershell
# Tek senaryo (görsel)
.\.venv\Scripts\python.exe run_single.py --lanes 3 --shoulder none --density congested --method DT_DVC --gui

# Tasarım aşaması: aday politikalar, tohum 1-20
.\.venv\Scripts\python.exe run_experiments.py --mode design --n-seeds 20 --workers 10 --output-dir results/design
.\.venv\Scripts\python.exe diagnose_classifier.py --seeds 1-5

# Değerlendirme: tohum 101-120 (yarıda kalırsa aynı komutla sürer)
.\.venv\Scripts\python.exe run_experiments.py --mode full --seed-start 101 --n-seeds 20 --workers 10
.\.venv\Scripts\python.exe run_experiments.py --mode sensitivity --seed-start 101 --n-seeds 20 --workers 10

# Tablolar, şekiller ve makale
.\.venv\Scripts\python.exe analyze_results.py
.\.venv\Scripts\python.exe plot_results.py
.\.venv\Scripts\python.exe -m paper.build_paper
```

Aynı tohum bütün yöntemlerde aynı araç talebini üretir; karşılaştırmalar bu nedenle tohum bazında eşleştirilmiştir.

## Atıf ve lisans

Atıf bilgisi `CITATION.cff` dosyasındadır. Kod MIT lisansıyla paylaşılmıştır.

Arda Yusuf Öztemür — Bilgisayar Mühendisliği Bölümü, Fırat Üniversitesi, Elazığ, Türkiye
