# 6-DoF CubeSat ADCS, Dual-Propulsion Orbital GNC & Live 3D WebGL Engineering Suite

<p align="center">
  🌐 <a href="README.md"><strong>English</strong></a> &nbsp;|&nbsp; <strong>Türkçe</strong>
</p>

<p align="center">
  <a href="https://github.com/nsclk/Attitude-Determination-And-Control/actions/workflows/ci.yml"><img src="https://github.com/nsclk/Attitude-Determination-And-Control/actions/workflows/ci.yml/badge.svg" alt="Open-Source CI"/></a>
  <a href="LICENSE"><img src="https://img.shields.io/badge/Kod%20Lisans%C4%B1-Apache%202.0-2EA043?style=flat-square" alt="Apache 2.0 License"/></a>
  <a href="LICENSE-DOCS"><img src="https://img.shields.io/badge/Makale%20%26%20G%C3%B6rseller-CC%20BY%204.0-1F6FEB?style=flat-square" alt="CC BY 4.0"/></a>
  <img src="https://img.shields.io/badge/MATLAB-R2022b%2B-0076A8?style=flat-square&logo=mathworks&logoColor=white" alt="MATLAB R2022b+"/>
  <img src="https://img.shields.io/badge/Three.js-60%20FPS%206--DoF%20WebGL-000000?style=flat-square&logo=threedotjs&logoColor=white" alt="Three.js 60 FPS WebGL"/>
  <img src="https://img.shields.io/badge/ANSI%20C99%20SIL-0%20mallocs%20%C2%B7%201.48%20%CE%BCs-2EA043?style=flat-square" alt="ANSI C99 SIL"/>
  <img src="https://img.shields.io/badge/6--DoF%20Orbital%20GNC-10%2F10%20PASS-1F6FEB?style=flat-square" alt="6-DoF Orbital GNC"/>
  <img src="https://img.shields.io/badge/Monte%20Carlo-100%2F100%20PASS-8957E5?style=flat-square" alt="100/100 Monte Carlo"/>
  <img src="https://img.shields.io/badge/IEEE%20TAES%20Paper-21%20pp%20%C2%B7%2037%20Refs-B31B1B?style=flat-square" alt="IEEE TAES Paper"/>
  <img src="https://img.shields.io/badge/Beamer%20Deck-24%20Slides%20(16%3A9)-D97706?style=flat-square" alt="24-Slide Deck"/>
</p>

<p align="center">
  <img src="results/orbital_figures/threejs_p1_5_replay_demo.gif" alt="Kaynak Problem 1–5 5400 s Doğrulanmış Three.js 60 FPS WebGL Simülasyonu (MATLAB REPLAY)" width="100%" />
</p>

<p align="center">
  <em><strong>1. Kaynak Problem 1–5 Simülasyonu — Three.js 60 FPS WebGL (<code>MATLAB REPLAY · 0 → 5400 s</code>):</strong> Doğrulanmış 5400 s (<code>54000</code> adım) LEO yörünge ve 1U CubeSat yönelim dinamiği, 11.7° eğik dipol / IGRF-13 manyetik alanı, Dünya gölgesi (<code>SUNLIT → ECLIPSE</code>) geçişi ve 9-durumlu MEKF çevrimiçi manyetometre bias kalibrasyonu (<code>[3, 5, 6] μT</code>).</em><br/>
  <strong>▶ <a href="results/orbital_figures/threejs_p1_5_replay_demo.mp4">Problem 1–5 Three.js 5400 s MP4 Kaydını İzle / İndir (1280×800, H.264)</a></strong> ·
  📄 <a href="docs/paper/cubesat_adcs_ieee.pdf">Q1 IEEE TAES Makalesi (21 s., PDF)</a> ·
  🎞️ <a href="docs/slides/cubesat_adcs_slides.pdf">24 Slaytlık Beamer Sunumu (PDF)</a>
</p>

<p align="center">
  <img src="results/orbital_figures/threejs_6dof_demo.gif" alt="Canlı 60 FPS Three.js 6-DoF CubeSat Yörünge, Çift İtki ve ANSI C99 SIL Simülatörü" width="100%" />
</p>

<p align="center">
  <em><strong>2. Canlı 6-DoF İtki &amp; Yörünge GNC Kokpiti — Three.js 60 FPS WebGL + Native ANSI C99 SIL (<code>LIVE SANDBOX</code>):</strong> Kimyasal Hohmann <code>+138 km</code> ateşlemesi (kehribar egzoz alevi + genişleyen 3B yörünge elipsi) ve Elektrikli İyon <code>5 mN</code> spirali (camgöbeği plazma demeti).</em><br/>
  <strong>▶ <a href="results/orbital_figures/threejs_6dof_demo.mp4">Three.js 6-DoF İtki MP4 Video Kaydını İzle / İndir (1280×800, H.264)</a></strong>
</p>

---

Bu depo, Alçak Dünya Yörüngesi (LEO) küçük uyduları (`1U / 3U / 6U` CubeSat) için **temel 5 başlangıç probleminden (Problem 1–5)** başlayıp **tam 6-Serbestlik Dereceli (6-DoF) Yönelim Belirleme, Arızaya Dayanıklı Kontrol, Çift İtki Yörünge GNC, Malloc-Free ANSI C99 SIL Uçuş Yazılımı, 100 Koşulu Monte Carlo, Canlı 60 FPS Three.js WebGL Kokpiti ve Q1 IEEE Akademik Yayınına** kadar uçtan uca doğrulanmış bütünleşik bir uzay aracı mühendislik paketidir.

1. **Kaynak Problem 1–5 Çekirdeği (`main_simulation.m` / `src/`):** LEO uydusunun 1 tam yörünge boyunca (`N = 54000`, `Δt = 0.1 s`, `5400 s`) 3–2–1 Euler dinamiği, pasif birim kuaterniyonlar, MRP, eğik dipol manyetik alanı ve 3 eksenli manyetometre ölçüm modelini makine hassasiyetinde (`≤ 1.27e-15`) çözer ve doğrular.
2. **Tam ADCS Mühendislik Paketi (`main_adcs_suite.m` / `adcs/`):** IGRF-13, Dünya gölgesi (tutulma), Güneş sensörü, MEMS jiroskop, 4 fiziksel bozucu tork, TRIAD/QUEST (Fisher CRLB doğrulamalı), çevrimiçi kalibrasyonlu 9-durumlu MEKF, 3 arızaya karşı $\chi^2$ NIS FDI ve B-Dot + Reaksiyon Tekeri/Manyetorker kapalı çevrim kontrolü.
3. **İleri ADCS, Simulink, ANSI C99 SIL & 100× Monte Carlo (`main_advanced_adcs.m` / `advanced_adcs/`, `simulink/`, `embedded/`):** Zenit Yıldız İzleyici (`26.2"` doğruluk), 19-sigma USQUE vs MEKF (`95°` stres testi), kısıtlı QP-MPC (`120°` manevra, `0.00%` hız ihlali), 5 alt-sistemli Simulink modeli, `0-malloc` ANSI C99 uçuş kodu (`1757 LOC`, `1.48 μs/step`, `5.12e-13` SIL eşliği) ve `100/100` paralel Monte Carlo kalifikasyonu.
4. **Birleşik Parametrik Senaryo Motoru (`load_scenario.m`, `run_scenario.m`, `scenarios/*.json`):** MATLAB ve Three.js arasında ortak tek JSON şemasıyla `1U/3U/6U` uydu, yörünge, sensör, arıza ve itki koşullarını tanımlama ve karşılaştırma.
5. **6-DoF Eşleşik Yörünge Mekaniği & Çift İtki GNC (`main_orbital_gnc.m` / `orbital_gnc/`):** Cowell RK4 ($J_2/J_3/J_4$, eş-dönen sürükleme, gölge SRP, değişken kütleli Tsiolkovsky), Kimyasal (`0.50 N, 220 s`) & Elektrikli İyon (`5 mN, 1500 s`) motorlar, `< 2.0°` ADCS ateşleme kapısı ve 4 otonom görev (**10/10 PASS**).
6. **Canlı 60 FPS Three.js 6-DoF WebGL + ANSI C99 SIL Kokpit (`visualization/web/`):** Gerçek zamanlı şekil değiştiren 3B yörünge elipsleri, GLSL kimyasal/iyon egzoz alevleri, canlı arıza enjeksiyonu, 4 sekmeli Senaryo Oluşturucu ve `5.55e-17` eşlikli canlı C99 SIL köprüsü.

---

## Görsel Anlatım: Problem 1–5'ten Canlı 6-DoF Görev Kontrolüne

### 1. Kaynak Problem 1–5 Çözümleri (Temel Çekirdek Simülasyonu — `main_simulation.m`)

Temel 5 problem (`n = 6`, `512 km`, `83.0°`, `Δt = 0.1 s`, `54000` adım) tek bir tutarlı çekirdek altında çözülmüş ve tüm kinematik/manyetik değişmezlikler makine hassasiyetinde (`≤ 1.27e-15`) doğrulanmıştır:

| Problem 1: 3–2–1 Euler Yönelim Dinamiği (`φ, θ, ψ` & `ω`) | Problem 2: Pasif Birim Kuaterniyonlar (`q₁..q₄` & `q̇`) |
| :---: | :---: |
| ![Problem 1 Euler Dynamics](results/figures/summary/summary_01_p1_attitude_dynamics.png) | ![Problem 2 Quaternions](results/figures/summary/summary_02_p2_quaternions.png) |
| **Problem 3: Modified Rodrigues Parameters (MRP `p₁..p₃`)** | **Problem 4: Eğik Dipol Dünya Manyetik Alanı (`H(t)` & `H_o(t)`)** |
| ![Problem 3 MRP](results/figures/summary/summary_03_p3_mrp.png) | ![Problem 4 Magnetic Field](results/figures/summary/summary_04_p4_magnetic_field.png) |

<p align="center">
  <strong>Problem 5: Gövde Ekseninde 3 Eksenli Manyetometre Ölçüm Modeli (<code>H_m(t) = A(t)·H_o(t) + b_m + η</code>)</strong><br/>
  <img src="results/figures/summary/summary_05_p5_magnetometer.png" alt="Problem 5 Magnetometer Model" width="76%" />
</p>

---

### 2. Canlı 60 FPS Three.js 6-DoF WebGL + Native ANSI C99 SIL Kokpit

| Kimyasal Hohmann Transferi (`0.50 N, 220 s` — Kehribar Egzoz Alevi) | Elektrikli İyon Spirali (`5.0 mN, 1500 s` — Camgöbeği Plazma Demeti) |
| :---: | :---: |
| ![WebGL Hohmann Burn](results/orbital_figures/webgl_01_hohmann_burn.png) | ![WebGL Ion Spiral](results/orbital_figures/webgl_02_ion_spiral.png) |
| `🔥 BURN ACTIVE` · `Align 0.0°/2.0°` · `Ap/Pe 622.1/512.0 km` · `ANSI C99 SIL 4.0 μs` (`\|JS−C99\| = 5.42e-20`) · Canlı genişleyen 3B yörünge elipsi ve kesikli hedef halka | `⚡ ION BURN` · `Align 0.0°/2.0°` · `Δv Rem 4401 m/s` · `ANSI C99 SIL 6.0 μs` (`\|JS−C99\| = 2.78e-17`) · Dünya etrafında yükselen 3B spiral izi ve canlı `Orbit Alt & Δv` grafiği |

---

### 3. Faz 2 — Uzay Ortamı, 9-Durumlu MEKF, Arızaya Dayanıklı FDI & Aktif ADCS (`main_adcs_suite.m`)

| Uzay Ortamı: IGRF-13 vs Eğik Dipol & Tutulma (`2141 s`) | Statik Kestirim (TRIAD/QUEST vs Fisher CRLB) & MEKF |
| :---: | :---: |
| ![ADCS 01 Space Environment](results/adcs_figures/adcs_01_space_environment.png) | ![ADCS 02 Attitude Estimation](results/adcs_figures/adcs_02_attitude_estimation_comparison.png) |
| **9-Durumlu MEKF Çevrimiçi Jiroskop & Manyetometre Kalibrasyonu** | **3 Arızalı Senaryoda $\chi^2$ NIS FDI (`58.7×` Hata Azaltımı)** |
| ![ADCS 03 MEKF Calibration](results/adcs_figures/adcs_03_mekf_online_calibration.png) | ![ADCS 04 FDI Fault Tolerant](results/adcs_figures/adcs_04_fdi_fault_tolerant.png) |
| **Kapalı Çevrim Aktif Kontrol (B-Dot + RW/MTQ Nadir `0.0029°`)** | **MATLAB 3B Görev Kontrol Animasyonu ([MP4](results/adcs_figures/adcs_3d_mission.mp4))** |
| ![ADCS 05 Active Control](results/adcs_figures/adcs_05_active_control.png) | ![MATLAB 3D Mission Animation](results/adcs_figures/adcs_3d_hero.gif) |

---

### 4. Faz 3 — Yıldız İzleyici, USQUE vs MEKF, QP-MPC, Simulink/C99 SIL & 100× Monte Carlo (`main_advanced_adcs.m`)

| Zenit (`-Z_B`) Yıldız İzleyici & KOZ Füzyonu (`26.2"` RMS) | `95°` Kayıp-Uzay Stres Testi: USQUE vs MEKF (`5.5×` Hızlı) |
| :---: | :---: |
| ![Adv 01 Star Tracker](results/advanced_figures/adv_01_star_tracker_fusion.png) | ![Adv 02 USQUE vs MEKF](results/advanced_figures/adv_02_ukf_vs_mekf.png) |
| **Çevik `120°` Manevra: Kısıtlı QP-MPC vs LQR vs PD (`0.00%` İhlal)** | **5 Alt-Sistemli Kapalı Çevrim Simulink Uçuş Modeli (`10 Hz`)** |
| ![Adv 03 MPC LQR PD](results/advanced_figures/adv_03_mpc_lqr_pd_slew.png) | ![Adv 04a Simulink Diagram](results/advanced_figures/adv_04a_simulink_diagram.png) |
| **Malloc-Free ANSI C99 SIL Doğrulaması (`5.12e-13`, `1.48 μs/step`)** | **100-Koşulu Paralel (`parfor`) Monte Carlo Kalifikasyonu (`100/100`)** |
| ![Adv 04 Simulink & SIL](results/advanced_figures/adv_04_simulink_and_sil.png) | ![Adv 05 Monte Carlo 100](results/advanced_figures/adv_05_monte_carlo_100.png) |

---

### 5. Faz 6 — Birleşik Parametrik Senaryo Motoru (`1U / 3U / 6U` Çoklu Görev Karşılaştırması)

<p align="center">
  <img src="results/scenarios/scenario_comparison.png" alt="Multi-Bus Parametric Scenario Comparison" width="88%" /><br/>
  <em>Tek kaynaklı <code>scenarios/*.json</code> şemasıyla <code>1U LEO 512 km</code>, <code>3U SSO 600 km</code> ve <code>1U ISS 408 km (~10× sürükleme)</code> görevlerinin otomatik 2×2 mühendislik karşılaştırması.</em>
</p>

---

### 6. Faz 7 — 6-DoF Eşleşik Yörünge Mekaniği, Çift İtki & Otonom GNC (`main_orbital_gnc.m`, `10/10 PASS`)

| M1: Kimyasal Hohmann (`512 → 650 km`, Tsiolkovsky `%0.0000` Hata) | M2: Kontrollü Retrograde Deorbit & Atmosfere Giriş (`< 120 km`) |
| :---: | :---: |
| ![Orb 01 Hohmann](results/orbital_figures/orb_01_hohmann_transfer.png) | ![Orb 02 Deorbit](results/orbital_figures/orb_02_deorbit_reentry.png) |
| **M3: Düzlem Değişimi (`+1°`) & 3U SSO $J_2$ Presesyon (`%0.23` Hata)** | **M4: İyon Spirali (`%0.09` Edelbaum) & ISS `408 km` İstasyon Koruma** |
| ![Orb 03 Plane Change & SSO](results/orbital_figures/orb_03_plane_change_j2_sso.png) | ![Orb 04 Ion Spiral & ISS SK](results/orbital_figures/orb_04_electric_spiral_drag.png) |

<p align="center">
  <strong>6-DoF İtki CG-Ofset (`1.5 mm` → `0.901 mN·m`) & Reaksiyon Tekeri Momentum Eşleşimi (Tepe `3.56 / 15.0 mN·m·s = %23.7`, Sıfır Doyma)</strong><br/>
  <img src="results/orbital_figures/orb_05_6dof_coupling_summary.png" alt="Orb 05 6-DoF Coupling Summary" width="82%" />
</p>

---

### 7. Bağımsız Uçuş Donanımı 3B CubeSat Modelleri (`1U / 3U / 6U` — `.glb` & `.stl`)

Her üç uydu sınıfı da canlı 60 FPS Three.js kokpiti ile bağımsız 3B dışa aktarıcı ([export_3d_models.mjs](scripts/export_3d_models.mjs)) arasında tek bir ortak PBR geometri modülünü ([spacecraft_models.js](visualization/web/spacecraft_models.js)) paylaşır. Dosyalar hem **glTF 2.0 (`.glb`, gerçek metre ölçeğinde PBR)** hem de **GitHub üzerinde doğrudan etkileşimli 3B görüntülenebilen ve 3B yazıcı/CAD uyumlu `.stl` (1:1 milimetre)** formatında sunulur:

<p align="center">
  <img src="models/cubesat_models_showcase.png" alt="Uçuş Donanımı 1U, 3U ve 6U CubeSat 3B Modelleri Vitrini" width="100%" />
</p>

| CubeSat Gövdesi | Fiziksel Boyut | Alt Parça / Üçgen | Gömülü PBR glTF 2.0 (`.glb`) | Etkileşimli CAD / 3B Yazıcı (`.stl`) |
| :--- | :---: | :---: | :---: | :---: |
| **1U Kutup LEO Gövdesi** | `10 × 10 × 10 cm` | `351` parça · `20,532` üçgen | [cubesat_1u.glb](models/cubesat_1u.glb) (`1.0 MB`) | [cubesat_1u.stl](models/cubesat_1u.stl) (`1.0 MB`) |
| **3U SSO Dünya Gözlem** | `10 × 10 × 30 cm` | `468` parça · `22,748` üçgen | [cubesat_3u.glb](models/cubesat_3u.glb) (`1.1 MB`) | [cubesat_3u.stl](models/cubesat_3u.stl) (`1.1 MB`) |
| **6U Çift-Optik Çoklu Görev** | `20 × 10 × 30 cm` | `711` parça · `34,318` üçgen | [cubesat_6u.glb](models/cubesat_6u.glb) (`1.4 MB`) | [cubesat_6u.stl](models/cubesat_6u.stl) (`1.7 MB`) |

*(Gömülü buruşuk Kapton MLI normal haritası, fırçalanmış CNC alüminyum, 45° pahlı GaAs güneş hücreleri, ISISpace tipi UHF şerit anten modülü, gömülü GPS/S-Band yuvaları ve canlı **Scene Layers → Cutaway (Internal ADCS)** ile incelenebilen iç PC/104 + çakışmasız RW/MTQ yığını dahildir. Tüm 6 modeli `node scripts/export_3d_models.mjs` ile yeniden üretebilirsiniz.)*

<details>
<summary><strong>📸 6 Açılı Mühendislik İnceleme Görselleri (1U · 3U · 6U — Tüm Yüzeyler + İç Kesit)</strong></summary>

Her pafta doğrudan gömülü PBR dokulu `.glb` dışa aktarımlarından (ve iç kesit modundan) 6 farklı açıyla üretilmiştir: **ISO 3/4 Genel**, **`+X_B` Ön (Ram)**, **`-X_B` Arka İtki**, **`+Z_B` Nadir Optik**, **`-Z_B` Zenit Güverte** ve **İç ADCS Kesiti**.

#### 1U Kutup LEO Gövdesi (`10 × 10 × 10 cm`)
![1U CubeSat 6 Açılı İnceleme](models/gallery_1u_all_angles.png)

#### 3U SSO Dünya Gözlem Gövdesi (`10 × 10 × 30 cm`)
![3U CubeSat 6 Açılı İnceleme](models/gallery_3u_all_angles.png)

#### 6U Çift-Optik Çoklu Görev Gövdesi (`20 × 10 × 30 cm`)
![6U CubeSat 6 Açılı İnceleme](models/gallery_6u_all_angles.png)

</details>

---

## Proje Yapısı

```text
Attitude Determination and Control/
├── main_simulation.m                  # Temel Problem 1–5 çalıştırma dosyası (doğrulama + 40 grafik)
├── main_adcs_suite.m                  # Tam ADCS Mühendislik Paketi ana scripti (7 aşamalı hat)
├── main_advanced_adcs.m               # Faz 3 İleri ADCS Paketi (ST, USQUE, MPC, Simulink, C99 SIL, 100× MC)
├── launch_3d_simulator.m              # Bağımsız 3B Görev Kontrol Simülatörü hızlı başlatıcısı (~3 s)
├── load_scenario.m                    # Faz 6/7 JSON senaryo yükleyici & fiziksel türetim (r0, ω0, ρ_atm, KOZ, propulsion)
├── run_scenario.m                     # Faz 6 parametrik tam P1–5 + ADCS koşucusu (izole results/scenarios/<id>/)
├── compare_scenarios.m                # Faz 6 çoklu senaryo karşılaştırma tablosu & 2×2 yayın figürü
├── main_orbital_gnc.m                 # Faz 7 6-DoF Yörünge Mekaniği, Çift İtki & 4 Otonom Görev ana scripti
├── README.md                          # İngilizce ana proje dokümantasyonu ve görsel anlatım
├── README.tr.md                       # Türkçe proje dokümantasyonu ve doğrulanmış metrik tabloları
├── orbital_gnc/                       # Faz 7 Eşlenmiş 6-DoF Cowell ECI Yörünge & İtki GNC Modülleri
│   ├── orb_config.m                   # Zonal harmonik (J2/J3/J4), çift itki (Kimyasal/İyon) & görev ayarları
│   ├── orb_propagator_6dof.m          # 6-DoF Cowell RK4 (J2/J3/J4, eş-dönen drag, SRP, Tsiolkovsky, J(m), RW/MTQ)
│   ├── orb_missions.m                 # 4 otonom görev (Hohmann, Deorbit, Düzlem Değişimi + SSO J2, İyon Spiral + ISS SK)
│   └── orb_verify_and_plot.m          # 10 kriterli nicel doğrulama karnesi & 5 adet 200 DPI mühendislik figürü
├── scenarios/                         # Faz 6/7 Birleşik Şema v1 Parametrik Görev Senaryoları (MATLAB ↔ Web, +propulsion)
│   ├── default_1u_leo_512km.json      # 1U LEO Nominal (512 km, 83.0° — doğrulanmış temel hat)
│   ├── 3u_sso_earth_obs.json          # 3U Güneş-Eşzamanlı Dünya Gözlem (600 km, 97.8° SSO)
│   ├── iss_400km_high_drag.json       # 1U ISS Yüksek Sürükleme (408 km, 51.6°, 12°/s takla, ~10× drag)
│   └── fault_storm_stress.json        # 1U Ağır Arıza & Bozucu Fırtınası (10× dipol, 2× jiro bias, 35 μT)
├── src/                               # Birleşik Problem 1–5 Görev Modülleri Çekirdeği
│   ├── config_params.m                # Merkezi parametreler (varsayılan n = 6)
│   ├── sim_p1_attitude_dynamics.m     # Problem 1: Euler açıları (phi, theta, psi), açısal hızlar ve DCM A(k)
│   ├── sim_p2_quaternions.m           # Problem 2: Birim kuaterniyonlar (q1..q4) ve türevleri (q1_dot..q4_dot)
│   ├── sim_p3_mrp.m                   # Problem 3: Modified Rodrigues Parameters (p1, p2, p3)
│   ├── sim_p4_magnetic_field.m        # Problem 4: Eğik dipol modeliyle Dünya manyetik alanı H(t) ve H_o(t)
│   ├── sim_p5_magnetometer.m          # Problem 5: Gövde ekseninde 3 eksenli manyetometre ölçüm modeli
│   ├── verify_simulation.m            # Problem 1–5 matematiksel/fiziksel değişmezlik doğrulaması
│   └── plot_all_results.m             # 35 ayrı PNG + 5 özet MATLAB figürü üretici
├── adcs/                              # Tam 1U CubeSat ADCS Mühendislik Paketi
│   ├── adcs_config.m                  # Genişletilmiş uzay ortamı, sensör, MEKF, FDI & kontrol ayarları
│   ├── adcs_space_environment.m       # IGRF-13, silindirik tutulma, Güneş sensörü, MEMS jiroskop, bozucular
│   ├── adcs_static_estimators.m       # Statik yönelim kestirimi: TRIAD (ham/kalibreli) & QUEST (Davenport)
│   ├── adcs_mekf_estimator.m          # 9-durumlu MEKF (yönelim + jiroskop bias + çevrimiçi manyetometre bias)
│   ├── adcs_fdi_fault_tolerant.m      # 3 manyetometre arızası, NIS/kayan-pencere FDI ve arızaya dayanıklı MEKF
│   ├── adcs_active_control.m          # Kapalı çevrim RK4: Faz A B-Dot sönümleme + Faz B RW/MTQ Nadir kontrolü
│   ├── adcs_verify_suite.m            # Otomatik nicel ADCS doğrulama karne raporu (PASS/FAIL)
│   ├── adcs_plot_suite.m              # 5 adet 200 DPI mühendislik figürü (PNG) üretici
│   ├── adcs_animate_3d.m              # MATLAB Etkileşimli 3B Görev Kontrol Simülatörü (MP4 + GIF + 2× PNG)
│   └── export_3d_telemetry.m          # Doğrulanmış telemetri JSON + 2K Dünya doku dışa aktarıcısı
├── advanced_adcs/                     # Faz 3 İleri ADCS Mühendislik Modülleri
│   ├── adv_config.m                   # Yıldız İzleyici, USQUE, MPC/LQR, Simulink, SIL ve MC parametreleri
│   ├── adv_star_tracker.m             # -Z_B Zenit Yıldız İzleyici (Güneş/Dünya/Açısal Hız körlük kuralları)
│   ├── fsw_adcs_step.m                # Saf fonksiyonel, malloc-free, %#codegen uçuş yazılımı çekirdeği
│   ├── adv_ukf_vs_mekf.m              # Crassidis–Markley USQUE (UKF) vs 9-durumlu MEKF (Nominal & 95° Stres)
│   ├── adv_mpc_lqr_pd.m               # 120° çevik manevra: Kısıtlı QP-MPC vs LQR vs Kuaterniyon PD
│   ├── adv_monte_carlo.m              # 100-koşulu paralel (parfor) kapalı çevrim Monte Carlo kampanyası
│   ├── adv_verify_all.m               # Faz 3 otomatik nicel doğrulama karne raporu (PASS/FAIL)
│   └── adv_plot_suite.m               # 5 adet 200 DPI Faz 3 mühendislik figürü üretici
├── simulink/                          # Programatik Kapalı Çevrim Simulink Uçuş Modeli
│   ├── build_adcs_simulink.m          # 5 alt-sistemli Simulink modeli kurucu, kaydedici ve koşturucu
│   └── adcs_flight_sim.slx            # Kaydedilmiş 10 Hz kapalı çevrim Simulink uçuş modeli
├── embedded/                          # Gömülü ANSI C99 Kod Üretimi, SIL Doğrulaması & Canlı SIL Daemon
│   ├── run_codegen_and_sil.m          # MATLAB/Embedded Coder ANSI C99 kod üretimi, denetim ve 2000-adım SIL
│   ├── sil_harness.c                  # Yerel C99 (CLOCK_MONOTONIC) SIL test koşucusu
│   ├── fsw_sil_daemon.c               # 0-malloc kalıcı stdin/stdout ANSI C99 canlı SIL köprü daemonu
│   ├── fsw_sil_daemon                 # Derlenmiş yerel Apple Silicon C99 uçuş yazılımı ikilisi (-O2 -std=c99)
│   └── codegen/                       # Üretilen bağımsız, 0-malloc ANSI C99 uçuş yazılımı (14 dosya, 1757 LOC)
├── visualization/                     # Three.js 60 FPS WebGL 3B Görselleştirme & Canlı SIL Hattı
│   ├── data/                          # MATLAB tarafından üretilen ortak 3B veri ve 2K dokular
│   │   ├── mission_telemetry.json     # 541 kare (10 s adımlı, 0-5400 s) tüm 3 mod telemetrisi
│   │   ├── earth_texture.png          # 2048×1024 eşdikdörtgen uydu albedo + batimetri + kutup dokusu
│   │   └── earth_spec.png             # 2048×1024 okyanus yansıma (specular) maskesi
│   └── web/                           # Three.js / WebGL 60 FPS Canlı Fizik + ANSI C99 SIL & Görev Kontrolü
│       ├── package.json               # Yerel (çevrimdışı) Three.js bağımlılık tanımı
│       ├── server.mjs                 # Sıfır bağımlılıklı Node.js HTTP sunucusu + C99 SIL & /api/scenarios köprüsü
│       ├── live_physics.js            # Saf tarayıcı ES modülü: 6-DoF Cowell RK4 (J2/J3/J4/Drag/SRP), çift itki GNC, MEKF+FDI & C99 SIL
│       ├── launch_web_sim.sh          # Tek komutluk hızlı başlatıcı (chmod +x)
│       ├── index.html                 # Birleşik Görev Kontrol HUD + İtki Kokpiti + 4-Sekmeli Senaryo Oluşturucu
│       ├── style.css                  # NASA/SpaceX cam efektli (glassmorphic) koyu uzay ve kokpit teması
│       ├── spacecraft_models.js       # Ortak uçuş donanımı 1U/3U/6U PBR 3B geometri üreticisi
│       └── app.js                     # 60 FPS WebGL motoru, 1U/3U/6U mesh, GLSL itki alevi & canlı şekil değiştiren yörünge
├── models/                            # İndirilebilir 1U/3U/6U 3B uydu modelleri (gömülü PBR .glb + 1:1 CAD/3B yazıcı .stl)
│   ├── cubesat_1u.glb / .stl          # 1U Kutup LEO CubeSat (351 parça, 20,532 üçgen)
│   ├── cubesat_3u.glb / .stl          # 3U SSO Dünya Gözlem CubeSat (468 parça, 22,748 üçgen)
│   ├── cubesat_6u.glb / .stl          # 6U Çift-Optik CubeSat (711 parça, 34,318 üçgen)
│   ├── cubesat_models_showcase.png    # 4'lü stüdyo PBR vitrini (1U, 1U Cutaway, 3U, 6U)
│   └── gallery_{1u,3u,6u}_all_angles.png  # Yüksek çözünürlüklü 6 açılı mühendislik inceleme paftaları (tüm yüzler + kesit)
├── docs/                              # Faz 5/8 Akademik IEEE TAES/JGCD Makalesi & 16:9 Beamer Sunumu (LaTeX)
│   ├── build_docs.sh                  # Tek komutluk yeniden üretilebilir LaTeX derleyici (chmod +x, --all|--paper|--slides)
│   ├── references.bib                 # 37 adet hakemli havacılık, ADCS & astrodinamik BibTeX kaynağı (0 uyarı)
│   ├── paper/                         # Q1 IEEE Transactions (2 sütun, IEEEtran) teknik makale
│   │   ├── cubesat_adcs_ieee.tex      # 11 bölüm, 6 formal önerme/ispat, 3 algoritma, 20 figür, 8 booktabs tablosu
│   │   └── cubesat_adcs_ieee.pdf      # Derlenmiş 21 sayfalık IEEE makalesi (Letter, 11.0 MiB, 0 hata/overfull)
│   └── slides/                        # Hibrit Koyu/Açık Uzay Temalı 16:9 Konferans Sunumu (Beamer)
│       ├── cubesat_adcs_slides.tex    # 24 slaytlık 16:9 Beamer kaynağı (3 koyu vitrin + 21 beyaz teknik slayt)
│       └── cubesat_adcs_slides.pdf    # Derlenmiş 24 slaytlık 16:9 sunum PDF'i (10.3 MiB, 0 hata/uyarı)
└── results/
    ├── simulation_results.mat         # Problem 1–5 tam veri kümesi ve doğrulama raporu
    ├── adcs_suite_results.mat         # Tam ADCS Paketi veri kümesi ve doğrulama raporu
    ├── advanced_adcs_results.mat      # Faz 3 İleri ADCS veri kümesi (ST, USQUE, MPC, Simulink, SIL, MC)
    ├── orbital_gnc_results.mat        # Faz 7 6-DoF Yörünge GNC & Çift İtki doğrulama veri kümesi (4 görev)
    ├── figures/                       # Problem 1–5 figürleri (p1..p5 + summary/summary_01_p1..05_p5.png)
    ├── adcs_figures/                  # ADCS Mühendislik Paketi görselleri & videoları
    │   ├── adcs_01_space_environment.png
    │   ├── adcs_02_attitude_estimation_comparison.png
    │   ├── adcs_03_mekf_online_calibration.png
    │   ├── adcs_04_fdi_fault_tolerant.png
    │   ├── adcs_05_active_control.png
    │   ├── adcs_06_3d_snapshot.png
    │   ├── adcs_07_3d_control_eclipse.png
    │   ├── adcs_3d_animation.gif
    │   └── adcs_3d_mission.mp4
    └── advanced_figures/              # Faz 3 İleri ADCS 200 DPI mühendislik figürleri & Simulink şeması
        ├── adv_01_star_tracker_fusion.png
        ├── adv_02_ukf_vs_mekf.png
        ├── adv_03_mpc_lqr_pd_slew.png
        ├── adv_04a_simulink_diagram.png
        ├── adv_04_simulink_and_sil.png
        └── adv_05_monte_carlo_100.png
    └── scenarios/                     # Faz 6 izole senaryo sonuçları (temel .mat dosyaları korunur)
        ├── default_1u_leo_512km/      # scenario_results.mat + adcs_figures/adcs_01..05.png
        ├── 3u_sso_earth_obs/          # scenario_results.mat + adcs_figures/adcs_01..05.png
        ├── iss_400km_high_drag/       # scenario_results.mat + adcs_figures/adcs_01..05.png
        └── scenario_comparison.png    # 2×2 çoklu senaryo mühendislik karşılaştırma figürü (200 DPI)
    └── orbital_figures/               # Faz 7 6-DoF Yörünge & İtki GNC 200 DPI figürleri & WebGL 2K ekran görüntüleri
        ├── orb_01_hohmann_transfer.png
        ├── orb_02_deorbit_reentry.png
        ├── orb_03_plane_change_j2_sso.png
        ├── orb_04_electric_spiral_drag.png
        ├── orb_05_6dof_coupling_summary.png
        ├── webgl_01_hohmann_burn.png  # Canlı 6-DoF WebGL + C99 SIL Kimyasal Hohmann ateşlemesi (2880×1800)
        ├── webgl_02_ion_spiral.png    # Canlı 6-DoF WebGL + C99 SIL Elektrik İyon spirali (2880×1800)
        ├── threejs_p1_5_replay_demo.gif # README en üst banner: 5400 s Problem 1–5 Three.js MATLAB REPLAY GIF
        ├── threejs_p1_5_replay_demo.mp4 # 5400 s Problem 1–5 Three.js MATLAB REPLAY HD video (1280×800, H.264)
        ├── threejs_6dof_demo.gif      # README 6-DoF canlı itki Three.js demo animasyonu (860×538)
        └── threejs_6dof_demo.mp4      # Tam çözünürlüklü 6-DoF Three.js demo video kaydı (1280×800, H.264)
```

---

## Çalıştırma

MATLAB (R2022b+, `igrfmagm` için Aerospace Toolbox ve `chi2inv` için Statistics and Machine Learning Toolbox) içinde proje klasörüne geçip aşağıdaki komutları çalıştırın:

```matlab
% 1) Temel Problem 1–5 simülasyonu, değişmezlik doğrulaması ve 40 grafik:
main_simulation

% 2) Tam 1U CubeSat ADCS Mühendislik Paketi (Problem 1–5 verisini otomatik yükler veya üretir):
main_adcs_suite

% 3) MATLAB Etkileşimli 3B Görev Kontrol Simülatörünü doğrudan aç (~3 s, medya yeniden üretmeden):
launch_3d_simulator

% 4) Three.js 60 FPS WebGL simülatörü için doğrulanmış telemetri JSON + 2K Dünya dokularını dışa aktar:
addpath('adcs'); export_3d_telemetry

% 5) Faz 3 İleri ADCS Paketi (Yıldız İzleyici, USQUE, MPC, Simulink, ANSI C99 SIL, 100× Monte Carlo):
main_advanced_adcs

% 6) Faz 6 Birleşik Parametrik Senaryo Motoru (herhangi bir scenarios/<id>.json dosyası ile tam simülasyon):
res_3u = run_scenario('3u_sso_earth_obs');
cmp    = compare_scenarios({'default_1u_leo_512km', '3u_sso_earth_obs', 'iss_400km_high_drag'});

% 7) Faz 7 6-DoF Yörünge Mekaniği, Çift İtki & 4 Otonom Görev Doğrulama Paketi (10/10 PASS + 5 PNG):
main_orbital_gnc
```

### Etkileşimli 60 FPS Three.js WebGL Simülatörü (Tarayıcı)

Harici CDN gerektirmeden %100 yerel çalışan 60 FPS WebGL görev kontrol simülatörünü başlatmak için terminalde proje klasöründen (ilk klonlamada bir kez `npm install` ile yerel `three` paketini kurun):

```bash
# İlk klonlamada yerel Three.js bağımlılığını kur:
cd visualization/web && npm install && cd ../..

# Tek komutluk başlatıcı (sunucuyu başlatır ve tarayıcıyı açar):
./visualization/web/launch_web_sim.sh

# veya yalnızca yerel Node.js sunucusunu başlatıp tarayıcıda http://localhost:8765 adresini açın:
node visualization/web/server.mjs
```

### Akademik IEEE Makalesi & 16:9 Beamer Sunumu (LaTeX)

```bash
# Hem 21 sayfalık IEEE makalesini hem 24 slaytlık 16:9 Beamer sunumunu tek komutla derle:
./docs/build_docs.sh

# Yalnızca makaleyi veya yalnızca sunumu derlemek için:
./docs/build_docs.sh --paper
./docs/build_docs.sh --slides

# Derlenen PDF çıktılarını aç:
open docs/paper/cubesat_adcs_ieee.pdf
open docs/slides/cubesat_adcs_slides.pdf
```

Farklı bir öğrenci sıra numarası `n` ile çalıştırmak için `main_simulation.m` içindeki `n_student` satırını değiştirip önce `main_simulation`, ardından `main_adcs_suite` çalıştırabilirsiniz:

```matlab
n_student = 6; % Varsayılan en kararlı yörünge (n = 1..15 taraması sonucu)
```

---

## Öğrenci Sıra Numarası Seçimi (`n = 6`)

`n = 1..15` aralığında yapılan parametrik tarama sonucunda **`n = 6`** seçilmiştir:

* **Gimbal Lock (Yunuslama Tekilliği) Payı:** $\max|\theta| = 55.59^\circ$ ($\min|\cos\theta| = 0.5650$) — tüm taranan `n` değerleri içinde $\pm 90^\circ$ tekilliğinden en uzak, en kararlı yörünge.
* **Sürekli MRP Davranışı:** $\min(1 + q_1) = 0.5560 > 0.5$ — gölge küme sıçramasına (shadow-set switch) gerek kalmadan tamamen sürekli ve yumuşak MRP eğrileri.
* **Yörünge Tutarlılığı:** $i = 83.0^\circ$, irtifa $h = 512\text{ km}$ ($r_0 = 6890.14\text{ km}$), Kepler yörünge hızı $\omega_0 = 0.001104\text{ rad/s}$ (Problem 1'deki $\omega_{\text{orbit}} = 0.0011\text{ rad/s}$ ile %0.36 uyum).

---

## Matematiksel Tutarlılık Düzeltmeleri (Problem 1–5 Başlangıç Tanımları Baskı/Notasyon Farkları)

Projede tüm görev modüllerinin birbiriyle makine hassasiyetinde tutarlı çalışması için başlangıç problem tanımlarındaki şu notasyon/baskı farkları düzeltilmiştir:

1. **Problem 1 (Yönelim Dinamiği):**
   * Atalet momentleri $J_x = 2.1\times 10^{-3},\; J_y = 2.0\times 10^{-3},\; J_z = 1.9\times 10^{-3}$ fiziksel olarak $\text{kg}\cdot\text{m}^2$ birimindedir (başlangıç metninde $m^4$ olarak basılmıştır).
   * Farklı `n` değerlerinde $\theta \to \pm 90^\circ$ yakınında sayısal patlamayı önlemek için `cos_theta_min = 1e-6` tekillik koruması eklenmiştir (`n = 6` için 0 kez tetiklenir).
2. **Problem 2 (Kuaterniyon Gösterimi):**
   * 3-2-1 (ZYX) Euler → skaler-ilk kuaterniyon ($q = q_1 + q_2 i + q_3 j + q_4 k$) dönüşümünde $q_4$ terimi birim norm ($\|q\| = 1$) ve $A(q) = A(\phi, \theta, \psi)$ eşitliği için $q_4 = \cos\frac{\phi}{2}\cos\frac{\theta}{2}\sin\frac{\psi}{2} - \sin\frac{\phi}{2}\sin\frac{\theta}{2}\cos\frac{\psi}{2}$ olarak uygulanmıştır (başlangıç metninde ikinci terimde `+` baskı hatası vardır).
   * Kuaterniyon türevleri ($\dot{q}$) Problem 1'deki Euler kinematiğiyle birebir örtüşen gövde-yörünge bağıl açısal hızı $\boldsymbol{\omega}_{b/o} = [\omega_x,\; \omega_y + \omega_o\cos\phi,\; \omega_z - \omega_o\sin\phi]^T$ ile hesaplanmıştır; böylece $\dot{q}(t) \equiv \frac{dq}{dt}$ tutarlılığı sağlanır.
3. **Problem 3 (MRP Gösterimi):**
   * Başlangıç tanımında MRP formülü skaler-son notasyona göre $p_i = q_i / (1 + q_4)$ yazılmıştır. Problem 2'de skaler bileşen $q_1$ olduğundan tutarlı eşleştirme $p_1 = q_2/(1+q_1),\; p_2 = q_3/(1+q_1),\; p_3 = q_4/(1+q_1)$ şeklinde uygulanmıştır; böylece $A_{\text{MRP}}(\mathbf{p}) = A_{\text{Euler}}(\phi, \theta, \psi)$ sağlanır.
   * Genel `n` değerleri için $1 + q_1 < 10^{-6}$ durumunda otomatik gölge küme geçişi (shadow-set switch) mevcuttur (`n = 6` için 0 kez tetiklenir).
4. **Problem 4 (Eğik Dipol Manyetik Alan):**
   * Eğik dipol modelinde $H_3(t)$ bileşeninin ikinci terimi, fiziksel birim dipol ekseni değişmezliği $(H_1/B_0)^2 + (H_2/B_0)^2 + (H_3/(2B_0))^2 \equiv 1$ koşulunu sağlayacak şekilde $+\cos(\omega_0 t)\sin(\varepsilon)\sin(\omega_e t)$ olarak düzeltilmiştir (başlangıç metninde `- 2 sin(w0*t) sin(eps) sin(we*t)` baskı hatası vardır).

---

## Tam 1U CubeSat ADCS Mühendislik Paketi Mimarisi (`adcs/`)

1. **Uzay Ortamı & Çoklu Sensör (`adcs_space_environment.m`):**
   * Dairesel LEO kinematiği (ECI/ECEF/Jeodezik), 10 s ızgarada değerlendirilip 0.1 s'ye kübik spline ile enterpole edilen gerçek **IGRF-13 (2024.5)** jeomanyetik alanı (Problem 4 eğik dipolü ile doğrudan karşılaştırma).
   * Silindirik Dünya gölgesi (tutulma) modeli, $\sigma = 0.5^\circ$ Dijital Güneş Sensörü (tutulmada kör / `NaN`), sürüklenen biaslı MEMS 3 eksenli jiroskop ve 4 gerçekçi bozucu tork (yerçekimi gradyanı, aerodinamik sürükleme, tutulma geçitli SRP, artık manyetik dipol).
2. **Statik Yönelim Kestirimi (`adcs_static_estimators.m`):**
   * Kalibresiz (ham biaslı) ve bias-düzeltmeli **TRIAD** ile tam $4\times 4$ Davenport $K$-matrisi özvektör tabanlı **QUEST** kestiricisi. Tutulma sırasında tek vektör gözlenemezliği nedeniyle `NaN` maskelemesi uygulanır; ayrıca $t \approx 5308\text{ s}$ civarında Güneş–manyetik alan açısının $11.20^\circ$'ye düşmesiyle oluşan geometrik hassasiyet kaybı (GDOP, tam 2-vektör Fisher Cramér–Rao alt sınırı $5.578^\circ$) nicel olarak ortaya konur.
3. **9-Durumlu Çarpımsal Genişletilmiş Kalman Filtresi (`adcs_mekf_estimator.m`):**
   * Hata durumu $\delta\mathbf{x} = [\delta\boldsymbol{\theta};\; \delta\mathbf{b}_g;\; \delta\mathbf{b}_m]^T$: $26.9^\circ$ başlangıç hatası ve sıfır bias başlangıcından (`[0,0,0]`) başlayarak yönelimi, MEMS jiroskop biasını ve Problem 5 manyetometre biasını (`[3, 5, 6] μT`) çevrimiçi olarak kalibre eder; Joseph-formu kovaryans güncellemesiyle hem **35.7 dakikalık tutulma** hem de **Güneş–B eşdoğrusallık GDOP bölgesi** boyunca kesintisiz ve $< 1^\circ$ doğrulukla çalışır.
4. **Arıza Tespit, İzolasyon ve Arızaya Dayanıklı MEKF (`adcs_fdi_fault_tolerant.m`):**
   * Problem 5 manyetometresine 3 gerçekçi arıza enjekte edilir: **F1** (`1200–1600 s`, X ekseni $+25\;\mu\text{T}$ ani bias sıçraması), **F2** (`2400–2800 s`, tutulma içinde Y ekseni donmuş/takılı sensör), **F3** (`4200–4600 s`, Z ekseni $\sigma = 25\;\mu\text{T}$ gürültü patlaması).
   * 3-DoF $\chi^2$ NIS, eksen bazlı normalize yenilik $|z_i|$, 2 s kayan pencere varyansı ve ham standart sapma donma algılayıcısı ile arızalı ekseni milisaniyeler–saniye altında izole eder ve uyarlanabilir ölçüm kovaryansı ($R_{\text{eff}} = 10^6 R_m$) ile korumasız MEKF'e kıyasla arıza penceresi yönelim hatasını **58.7 kat** azaltır.
5. **Kapalı Çevrim Aktif ADCS Kontrolü (`adcs_active_control.m`):**
   * Tam RK4 entegrasyonu (`dt = 0.1 s`), canlı çevresel bozucu torklar, kesin 3B LVLH kinematiği ve eşlenmiş katı gövde + 3 eksenli Reaksiyon Tekerleği (RW) + Manyetorker (MTQ) dinamiği.
   * **Faz A (`0–2200 s`):** Roket ayrılması sonrası $6.41^\circ/\text{s}$ takla hızından Avanzini–Giulietti kararlı kazanç sınırlı pasif **B-Dot** manyetorker sönümleme ($0.105^\circ/\text{s}$'ye düşüş).
   * **Faz B (`2200–5400 s`):** Kuaterniyon PD + jiroskopik dekuplajlı 3 eksenli RW Nadir yönlendirme + Lyapunov-pasif sürekli MTQ momentum boşaltımı ($36.5\text{ s}$ yerleşme, $0.0029^\circ$ kararlı durum RMS hatası).
6. **Görselleştirme & 3B Görev Kontrol Simülatörü (`adcs_plot_suite.m`, `adcs_animate_3d.m`, `launch_3d_simulator.m`):**
   * **5 Mühendislik Figürü (`adcs_plot_suite.m`):** Uzay ortamı, statik kestiriciler, çevrimiçi MEKF kalibrasyonu, FDI arıza dayanımı ve kapalı çevrim kontrol için 5 adet 200 DPI PNG grafik.
   * **Etkileşimli 3B CubeSat Görev Kontrol Simülatörü (`adcs_animate_3d.m` & `launch_3d_simulator.m`):** STK / NASA GMAT estetiğinde koyu uzay temalı, 3B yıldız alanlı, çift panelli ve canlı alt telemetri şeritli tam simülatör:
     - **Sol 3B Panel (Yörünge Çerçevesi — Ayrıntılı 1U CubeSat):** Fırçalanmış alüminyum köşe rayları, altın MLI termal kaplama, gümüş hücre ızgaralı açılır güneş panelleri, `+Z_B` nadir optik teleskop ve yarı saydam camgöbeği FOV konisi, 3 minyatür reaksiyon tekerleği diski, `+X_B` Güneş sensörü ve 4 UHF anten. **Mode 1 (Problem 1 + MEKF Tracking):** Zümrüt yeşili MEKF kestirim kafesi, `B_orb` / `Sun` vektörleri (tutulmada `ECLIPSE — SUN SENSOR BLIND` rozeti) ve sönümlenen `+Z_B` izi. **Mode 2 (Active Control: B-Dot → Nadir):** Sabit camgöbeği hedef Nadir referans kafesi, canlı açısal hız ($\boldsymbol{\omega}_{bi}$) ve manyetorker dipolü ($\mathbf{m}_{\text{MTQ}}$) vektörleri ve `PHASE A: B-DOT DETUMBLING` / `PHASE B: NADIR POINTING` durum rozeti.
     - **Sağ 3B Panel (ECI — Dönen Dokulu 3B Dünya & LEO):** MATLAB `topo.mat` topografyasıyla kıta/okyanus/kutup buzullu ve GMST ile dönen 3B Dünya, fiziksel gündüz/gece terminatörü + alacakaranlık kuşağı, atmosferik hale (`1.035 R_E`), eş-dönen 8 adet eğik jeomanyetik dipol alan çizgisi (`L = 1.85`, `11.7°`), 3B silindirik Dünya umbra gölge konisi, güneşli/tutulma LEO yörünge halkası ve canlı nadir tarama izi (swath).
     - **Senkronize Alt Telemetri & Etkileşimli Kontroller:** Hareketli zaman imleçli canlı grafikler (Mode 1: MEKF 3B hata + çevrimiçi manyetometre biası; Mode 2: $\|\boldsymbol{\omega}_{bi}\|$ + Nadir hatası `< 0.1°` hedefi). Etkileşimli pencerede `[Play/Pause]`, zaman kaydırıcısı (`0–5400 s`), hız seçici (`1x`, `2x`, `5x`, `10x`), mod geçişi (`Mode 1` / `Mode 2`), kamera ön ayarları (`Isometric`, `Nadir View`, `Side View`, `Polar Orbit`) ve 3B fare ile serbest döndürme (`launch_3d_simulator` ile ~3 saniyede doğrudan açılır).
     - **Medya Çıktıları (`export_media = true`):** `adcs_3d_mission.mp4` (`240 kare`, `24 fps`, `10.0 s`, `1440×780`, çift-mod HD video), `adcs_3d_animation.gif` (`120 kare`, `1440×780`, Mode 1 tam yörünge), `adcs_06_3d_snapshot.png` (`200 DPI`, Mode 1 güneşli yakınsanmış anlık görüntü) ve `adcs_07_3d_control_eclipse.png` (`200 DPI`, Mode 2 Faz B Nadir + tutulma gölge konisi anlık görüntüsü).

---

## Three.js 60 FPS WebGL 3B Görselleştirme Hattı (`visualization/`)

Doğrulanmış MATLAB ADCS simülasyon çıktıları, aynı fiziksel yönelim kuaterniyonlarını ve yörünge kinematiğini paylaşan tarayıcı tabanlı **Three.js / WebGL** 60 FPS gerçek zamanlı etkileşimli görev kontrol simülatörüne aktarılır.

### 1. Ortak Telemetri & 2K Dünya Doku Dışa Aktarıcısı (`adcs/export_3d_telemetry.m`)

* `results/simulation_results.mat` ve `results/adcs_suite_results.mat` dosyalarından `stride = 100` (`Δt = 10.0 s`, `541` örnek, `0–5400 s`, tam `t = 2200 s` geçiş noktası dahil) ile `visualization/data/mission_telemetry.json` dosyasını üretir (`0 NaN/Inf`, tüm kuaterniyon birim norm hatası `< 3.4e-16`).
* Tüm üç görev modunu eksiksiz içerir: `mode1_mekf` (`q_true`, `q_mekf`, 3B hata, $\hat{\mathbf{b}}_m$), `mode2_ctrl` (`phase`, `q_ctrl`, $\boldsymbol{\omega}_{bi}$, nadir hatası, $\mathbf{m}_{\text{MTQ}}$, $\mathbf{h}_{\text{RW}}$) ve `mode3_fdi` (korumasız vs. FDI-MEKF hatası, NIS, gerçek/tespit edilen arıza maskeleri).
* MATLAB yerleşik `topo.mat` topografyasını `-180°..+180°E` / `+90°N` üstte olacak şekilde `2048×1024` çözünürlüğe yükselterek `visualization/data/earth_texture.png` (uydu albedo + batimetri + kutup buzulları) ve `visualization/data/earth_spec.png` (okyanus `255` / kara `25` yansıma maskesi) dokularını oluşturur.

### 2. Three.js 60 FPS Etkileşimli WebGL Görev Kontrol Simülatörü (`visualization/web/`)

* **%100 Çevrimdışı 60 FPS Çift-Makaslı WebGL Motoru (`app.js`, `server.mjs`):** Yerel `three` paketi ve sıfır bağımlılıklı Node.js sunucusuyla (`http://localhost:8765`, `./visualization/web/launch_web_sim.sh`) tek bir WebGL tuvali üzerinde varsayılan **Split View** (Sol: bağımsız `OrbitControls`'lu Yörünge Çerçevesi 1U CubeSat + dönen Dünya ufku; Sağ: özel GLSL gündüz/gece terminatörlü + okyanus specular yansımalı + Fresnel atmosfer haleli ECI Dünya, umbra silindiri, `11.7°` dipol çizgileri ve canlı ECI CubeSat) ve `[Split | CubeSat | Earth]` görünüm modları sunar.
* **Yumuşak 60 FPS Kuaterniyon SLERP & 3 Canlı Görev Modu:** `new THREE.Quaternion(q2, q3, q4, q1)` ile 541 telemetri örneği arasında kesintisiz enterpolasyon yaparak **M1 (MEKF Tracking)**, **M2 (Active Control: B-Dot → RW Nadir + canlı 3 eksenli RW momentum çubukları)** ve **M3 (FDI Faults: F1/F2/F3 alarm şeritleri, korumasız hayalet kafes ve X/Y/Z eksen izolasyon rozetleri)** modlarını canlı çalıştırır.
* **NASA/SpaceX Görev Kontrol HUD'ı:** Canlı görev saati (`MET`), `SUNLIT` / `ECLIPSE` durum hapı, açılır-kapanır 6 katman anahtarı (`Dipole Field Lines`, `Earth Shadow Umbra`, `Nadir FOV Cone`, `Reference Wireframe`, `Telemetry Vectors`, `Auto-Orbit Camera`), tıklayarak zamana atlanabilen 2 adet High-DPI telemetri grafiği, `Play/Pause` (`Space`), `1×–150×` hız seçici (varsayılan `60×`) ve görev yer imleri (`Start`, `F1 Bias`, `Switch 2200s`, `Eclipse + F2`, `F3 Noise`).

---

## Doğrulama Sonuçları (`n = 6`, MATLAB R2022b, `checkcode`: 0 Uyarı)

### A. Temel Problem 1–5 Değişmezlik Doğrulaması (`verify_simulation.m`)

| Modül | Kontrol Edilen Metrik | Ölçülen Değer | Durum |
| :--- | :--- | :--- | :---: |
| **P1** | $\max\|A^T A - I\|_F$ (DCM dikliği) | `6.453e-16` | PASS |
| **P1** | $\max|\det(A) - 1|$ (sağ-el dönüşüm) | `4.441e-16` | PASS |
| **P1** | $\max|\theta|$ / tekillik koruması | `55.59°` / `0` tetikleme | PASS |
| **P2** | $\max|\|q\| - 1|$ (birim kuaterniyon) | `3.331e-16` | PASS |
| **P2** | $\max|q \cdot \dot{q}|$ (diklik) | `2.575e-19` | PASS |
| **P2** | $\max\|A_{\text{Euler}} - A_q\|_F$ | `9.830e-16` | PASS |
| **P2** | $\max\|dq/dt - \dot{q}\|$ (kinematik uyum) | `1.132e-07` | PASS |
| **P3** | $\max\|A_{\text{Euler}} - A_{\text{MRP}}\|_F$ | `1.273e-15` | PASS |
| **P4** | Dipol eksen değişmezi hatası | `8.882e-16` | PASS |
| **P4** | $\max|\|H_o\| - 1|$ (birim doğrultu kosinüsü) | `3.331e-16` | PASS |
| **P4** | Dünya manyetik alanı $\|H\|$ aralığı | `24.28 – 46.77 μT` | PASS |
| **P5** | İdeal gövde norm koruması (DC / $\mu\text{T}$) | `4.441e-16` / `2.132e-14` | PASS |
| **P5** | Örneklem bias (DC, hedef `[0.04, 0.06, 0.08]`) | `[0.0400, 0.0600, 0.0800]` | PASS |
| **P5** | Örneklem $\sigma$ (DC, hedef `0.008`) | `[0.00802, 0.00801, 0.00800]` | PASS |
| **P5** | Örneklem bias ($\mu\text{T}$, hedef `[3, 5, 6]`) | `[2.999, 4.994, 6.008]` | PASS |
| **P5** | Örneklem $\sigma$ ($\mu\text{T}$, hedef `1.66`) | `[1.659, 1.655, 1.661]` | PASS |

### B. Tam ADCS Mühendislik Paketi Nicel Doğrulaması (`adcs_verify_suite.m`)

| Modül | Kontrol Edilen Metrik | Hedef / Kriter | Ölçülen Değer | Durum |
| :--- | :--- | :--- | :--- | :---: |
| **Uzay Ortamı** | Dünya tutulma (eclipse) süresi | `500 – 3000 s` | `2141.0 s` (%39.6 yörünge) | PASS |
| **Uzay Ortamı** | IGRF-13 $\|B\|$ aralığı & Dipol farkı | Sonlu, `20 – 60 μT` | `20.20 – 47.78 μT` (RMSE `6.13 μT`, ort. açı `9.32°`) | PASS |
| **Uzay Ortamı** | Tepe bozucu torklar (Toplam / GG / Aero / SRP / Res) | Sonlu | `7.44e-9` (`3.63e-10` / `3.56e-9` / `6.88e-10` / `4.58e-9`) N·m | PASS |
| **Statik** | TRIAD (ham biaslı) RMS | Referans | `17.888°` (güneşli) | — |
| **Statik** | Tüm güneşli RMS (Fisher CRLB = `5.578°`, $\min\alpha=11.20^\circ$) | `QUEST < TRIAD` | TRIAD `5.667°`, QUEST `5.666°` | PASS |
| **Statik** | İyi koşullu güneşli RMS ($\alpha \ge 20^\circ$, %93.7) | `< 5.0°` & `Q < T` | TRIAD `4.340°`, QUEST `4.339°` | PASS |
| **Statik** | Güneşli medyan hata & tutulma `NaN` maskesi | `< 5.0°` & `NaN` | TRIAD `2.510°`, QUEST `2.507°` (Tutulma: %100 `NaN`) | PASS |
| **9-Durumlu MEKF** | Kararlı durum 3B RMS (`t >= 600 s`, güneşli) | `< 1.0°` | `0.604°` (güneşli: `0.422°`) | PASS |
| **9-Durumlu MEKF** | Tutulma (eclipse) 3B RMS | `< 2.0°` | `0.773°` | PASS |
| **9-Durumlu MEKF** | Çevrimiçi manyetometre biası $\hat{\mathbf{b}}_m$ (hedef `[3, 5, 6] μT`) | Maks. hata `< 0.5 μT` | `[3.005, 5.002, 5.977] μT` (maks. hata `0.023 μT`) | PASS |
| **9-Durumlu MEKF** | Çevrimiçi jiroskop biası maks. hatası | `< 1.0e-4 rad/s` | `6.90e-06 rad/s` | PASS |
| **9-Durumlu MEKF** | Kuaterniyon birim norm hatası | `< 1.0e-10` | `4.44e-16` | PASS |
| **FDI-MEKF** | Arıza tespit gecikmeleri (F1 / F2 / F3) | Her biri `< 10.0 s` | `[0.00, 0.90, 0.10] s` | PASS |
| **FDI-MEKF** | Doğru Tespit (TPR) / Yanlış Alarm (FPR) / İzolasyon | `> 85%` / `< 5%` | `99.92%` / `0.34%` / `99.92%` | PASS |
| **FDI-MEKF** | Arıza penceresi 3B RMS (Korumasız → FDI-MEKF) | `< 0.5x` & `< 2.5°` | `28.189°` → `0.480°` (**58.7x** iyileşme; maks `46.58°` → `1.86°`) | PASS |
| **Aktif Kontrol** | Faz A B-Dot takla sönümleme (`0–2200 s`) | `> 6°/s` → `< 0.5°/s` | `6.406°/s` → `0.105°/s` | PASS |
| **Aktif Kontrol** | Faz B Nadir yönlendirme (`t >= 3000 s` RMS & yerleşme) | `< 0.5°` | `0.0029°` (1° yerleşme: `36.5 s`) | PASS |
| **Aktif Kontrol** | Eyleyici sınırları ($\max|h_{\text{rw}}|$, $\max|m_{\text{mtq}}|$, $\max|T_{\text{rw}}|$) | `<= 15 mNms`, `<= 0.20 Am²`, `<= 1.0 mNm` | `0.081 mN·m·s` / `0.0150 A·m²` / `0.0641 mN·m` | PASS |

### C. 3B Görselleştirme & Telemetri Hattı Kalite Doğrulaması (QA)

| Bileşen | Kontrol Edilen Çıktı / Metrik | Ölçülen Değer | Durum |
| :--- | :--- | :--- | :---: |
| **Telemetri & Doku** | `mission_telemetry.json` (`adcs/export_3d_telemetry.m`) | `578.1 KB`, `541` kare (`0–5400 s`), 3 mod, `0 NaN`, `checkcode: 0` | PASS |
| **Telemetri & Doku** | `earth_texture.png` & `earth_spec.png` | `2048×1024` (`1.09 MiB` / `23.0 KB`), doğru kıta yönelimi | PASS |
| **Three.js WebGL** | Canlı Chrome/Playwright QA (`http://localhost:8765`, `1440×900`) | `60 FPS` Metal WebGL, `0` konsol hatası/uyarısı, `0` başarısız/404 ağ isteği, 3 mod + Split/CubeSat/Earth + HUD tam | PASS |

---

## Faz 3: İleri 1U CubeSat ADCS Mühendislik Paketi (`advanced_adcs/`, `simulink/`, `embedded/`)

Faz 3, uçuşa hazır uydu yönelim mühendisliği standartlarını doğrulayan 5 ileri düzey alt sistemi tek bir otomatik doğrulama hattı (`main_advanced_adcs.m`) altında birleştirir:

1. **$-Z_B$ Zenit Yıldız İzleyici & Körlük Modeli (`adv_star_tracker.m`):** $\sigma_{xy} = 10''$, $\sigma_z = 50''$ (`2 Hz`) hassasiyetinde kuaterniyon ölçümü ile fiziksel Güneş ($30^\circ$), Dünya ufku ($67.8^\circ + 25^\circ = 92.8^\circ$) ve yüksek açısal hız ($> 1.5^\circ/\text{s}$) körlük (KOZ) kuralları. Yıldız izleyici kilitlendiğinde 3B kestirim doğruluğu **26.2 yay-saniyesine (`0.0073°`)** iner.
2. **Crassidis–Markley USQUE (UKF) vs. 9-Durumlu MEKF (`adv_ukf_vs_mekf.m`):** 19 sigma noktalı, Genelleştirilmiş Rodrigues Parametreli (GRP) 9-durumlu USQUE ile 9-durumlu MEKF'in hem nominal (`26.9°` başlangıç, `5400 s` tam yörünge + tutulma + yıldız izleyici) hem de büyük doğrusal-dışı hata stres (`95°` başlangıç, `1800 s`) senaryolarında birebir karşılaştırması. `95°` stres testinde USQUE, doğrusallaştırılmış MEKF'e göre **5.5× daha hızlı yakınsar** (`254.8 s` vs `1406.7 s`) ve **8.2× daha düşük RMS hata** (`1.84°` vs `15.07°`) üretir; her iki filtre de 3-DoF NEES tutarlılığını (`2.74` / `2.85`, ideal `3.0`) korur.
3. **120° Çevik Manevra — Kısıtlı QP-MPC vs. LQR vs. Kuaterniyon PD (`adv_mpc_lqr_pd.m`):** `quadprog` tabanlı sıkıştırılmış dışbükey QP-MPC (`P = 20, M = 6`, DARE terminal maliyeti, jeodezik dönme vektörü), tam 3B doğrusal-dışı RK4 uydu+RW tesisi üzerinde hem eyleyici tork/momentum sınırlarını (`|T_rw| <= 1.0 mN·m`, `|h_rw| <= 15 mN·m·s`) hem de Yıldız İzleyici kilidini koruyan **sert açısal hız sınırını (`|ω_i| <= 2.5°/s`)** `%0.00` ihlal (`2.495°/s` tepe) ve `30.4 s` yerleşme ile sağlarken, kısıtsız PD (`4.88°/s`, `%7.2` ihlal) ve LQR (`48.71°/s`, `%2.4` ihlal) hız sınırını aşar.
4. **Programatik Simulink Uçuş Modeli & `malloc`-Free ANSI C99 SIL (`build_adcs_simulink.m`, `fsw_adcs_step.m`, `run_codegen_and_sil.m`):**
   * 5 renk kodlu alt sistemden (`Space_Environment`, `Sensor_Suite`, Atomik `10 Hz` `Flight_Software_ADCS`, `Actuators`, RK4 `Spacecraft_Dynamics`) oluşan `simulink/adcs_flight_sim.slx` modeli, tek kaynak `fsw_adcs_step.m` çekirdeğini doğrudan koşturur (`0.373°/s` B-dot, `0.0174°` Nadir SS, `32.9"` ST kestirim).
   * MATLAB/Embedded Coder ile `%#codegen` çekirdekten üretilen bağımsız **ANSI C99** uçuş yazılımı (`embedded/codegen/`, `14` dosya, `1757` LOC, **`0` dinamik bellek/malloc**, `1912 B` sabit RAM), `cc -O2 -std=c99` ile derlenip 2000 kapalı çevrim adımda MATLAB referansıyla bit düzeyinde (`5.12e-13` maks fark, kuaterniyon `2.22e-16`) ve **`1.48 μs/adım`** (`29.4×` hızlanma, `100 ms` 10 Hz bütçesinin yalnızca `%0.0015`'i) gerçek zamanlı performansla doğrulanır.
5. **100-Koşulu Paralel Kapalı Çevrim Monte Carlo Kampanyası (`adv_monte_carlo.m`):** 10 paralel işçi (`parfor`) üzerinde rastgele 3B başlangıç yönelimi ($SO(3)$), $3\text{–}10^\circ/\text{s}$ takla hızı, $\pm 15\%$ köşegen / $\pm 5\%$ çapraz atalet tensörü sapması, $\pm 30\%$ sensör bias/gürültü saçılımı ve rastgele eksen/zamanlı $+25\;\mu\text{T}$ arıza enjeksiyonu altında **%100.0 (100/100) görev başarısı** ve sıfır reaksiyon tekerleği doyumu.

### D. Faz 3 İleri ADCS Mühendislik Doğrulama Karnesi (`adv_verify_all.m`, `checkcode`: 0 Uyarı / 11 Dosya)

| Modül | Kontrol Edilen Metrik | Hedef / Kriter | Ölçülen Değer | Durum |
| :--- | :--- | :--- | :--- | :---: |
| **Yıldız İzleyici** | Kullanılabilirlik & Körlük Dağılımı (`-Z_B`, `2 Hz`) | `%10 – %99`, aktif KOZ | `%14.1` (Dünya `%85.9`, KOZ `92.8°`; Güneş `%0.0`; Hız `%0.0`) | PASS |
| **Yıldız İzleyici** | Füzyonlu Kestirim Doğruluğu & Birim Norm | `< 0.1°`, `< 1e-10` | `0.0073°` (**26.2"**), norm hatası `2.22e-16` | PASS |
| **USQUE vs MEKF** | Nominal ST RMS & Çevrimiçi $b_m$ Hatası | `< 0.1°` & `< 0.5 μT` | MEKF `26.2"` / UKF `26.2"`, maks $b_m$ hatası `0.009 μT` | PASS |
| **USQUE vs MEKF** | `95°` Stres Yakınsama (`< 2°`) & RMS / Son Hata | UKF üstünlüğü | UKF `254.8 s` (`1.84°` / `0.156°`) vs MEKF `1406.7 s` (`15.07°` / `1.088°`) | PASS |
| **USQUE vs MEKF** | 3-DoF NEES Tutarlılığı & CPU Maliyeti | NEES $\approx 3.0$ | NEES: UKF `2.74` / MEKF `2.85` \| CPU: `0.082` vs `0.027 ms/adım` (`3.04×`) | PASS |
| **120° Manevra** | Sert Hız Kısıtı (`|ω_i| <= 2.5°/s`) & İhlal | MPC `<= 2.55°/s`, `< 1%` | **MPC `2.495°/s` (`%0.00`)** vs PD `4.875°/s` (`%7.2`) & LQR `48.71°/s` (`%2.4`) | PASS |
| **120° Manevra** | Yerleşme (`1° / 0.1°`), Son Hata & Eyleyici Sınırı | `< 0.1°`, `<= 1.0 mN·m` | MPC `30.4 / 31.2 s` (`0.00000°`), maks `|T_rw| = 0.914 mN·m`, `|h_rw| = 0.091 mN·m·s` | PASS |
| **Simulink Model** | `adcs_flight_sim.slx` + Şema PNG & Kapalı Çevrim | B-dot `< 0.5°/s`, Nadir `< 0.2°` | B-dot `0.373°/s`, Nadir SS `0.0174°`, ST Kestirim `0.0091°` (**32.9"**) | PASS |
| **ANSI C99 & SIL** | Kod Denetimi (`embedded/codegen/`, 14 dosya) | `0 malloc`, sabit RAM | `1757 LOC`, **`0` malloc**, `1912 B` statik durum/GÇ RAM | PASS |
| **ANSI C99 & SIL** | 2000-Adım C99 vs MATLAB Bit-Düzeyi SIL | Maks fark `< 1e-11` | Maks `5.12e-13` ($\Delta q = 2.22\times 10^{-16}$, $\Delta T_{\text{rw}} = 5.42\times 10^{-20}$) | PASS |
| **ANSI C99 & SIL** | Gerçek Zamanlı Yürütme Hızı (`100 ms` Bütçe) | `<< 100 ms` | C99 **`1.48 μs/adım`** vs MATLAB `43.4 μs` (**29.4×**, bütçenin `%0.0015`'i) | PASS |
| **Monte Carlo** | 100-Koşulu Paralel Dağılım Kampanyası (`114.6 s`) | Başarı `>= %95` | **%100.0 (100/100 PASS)** | PASS |
| **Monte Carlo** | %95 Yüzdelik Performans & Sıfır RW Doyumu | Nadir `< 0.2°`, `< 15 mN·m·s` | B-dot `0.338°/s`, Nadir SS `0.0251°`, Yerleşme `51.0 s`, FDI `0.19 s`, maks `|h_rw| = 0.346 mN·m·s` | PASS |

---

## Faz 4: Gerçek Zamanlı Canlı Fizik Motoru & Yerel ANSI C99 SIL Web Simülatörü (`visualization/web/`, `embedded/fsw_sil_daemon.c`)

Faz 4, tarayıcı tabanlı 3B Görev Kontrol Simülatörünü (`http://localhost:8765`) önceden hesaplanmış oynatmanın ötesine taşıyarak **birleşik `[LIVE SANDBOX | MATLAB REPLAY]` gerçek zamanlı hibrit fizik + canlı yerel ANSI C99 Software-in-the-Loop (SIL)** platformuna dönüştürür:

1. **Yerel `malloc`-Free ANSI C99 SIL Daemonu & Node HTTP Köprüsü (`embedded/fsw_sil_daemon.c`, `visualization/web/server.mjs`):**
   * `embedded/fsw_sil_daemon.c`, MATLAB/Embedded Coder tarafından üretilen `embedded/codegen/fsw_adcs_step.c` (`1757 LOC`, **`0` dinamik bellek / `malloc`**) uçuş yazılımını kalıcı statik tamponlar üzerinde `stdin`/`stdout` üzerinden koşturan ve her adımı `CLOCK_MONOTONIC` ile mikrosaniye cinsinden ölçen yerel bir C99 işlemidir (`clang -O2 -std=c99`, `0` uyarı).
   * `visualization/web/server.mjs`, tüm mevcut statik rotaları (`/`, `/web/*`, `/data/*`, `/node_modules/*`, `/favicon.ico`) koruyarak FIFO kuyruklu ve otomatik yeniden başlatmalı iki JSON API uç noktası sunar:
     - `GET /api/sil_status`: Daemon durumu, `c99_loc: 1757`, `malloc_count: 0`, toplam çağrı sayısı ve ortalama `μs/adım`.
     - `POST /api/fsw_step`: Tekil `{ args: [136 double] }` (sütun-büyük `P_prev[81]`) veya toplu `{ batch: [...] }` isteklerini doğrudan derlenmiş ANSI C99 ikilisine yürütüp `103` çıktı + `c_us` döndürür.
2. **Gerçek Zamanlı Tarayıcı 10 Hz RK4 Fizik & Uçuş Yazılımı Motoru (`visualization/web/live_physics.js`):**
   * Harici bağımlılıksız saf ES modülü (`LiveCubeSatEngine`): tam 3B LVLH kinematiği, 4 çevresel bozucu tork (GG, Aero Drag, tutulma geçitli SRP, artık manyetik dipol), eşlenmiş katı gövde + 3 eksenli Reaksiyon Tekerleği (`|T_rw| <= 1 mN·m`, `|h_rw| <= 15 mN·m·s`) + Manyetorker (`|m_mtq| <= 0.20 A·m²`) RK4 entegratörü, 3 KOZ kurallı `-Z_B` Yıldız İzleyici ve birebir 9-durumlu MEKF + eksen bazlı $\chi^2$ FDI çekirdeği.
   * Varsayılan **`nadir_acq`** açılış senaryosu (`[35°, -25°, 45°]` başlangıç yönelimi, `[2.0, -1.5, 1.0] °/s` hız) ile sayfa açılır açılmaz CubeSat'in taklasını sönümleyip camgöbeği FOV konisini Nadir'e kilitlemesini (`< 0.1°`) ve Yıldız İzleyiciyi yay-saniyesi hassasiyetinde kilitlemesini canlı olarak gösterir.
   * **`[ANSI C99 SIL Live]`** seçildiğinde, her FSW kestirim/kontrol adımını canlı `POST /api/fsw_step` üzerinden yerel C99 daemonuna yönlendirir, paralel JS `float64` çıktısıyla canlı karşılaştırıp `|JS − C99|` bit farkını raporlar ve sunucu erişilemezse otomatik olarak JS çekirdeğine düşer.
3. **Açılır-Kapanır Görev Kokpiti & 3B Canlı Sahne (`index.html`, `style.css`, `app.js`):**
   * Üst çubukta **`[LIVE SANDBOX]`** (varsayılan) / **`[MATLAB REPLAY]`** motor geçişi, canlı görev rozetleri (`SUNLIT / ECLIPSE`, `★ ST LOCK / ✕ ST BLIND`, `✓ FDI OK / ⚠ FAULT ISOL`, `JS FLOAT64 / ANSI C99 SIL · X.X μs`) ve `288px` esnek sağ **Mission Cockpit** çekmecesi (`Key C`):
     - **ADCS Modu & Hedef Yönlendirme:** `Free Drift`, `B-Dot`, `Nadir Lock`, `Custom R/P/Y` (`-90°..+90°` kaydırıcılar 3B Camgöbeği Hedef Kafesini canlı döndürür) ve `2.5°/s ST-Safe Rate Limit`.
     - **Canlı Arıza Enjeksiyonu & Sensörler:** Manyetometre X/Y/Z eksenlerinde anlık `OK | +25μT | Stuck | Noise` enjeksiyonu, `FDI χ² Protection` aç/kapa anahtarı (kapalıyken korumasız MEKF sapmasını, açılınca anında eksen izolasyonu ve toparlanmayı canlı izleme) ve `-Z_B` Yıldız İzleyici `Auto (3 KOZ) | Force Blind` anahtarı.
     - **Bozucular, Hazır Aksiyonlar & Kazançlar:** `Kick Tumble (+6°/s)`, `Impulse Kick`, `Jump Eclipse`, `Reset Nadir`, çevresel bozucu anahtarı ve canlı `kp`, `kd`, `bdot` kazanç kaydırıcıları.
     - **3B & Alt Telemetri:** `-Z_B` Yıldız İzleyici konisi (zümrüt kilitli / kırmızı kör), çift referans kafesi (Zümrüt MEKF $\hat{q}$ + Camgöbeği Hedef $q_{\text{target}}$), canlı `1×–60×` zaman hızlandırma (varsayılan `2×`) ve 2 adet kayan `300 s` High-DPI canlı grafik. `MATLAB REPLAY` modu Faz 2/3 özelliklerini %100 korur.

### E. Faz 4 Canlı Fizik & Native ANSI C99 SIL Uçtan Uca Kalite Doğrulaması (QA)

| Bileşen | Kontrol Edilen Metrik / Senaryo | Ölçülen Değer | Durum |
| :--- | :--- | :--- | :---: |
| **Native C99 SIL Daemon** | `embedded/fsw_sil_daemon.c` bellek denetimi & derleme | `clang -O2 -std=c99`, `0` uyarı, **`0` `malloc`/`free`**, `1757 LOC` | PASS |
| **SIL HTTP API** | `GET /api/sil_status` & `POST /api/fsw_step` (`136` giriş → `103` çıkış) | `200 OK`, `available: true`, `malloc_count: 0`, `q_norm = 1.000000`, `c_us = 6.06 μs` ort. (`< 50 μs`, `6752` canlı çağrı) | PASS |
| **JS ↔ ANSI C99 Eşliği** | Canlı tarayıcıda paralel `|JS float64 − ANSI C99|` bit farkı | `5.33e-15` (API) / **`1.08e-19`** (canlı HUD) | PASS |
| **Canlı Nadir Yakalama** | Varsayılan `LIVE SANDBOX` (`[35°, -25°, 45°]` → Nadir + ST Kilidi) | Hedef hata `65.3° → 0.051°`, MEKF **`40"`**, `★ ST LOCK · 40"` (`t = 49.4 s`) | PASS |
| **Canlı Arıza & FDI (C99 SIL)** | `FDI OFF` + `X: +25 μT` (ST kör) → `FDI ON` izolasyon & toparlanma | `FDI OFF`: MEKF `5.42°`'ye saptı → `FDI ON`: `X · ISOL` (`NIS 74.4`), hata `2.49°`'ye (ST Auto ile **`56"`**'ye) indi | PASS |
| **Kokpit & Özel Aksiyonlar** | `Custom R/P/Y [35°, -25°, 40°]`, `Kick Tumble`, `Jump Eclipse`, Kokpit | Özel hedef `4.92° → 157"` (MEKF `19"`), `Kick`: `0.06 → 5.63°/s`, `Eclipse`: `● ECLIPSE`, Kokpit `288px ↔ 1px` | PASS |
| **Tarayıcı & Regresyon QA** | Chrome Metal WebGL (`1440×900`, `LIVE SANDBOX` ↔ `MATLAB REPLAY`) | **`60 FPS`**, **`0`** konsol hatası/uyarısı, **`0`** sayfa hatası, **`0`** 404/başarısız istek, `0.0 px` üst çubuk kayması, Replay M1/M2/M3 tam | PASS |

---

## Faz 5 & Faz 8: Q1 Akademik IEEE Makalesi & 16:9 Konferans Beamer Sunumu (`docs/`)

Faz 5 ve Faz 8, tüm Faz 1–7 doğrulanmış sayısal metriklerini (ADCS, Parametrik 1U/3U/6U Senaryo Motoru, 6-DoF Cowell Yörünge GNC, Çift İtki ve Canlı 6-DoF WebGL + C99 SIL) ve mühendislik figürlerini hakemli üst düzey dergi (`IEEE Transactions on Aerospace and Electronic Systems` / `AIAA JGCD`) standardında yeniden üretilebilir LaTeX yayın paketine dönüştürür:

1. **Q1 IEEE Çift Sütunlu Teknik Makale ([cubesat_adcs_ieee.pdf](docs/paper/cubesat_adcs_ieee.pdf) / [cubesat_adcs_ieee.tex](docs/paper/cubesat_adcs_ieee.tex)):**
   * `IEEEtran` dergi formatında (`\documentclass[journal]{IEEEtran}`, `21` sayfa, US Letter `612 × 792 pts`, `11.0 MiB`), üstte 1 satırda özelleştirilebilir yazar bloğu (`\author`), `\IEEEPARstart` ilk harf, `\markboth` üst bilgi, resmi **Nomenclature** tablosu, **11 bölüm**, **20 yüksek çözünürlüklü figür** (tüm MATLAB/Simulink/Monte Carlo/Parametrik/6-DoF Yörünge GNC grafikleri + 2 panelli etkileşimli 3B Görev Kontrol ve `2880×1800` Canlı 6-DoF WebGL + C99 SIL vitrini) ve **8 `booktabs` doğrulama tablosu** içerir.
   * **Matematiksel Titizlik & Hakem Standardı (`amsthm` + `algorithm`):**
     - **6 Formal Önerme ve İspat:** (1) Pasif–Aktif kuaterniyon ikiliği ve hatalı işaretli dönüşümün $\frac{1}{2}\sin\phi\sin\theta\sin\psi$ birim norm ihlali; (2) Eğik jeomanyetik dipol değişmezliği $(H_1/B_0)^2 + (H_2/B_0)^2 + (H_3/(2B_0))^2 \equiv 1$ (`8.882e-16`); (3) İki-vektör Fisher Bilgi Matrisi ve `11.20°` Güneş–**B** GDOP tekilliğini açıklayan kesin Cramér–Rao Alt Sınırı (`5.578°`); (4) Avanzini–Giulietti B-Dot Lyapunov pasifliği, dönen dipol özdeğer sınırı ($\mathrm{Re}(\lambda) \ge -1.5\omega_0$) ve MTQ momentum boşaltımı kararlılığı ($\dot{V}_{\text{rw}} = -k_{\text{dump}}\|\mathbf{h}_{\text{rw},\perp}\|^2 \le 0$); (5) $J_2$ Güneş-eşzamanlı düğüm presesyonu ($\dot{\bar{\Omega}}_{J_2} = -\frac{3}{2}n J_2 (R_E/p)^2\cos i$) ve sürekli teğetsel düşük itki için Edelbaum $\Delta v = |v_1 - v_2|$ optimalliği; (6) Değişken kütleli 6-DoF itki CG-sapma torku altında reaksiyon tekerleği momentum sınırı ve itki ekseni BBQ yuvarlanma dengelemesinin ateşleme süresinden bağımsız üst sınırı ($\|\mathbf{h}_{\text{rw},\perp}\| \le \|\mathbf{h}_{\text{rw},\perp}(0)\| + 2\|\mathbf{r}_{\text{cg}}\times\mathbf{F}_T\|/\omega_r = 4.13\text{ mN}\cdot\text{m}\cdot\text{s}$).
     - **3 Resmi Algoritma Bloğu:** **Algorithm 1** (Sıkıştırılmış Dışbükey QP Jeodezik MPC), **Algorithm 2** (`malloc`-Free Tek Döngülü `fsw_adcs_step` Uçuş Yazılımı) ve **Algorithm 3** (`< 2.0°` ADCS Kilitli Otonom Yörünge Manevrası Durum Makinesi).
     - **Q1 Eleştirel Tartışma ve Sınırlar (Bölüm X-C):** MEKF vs. USQUE işlemci/doğrusallık ödünleşimi, IGRF-13 vs. dipol (`9.32°`) uçuş etkisi, gömülü QP çözücü (OSQP) yolu, sonlu ateşleme yerçekimi/yay kayıpları, yakıt çalkantısı (slosh), parçalı üstel vs. NRLMSISE-00 termosferik sürükleme ve modellenmemiş donanım etkileri (esnek anten/panel modları, RW mikro-titreşim/sürtünme, MTQ–manyetometre EMI, radyasyon SEU, STM32H7 PIL/HIL yol haritası).
   * **Kaynakça ([references.bib](docs/references.bib)):** **37** adet özgün hakemli havacılık, ADCS, uzay itkisi ve astrodinamik kaynağı (Markley & Crassidis, Wertz, Shuster & Oh, Lefferts–Markley–Shuster, Crassidis–Markley, Schaub & Junkins, Avanzini & Giulietti, Alken et al. IGRF-13, Soken & Hajiyev, Rawlings–Mayne–Diehl, Stellato et al. OSQP, Wie & Barba, Liebe, Bar-Shalom, Vallado, Battin, Montenbruck & Gill, Curtis, Prussing & Conway, Chobotov, King-Hele, Edelbaum, Lemmer, Krejci & Lozano, Picone et al. NRLMSISE-00 vb.; `37/37` çözümlü, `0` BibTeX uyarısı).
2. **Hibrit Koyu/Açık Uzay Temalı 16:9 Beamer Konferans Sunumu ([cubesat_adcs_slides.pdf](docs/slides/cubesat_adcs_slides.pdf) / [cubesat_adcs_slides.tex](docs/slides/cubesat_adcs_slides.tex)):**
   * `24` slaytlık 16:9 geniş ekran (`453.543 × 255.118 pts`, `10.3 MiB`) sunum: derin uzay laciverdi (`#0B1F3A`) **3 koyu vitrin slaytı** (Slayt 1 Kapak + 3B Görev Kontrol, Slayt 21 Canlı 60 FPS Three.js 6-DoF WebGL + ANSI C99 SIL Kokpit & `2880×1800` Kimyasal/İyon görüntüleri, Slayt 24 Özet & Soru-Cevap Kapanışı) ve camgöbeği/altın vurgulu **21 temiz beyaz teknik slayt** (Slayt 2–20 & 22–23: 7-Fazlı Mimari, Dinamik/Değişmezler, Uzay Ortamı, Statik CRLB, MEKF, FDI, B-Dot/RW, Yıldız İzleyici, USQUE vs MEKF, QP-MPC, Simulink, ANSI C99 SIL, 100× Monte Carlo, Faz 6 Parametrik 1U/3U/6U Motor, Faz 7 6-DoF Cowell & Çift İtki, M1 Hohmann & M2 Deorbit, M3 Düzlem Değişimi & $J_2$ SSO, M4 İyon Spirali & ISS SK, 6-DoF CG-Sapma & RW Eşleşmesi, Faz 1–7 Ana Doğrulama Karnesi ve Mühendislik Çıkarımları / Yol Haritası).
3. **Tek Komutluk Yeniden Üretilebilir Derleyici ([build_docs.sh](docs/build_docs.sh)):**
   * `/Library/TeX/texbin` yolunu otomatik algılayarak makaleyi (`pdflatex → bibtex → 2× pdflatex`) ve sunumu (`2× pdflatex`) sıfırdan derler (`./docs/build_docs.sh [--all|--paper|--slides]`).

### F. Faz 5 & Faz 8 Akademik Yayın & Beamer Sunum Kalite Doğrulaması (QA)

| Bileşen | Kontrol Edilen Metrik / Denetim | Ölçülen Değer | Durum |
| :--- | :--- | :--- | :---: |
| **Derleme Betiği** | `bash docs/build_docs.sh` uçtan uca temiz derleme | Çıkış kodu `0`, her iki PDF otomatik üretildi (`chmod +x`) | PASS |
| **IEEE Makalesi** | `docs/paper/cubesat_adcs_ieee.pdf` yapı & boyut | **`21` sayfa**, US Letter (`612 × 792 pts`), `11.0 MiB` (`11,508,949 B`), tam PDF meta verisi | PASS |
| **IEEE İçerik & Log** | LaTeX / BibTeX / `hyperref` / taşma & sanitasyon denetimi | **`0` hata**, **`0` uyarı**, **`0` BibTeX uyarısı** (`37/37` atıf), **`0` `[?]`**, **`0` `Overfull \hbox/\vbox`**, `0` ders/taslak kalıntısı | PASS |
| **IEEE Görsel QA** | `pdftoppm` ile anahtar sayfaların (s. 1, 13–21) birebir görsel denetimi | 11 bölüm, 6 önerme/ispat, 3 algoritma, 20 figür (WebGL dahil), 8 tablo, 2 sütunlu dengeli kaynakça — `0` taşma/kırpma | PASS |
| **Beamer Sunumu** | `docs/slides/cubesat_adcs_slides.pdf` yapı & log | **`24` slayt**, 16:9 (`453.543 × 255.118 pts`), `10.3 MiB` (`10,789,035 B`), **`0` hata/uyarı/overfull** | PASS |
| **Beamer Görsel QA** | `pdftoppm` ile anahtar slaytların (s. 1–2, 15–24) birebir görsel denetimi | Hibrit koyu (1, 21, 24) / beyaz (2–20, 22–23) tema, %100 Faz 1–7 `README.md` metrik uyumu, `0` taşma/çakışma | PASS |

---

## Faz 6: Birleşik Parametrik Senaryo Sistemi & Three.js 3B Senaryo Oluşturucu (`scenarios/`, `load_scenario.m`, `visualization/web/`)

Faz 6, hem MATLAB ADCS simülasyon hattını hem de 60 FPS Three.js WebGL + yerel ANSI C99 SIL simülatörünü **tek bir paylaşımlı JSON şeması (`schema_version: 1`)** etrafında tamamen parametrik hale getirir. Tarayıcıdaki **4-Sekmeli Senaryo Oluşturucu** ile tasarlanan ve `scenarios/<id>.json` dosyasına kaydedilen herhangi bir uydu/yörünge görevi, tek satırda MATLAB'de (`run_scenario('<id>')`) doğrulanabilir veya canlı C99 uçuş yazılımı ile tarayıcıda anında uçurulabilir.

### 1. Paylaşımlı Parametrik JSON Şeması (`scenarios/*.json`) & 4 Hazır Görev Ön Ayarı

Her senaryo dosyası 6 ana fiziksel bloğu (`orbit`, `spacecraft`, `initial`, `sensors`, `faults`, `actuators`, `control_estimation`) tanımlar; hem `load_scenario.m` hem de `live_physics.js` aynı fiziksel türetim kurallarını uygular:

* **Otomatik Fiziksel Türetim:** Yörünge yarıçapı $r_0 = (R_E + h)\times 10^3$, Kepler açısal hızı $\omega_0 = \sqrt{\mu / r_0^3}$, üstel atmosfer yoğunluğu $\rho_{\text{atm}} = 5.0\times 10^{-13}\exp(-(h - 512)/60)\;\text{kg/m}^3$ (isteğe bağlı manuel `rho_atm_override` ile), ve Yıldız İzleyici Dünya ufku körlük açısı $\theta_{\text{excl}} = \arcsin(R_E / (R_E + h)) + \theta_{\text{KOZ}}$.

| Senaryo ID (`scenarios/*.json`) | Gövde | Yörünge ($h$, $i$) | $\rho_{\text{atm}}$ [kg/m³] | MEKF SS [°] | FDI FT / Naive [°] | Detumble → Nadir SS | Maks $\|h_{\text{rw}}\|$ [mN·m·s] | ST Kilit |
| :--- | :---: | :--- | :---: | :---: | :---: | :--- | :---: | :---: |
| **`default_1u_leo_512km`** | `1U` | `512 km`, `83.0°` | `5.00e-13` | `0.606°` | `0.482°` / `28.00°` | `6.41 → 0.105°/s`, `0.0029°` | `0.081 / 15.0` | `14.1%` |
| **`3u_sso_earth_obs`** | `3U` | `600 km`, `97.8°` | `1.15e-13` | `0.453°` | `0.543°` / `27.47°` | `6.41 → 2.046°/s`, `0.0222°` | `1.651 / 40.0` | `75.2%` |
| **`iss_400km_high_drag`** | `1U` | `408 km`, `51.6°` | `2.83e-12` | `0.478°` | `0.297°` / `19.85°` | `12.03 → 0.788°/s`, `0.0186°` | `0.224 / 15.0` | `13.5%` |
| **`fault_storm_stress`** | `1U` | `512 km`, `83.0°` | `5.00e-13` | *(10× artık dipol, 2× jiro bias, `±35 μT` 3'lü arıza fırtınası stres ön ayarı)* | — | — | — | — |

### 2. MATLAB Parametrik Senaryo Motoru (`load_scenario.m`, `run_scenario.m`, `compare_scenarios.m`)

* **`[params, cfg, acfg, scen] = load_scenario(input)`:** Dosya yolu veya kısa ID ile JSON yükler; tüm uzay aracı atalet (`J_diag` + çapraz `J_offdiag`), yörünge, sensör, 3 arıza takvimi, eyleyici ve kazanç parametrelerini uygular ve çıktıları temel `results/simulation_results.mat` / `adcs_suite_results.mat` dosyalarına **hiç dokunmadan** izole `results/scenarios/<id>/` klasörüne yönlendirir.
* **`res = run_scenario(id_or_path, opts)`:** Tek çağrıda tam Problem 1–5 (`sim_p1..p5`, `verify_simulation`) + Tam ADCS Paketi + Zenit Yıldız İzleyici hattını koşturur, `results/scenarios/<id>/scenario_results.mat` ve `adcs_01..05.png` grafiklerini kaydeder.
* **`cmp = compare_scenarios(ids, open_window)`:** Eksik senaryoları otomatik çalıştırır, çoklu senaryo mühendislik tablosunu yazdırır ve 2×2 yayın figürünü (`results/scenarios/scenario_comparison.png`: MEKF hatası, B-Dot→Nadir $\|\boldsymbol{\omega}\|$, Faz B Nadir yakınsaması, FDI RMS & Tepe RW momentumu) üretir.

### 3. Node.js Scenario API, Dinamik Canlı Fizik & Three.js 4-Sekmeli Senaryo Oluşturucu (`visualization/web/`)

* **Node.js Scenario REST API (`visualization/web/server.mjs`):** Mevcut statik ve C99 SIL uç noktalarına ek olarak `GET /api/scenarios` (tüm ön ayarları listeler, `default_1u_leo_512km` ilk sırada), `GET /api/scenarios/:id` (`^[a-zA-Z0-9_-]{1,64}$` doğrulaması; `../` yol geçişini `400` ile reddeder) ve `POST /api/scenarios` (256 KB sınır, SPD atalet/sonlu sayı kontrolü ve `scenarios/<id>.json`'a atomik yazma) uç noktalarını sunar.
* **Dinamik Fizik & Yerel ANSI C99 SIL Gönderimi (`visualization/web/live_physics.js`):** `applyScenario(scenJson)` tam 3×3 SPD atalet tensörü (`J_mat`/`J_inv`), otomatik türetilen $r_0/\omega_0/\rho_{\text{atm}}/\text{KOZ}$ ve tüm güncel kazanç/eyleyici/sensör parametrelerini canlı olarak hem JS RK4 motoruna hem de **`136`-double ANSI C99 SIL** vektörüne aktarır; böylece yerel `fsw_sil_daemon` herhangi bir `1U / 3U / 6U` görevini doğrudan yürütür. `exportScenario()` ve `getOrbitGeometrySamples()` tam gidiş-dönüş (round-trip) ve dinamik 3B yörünge yenilemesi sağlar.
* **4-Sekmeli Cam Efektli Senaryo Oluşturucu & Canlı `1U / 3U / 6U` Mesh Dönüşümü (`index.html`, `style.css`, `app.js`):**
  - Üst çubukta canlı **Ön Ayar Seçici** ve **`[⚙ Scenario Builder]`** (`S` kısayolu) düğmesi; modalda **4 sekme** (*1. Orbit & Environment* + anlık türetilen $r_0 / \omega_0 / T_{\text{orb}} / \rho_{\text{atm}} / \text{Earth KOZ}$ şeridi, *2. Spacecraft & Initial State* + `1U/3U/6U` tek tıkla atalet doldurucu, *3. Sensors & Faults* + düzenlenebilir 3 satırlı arıza tablosu, *4. Actuators & Control*) ve **`Apply & Restart Live`**, **`Save to scenarios/`**, **`Export JSON`**, **`Import JSON`** aksiyonları.
  - Senaryo uygulandığında CubeSat gövdesi ve referans kafesleri bellek sızıntısız (`dispose`) olarak **`1U` (`1×1×1`)**, **`3U` (`1×1×3` uzun EO gövdesi + üçlü güneş kanatları + büyük optik teleskop)** veya **`6U` (`2×1×3` geniş gövde + ikiz teleskop/ST)** geometrisine anında dönüşür; ECI yörünge halkası, Dünya umbra gölge konisi, dipol eğimi ve Kokpit kazanç kaydırıcıları gerçek zamanlı güncellenir.

### G. Faz 6 Birleşik Parametrik Senaryo Sistemi Kalite Doğrulaması (QA)

| Bileşen | Kontrol Edilen Metrik / Senaryo | Ölçülen Değer | Durum |
| :--- | :--- | :--- | :---: |
| **MATLAB Senaryo Motoru** | `checkcode` (`load_scenario`, `run_scenario`, `compare_scenarios`) | **`0` uyarı / sorun** (`3/3` dosya temiz), temel `.mat` dosyaları %100 korundu | PASS |
| **MATLAB 3-Senaryo Koşusu** | `default_1u_leo_512km`, `3u_sso_earth_obs`, `iss_400km_high_drag` + `scenario_comparison.png` | 4 JSON geçerli, 3 izole `scenario_results.mat` + 15 ADCS figürü + 2×2 karşılaştırma PNG doğrulandı (`~10×` ISS drag, `20×` 3U RW momentumu) | PASS |
| **Node Scenario REST API** | `GET /api/scenarios`, `GET /api/scenarios/:id`, `POST /api/scenarios` güvenlik | `4/4` ön ayar listelendi, `..%2Fevil` ve `../evil` yol geçişi **`400`** ile reddedildi, atomik disk yazımı doğrulandı | PASS |
| **3U SSO + ANSI C99 SIL** | Tarayıcıda `3u_sso_earth_obs` → `[ANSI C99 SIL Live]` (`1440×900`) | 3U gövde + `600 km / 97.8°` ECI halka, **`5.00 μs/adım`**, `\|JS − C99\| = 6.94e-18` (`< 1e-10`), **`60 FPS`** | PASS |
| **Senaryo Oluşturucu & Kayıt** | 4 sekme, `alt_km = 550` canlı türetim, `Save to scenarios/`, `Apply & Restart Live` | `r0: 6928.1 km`, `ρ_atm: 2.65e-13 kg/m³` anlık güncellendi, diske JSON yazıldı & `550 km` canlı uygulandı | PASS |
| **Tarayıcı & Regresyon QA** | Chrome Metal WebGL (`1440×900`, `LIVE SANDBOX` ↔ `MATLAB REPLAY`) | **`60 FPS`** (`60.6` rAF), **`0`** konsol hatası/uyarısı, **`0`** başarısız istek, `0` yetim daemon, Replay M1–M3 tam | PASS |

---

## Faz 7: Eşlenmiş 6-DoF Yörünge Mekaniği, Çift İtki Sistemi & Otonom Yörünge GNC (`orbital_gnc/`, `main_orbital_gnc.m`, `visualization/web/`)

Faz 7, kinematik dairesel LEO yaklaşımını tam **eşlenmiş 6-DoF (3-DoF öteleme + 3-DoF yönelim) Cowell ECI yörünge dinamiği**, **Çift İtki Sistemi (Yüksek İtkili Kimyasal + Yüksek $I_{\text{sp}}$ Elektrik İyon)** ve **otonom `< 2.0°` yönelim kilitli Yörünge GNC** mimarisine yükseltir. Hem MATLAB doğrulama paketi (`main_orbital_gnc.m`) hem de tarayıcıdaki 60 FPS Three.js WebGL motoru (`live_physics.js`, `app.js`) aynı `scenarios/*.json` `"propulsion"` şemasını paylaşır.

### 1. Eşlenmiş 6-DoF Cowell RK4 Fizik Modeli & Çift İtki Dinamiği

* **Tam ECI Kuvvet Modeli (`orb_propagator_6dof.m` & `live_physics.js`):** İki cisim yerçekimine ($-\mu\mathbf{r}/r^3$) ek olarak kesin Kartezyen **$J_2, J_3, J_4$ zonal harmonik bozucuları**, `512 km`'de `5.0e-13 kg/m³`'e sabitlenip `300 km` ve `200 km` altında dikleşen ölçek yükseklikli **eş-dönen üstel atmosfer sürüklemesi** ($\mathbf{v}_{\text{rel}} = \mathbf{v} - \boldsymbol{\omega}_e \times \mathbf{r}$), silindirik tutulma geçitli **Güneş Radyasyon Basıncı (SRP)** ve canlı anlık LVLH yörünge çerçevesinden hesaplanan **eşlenmiş itki ivmesi** ($\mathbf{a}_{\text{thr}} = (F/m)\,\mathbf{u}_{\text{thr,ECI}}$).
* **Tsiolkovsky Değişken Kütle, Atalet & İtki-Yönelim Eşleşmesi:**
  - Çift motor mimarisi (1U ön ayar: **Kimyasal** `0.50 N`, `I_sp = 220 s`; **Elektrik İyon** `5.0 mN`, `I_sp = 1500 s`, `m_dry = 1.0 kg`, `m_prop = 0.35 kg`; 3U ön ayar: `1.2 N @ 225 s` / `12 mN @ 1600 s`, `3.2 + 0.80 kg`).
  - Yakıt tüketimi $\dot{m} = -F / (I_{\text{sp}}\,g_0)$ ve değişken atalet tensörü $J(m) = J_{\text{dry}} + (m_{\text{prop}}/m_{\text{prop},0})J_{\text{prop}}$ canlı entegre edilir.
  - **Sıkı `< 2.0°` ADCS Ateşleme Kilidi & CG-Sapma Torku:** Motor yalnızca $+X_B$ itki vektörü hedef ateşleme ekseniyle `<= 2.0°` hizalandığında (`BURN_ACTIVE`) ateşler. Ateşleme sırasında $\mathbf{r}_{\text{off}} = [0,\, 1.5,\, -1.0]\text{ mm}$ ağırlık merkezi sapmasından doğan **`0.901 mN·m`** (`0.75 mN·m` Z, `0.50 mN·m` Y) bozucu torku, 3 eksenli Reaksiyon Tekerlekleri (`±1.0 mN·m`, `±15 mN·m·s`) + MTQ momentum boşaltımı + itki ekseni BBQ yuvarlanma dengelemesi ile **sıfır RW doyumu** (`maks |h_rw| = 3.56 / 15.0 mN·m·s`, `%23.7`) altında aktif olarak bastırılır.

### 2. MATLAB 4 Otonom Yörünge Görevi & 5 Yayın Figürü (`main_orbital_gnc.m`, `results/orbital_figures/orb_01..05.png`)

1. **Görev 1 — 2-Ateşlemeli Sonlu İtkili Hohmann Yörünge Yükseltme (`512 → 650 km`, Kimyasal `0.50 N`, `orb_01_hohmann_transfer.png`):** Otonom prograde yönelim → Ateşleme 1 (apogee `650 km`) → Apogee'ye süzülme → Ateşleme 2 daireselleştirme (`648.11 km`, `e = 0.00055`, `Δv = 77.83 m/s` vs. Vis-Viva `75.04 m/s`, `47.83 g` yakıt, Tsiolkovsky hatası `0.0000%`, `0` hizalama ihlali).
2. **Görev 2 — Kontrollü 180° Retrograde Yörüngeden Çıkış & Atmosfere Giriş (`512 km → < 120 km`, `orb_02_deorbit_reentry.png`):** `30.4 s`'de 180° çevik retrograde dönüş ve ateşleme (`Δv = 115.59 m/s` vs. dürtüsel `116.63 m/s`, `70.43 g` yakıt) → `t = 42.7 dk`'da `120 km` atmosfer arayüzünü aşarak `103.52 km` minimum irtifaya iniş ve `5.33e-3 m/s²` (`19,779×` yoğunluk artışı) sürükleme sıçraması.
3. **Görev 3 — Düğüm Eğiklik Düzlem Değişimi (`83.0° → 84.0°`) & 10-Yörüngelik `3U SSO` $J_2$ Presesyonu (`orb_03_plane_change_j2_sso.png`):** Yörünge normaline 90° yönelim ile `+1.0°` eğiklik değişimi (`83.9958°`, hata `0.0042°`, `Δv = 133.60 m/s` vs. `132.75 m/s`, `+%0.64` sonlu yay kaybı) ve `600 km / 97.8°` 3U SSO'da simüle edilen `dΩ/dt = +0.9894°/gün` vs. analitik `+0.9872°/gün` (**`%0.23` uyum**).
4. **Görev 4 — 12-Yörüngelik Elektrik İyon Spirali (`5 mN`, `I_sp = 1500 s`) & 20-Yörüngelik ISS `408 km` Sürükleme İstasyon-Tutma (`orb_04_electric_spiral_drag.png`):** Sürekli teğetsel İyon spirali ile `+284.3 km` tırmanış (`505.6 → 789.9 km`, `max e = 0.0032`, `13.93 g` Ksenon, `Δv = 152.55 m/s` vs. Edelbaum `152.41 m/s`, **`%0.09` hata**); ISS `408 km`'de kontrolsüz `-0.287 km` sürükleme kaybına karşılık kapalı çevrim İyon SK ile `max |Δh| = 0.0533 km` (`0.156 m/s`, `14.3 mg` Xe).
5. **6-DoF Eşleşme & Özet Karne (`orb_05_6dof_coupling_summary.png`):** `0.901 mN·m` CG-sapma torkunun aktif RW reddi, 3 eksenli RW momentum boşaltımı (`%23.7` tepe kullanım), değişken kütle/atalet $m(t)/J(m)$ ve 10/10 analitik doğrulama özeti.

### 3. Three.js 60 FPS Canlı 3B İtki Alevi, Şekil Değiştiren Yörünge & İtki Kokpiti (`visualization/web/`)

* **3B De Laval Roket Nozulu & Özel GLSL İtki Alevi (`app.js`):** `1U / 3U / 6U` CubeSat'lerin `-X_B` arka yüzüne işlenmiş gunmetal nozul + çift katmanlı eklemeli GLSL alev ve dinamik `PointLight` eklendi: **Kimyasal** modda beyaz-altın çekirdekli ve titreyen kehribar/turuncu alev; **Elektrik İyon** modda ince parlak camgöbeği/elektrik-mavisi plazma huzmesi (yalnızca `throttle > 0.01` iken görünür, `MATLAB REPLAY`'de gizli).
* **Gerçek Zamanlı Şekil Değiştiren 3B Oskülatör Yörünge & İşaretçiler:** Ateşleme sırasında `engine.getLiveOsculatingOrbit(160)` ile ECI yörünge halkası canlı olarak Hohmann transfer elipsine uzar veya Deorbit sırasında Dünya atmosferine dalar; altın **Apogee (`Ap`)**, camgöbeği **Perigee (`Pe`)**, kesikli zümrüt **Hedef Yörünge**, uçulmuş yörünge izi (`getFlownTrail()`) ve `< 120 km` **Re-Entry Uyarı Şeridi** gerçek zamanlı güncellenir.
* **İtki & Yörünge GNC Kokpiti, `150×` Hız & 3. Telemetri Grafiği (`index.html`, `style.css`, `app.js`):** Sağ Kokpit'te `[🔥 Chem | ⚡ Ion]` motor geçişi, `[⛽ Refuel]`, 6 otonom/manuel manevra (`Hold Orbit`, `Hohmann +138km`, `Deorbit <120km`, `Plane Δi +1°`, `Ion Spiral`, `Manual Prograde` + `Retro / Normal`), canlı GNC durum hapı (`IDLE / SLEW TO BURN / BURN ACTIVE / ION BURN / COAST / REENTRY`), animasyonlu yakıt çubuğu, `1×–150×` canlı zaman hızlandırma, alt sağda `[Orbit Alt & Δv]` 3. grafik sekmesi ve Senaryo Oluşturucu Sekme 4'te tam `Propulsion System` editörü.

### H. Faz 7 6-DoF Yörünge Mekaniği, Çift İtki & Canlı WebGL Kalite Doğrulaması (QA)

| Bileşen | Kontrol Edilen Metrik / Senaryo | Hedef / Kriter | Ölçülen Değer | Durum |
| :--- | :--- | :--- | :--- | :---: |
| **MATLAB Statik & Şema** | `checkcode` (`6` dosya), `scenarios/*.json` (`4` preset) & temel `.mat` | `0` sorun, geçerli `"propulsion"`, temel korunur | **`0` uyarı/sorun**, `4/4` JSON geçerli, `simulation_results.mat` dokunulmadı | PASS |
| **MATLAB M1 Hohmann** | `512 → 650 km` 2-Ateşleme (Kimyasal `0.50 N`, `I_sp = 220 s`) | `650±3 km`, `e < 0.01`, Tsiol `< 0.5%`, `0` kilit ihlali | SMA `648.11 km`, `e = 0.00055`, `Δv = 77.83 m/s` (Vis-Viva `75.04`), Tsiol `0.0000%`, maks hiza `1.999°` | PASS |
| **MATLAB M2 Deorbit** | 180° Retrograde Yörüngeden Çıkış (`512 km → < 120 km`) | `< 120 km` giriş, gerçekçi sürükleme sıçraması | Min irtifa **`103.52 km`** (`t = 42.7 dk`), `Δv = 115.59 m/s`, tepe drag `5.33e-3 m/s²` (`19,779×` $\rho$) | PASS |
| **MATLAB M3 Düzlem + $J_2$** | `+1.0°` Eğiklik & 10-Yörünge `3U SSO` (`600 km / 97.8°`) | `|Δi| <= 0.05°`, $J_2$ `< 5%` | `i = 83.9958°` (hata `0.0042°`, `Δv = 133.60 m/s`), `dΩ/dt = +0.9894°/gün` vs `+0.9872°/gün` (**`0.23%`**) | PASS |
| **MATLAB M4 İyon + ISS SK** | 12-Yörünge İyon Spiral (`5 mN`) & 20-Yörünge ISS `408 km` SK | Edelbaum `< 5%`, SK `|Δh| < 0.20 km` | `+284.3 km` (`13.93 g` Xe, Edelbaum **`0.09%`**); ISS SK max `|Δh| = 0.0533 km` vs `-0.287 km` serbest düşüş | PASS |
| **MATLAB 6-DoF & Görsel QA** | `0.901 mN·m` CG-offset torku & 5× 200 DPI PNG (`orb_01..05.png`) | RW doyumsuz (`< 15 mN·m·s`), `0` çakışma | Tepe `|h_rw| = 3.56 / 15.0 mN·m·s` (`%23.7`), `5/5` PNG görsel olarak temiz & yayın kalitesinde | PASS |
| **WebGL Test 1 (Hohmann)** | Canlı Chrome Metal WebGL (`1440×900`): `Hohmann +138km` @ `30×` | `SLEW → BURN`, kehribar alev, Apogee tırmanışı | `↻ SLEW TO BURN → 🔥 BURN ACTIVE` (`Align 0.0°`), Apogee `512 → 592.9 km`, `Δv = 22.5 m/s`, yakıt `%96.0`, 3B yörünge uzaması + kehribar alev doğrulandı | PASS |
| **WebGL Test 2 (İyon Spiral)** | `Electric Ion 5mN` + `Ion Spiral` canlı geçiş | Mavi plazma alevi, düşük yakıt debisi | `⚡ ION BURN · 5.0 mN`, camgöbeği/elektrik-mavisi plazma alevi, `Δv Rem = 4243 m/s`, düşük debi (`%95.5`) doğrulandı | PASS |
| **WebGL Test 3 (Deorbit)** | Sıfırla → `Chemical` → `Deorbit <120km` @ `60×` | 180° retrograde alev, Perigee `< 120 km` | 180° retrograde dönüş + canlı alev, Perigee `512 → 98.4 km` (`< 120 km`), `Δv = 118.4 m/s`, `e = 0.0309` | PASS |
| **WebGL Test 4 & Regresyon** | `ANSI C99 SIL Live`, Builder Sekme 4, `MATLAB REPLAY`, Chrome QA | `< 1e-10` eşlik, `60 FPS`, `0` hata/uyarı/çakışma | **`5.00 μs/adım`**, `\|JS − C99\| = 5.55e-17`, Sekme 4 tam dolu, Replay M1–M3 temiz, **`60 FPS`**, **`0`** konsol/sayfa/ağ hatası, **`0` px** üst çubuk çakışması, `0` yetim daemon | PASS |

---

## Açık Kaynak Katkı, Atıf ve Lisans

* **Katkı Rehberi & Yol Haritası:** Yeni `scenarios/*.json` görev ön ayarları, ADCS/astrodinamik algoritmaları, gömülü HIL portları ve Three.js kokpit özellikleri için **[CONTRIBUTING.md](CONTRIBUTING.md)** ve **[ROADMAP.md](ROADMAP.md)** belgelerine göz atabilirsiniz. Her Pull Request 4 aşamalı ücretsiz GitHub Actions CI hattından ([ci.yml](.github/workflows/ci.yml)) otomatik geçer.
* **Akademik Atıf:** Bu yazılımı, senaryoları veya IEEE makalesini çalışmalarınızda kullanırsanız **[CITATION.cff](CITATION.cff)** (GitHub "Cite this repository" butonu) üzerinden atıf verebilirsiniz.
* **Çift Lisans:** Tüm kaynak kodlar **[Apache License 2.0](LICENSE)**, akademik makale/sunum/figürler (`docs/`, `results/`) ise **[CC BY 4.0](LICENSE-DOCS)** altında lisanslanmıştır.

**Enes Çelik** — Department of Astronautical Engineering
