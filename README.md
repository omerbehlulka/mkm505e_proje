# MKM 505E Otonom Araç Yanal ve Boylamasına Kontrol Projesi

**MKM 505E İleri Mekatronik Kontrol Yöntemleri** dersi kapsamında geliştirilen, 4-DOF dinamik bisiklet modeli üzerinde **Boylamasına CBF-CLF-QP + FSM** güvenlik katmanı ile **LQR, NDI, MPC, SMC ve CBF** yanal kontrolcülerini ortak senaryolarda karşılaştıran modüler MATLAB platformudur.

---

## 1. Proje Dizin Yapısı ve Modüler Mimari

```text
/mkm505e_proje
├── /utils                        # Ortak matematiksel ve kontrol yardımcıları
│   ├── aci_normallestir.m        # [-pi, pi] açı normalizasyonu
│   ├── carpisma_guncelle.m       # 2D fiziksel çarpışma takibi
│   ├── doyur.m                   # Doyum (saturation) fonksiyonu
│   ├── YanalKontrolUyarlayici.m  # MPC, LQR ve NDI için ortak sınıf arayüzü
│   └── yol_izdusumu.m            # Ortak yol izdüşümü ve eğrilik hesabı
├── /mpc                          # Model Predictive Control (LPV-ZOH QP)
│   ├── mpc_controller.m          # Tune edilmiş yanal MPC (Np=18, Nc=5, ZOH, r_ref)
│   └── YanalMPC.m                # Ortak simülasyon uyarlayıcı sınıfı
├── /lqr                          # Linear Quadratic Regulator (Gain-Scheduled dlqr)
│   ├── lqr_controller.m          # Bryson kuralı ile hıza bağlı LQR
│   └── YanalLQR.m                # Ortak simülasyon uyarlayıcı sınıfı
├── /ndi                          # Nonlinear Dynamic Inversion
│   ├── ndi_controller.m          # Arctan kayma açılı cebirsel dinamik tersinme
│   └── YanalNDI.m                # Ortak simülasyon uyarlayıcı sınıfı
├── /smc                          # Sliding Mode Control (Sınır tabakalı kayan kip)
│   ├── smc_controller.m          # Ortak fonksiyon arayüzü (YanalSMC sarmalayıcısı)
│   ├── YanalSMC.m                # Belirsizlik aralıklı (70-150 kN/rad) Yanal SMC sınıfı
│   └── smc_deneme.m              # SMC-MPC karşılaştırması ve kuru/ıslak gürbüzlük testleri
├── /cbf                          # Boylamasına güvenlik ve FSM-CBF-CLF-QP katmanı
│   ├── BoylamasinaCBF.m          # Genel amaçlı boylamasına CBF-CLF-QP sınıfı
│   ├── sollama_cbf_adimi.m       # Şerit değişimi fizibilite testi (e in {0,1}), h_diag ve QP
│   ├── mkm_cbf_deneme_main.m     # Tekil S1-S4 deney çalıştırıcı, MAT kaydı ve tanı grafikleri
│   ├── mkm_cbf_deneme.m          # Özgün referans FSM/CBF deneyi
│   └── YanalCBF.m                # Modüler YanalCBF kontrolcü sınıfı
├── /simulasyon                   # Ortak simülasyon çekirdeği
│   ├── SurusSimulasyonu.m        # Konsol, kokpit, video ve benchmark için tek sürüş adımı
│   ├── sollama_senaryosu_kur.m   # S1-S4 senaryoları için ortak şablon kurucu
│   ├── senaryo_katalogu.m        # Aktif senaryo listesi (S1-S4)
│   ├── trafik_ilerlet.m          # Ego farkındalıklı çevre trafik ve S4 ani fren mantığı
│   └── sollama_sonucu.m          # Makale performans, konfor, kararlılık ve güvenlik metrikleri
├── /ui                           # İnteraktif kokpit, video kaydı ve makale grafikleri
│   ├── mkm_arayuz_kokpit.m       # 3D Chase + 2D + dinamik telemetri + 4 kontrolcülü hayalet modu
│   ├── kokpit_video_kaydet.m     # Arka planda (headless) kasmadan 1280x720 MP4 kaydedici
│   ├── arac_gorsel_yardimcisi.m  # hgtransform GPU dönüşümlü 3D/2D araç ve yol çizicisi
│   ├── makale_ciktilari_uret.m   # CSV, MAT, LaTeX tabloları ve Fig 1-5 (PNG/PDF) üreticisi
│   ├── sollama_grafikleri.m      # Tekil deney yörünge, kontrolcü tanı grafikleri ve MP4
│   ├── sollama_yolu_ciz.m        # Canlı filtrelenmiş sollama referans çizimi
│   ├── canli_gorsel_baslat.m     # Konsol modu canlı pencere başlatıcısı
│   └── canli_gorsel_guncelle.m   # Konsol modu canlı güncelleyicisi
├── /cikti                        # Senaryo PNG grafikleri, özet grafik ve kokpit MP4 kayıtları
├── /paper_outputs                # test.m sonunda üretilen makale tablo, CSV, MAT ve şekilleri
├── AracModel.m                   # 4-DOF doğrusal olmayan dinamik bisiklet modeli (10 alt adımlı RK4)
├── OtonomKararPlanlayici.m       # Sollama karar mantığı (FSM) ve 2. derece kritik sönümlü referans filtresi
├── senaryo1.m                    # S1: Nominal (Kuru asfalt, 14 -> 22 m/s)
├── senaryo2.m                    # S2: Yüksek Hız (Kuru asfalt, 18 -> 30 m/s)
├── senaryo3.m                    # S3: Yağmurlu Zemin (%50 tutunma kaybı, Plant Ca = 75 kN/rad)
├── senaryo4.m                    # S4: Acil Kaçınma / Manevra İptali (L -> BL) ve Toparlanma
├── main.m                        # Ana başlatıcı (kokpit veya konsol modu)
├── mkm_arayuz.m                  # Kokpit başlatıcı fonksiyonu
├── proje_yollari.m               # Tüm alt klasörleri MATLAB arama yoluna ekler
├── startup.m                     # MATLAB açılış yol yapılandırması
└── test.m                        # 4 senaryo x 5 kontrolcü benchmark + paper_outputs/ üretimi
```

> [!NOTE]
> LQR için **Control System Toolbox** (`dlqr`), CBF-CLF-QP ve MPC için **Optimization Toolbox** (`quadprog`) gerekir.

---

## 2. Test Senaryoları (`S1`–`S4`)

Tüm senaryolar 3 şeritli otoyolda (`LANE_WIDTH = 3.0 m`), 6 hareketli çevre aracı ile `dt = 0.05 s` (20 Hz), `40 s` süre ve `rng(42)` başlangıcıyla çalışır.

| Kod | Dosya | Başlangıç → Hedef Hız | Plant $C_\alpha$ / Nominal | Özel Koşul |
| :---: | :--- | :---: | :---: | :--- |
| **S1** | `senaryo1.m` | `14 → 22 m/s` | `150 / 150 kN/rad` | Nominal kuru asfalt çoklu sollama (`LOOKAHEAD_BLOCK = 55 m`) |
| **S2** | `senaryo2.m` | `18 → 30 m/s` | `150 / 150 kN/rad` | Yüksek hız kararlılık testi (`LOOKAHEAD_BLOCK = 85 m`) |
| **S3** | `senaryo3.m` | `14 → 22 m/s` | `75 / 150 kN/rad` | %50 tutunma kaybı — model belirsizliği gürbüzlük testi (S1 ile aynı trafik) |
| **S4** | `senaryo4.m` | `14 → 22 m/s` | `150 / 150 kN/rad` | Sollama (`L`) başladıktan `1.0 s` sonra hedef araç ani fren (`-6 m/s²`, `2.5 s`) → `BL` manevra iptali ve toparlanma |

---

## 3. Araç Modeli, Güvenlik Katmanı ve Kontrolcüler

- **Ortak 4-DOF Araç Modeli (`AracModel.m`):** Durum vektörü $x = [X, Y, \psi, v_x, v_y, r]^T$, doğrusal olmayan $\arctan$ kayma açıları, 10 alt adımlı RK4 entegrasyonu ve ortak eyleyici kısıtları ($|\delta| \le 15^\circ$, $|\dot{\delta}| \le 25^\circ/\text{s}$, $|a_x| \le 0.3g$).
- **Üst Katman FSM + Boylamasına CBF-CLF-QP (`OtonomKararPlanlayici.m`, `cbf/sollama_cbf_adimi.m`):** `ACC / L / R / BL / BR` durum makinesi, 2 değişkenli QP (`u = [a; delta_v]`), şerit fizibilite testi ($e \in \{0,1\}$), `fc/ft/bt` bariyer kayıtları ve kritik sönümlü 2. derece referans filtresi ($\omega = 1.1\text{ rad/s}, \zeta = 1.0$).
- **Yanal Kontrolcüler:**
  - **LQR (`lqr/lqr_controller.m`):** Hıza bağlı ZOH ayrıklaştırma ve Bryson kuralı ile çevrimiçi `dlqr` kazanç çizelgeleme.
  - **NDI (`ndi/ndi_controller.m`):** Kritik sönümlü kutup atama ($\omega_n = 1.5, \zeta = 1.0$) ve $\arctan$ kayma dinamiği tersinmesi.
  - **MPC (`mpc/mpc_controller.m`):** ZOH ayrıklaştırmalı yoğunlaştırılmış QP (`Np = 18`, `Nc = 5`, `Q = diag([80, 1.5, 25, 1.5])`, `R = 10`, `R_delta = 150`, `W_ay = 0.15`, yumuşak `ay_max = 4.0 m/s²`), `r_ref` savrulma hızı ve Frenet `e_y_dot` takibi.
  - **SMC (`smc/YanalSMC.m`, `smc/smc_controller.m`):** $C_\alpha \in [70, 150]\text{ kN/rad}$ belirsizlik aralığına göre tasarlanmış sınır tabakalı ($\text{sat}(s/\Phi)$) kayan kip kontrolcüsü.

---

## 4. Kokpit Arayüzü ve Arka Plan Video Kaydı

- **Performanslı 3D/2D Görselleştirme (`ui/mkm_arayuz_kokpit.m`, `ui/arac_gorsel_yardimcisi.m`):**
  - `hgtransform` GPU dönüşümlü araçlar, tam opak 2 noktalı düz otoyol, `uipanel` + dikdörtgen kırpmalı (`ClippingStyle = 'rectangle'`) yüksek açılı 3D Chase Camera (`h = 6.5 m`, `camva = 48°`) ve orantılı 2D kuşbakışı görünümü.
  - Gerçek zamanlı kare atlama (frame-pacing) ve yalnızca sınır değiştiğinde güncellenen dinamik Y-eksenli telemetri grafikleri (`δ`, `e_y`, `Risk`).
- **Eş Zamanlı 4 Kontrolcü "Hayalet" Modu:**
  - Üst çubuktaki **`4 Kontrolcü`** düğmesi veya `mkm_arayuz('senaryo1', 'hepsi')` ile **MPC, NDI, LQR ve SMC** yarı saydam hayaletler olarak üst üste izlenebilir.
  - Herhangi bir grafikteki **legend** öğesine tıklayarak ilgili kontrolcüyü 3D/2D araçlar, yörünge izleri ve tüm telemetri grafiklerinde senkronize olarak açıp kapatabilirsiniz.
- **Kasmadan MP4 Video Kaydı (`ui/kokpit_video_kaydet.m`):**
  - Kokpitteki **`🎬 Video`** düğmesiyle veya komut satırından penceresiz (headless) olarak `1280×720` MPEG-4 video kaydedilebilir.

---

## 5. Güncel Benchmark Sonuçları (`S1`–`S4`)

`test.m` ile alınan `paper_outputs/summary_metrics.csv` özeti (tüm koşularda `QP Fail = 0`, çarpışma sayısı `0`):

| Senaryo | Kontrolcü | $\text{RMSE}_{\text{ref}}$ (cm) | Max OS (%) | $T_s$ (s) | $\max\|a_y\|$ (m/s²) | $\max\|j_y\|$ (m/s³) | $\max\|\beta\|$ (°) | Doyum (%) | Ort. CPU (ms) | $d_{\min}$ (m) |
| :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| **S1** | LQR | 19.53 | 0.00 | 5.90 | 1.47 | **5.4** | 0.38 | 0.0 | 2.01 | 1.13 |
| **S1** | NDI | **1.52** | 0.00 | **5.33** | 3.58 | 39.7 | 0.91 | 0.8 | **0.06** | 1.13 |
| **S1** | MPC | 2.02 | 0.00 | 5.35 | 2.94 | 23.1 | 0.84 | 0.0 | 2.16 | 1.13 |
| **S1** | SMC | 21.66 | 0.00 | 6.08 | **1.26** | 8.0 | **0.35** | 0.0 | 0.06 | 1.13 |
| **S2** | LQR | 18.86 | 0.00 | 5.90 | 1.54 | **5.1** | 0.23 | 0.0 | 1.26 | 1.13 |
| **S2** | NDI | **1.50** | 0.00 | **5.33** | 3.62 | 39.7 | 0.63 | 0.6 | 0.04 | 1.13 |
| **S2** | MPC | 2.16 | 0.00 | 5.35 | 2.78 | 19.8 | 0.52 | 0.0 | 1.73 | 1.13 |
| **S2** | SMC | 20.94 | 0.00 | 6.07 | **1.31** | 8.0 | **0.20** | 0.0 | **0.04** | 1.13 |
| **S3** | LQR | 19.94 | 0.00 | 5.85 | 1.49 | **3.5** | 0.51 | 0.0 | 0.93 | 1.13 |
| **S3** | NDI | 10.27 | 1.64 | **4.12** | 1.93 | 19.8 | 0.74 | 0.8 | 0.04 | 1.10 |
| **S3** | MPC | **4.12** | **0.00** | 5.30 | 2.29 | 12.1 | 0.87 | **0.0** | 1.62 | 1.13 |
| **S3** | SMC | 21.99 | 0.00 | 6.03 | **1.22** | 5.3 | **0.47** | 0.0 | **0.03** | 1.13 |
| **S4** | LQR | 17.51 | 0.00 | 5.90 | 1.82 | **8.0** | 0.59 | 0.0 | 0.89 | 0.75 |
| **S4** | NDI | **1.31** | 0.00 | **5.30** | 3.93 | 39.7 | 1.14 | 0.8 | 0.03 | 0.89 |
| **S4** | MPC | 1.95 | 0.00 | 5.35 | 3.46 | 27.5 | 1.11 | **0.0** | 1.58 | **0.89** |
| **S4** | SMC | 18.85 | 0.00 | 6.10 | **1.61** | 12.6 | **0.53** | 0.0 | **0.02** | 0.70 |

---

## 6. Kullanım Kılavuzu

```matlab
% 0. Proje yollarını ekle
startup;

% 1. İnteraktif kokpit (tekli veya 4 kontrolcü hayalet modu)
main;                                   % Varsayılan kokpiti açar
mkm_arayuz('senaryo1', 'hepsi');        % 4 kontrolcü (MPC+NDI+LQR+SMC) hayalet modu
mkm_arayuz('senaryo4', 'mpc');          % S4 Acil Kaçınma tekli MPC görünümü

% 2. Arka planda kasmadan kokpit MP4 video kaydı (cikti/ klasörüne)
kokpit_video_kaydet('senaryo1', 'hepsi');
kokpit_video_kaydet('senaryo4', 'mpc', '', struct('adim_atla', 1)); % 20 FPS

% 3. Toplu benchmark (20 senaryo grafiği -> cikti/, makale tablo & şekilleri -> paper_outputs/)
test;

% 4. Tekil senaryo tanı grafikleri, MAT ve animasyon kaydı
res = mkm_cbf_deneme_main('MPC', 'S4', false);      % Grafikler + results_MPC_S4.mat
res = mkm_cbf_deneme_main('NDI', 'S2', true, true); % Ek olarak Animation_NDI_S2.mp4

% 5. SMC - MPC karşılaştırma ve gürbüzlük denemesi
smc_deneme();
smc_deneme({'kuru25', 'islak25', 'kuru30', 'islak30'}, struct(), 'smc_grafikler');
```
