# MKM 505E Otonom Araç Yanal ve Boylamasına Kontrol Projesi Dokümantasyonu

Bu belge, **MKM 505E İleri Mekatronik Kontrol Yöntemleri** dersi kapsamında geliştirilen nesne tabanlı, modüler otonom araç yanal/boylamasına kontrol ve senaryo karşılaştırma platformunun detaylı mimari, teorik, 3D görselleştirme, ortak araç modeli ve test dokümantasyonudur.

---

## 1. Proje Dizin Yapısı ve Modüler Mimari

Proje, genişletilebilir, nesne yönelimli (OOP) ve temiz bir klasör yapısında kurgulanmıştır:

```text
/mkm_proje
├── /utils                 # [YENİ] Genel Matematiksel ve Kontrol Yardımcı Fonksiyonları
│   ├── aci_normallestir.m # [-pi, pi] açı normalizasyonu (Tüm kontrolcüler ve modeller için ortak)
│   └── doyur.m            # Saturation / sınırlandırma fonksiyonu
├── /mpc                   # Nesne tabanlı Yanal MPC kontrolcüsü
│   └── YanalMPC.m         # Çekirdek classdef YanalMPC sınıfı (Titreşimsiz, yumuşatılmış QP)
├── /cbf                   # CBF-CLF-QP kontrolcü altyapısı (mkm_cbf_deneme korunmuştur)
│   ├── BoylamasinaCBF.m   # Boylamasına Hız ve Kaza Önleme Bariyer Sınıfı (CBF-CLF-QP)
│   ├── mkm_cbf_deneme.m   # Orijinal FSM, CBF bariyer ve trafik simülasyonu
│   └── YanalCBF.m         # Modüler YanalCBF kontrolcü sınıfı
├── /lqr                   # [BOŞ] LQR kontrolcüsü için ayrılmış modül klasörü
├── /ndi                   # [BOŞ] NDI (Nonlinear Dynamic Inversion) için ayrılmış klasör
├── /smc                   # Nesne tabanlı Yanal SMC (Sliding Mode Control) kontrolcüsü
│   ├── YanalSMC.m         # Çekirdek classdef YanalSMC sınıfı (Sınır tabakalı kayan kip)
│   └── smc_deneme.m       # SMC-MPC karşılaştırması ve kuru/ıslak gürbüzlük testleri
├── /ui                    # Kullanıcı Arayüzü ve Canlı Görselleştirme Modülü
│   ├── mkm_arayuz.m       # İnteraktif Kokpit Arayüzü (3D Chase, Hız Slider, HUD, Butonlar)
│   ├── arac_gorsel_yardimcisi.m # Yüksek sadakatli 3D araç meşleri ve yol çizicisi
│   ├── canli_gorsel_baslat.m    # Canlı görselleştirme pencereleri başlatıcısı
│   └── canli_gorsel_guncelle.m  # 3D tekerlek dönüşü, kamera ve telemetri güncelleyicisi
├── /cikti                 # Elde edilen tüm PNG grafikleri ve simülasyon kayıtları (/çıktı kavşağı)
│   ├── karsilastirma_ozeti.png
│   ├── senaryo1_mpc.png ... senaryo5_mpc.png
│   └── senaryo1_cbf.png ... senaryo5_cbf.png
├── AracModel.m            # Ortak Araç Dinamik Modeli Sınıfı (Tüm kontrolcüler için ortak)
├── OtonomKararPlanlayici.m# Ortak Davranış Karar & Dinamik Waypoint Planlayıcısı
├── senaryo1.m             # Senaryo 1: Kritik Yüksek Hızlı Uzun Geyik Testi (ISO 3888-2 DLC @ 90 km/h - 650 m)
├── senaryo2.m             # Senaryo 2: Islak/Kaygan Zeminde Uzun Acil Kaçınma ve Model Belirsizliği (500 m)
├── senaryo3.m             # Senaryo 3: Yüksek Hızlı Çoklu Araç Slalom ve Otoyol Makas (750 m)
├── senaryo4.m             # Senaryo 4: Yüksek Hızlı Geniş Viraj İçi Acil Kaçınma (550 m, R=150 m)
├── senaryo5.m             # Senaryo 5: Uzun Parkurlu Agresif S-Virajları (Chicane) ve Rezonans Testi (600 m)
├── main.m                 # Ana başlatıcı (Kokpit arayüzü veya konsol modu)
├── test.m                 # Tüm kontrolcüleri 5 senaryoda koşturan karşılaştırmalı benchmark scripti
└── startup.m              # MATLAB ortam yollarını otomatik yapılandıran script
├── main.m                 # Ana başlatıcı (Kokpit arayüzü veya konsol modu)
├── test.m                 # Tüm kontrolcüleri 5 senaryoda koşturan karşılaştırmalı benchmark scripti
└── startup.m              # MATLAB ortam yollarını otomatik yapılandıran script
```

> [!NOTE]
> `/çıktı` klasör adı için Türkçe karakter desteği amacıyla Windows NTFS kavşağı (junction) tanımlanmış olup `/cikti` ve `/çıktı` aynı dizini temsil eder.

---

## 2. Ortak Araç Modeli (`AracModel.m`)

Tüm kontrolcülerin (MPC, CBF, SMC ve gelecekte LQR, NDI) ortak bir fiziksel araç dinamik gövdesi üzerinden simüle edilmesi için `AracModel` sınıfı geliştirilmiştir.

### 2.1 Model Özellikleri
- **Durum Vektörü ($x$):**
  $$x = \begin{bmatrix} X & Y & \psi & v_x & v_y & r \end{bmatrix}^T$$
- **Dinamik Bisiklet Modeli (Dynamic Bicycle Model):**
  Ön ve arka dingil yanal lastik kuvvetleri doğrusal lastik modeli üzerinden hesaplanır:
  $$\alpha_f = \delta - \frac{v_y + L_f r}{v_x}, \quad \alpha_r = -\frac{v_y - L_r r}{v_x}$$
  $$F_{yf} = 2 C_{\alpha f} \alpha_f, \quad F_{yr} = 2 C_{\alpha r} \alpha_r$$
  $$\dot{v}_y = \frac{F_{yf} \cos(\delta) + F_{yr}}{M} - v_x r$$
  $$\dot{r} = \frac{L_f F_{yf} \cos(\delta) - L_r F_{yr}}{I_z}$$
- **Kontrolcülere Durum-Uzay Matrisleri Sağlama:**
  Herhangi bir yanal kontrolcü için `durum_uzay_matrisleri_al(vx, dt)` metodu sürekli $(A, B)$ ve ayrık $(A_d, B_d)$ matrislerini anında üretir.
- **Eyleyici Sınırları ve Güvenlik:**
  Maksimum direksiyon açısı ($|\delta| \le 25^\circ$) ve eyleyici hız limiti ($|\dot{\delta}| \le 40^\circ/\text{s}$) fiziksel kısıt olarak kontrol edilir.

---

## 3. Ortak Otonom Karar ve Waypoint Planlayıcısı (`OtonomKararPlanlayici.m`)

Otonom aracın çevresel algı ve durum farkındalığına dayalı olarak ortak karar almasını ve yerel rota planlamasını yürütür:
- **Çevresel Farkındalık:** Öndeki araçlar ve statik engeller için anlık mesafe ($d_x$) ve Çarpışma Zamanı (TTC) hesaplar.
- **Durum Makinesi (FSM):**
  - `SERIT_KORUMA`: Güvenli sürüş koşullarında nominal koridor takibi.
  - `HIZ_AZALTMA`: Öndeki yavaş araç takip mesafesine girdiğinde frenleme/yavaşlama tavsiyesi.
  - `SOLLAMA_SOL`: Sol şerit boş ise 5. derece polinom yumuşatmasıyla sol şeride geçiş.
  - `SAGA_DONUS`: Sollama tamamlandıktan sonra güvenli mesafede sağ şeride dönüş.
  - `ACIL_DURMA`: Kritik TTC (< 1.5s) durumlarında maksimum frenleme uyarısı.
- **Dinamik Waypoint Üretimi:** Kural tabanlı benchmark testlerinde standart pist geometrisini bozmamak adına `dinamik_waypoint_uret_aktif` bayrağı ile dinamik rota değiştirme yönetilir.

---

## 4. İki Seviyeli Çözülmüş (Decoupled) Kontrol: Boylamasına CBF + Yanal MPC

Sistem, otonom araç mekatroniğinde modern standart olan hibrit kontrol mimarisine sahiptir:
1. **Yanal Kontrol (Lateral Tracking) -> `YanalMPC.m`:**
   - 15 adımlık öngörü ufku ($N_p=15$) ve 5 adımlık kontrol ufku ($N_c=5$) ile optimize direksiyon açısı $\delta$ üretir.
   - QP içerisinde direksiyon değişim ağırlığı ($R_\Delta = 150.0$), sürekli eğrilik interpolasyonu ve EPS düşük geçiren filtre ile direksiyon titreşimleri (chattering) sıfırlanmıştır.
2. **Boylamasına Kontrol (Longitudinal Safety) -> `BoylamasinaCBF.m`:**
   - Hız takibi (CLF) ve kaza önleme bariyeri (CBF) ile optimum ivme/frenleme $a_{opt}$ üretir.
   - Öndeki çevre araçlar veya bariyerlerle olan güvenli takip mesafesini mutlak olarak garanti eder.

### 4.1 Yanal SMC (`YanalSMC.m`)

Yanal MPC yerine seçilebilen, lastik rijitliği belirsizliğine karşı tasarlanmış kayan kipli kontrolcüdür. Boylamasına kontrol için aynı `BoylamasinaCBF` sınıfını kullanır. Kokpit menüsünden, `main.m` içinde `secilen_yanal_kontrolcu = 'smc'` ile ve `test.m` üzerinden çalışır.

- **Kayan yüzey ve hata dinamiği:**
  $$s = \dot{e}_y + \lambda_1 e_y + \lambda_2 e_\psi, \quad \ddot{e}_y = f_y + g_y \delta - v_x^2 \kappa$$
- **Kontrol kuralı:** Titreşimi azaltmak için $\text{sgn}$ yerine sınır tabakalı $\text{sat}$ kullanılır:
  $$\delta = \frac{\hat{u} - K\,\text{sat}(s/\Phi)}{\hat{g}}, \quad \hat{u} = v_x^2 \kappa - \hat{f} - \lambda_1 \dot{e}_y - \lambda_2 \dot{e}_\psi$$
- **Belirsizlik modeli:** Gerçek zemin rijitliği (`senaryo.arac.CAF`) kontrolcüye verilmez. $\hat{f}$ ve $\hat{g}$, $C_\alpha \in [70, 150]\text{ kN/rad}$ aralığının geometrik ortalamasıyla ($\approx 102.5\text{ kN/rad}$) hesaplanır.
- **Eyleyici sınırları:** Açı ve açısal hız sınırları kontrolcü içinde de uygulanır. Yol eğriliği ileri beslemesi $0.85g$ yanal ivme talebiyle sınırlıdır.

| Parametre | Alan adı | Değer |
| :---: | :---: | :---: |
| Yanal hata ağırlığı $\lambda_1$ | `lambda_1` | $3.0\text{ 1/s}$ |
| Sapma hatası ağırlığı $\lambda_2$ | `lambda_2` | $5.0\text{ m/(s·rad)}$ |
| Gürbüzlük kazancı $K$ | `K` | $5.0\text{ m/s}^2$ |
| Sınır tabakası $\Phi$ | `Phi` | $0.5\text{ m/s}$ |

> [!WARNING]
> Sınır tabakası içinde davranışı $K/\Phi$ oranı belirler. $K/\Phi = 13.3$ değerinde hız doyumlu limit çevrimi görüldüğü için oran $10$ seçilmiştir. Ölçüm gürültüsü payı düşüktür: varsayılan gürültünün ($1\sigma$: $y$ 2 cm, $\psi$ 0.1°, $v_y$ 0.02 m/s, $r$ 0.1°/s) iki katında araç yoldan $0.4$-$3\text{ m}$ sapabilmiştir. Bölüm 6.1'deki sonuçlar gürültüsüzdür.

---

## 5. Gerçek Zamanlı 3D Görselleştirme ve Çok Şeritli Otoyol

Görselleştirme altyapısı `/ui/arac_gorsel_yardimcisi.m` ve `ui/mkm_arayuz.m` altında modernize edilmiştir:
- **Doğru Yol Sınırları ve Şerit Çizgileri:**
  Her senaryo için asfaltın fiziksel sol/sağ sınırları (`yol_sol_sinir`, `yol_sag_sinir`) ve şerit ayırıcı beyaz çizgiler (`serit_cizgileri`) bağımsız modellenmiştir. Böylece trafik araçlarının yol dışına taşma hatası tamamen giderilmiştir.
- **3D Gerçekçi Araç Modelleri:**
  - Kırmızı metalik ego araç, çok renkli çevre araçlar (mavi, gümüş, turuncu, siyah, yeşil).
  - Şeffaf pencereli aerodinamik kabin, ön farlar, stop lambaları.
  - Dinamik olarak yönlendirilen ön tekerlekler: $\psi + \delta$ açısıyla gerçek zamanlı direksiyon hareketi.
  - Çevre araçların üzerinde kendi bağımsız yönelim açıları ($\psi_{sv}$) ve canlı hız etiketleri.
- **3D Chase Kamera (Arkadan Takip):**
  Aracın $14.5\text{ m}$ arkasından ve $4.0\text{ m}$ yukarısından pürüzsüz takip açısı.

---

## 6. Karşılaştırmalı Benchmark Test Sonuçları (`test.m`)

Tüm 5 senaryoda aktif kontrolcülerin benchmark sonuçları:

| Senaryo | Kontrolcü | $|e_y|_{maks}$ [m] | $e_{y,rms}$ [m] | $|\delta|_{maks}$ [$^\circ$] | $|\dot{\delta}|_{maks}$ [$^\circ/\text{s}$] | $|a_y|_{maks}$ [g] | Risk$_{\text{maks}}$ | Ort. Süre |
| :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| **Senaryo 1 (Geyik)** | **MPC** | **$0.0552$** | **$0.0222$** | $1.32^\circ$ | $5.59^\circ/\text{s}$ | $0.30g$ | $31.5$ | $1.03\text{ ms}$ |
| Senaryo 1 (Geyik) | CBF | $0.7654$ | $0.3298$ | $1.01^\circ$ | $3.45^\circ/\text{s}$ | $0.25g$ | $29.5$ | $0.36\text{ ms}$ |
| **Senaryo 2 (Islak)** | **MPC** | **$0.0644$** | **$0.0174$** | $1.42^\circ$ | $4.19^\circ/\text{s}$ | $0.16g$ | $25.2$ | $0.70\text{ ms}$ |
| Senaryo 2 (Islak) | CBF | $0.6680$ | $0.2788$ | $1.14^\circ$ | $3.19^\circ/\text{s}$ | $0.13g$ | $32.9$ | $0.27\text{ ms}$ |
| **Senaryo 3 (Makas)** | **MPC** | **$0.0339$** | **$0.0131$** | $1.49^\circ$ | $4.41^\circ/\text{s}$ | $0.27g$ | $16.9$ | $0.60\text{ ms}$ |
| Senaryo 3 (Makas) | CBF | $2.0354$ | $0.5932$ | $16.44^\circ$ | $256.5^\circ/\text{s}$ | $2.02g$ | $78.0$ | $0.34\text{ ms}$ |
| **Senaryo 4 (Viraj)** | **MPC** | **$0.1321$** | **$0.0367$** | $2.73^\circ$ | $37.66^\circ/\text{s}$ | $0.36g$ | $36.6$ | $0.54\text{ ms}$ |
| Senaryo 4 (Viraj) | CBF | $2.5902$ | $1.5061$ | $24.57^\circ$ | $386.2^\circ/\text{s}$ | $2.85g$ | $75.0$ | $0.27\text{ ms}$ |
| **Senaryo 5 (Şikan)** | **MPC** | **$0.3752$** | **$0.0621$** | $7.58^\circ$ | $40.0^\circ/\text{s}$ | $0.89g$ | $41.0$ | $0.56\text{ ms}$ |
| Senaryo 5 (Şikan) | CBF | $0.5196$ | $0.2924$ | $6.11^\circ$ | $122.2^\circ/\text{s}$ | $0.98g$ | $38.1$ | $0.23\text{ ms}$ |

Tüm grafikler otomatik olarak `/cikti/` klasörüne kaydedilmiştir.

### 6.1 SMC Sonuçları

> [!NOTE]
> Bu sonuçlar güncel senaryolarla alınmıştır. S1, S2, S4 ve S5 senaryoları değiştiği için yukarıdaki MPC ve CBF satırlarıyla doğrudan karşılaştırılmamalıdır; karşılaştırma için `test.m` veya `smc_deneme.m` çalıştırılmalıdır.

| Senaryo | $|e_y|_{maks}$ [m] | $e_{y,rms}$ [m] | $|\delta|_{maks}$ [$^\circ$] | $|\dot{\delta}|_{maks}$ [$^\circ/\text{s}$] | $|a_y|_{maks}$ [g] | Çarpışma |
| :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| Senaryo 1 (Geyik) | $0.0106$ | $0.0052$ | $1.23^\circ$ | $11.1^\circ/\text{s}$ | $0.27g$ | $0$ |
| Senaryo 2 (Islak) | $0.0413$ | $0.0200$ | $1.25^\circ$ | $5.62^\circ/\text{s}$ | $0.15g$ | $0$ |
| Senaryo 3 (Makas) | $0.0061$ | $0.0025$ | $1.42^\circ$ | $6.94^\circ/\text{s}$ | $0.26g$ | $0$ |
| Senaryo 4 (Viraj) | $0.0096$ | $0.0050$ | $3.68^\circ$ | $40.0^\circ/\text{s}$ | $0.49g$ | $0$ |
| Senaryo 5 (Şikan) | $0.0055$ | $0.0021$ | $2.45^\circ$ | $5.04^\circ/\text{s}$ | $0.38g$ | $0$ |

Senaryo 4'teki $40^\circ/\text{s}$ tek adımlık bir tepedir ve viraj çıkışındaki eğrilik sıçramasından kaynaklanır.

**Gürbüzlük testleri** (`smc_deneme`, Senaryo 1 yolu, engelsiz):

| Test | Hız | $C_\alpha$ [kN/rad] | $|e_y|_{maks}$ [m] | $|\dot{\delta}|_{maks}$ [$^\circ/\text{s}$] |
| :---: | :---: | :---: | :---: | :---: |
| `kuru25` | $25\text{ m/s}$ | $150$ | $0.0106$ | $11.1^\circ/\text{s}$ |
| `islak25` | $25\text{ m/s}$ | $70$ | $0.0846$ | $13.3^\circ/\text{s}$ |
| `kuru30` | $30\text{ m/s}$ | $150$ | $0.0195$ | $18.4^\circ/\text{s}$ |
| `islak30` | $30\text{ m/s}$ | $70$ | $0.1240$ | $22.1^\circ/\text{s}$ |

---

## 7. Kullanım Kılavuzu

### 7.1 Çalıştırma ve Arayüz
```matlab
cd('mkm_proje');

% 1. Yollari eklemek icin:
startup;

% 2. İnteraktif GUI Kokpitini baslatmak icin:
main;
```

### 7.2 Karşılaştırmalı Benchmark Testleri
```matlab
cd('mkm_proje');
test;
```
Tüm 15 senaryo/kontrolcü grafiği ve `karsilastirma_ozeti.png` dosyası doğrudan `/cikti/` klasörüne kaydedilir.

### 7.3 SMC Denemeleri
`smc_deneme`, SMC ve MPC'yi aynı döngüde karşılaştırır; `test.m` ve `/cikti/` klasörüne dokunmaz.
```matlab
addpath('smc');

% Tüm senaryolar, varsayılan kazançlar
smc_deneme();

% Seçili senaryolarda kazanç değişikliği
smc_deneme([1 2], struct('K', 4));

% Kuru/ıslak gürbüzlük testleri, grafikler klasöre kaydedilir
smc_deneme({'kuru25', 'islak25', 'kuru30', 'islak30'}, struct(), 'smc_grafikler');
```

---

`smc` dalında `main`'e göre nelerin değiştiği için bkz. [SMC_DEGISIKLIKLER.md](SMC_DEGISIKLIKLER.md).
