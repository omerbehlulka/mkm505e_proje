# `smc` Dalındaki Değişiklikler (`main` ile Karşılaştırma)

Bu belge, `smc` dalında yapılan değişiklikleri `main` dalıyla karşılaştırır. Karşılaştırma 24.11.2026 tarihinde GitHub'daki `main` dalına (`v0.0.1`, commit `8e6cc77`) göre yapılmıştır. O tarihte `main`'e başka bir değişiklik gönderilmemişti; `main`'e sonradan eklenen değişiklikler bu karşılaştırmada yer almaz.

## 1. Özet

| Konu | `main` (`v0.0.1`) | `smc` dalı |
| :--- | :--- | :--- |
| Yanal kontrolcüler | MPC, CBF | MPC, CBF, **SMC** |
| Kurulmamış kontrolcü (LQR, NDI) | `test.m` sessizce atlıyor, kokpit seçime izin veriyor | `test.m` hata veriyor, kokpit ve `main.m` uyarıp önceki seçimde kalıyor |
| Çarpışma ölçümü | Yok | `test.m` tablosunda `Carpisma` sütunu; kokpit ve konsol modunda risk 100 ve `ÇARPIŞMA` uyarısı |
| Direksiyon metrikleri | Kontrolcünün komut ettiği açı | Araca uygulanan açı (açı ve hız sınırlarından sonra) |
| `main.m` konsol modu | Çöküyor (`Unrecognized field name "hist_sure"`) | Çalışıyor |
| Kokpitte MPC'nin lastik modeli | Senaryonun gerçek $C_\alpha$ değeri | Sabit nominal $150\text{ kN/rad}$ (`test.m` ile aynı) |
| S1, S2 engelleri | Araç engelin içinden geçiyor | Araç şeridi değiştirdikten sonra engele varıyor |
| S4 şerit değişimi | "3,5 m" denen değişim yaklaşık 1 m | Gerçekten 3,5 m |
| S5 yol kırığı | $x=50$ ve $x=450$'de köşe (3,7 g yanal ivme talebi) | Yumuşak giriş ve çıkış (0,37 g) |

## 2. Yeni Dosyalar

| Dosya | Görevi |
| :--- | :--- |
| `smc/YanalSMC.m` | Yanal SMC kontrolcüsü (README, Bölüm 4.1) |
| `smc/smc_deneme.m` | SMC ve MPC'yi aynı döngüde karşılaştırır, kuru/ıslak gürbüzlük testleri (README, Bölüm 7.3) |
| `utils/carpisma_guncelle.m` | Ego ile engel/araç arasındaki çarpışmayı bulur. Ego gövdesine göre dikdörtgen örtüşme testi yapar; engellerin boyutu tanımlı olmadığı için ego ile aynı boyutta kabul edilir |

## 3. Değişen Dosyalar

**`test.m`**
- SMC kurulumu eklendi. Gerçek zemin rijitliği (`senaryo.arac.CAF`) SMC'ye bilerek verilmez.
- Kurulumu olmayan bir kontrolcü listede kalırsa artık `Kontrolcu kurulumu eksik` hatası verir. **LQR ve NDI'yı ekleyecekler kurulumlarını buraya da yazmalı.**
- Çarpışma sayılıyor ve tabloya `Carpisma` sütunu eklendi.
- Direksiyon açısı kaydı `delta` (komut) yerine `arac.delta` (uygulanan açı) oldu. Önceki ölçümde CBF için 40°/s sınırını aşan, fiziksel olarak imkânsız değerler (S4'te 549°/s) çıkıyordu.

**`main.m`**
- `secilen_yanal_kontrolcu = 'smc'` çalışıyor. LQR ve NDI hâlâ uyarı veriyor.
- Konsol modu düzeltildi: `ego` bir struct kopyası olduğu için `ego.hist_*` dizilerine ekleme yapılması hem `hist_sure` hatasına hem de canlı grafiklerde boyut uyuşmazlığına yol açıyordu. Kayıtlar zaten `AracModel` içinde tutulduğu için bu blok kaldırıldı, hesaplama süresi ayrı bir dizide tutuluyor.
- Çarpışma anında risk 100 oluyor. Sonuç özetine çarpışma sayısı eklendi; çarpışma varsa değerlendirme `ÇARPIŞMA` yazıyor.

**`ui/mkm_arayuz_kokpit.m`**
- Kontrolcü menüsüne SMC eklendi. LQR veya NDI seçilince uyarı çıkıyor ve önceki seçime dönülüyor.
- Kokpitteki MPC artık senaryonun gerçek $C_\alpha$ değerini değil, `test.m`'deki gibi $150\text{ kN/rad}$ nominal değeri kullanıyor. Önceden ıslak zeminde (S2) MPC'ye gerçek değer verildiği için kokpit ve `test.m` farklı sonuç veriyordu.
- "Tekrar" düğmesi parkur bitince tek tıkla baştan oynatıyor.
- Çarpışma anında risk 100 oluyor; HUD sıfırlanana kadar kırmızı `ÇARPIŞMA: <nesne>` yazıyor.
- Yol sabitken (`dinamik_waypoint_uret_aktif = false`) HUD'da "Sollama" ve "Sağa Geri Dönüş" yerine `Yol Takibi` yazıyor. Bu kararlar yolu değiştirmediği için önceki yazı yanıltıcıydı.
- Senaryo değişince veya sıfırlanınca önceki koşunun yolları ve araçları haritada kalıyordu (`cla` gizli çizimleri silmiyor). Artık eksenler tamamen temizleniyor.
- Pencere tam ekran açılıyor.

**`ui/arac_gorsel_yardimcisi.m`**
- Engel ve araç yazıları, nesne görüş alanının dışındayken grafiğin dışına taşmıyor.

**`senaryo1.m`, `senaryo2.m`: engel konumları**

Referans yol sabit çizilmiş olduğu ve yanal kontrolcüler engelleri görmediği için, engel yolun üzerindeyse her kontrolcü engelin içinden geçiyordu. Engeller, araç şerit değişimini bitirdikten sonra varacağı yerlere taşındı.

| Senaryo | Engel | `main` | `smc` |
| :---: | :--- | :--- | :--- |
| S1 | Arıza Aracı 1 | $x=60$ | $x=110$ |
| S1 | Arıza Aracı 2 | $x=360$ | $x=410$ |
| S2 | 1. engel | $x=45$, $8\text{ m/s}$ giden "Yavaş Araç 1" | $x=95$, duran "Duran Araç 1" |
| S2 | Duran Araç 2 | $x=195$ | $x=245$ |

S2'deki yavaş araç, CBF'nin hızı $4,3\text{ m/s}$'ye kadar düşürmesine yol açıyordu; artık en düşük hız yaklaşık $18\text{ m/s}$.

**`senaryo4.m`: yol geometrisi**
- Önceki formül şerit değişimini viraj yarıçapına ekliyordu ($R + d$). Bu, yayın merkezini kaydırdığı için "3,5 m'lik şerit değişimi" yolda yalnızca yaklaşık 1 m'lik kaymaya dönüşüyordu.
- Artık iç şeridin merkezi bir taban çizgi olarak çiziliyor ve referans yol bu çizgiden dışa doğru paralel kaydırılıyor. Yol sınırları ve şerit çizgisi de taban çizgiye göre çiziliyor.
- Engel, iç şeritte manevra başlangıcından 60 m ileriye konuldu.

**`senaryo5.m`: yol kırığı**
- Sinüs, düz yola yumuşak geçmeden bağlanıyordu; $x=50$ ve $x=450$'de yol 6,5° kırılıyordu. Bu noktalarda eğrilik $0,1125\text{ 1/m}$'ye çıkıyor ve $18\text{ m/s}$'de yaklaşık $3,7g$ yanal ivme istiyordu.
- Sinüs aynen duruyor, ama genliği ilk ve son 50 m'de 0'dan yumuşakça büyüyüp küçülüyor. En büyük eğrilik $0,0112\text{ 1/m}$'ye ($0,37g$) indi; aradaki dalgalar değişmedi.
- Dosyanın başındaki "direksiyon hız doyumunu (40°/s) zorlar" ifadesi artık geçerli değil. Eski yolda da doyuma yalnızca bu iki köşede ulaşılıyordu.

**`README.md`**
- SMC bölümleri (4.1, 6.1, 7.3) eklendi. Bu dosya (`SMC_DEGISIKLIKLER.md`) da yeni.

**Dokunulmayan dosyalar:** `AracModel.m`, `OtonomKararPlanlayici.m`, `mpc/YanalMPC.m`, `cbf/BoylamasinaCBF.m`, `cbf/YanalCBF.m`, `senaryo3.m`.

## 4. Test Sonuçlarının Karşılaştırması

Her iki sürümde de aynı testler çalıştırıldı.

| Test | `main` | `smc` |
| :--- | :--- | :--- |
| `test.m` | Çalışıyor; SMC ve çarpışma sütunu yok | Çalışıyor; 15 satır ve çarpışma sütunu |
| `main.m` konsol modu (S3 CBF ve S1 MPC) | İki durumda da `hist_sure` hatasıyla çöküyor | Çalışıyor; S3 CBF'de `ÇARPIŞMA - Sedan (Gümüş)` |
| Kokpit "Tekrar" düğmesi | İlk tıklamada oynatmıyor | Tek tıkla oynatıyor |
| Kokpit, S3 CBF çarpışması | Risk en fazla 78, HUD "KRİTİK \| Sollama" | Risk 100, HUD `ÇARPIŞMA` |
| Kokpit, S3'ten S5'e geçiş | Haritada önceki koşudan 28 araç parçası ve eski yollar kalıyor | Sadece S5 çiziliyor |

`test.m` sonuçlarında değişen değerler:

| Senaryo | Kontrolcü | Metrik | `main` | `smc` | Neden |
| :---: | :---: | :--- | :---: | :---: | :--- |
| S3 | CBF | $|\dot{\delta}|_{maks}$ | $327^\circ/\text{s}$ | $40^\circ/\text{s}$ | Uygulanan açı ölçülüyor |
| S3 | CBF | Çarpışma | Ölçülmüyor | $1$ | Çarpışma sayılıyor |
| S4 | MPC | $|e_y|_{maks}$ | $0.132\text{ m}$ | $0.054\text{ m}$ | Yol geometrisi değişti |
| S4 | CBF | $|e_y|_{maks}$ | $2.59\text{ m}$ | $15.03\text{ m}$ | Yol geometrisi değişti (bkz. Bölüm 5) |
| S4 | CBF | $|\dot{\delta}|_{maks}$ | $549^\circ/\text{s}$ | $40^\circ/\text{s}$ | Uygulanan açı ölçülüyor |
| S5 | MPC | $|e_y|_{maks}$ | $0.375\text{ m}$ | $0.036\text{ m}$ | Yol kırığı kaldırıldı |
| S5 | MPC | $|\dot{\delta}|_{maks}$ | $40^\circ/\text{s}$ | $6.2^\circ/\text{s}$ | Yol kırığı kaldırıldı |

S1, S2 ve S3'te MPC ve CBF'nin yanal hataları neredeyse aynı kaldı; küçük farklar S1 ve S2'deki engellerin yeni yerinden geliyor. README'nin 6. bölümündeki tablo `main` sürümüyle alınmıştır.

## 5. Açık Konular ve Ekibe Notlar

| Konu | Kimi ilgilendiriyor | Durum |
| :--- | :--- | :--- |
| `AracModel.durum_uzay_matrisleri_al` lastik kuvvetinde $2C_\alpha$ kullanıyor, simülasyondaki araç modeli ise $C_\alpha$. README'nin 2.1 bölümündeki denklemler de $2C_\alpha$ yazıyor | LQR (Nilsu) | Değiştirilmedi. Bu matrislerle tasarım yapılırsa model yanlış olur |
| `YanalCBF` S4'te yoldan 15 m çıkıyor, S3'te 1 çarpışma yapıyor | CBF (Batu) | Değiştirilmedi |
| `test.m` artık kurulmamış kontrolcüde hata veriyor | LQR (Nilsu), NDI (Buğra) | Kendi kurulumlarını `test.m`, `main.m` ve kokpite eklemeleri gerekiyor |
| `YanalMPC` izdüşümünde en yakın nokta aracın önündeyse referans basamaklı ilerliyor | MPC (Ömer) | Değiştirilmedi; ölçülen etkisi küçük (S5'te düzeltme hatayı 0,036'dan 0,040 m'ye çıkarıyor) |
| S2'de şerit değişimi 70 m; zemin kayganlığı yeterince zorlanmıyor (en fazla yaklaşık $0.15g$). 50 m önerisi: yaklaşık $0.3g$, çarpışma yok | Grup | Karar bekleniyor |
| S3'te sabit yol aracı 2'nin arkasına sokuyor; tamponlar arası en az yaklaşık 1,2 m kalıyor, hız 30 km/h'ye düşüyor | Grup | Karar bekleniyor |
| S4'te düz yol ile viraj arasında geçiş eğrisi yok; eğrilik ani değişiyor. SMC'nin $40^\circ/\text{s}$ tepesi viraj çıkışında, tek adımlık | Grup | Şimdilik bırakıldı |
| README'nin 6. bölümündeki MPC ve CBF tablosu `main` sürümüne ait | Grup | Yeni senaryolarla `test.m` yeniden çalıştırılınca güncellenmeli |
