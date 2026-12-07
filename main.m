% MAIN.M - MKM 505E Otonom Arac Kontrol ve Karsilastirma Ana Calistiricisi.
%
% Bu script, 4 farkli otoyol sollama senaryosu (S1-S4) ve farkli yanal
% kontrolculer (MPC, CBF, LQR, NDI ve SMC) arasinda secim yaparak gercek zamanli
% canli gorsellestirme ve kapsamli telemetri / risk analizleri sunar.
%
% MKM 505E - Gelismis Kontrol Yontemleri (Donem Projesi)

clc;
clear;
close all;

fprintf('=================================================================\n');
fprintf(' MKM 505E: OTONOM ARAC YANAL KONTROL VE SURUS SIMULASYONU\n');
fprintf('=================================================================\n\n');

%% 1. KULLANICI SECIMLERI VE AYARLAR
% -------------------------------------------------------------------------
% Calisma Modu:
%   'arayuz' : Kullanici dostu interaktif GUI Kokpiti (Oynatma hizi slider'i, 3D Chase, butonlar)
%   'konsol' : Klasik termin5al tabanli simulasyon ve PNG cikti uretimi
calisma_modu = 'arayuz';

% Senaryo Secimi: 'senaryo1' (S1), 'senaryo2' (S2), 'senaryo3' (S3), 'senaryo4' (S4)
secilen_senaryo = 'senaryo1';

% Yanal Kontrolcu Secimi: 'mpc', 'cbf', 'lqr', 'ndi', 'smc'
secilen_yanal_kontrolcu = 'mpc';

% Canli Gorsellestirme (Konsol modu icin): true / false
canli_gosterim = true;
% -------------------------------------------------------------------------

%% 2. YOLLARIN VE MODULLERIN EKLENMESI
mevcut_dizin = fileparts(mfilename('fullpath'));
if isempty(mevcut_dizin); mevcut_dizin = pwd; end

addpath(mevcut_dizin);
proje_yollari();

%% 2.1 INTERAKTIF KOKPIT ARAYUZU KONTROLU
if strcmpi(calisma_modu, 'arayuz')
    fprintf('Kullanici dostu interaktif Kokpit Arayuzu (mkm_arayuz) baslatiliyor...\n');
    fprintf('Arayuz uzerinden senaryo secimi, oynatma hizi (0.25x - MAX), play/pause yapabilirsiniz.\n\n');
    mkm_arayuz(secilen_senaryo, secilen_yanal_kontrolcu);
    return;
end

%% 3. SENARYO YUKLEME
if isnumeric(secilen_senaryo)
    senaryo_fonk = sprintf('senaryo%d', secilen_senaryo);
else
    senaryo_fonk = secilen_senaryo;
end

if exist(senaryo_fonk, 'file') ~= 2
    error('Gecersiz senaryo dosyasi: %s.m bulunamadi.', senaryo_fonk);
end

senaryo = feval(senaryo_fonk);

fprintf('Yuklenen Senaryo : [%s] %s\n', senaryo.kod_adi, senaryo.baslik);
fprintf('Senaryo Tanımı   : %s\n', senaryo.tanim);
fprintf('Hedef Hız        : %.1f m/s (%.1f km/h) | Süre: %.1f s\n', ...
    senaryo.hedef_hiz, senaryo.hedef_hiz * 3.6, senaryo.simulasyon_suresi);
fprintf('Seçilen Kontrolcü: [%s]\n\n', upper(secilen_yanal_kontrolcu));

%% 4. KONTROLCU ILKLENDIRME
sim = SurusSimulasyonu(senaryo, secilen_yanal_kontrolcu);
dt = sim.dt;

%% 5. SIMULASYON VE GORSEL ILKLENDIRME
adim_sayisi = sim.adim_sayisi;

% Canli gorsellestirme baslat
if canli_gosterim
    params_gorsel = senaryo.arac;
    params_gorsel.ornekleme_zamani = dt;
    gorseller = canli_gorsel_baslat(senaryo, secilen_yanal_kontrolcu);
end

kamera_takip = true;

fprintf('Simülasyon calisiyor... Canli pencereyi izleyebilirsiniz.\n\n');
hist_sure = zeros(adim_sayisi, 1);
tic_sim = tic;

%% 6. ANA DONGU
for k = 1:adim_sayisi
    t = (k - 1) * dt;

    adim = sim.ilerlet(k);
    ego = sim.arac.struct_al();
    hist_sure(k) = adim.sure;
    % Canli grafik guncelle
    if canli_gosterim && mod(k, 2) == 0
        if sim.sollama; sollama_yolu_ciz(gorseller.yol_tutucu,sim.referans_yolu(1:k,:)); end
        gorseller = canli_gorsel_guncelle(gorseller, ego, t, ego.delta, adim.ey, adim.ev, ego.hist_risk(k), sim.trafik, senaryo.arac, kamera_takip);
    end
end

carpilanlar = sim.carpilanlar;
sure_sim = toc(tic_sim);
fprintf('Simülasyon tamamlandı! (Geçen Gerçek Zaman: %.2f s)\n\n', sure_sim);

%% 7. DETAYLI ANALIZ VE METRIK CIKTILARI
ey_dizi = ego.hist_ey;
ev_dizi = ego.hist_ev;
delta_dizi = ego.hist_delta * 180 / pi;
d_delta_dizi = (diff(ego.hist_delta) / dt) * 180 / pi;
ay_dizi = ego.hist_ay / 9.81;
risk_dizi = ego.hist_risk;

fprintf('=================================================================\n');
fprintf(' DETAYLI PERFORMANS VE RISK ANALIZI: [%s] - %s\n', upper(secilen_yanal_kontrolcu), senaryo.baslik);
fprintf('=================================================================\n');

fprintf('\n1. YANAL HATA ANALIZI (e_y):\n');
fprintf('   - Maksimum Mutlak Hata (|e_y|_maks) : %8.4f m\n', max(abs(ey_dizi)));
fprintf('   - Ortalama Yanal Hata (mean)        : %8.4f m\n', mean(ey_dizi));
fprintf('   - RMS Yanal Hata (rms)              : %8.4f m\n', sqrt(mean(ey_dizi.^2)));

fprintf('\n2. BOYLAMASINA HIZ HATASI ANALIZI (e_v = v_{hedef} - v_x):\n');
fprintf('   - Maksimum Hız Hatası (|e_v|_maks)   : %8.4f m/s (%5.2f km/h)\n', max(abs(ev_dizi)), max(abs(ev_dizi))*3.6);
fprintf('   - Ortalama Hız Hatası (mean)         : %8.4f m/s\n', mean(ev_dizi));
fprintf('   - RMS Hız Hatası (rms)               : %8.4f m/s\n', sqrt(mean(ev_dizi.^2)));

fprintf('\n3. DIREKSIYON KONTROL EFORU (delta):\n');
fprintf('   - Maksimum Direksiyon Açısı (|delta|) : %8.2f derece (Limit: %.1f deg)\n', ...
    max(abs(delta_dizi)), senaryo.arac.maks_direksiyon_acisi * 180 / pi);
fprintf('   - Maksimum Direksiyon Hızı (|delta_nokta|) : %6.2f deg/s (Limit: %.1f deg/s)\n', ...
    max(abs(d_delta_dizi)), senaryo.arac.maks_direksiyon_hizi * 180 / pi);
fprintf('   - Toplam Kontrol Enerjisi (integral delta^2 dt) : %8.4f rad^2*s\n', sum(ego.hist_delta.^2) * dt);

fprintf('\n4. SURUS GUVENLIGI VE RISK PUANLARI (0 - 100):\n');
fprintf('   - Maksimum Risk Puanı (Risk_maks)   : %8.1f / 100\n', max(risk_dizi));
fprintf('   - Ortalama Risk Puanı (Risk_mean)   : %8.1f / 100\n', mean(risk_dizi));
fprintf('   - Maksimum Yanal İvme (|a_y|_maks)  : %8.2f g\n', max(abs(ay_dizi)));
fprintf('   - Ortalama Hesaplama Süresi         : %8.2f ms\n', mean(hist_sure) * 1000);

fprintf('   - Çarpışma Sayısı                   : %8d\n', length(carpilanlar));

if ~isempty(carpilanlar)
    fprintf('   - Güvenlik Değerlendirmesi         : ÇARPIŞMA - %s\n', strjoin(carpilanlar, ', '));
elseif max(risk_dizi) < 25.0
    fprintf('   - Güvenlik Değerlendirmesi         : MÜKEMMEL - Güvenli Bölge (Yeşil)\n');
elseif max(risk_dizi) < 60.0
    fprintf('   - Güvenlik Değerlendirmesi         : KONTROLLÜ MANEVRA - Dinamik Bölge (Sarı)\n');
else
    fprintf('   - Güvenlik Değerlendirmesi         : YÜKSEK RİSK / KRİTİK SINIR (Kırmızı)\n');
end
fprintf('=================================================================\n\n');

% Rapor Grafigini Kaydet
fig_cikis = figure('Name', 'Detayli Analiz Sonuclari', 'Position', [100, 100, 1000, 800], 'Visible', 'off');

subplot(4, 1, 1);
plot(sim.referans_yolu(:,1), sim.referans_yolu(:,2), 'k--', 'LineWidth', 1.5, 'DisplayName', 'Referans');
hold on;
plot(ego.hist_x, ego.hist_y, 'r-', 'LineWidth', 2.0, 'DisplayName', sprintf('Ego (%s)', upper(secilen_yanal_kontrolcu)));
grid on; xlabel('X [m]'); ylabel('Y [m]');
title(sprintf('[%s] %s - Yörünge Takibi', upper(secilen_yanal_kontrolcu), senaryo.baslik));
legend('Location', 'best');

subplot(4, 1, 2);
yyaxis left;
plot(ego.hist_time, ey_dizi, 'm-', 'LineWidth', 1.5);
ylabel('Yanal Hata e_y [m]');
yyaxis right;
plot(ego.hist_time, ev_dizi, 'Color', [0, 0.5, 0.8], 'LineWidth', 1.5);
ylabel('Hız Hatası e_v [m/s]');
grid on; title('Yanal Hata ve Hız Hatası Profili');

subplot(4, 1, 3);
plot(ego.hist_time, delta_dizi, 'b-', 'LineWidth', 1.5);
hold on;
yline(senaryo.arac.maks_direksiyon_acisi*180/pi, 'r--');
yline(-senaryo.arac.maks_direksiyon_acisi*180/pi, 'r--');
grid on; ylabel('\delta [\circ]'); title('Direksiyon Açısı Kontrolü');

subplot(4, 1, 4);
plot(ego.hist_time, risk_dizi, 'Color', [0.85, 0.2, 0.1], 'LineWidth', 1.5);
hold on; yline(25, 'g--'); yline(60, 'r--');
grid on; xlabel('Zaman [s]'); ylabel('Risk (0-100)'); title('Bileşik Risk Puanı Değişimi');

cikti_dizin = fullfile(mevcut_dizin, 'cikti');
if ~exist(cikti_dizin, 'dir'); mkdir(cikti_dizin); end
cikis_png = fullfile(cikti_dizin, sprintf('%s_%s.png', senaryo.kod_adi, lower(secilen_yanal_kontrolcu)));
saveas(fig_cikis, cikis_png);
close(fig_cikis);
fprintf('Grafik kaydedildi: %s\n\n', cikis_png);
