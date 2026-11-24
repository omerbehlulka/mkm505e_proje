% MAIN.M - MKM 505E Otonom Arac Kontrol ve Karsilastirma Ana Calistiricisi.
%
% Bu script, 5 farkli zorlu surus senaryosu ve farkli yanal kontrolculer
% (MPC, CBF ve gelecekte LQR, NDI, SMC) arasinda secim yaparak gercek zamanli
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

% Senaryo Secimi: 'senaryo1', 'senaryo2', 'senaryo3', 'senaryo4', 'senaryo5'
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
addpath(fullfile(mevcut_dizin, 'utils'));
addpath(fullfile(mevcut_dizin, 'ui'));
addpath(fullfile(mevcut_dizin, 'mpc'));
addpath(fullfile(mevcut_dizin, 'cbf'));
addpath(fullfile(mevcut_dizin, 'lqr'));
addpath(fullfile(mevcut_dizin, 'ndi'));
addpath(fullfile(mevcut_dizin, 'smc'));
addpath(fullfile(mevcut_dizin, 'cikti'));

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
switch lower(secilen_yanal_kontrolcu)
    case 'mpc'
        mpc_ayarlari.arac_kutlesi          = senaryo.arac.M;
        mpc_ayarlari.eylemsizlik_momenti_z = senaryo.arac.IZ;
        mpc_ayarlari.on_dingil_mesafesi    = senaryo.arac.LF;
        mpc_ayarlari.arka_dingil_mesafesi  = senaryo.arac.LR;
        mpc_ayarlari.on_lastik_rijitligi   = 150000.0; % Nominal model kuru asfalt kabul edilir
        mpc_ayarlari.arka_lastik_rijitligi = 150000.0;
        mpc_ayarlari.ornekleme_zamani      = 0.05;
        mpc_ayarlari.tahmin_ufku           = 15;
        mpc_ayarlari.kontrol_ufku          = 5;
        mpc_ayarlari.durum_agirlik_matrisi_Q = diag([3.5, 0.3, 10.0, 0.8]);
        mpc_ayarlari.kontrol_agirlik_matrisi_R = 2.0;
        mpc_ayarlari.kontrol_degisim_agirlik_matrisi_R_delta = 150.0;
        mpc_ayarlari.yumusatma_katsayisi   = 0.80;
        mpc_ayarlari.maks_direksiyon_acisi = senaryo.arac.maks_direksiyon_acisi;
        mpc_ayarlari.min_direksiyon_acisi  = senaryo.arac.min_direksiyon_acisi;
        mpc_ayarlari.maks_direksiyon_hizi  = senaryo.arac.maks_direksiyon_hizi;

        kontrolcu = YanalMPC(mpc_ayarlari);
        boylamasina_cbf = BoylamasinaCBF(senaryo.arac);

    case 'cbf'
        cbf_ayarlari.LF = senaryo.arac.LF;
        cbf_ayarlari.LR = senaryo.arac.LR;
        cbf_ayarlari.L_FC = senaryo.arac.L_FC;
        cbf_ayarlari.L_RC = senaryo.arac.L_RC;
        cbf_ayarlari.W_LC = senaryo.arac.W_LC;
        cbf_ayarlari.W_RC = senaryo.arac.W_RC;
        cbf_ayarlari.M = senaryo.arac.M;
        cbf_ayarlari.IZ = senaryo.arac.IZ;
        cbf_ayarlari.CAF = senaryo.arac.CAF;
        cbf_ayarlari.CAR = senaryo.arac.CAR;
        cbf_ayarlari.LANE_WIDTH = senaryo.arac.LANE_WIDTH;

        kontrolcu = YanalCBF(cbf_ayarlari);

    case 'smc'
        % Gercek zemin rijitligi (senaryo.arac.CAF) kontrolcuye bilerek verilmez
        smc_ayarlari.arac_kutlesi          = senaryo.arac.M;
        smc_ayarlari.on_dingil_mesafesi    = senaryo.arac.LF;
        smc_ayarlari.arka_dingil_mesafesi  = senaryo.arac.LR;
        smc_ayarlari.ornekleme_zamani      = 0.05;
        smc_ayarlari.maks_direksiyon_acisi = senaryo.arac.maks_direksiyon_acisi;
        smc_ayarlari.min_direksiyon_acisi  = senaryo.arac.min_direksiyon_acisi;
        smc_ayarlari.maks_direksiyon_hizi  = senaryo.arac.maks_direksiyon_hizi;

        kontrolcu = YanalSMC(smc_ayarlari);
        boylamasina_cbf = BoylamasinaCBF(senaryo.arac);

    case {'lqr', 'ndi'}
        fprintf('UYARI: [%s] yanal kontrolcusu proje planina gore su an bos birakilmistir.\n', upper(secilen_yanal_kontrolcu));
        fprintf('Lutfen su anda calisan [mpc], [cbf] veya [smc] kontrolcusunu seciniz.\n\n');
        return;

    otherwise
        error('Bilinmeyen kontrolcu: %s. Gecerli secenekler: mpc, cbf, lqr, ndi, smc', secilen_yanal_kontrolcu);
end

%% 5. SIMULASYON, ORTAK ARAC MODELI VE OTONOM PLANLAYICI
dt = 0.05;
adim_sayisi = floor(senaryo.simulasyon_suresi / dt);

% Ortak Arac Modelini Olustur
arac = AracModel(senaryo.arac);
arac.durum_ayarla(senaryo.ego_baslangic(1), senaryo.ego_baslangic(2), ...
                  senaryo.ego_baslangic(3), senaryo.ego_baslangic(4));
arac.gecmis_temizle(adim_sayisi);
ego = arac.struct_al();

% Ortak Otonom Karar ve Waypoint Planlayici
karar_planlayici = OtonomKararPlanlayici();

surr_vehicles = senaryo.cevre_araclar;

% Canli gorsellestirme baslat
if canli_gosterim
    params_gorsel = senaryo.arac;
    params_gorsel.ornekleme_zamani = dt;
    gorseller = canli_gorsel_baslat(senaryo, secilen_yanal_kontrolcu);
end

kamera_takip = true;

fprintf('Simülasyon calisiyor... Canli pencereyi izleyebilirsiniz.\n\n');
hist_sure = zeros(adim_sayisi, 1);
carpilanlar = {};
tic_sim = tic;

%% 6. ANA DONGU
for k = 1:adim_sayisi
    t = (k - 1) * dt;

    % 1. Ortak Otonom Karar & Dinamik Waypoint Uretimi
    [referans_yol_guncel, hedef_hiz_guncel, karar_bilgi] = ...
        karar_planlayici.karar_ve_waypoint_uret( ...
            arac, senaryo.referans_yol, senaryo.hedef_hiz, senaryo.engeller, surr_vehicles);

    % 2. Kontrolcu Adimi
    if ~strcmpi(secilen_yanal_kontrolcu, 'cbf')
        [delta, bilgi] = kontrolcu.kontrol_hesapla(arac.struct_al(), referans_yol_guncel, hedef_hiz_guncel);
        % Boylamasina CBF Kontrolcusu (Guvenlik Bariyeri + Hiz Takibi)
        engeller = [];
        if isfield(senaryo, 'engeller'); engeller = senaryo.engeller; end
        [a_boylamasina, cbf_boy_bilgi] = boylamasina_cbf.kontrol_hesapla(arac.struct_al(), hedef_hiz_guncel, engeller, surr_vehicles);
        bilgi.a_opt = a_boylamasina;
        bilgi.cbf_boy = cbf_boy_bilgi;
    elseif strcmpi(secilen_yanal_kontrolcu, 'cbf')
        [delta, bilgi] = kontrolcu.kontrol_hesapla(arac.struct_al(), referans_yol_guncel, hedef_hiz_guncel, surr_vehicles);
        a_boylamasina = bilgi.a_opt;
    end

    % 3. Boylamasina Hiz ve Hiz Hatasi (e_v = v_des - v_x)
    hiz_hatasi = hedef_hiz_guncel - arac.vx;

    % 4. Risk Puani Hesaplama (Bilesik Metrik: Seritten cikma + Yanal ivme + TTC)
    risk_lane = abs(bilgi.yanal_hata) / (senaryo.arac.LANE_WIDTH / 2);
    risk_slip = abs(arac.ay) / (0.85 * 9.81);

    ttc_min = 10.0;
    tum_engeller = [];
    if isfield(senaryo, 'engeller') && ~isempty(senaryo.engeller)
        tum_engeller = senaryo.engeller;
    end
    if ~isempty(surr_vehicles)
        tum_engeller = [tum_engeller, surr_vehicles];
    end
    if ~isempty(tum_engeller)
        for e_i = 1:length(tum_engeller)
            d_x = tum_engeller(e_i).x - arac.x;
            v_rel = arac.vx - tum_engeller(e_i).v;
            if d_x > 0 && abs(tum_engeller(e_i).y - arac.y) < senaryo.arac.LANE_WIDTH/1.5 && v_rel > 0.1
                ttc_val = d_x / v_rel;
                if ttc_val < ttc_min; ttc_min = ttc_val; end
            end
        end
    end
    risk_ttc = max(0, 1.0 - (ttc_min / 4.0));
    risk_puani = 100 * (0.40 * min(risk_lane, 1.0) + 0.35 * min(risk_slip, 1.0) + 0.25 * risk_ttc);

    % Nesneyle ortusme aninda risk en yuksek seviyededir
    if ~isempty(carpisma_guncelle({}, arac, tum_engeller)); risk_puani = 100; end
    carpilanlar = carpisma_guncelle(carpilanlar, arac, tum_engeller);

    % 5. Ortak Arac Modeli Uzerinden Adim Ilerletme (Plant Dinamik Simülasyonu)
    [ay_anlik, dvx, dvy, dr] = arac.adim_ilerlet(delta, a_boylamasina, dt, bilgi.yanal_hata, hiz_hatasi, risk_puani, k);
    ego = arac.struct_al();

    % Cevre araclari guncelle (Dinamik ve Dogru Kinematik)
    if ~isempty(surr_vehicles)
        for i = 1:length(surr_vehicles)
            psi_sv = 0.0;
            if isfield(surr_vehicles(i), 'psi'); psi_sv = surr_vehicles(i).psi; end
            surr_vehicles(i).x = surr_vehicles(i).x + surr_vehicles(i).v * cos(psi_sv) * dt;
            surr_vehicles(i).y = surr_vehicles(i).y + surr_vehicles(i).v * sin(psi_sv) * dt;
        end
    end

    % C. Engele Karsi TTC (Time-to-Collision) Riski
    ttc_min = 10.0;
    tum_engeller = [];
    if isfield(senaryo, 'engeller') && ~isempty(senaryo.engeller)
        tum_engeller = senaryo.engeller;
    end
    if ~isempty(surr_vehicles)
        tum_engeller = [tum_engeller, surr_vehicles];
    end

    if ~isempty(tum_engeller)
        for i = 1:length(tum_engeller)
            eng = tum_engeller(i);
            d_x = eng.x - ego.x;
            d_y = abs(eng.y - ego.y);
            v_rel = ego.vx - eng.v;
            if d_x > 0 && d_y < senaryo.arac.LANE_WIDTH / 1.5 && v_rel > 0.1
                ttc_i = d_x / v_rel;
                if ttc_i < ttc_min; ttc_min = ttc_i; end
            end
        end
    end
    risk_ttc = max(0, 1.0 - (ttc_min / 4.0)); % 4 saniyenin altinda risk artar

    % Bilesik Risk Puani (0 - 100 arasi)
    anlik_risk = 100 * (0.40 * min(risk_lane, 1.0) + 0.35 * min(risk_slip, 1.0) + 0.25 * risk_ttc);
    if ~isempty(carpisma_guncelle({}, arac, tum_engeller)); anlik_risk = 100; end

    % Kayit (diger seriler adim_ilerlet icinde AracModel'e yazilir)
    hist_sure(k) = bilgi.hesaplama_suresi;

    % Canli grafik guncelle
    if canli_gosterim && mod(k, 2) == 0
        gorseller = canli_gorsel_guncelle(gorseller, ego, t, delta, bilgi.yanal_hata, hiz_hatasi, anlik_risk, surr_vehicles, senaryo.arac, kamera_takip);
    end
end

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
plot(senaryo.referans_yol(:, 1), senaryo.referans_yol(:, 2), 'k--', 'LineWidth', 1.5, 'DisplayName', 'Referans');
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
