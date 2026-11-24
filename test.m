% TEST.M - MKM 505E Tum Yanal Kontrolculerin 5 Senaryoda Karsilastirmali Testi.
%
% Bu script, aktif tum yanal kontrolculeri (su an MPC, CBF ve SMC; LQR, NDI
% eklendiginde otomatik dahil edilir) 5 farkli surus senaryosunda kosturur.
% Hem matematiksel metrikleri (max, min, mean, rms) hesaplar hem de her test
% icin '<senaryo_adi>_<yanalkontrolcu>.png' formatinda grafik kaydeder.
%
% MKM 505E - Gelismis Kontrol Yontemleri (Donem Projesi)

clc;
clear;
close all;

fprintf('========================================================================================\n');
fprintf(' MKM 505E: TUM YANAL KONTROLCULERIN 5 SENARYODA KARSILASTIRMALI BENCHMARK TESTI\n');
fprintf('========================================================================================\n\n');

%% 1. YOLLARI EKLE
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

%% 2. KONTROLCU VE SENARYO LISTESI
tum_kontrolculer = {'mpc', 'cbf', 'lqr', 'ndi', 'smc'};
senaryo_listesi = {'senaryo1', 'senaryo2', 'senaryo3', 'senaryo4', 'senaryo5'};

% Aktif kontrolculeri tespit et
aktif_kontrolculer = {};
for i = 1:length(tum_kontrolculer)
    k_ad = tum_kontrolculer{i};
    switch k_ad
        case 'mpc'
            if exist('YanalMPC', 'class') == 8; aktif_kontrolculer{end+1} = k_ad; end
        case 'cbf'
            if exist('YanalCBF', 'class') == 8; aktif_kontrolculer{end+1} = k_ad; end
        case 'lqr'
            if exist('YanalLQR', 'class') == 8; aktif_kontrolculer{end+1} = k_ad; end
        case 'ndi'
            if exist('YanalNDI', 'class') == 8; aktif_kontrolculer{end+1} = k_ad; end
        case 'smc'
            if exist('YanalSMC', 'class') == 8; aktif_kontrolculer{end+1} = k_ad; end
    end
end

fprintf('Aktif Kontrolcüler : %s\n', strjoin(upper(aktif_kontrolculer), ', '));
fprintf('Boş Bırakılanlar   : %s\n', strjoin(upper(setdiff(tum_kontrolculer, aktif_kontrolculer)), ', '));
fprintf('Test Edilecek Senaryolar: %s\n\n', strjoin(senaryo_listesi, ', '));

%% 3. BENCHMARK KOSU VE METRIK KAYDI
dt = 0.05;
toplam_kosu = length(senaryo_listesi) * length(aktif_kontrolculer);
kosu_sayac = 0;

% Sonuc Tablosu Icin Diziler
tbl_senaryo     = {};
tbl_kontrolcu   = {};
tbl_ey_max      = [];
tbl_ey_min      = [];
tbl_ey_mean     = [];
tbl_ey_rms      = [];
tbl_ev_max      = [];
tbl_ev_rms      = [];
tbl_delta_max   = [];
tbl_delta_rms   = [];
tbl_ddelta_max  = [];
tbl_ay_max      = [];
tbl_risk_max    = [];
tbl_risk_mean   = [];
tbl_sure_mean   = [];
tbl_carpisma    = [];

tic_benchmark = tic;

for s_idx = 1:length(senaryo_listesi)
    s_kod = senaryo_listesi{s_idx};
    senaryo = feval(s_kod);

    fprintf('----------------------------------------------------------------------------------------\n');
    fprintf('>>> SENARYO %d: %s (%s) @ %.1f m/s\n', senaryo.no, senaryo.kod_adi, senaryo.baslik, senaryo.hedef_hiz);
    fprintf('----------------------------------------------------------------------------------------\n');

    for k_idx = 1:length(aktif_kontrolculer)
        k_kod = aktif_kontrolculer{k_idx};
        kosu_sayac = kosu_sayac + 1;
        fprintf('  [%d/%d] Kontrolcü: %-5s ... ', kosu_sayac, toplam_kosu, upper(k_kod));

        % Kontrolcuyu ornekle
        if strcmpi(k_kod, 'mpc')
            ayarlar.arac_kutlesi          = senaryo.arac.M;
            ayarlar.eylemsizlik_momenti_z = senaryo.arac.IZ;
            ayarlar.on_dingil_mesafesi    = senaryo.arac.LF;
            ayarlar.arka_dingil_mesafesi  = senaryo.arac.LR;
            ayarlar.on_lastik_rijitligi   = 150000.0;
            ayarlar.arka_lastik_rijitligi = 150000.0;
            ayarlar.ornekleme_zamani      = dt;
            ayarlar.tahmin_ufku           = 15;
            ayarlar.kontrol_ufku          = 5;
            ayarlar.durum_agirlik_matrisi_Q = diag([3.5, 0.3, 10.0, 0.8]);
            ayarlar.kontrol_agirlik_matrisi_R = 2.0;
            ayarlar.kontrol_degisim_agirlik_matrisi_R_delta = 150.0;
            ayarlar.yumusatma_katsayisi   = 0.80;
            ayarlar.maks_direksiyon_acisi = senaryo.arac.maks_direksiyon_acisi;
            ayarlar.min_direksiyon_acisi  = senaryo.arac.min_direksiyon_acisi;
            ayarlar.maks_direksiyon_hizi  = senaryo.arac.maks_direksiyon_hizi;
            kontrolcu = YanalMPC(ayarlar);
            boylamasina_cbf = BoylamasinaCBF(senaryo.arac);

        elseif strcmpi(k_kod, 'cbf')
            ayarlar.LF = senaryo.arac.LF;
            ayarlar.LR = senaryo.arac.LR;
            ayarlar.L_FC = senaryo.arac.L_FC;
            ayarlar.L_RC = senaryo.arac.L_RC;
            ayarlar.W_LC = senaryo.arac.W_LC;
            ayarlar.W_RC = senaryo.arac.W_RC;
            ayarlar.M = senaryo.arac.M;
            ayarlar.IZ = senaryo.arac.IZ;
            ayarlar.CAF = senaryo.arac.CAF;
            ayarlar.CAR = senaryo.arac.CAR;
            ayarlar.LANE_WIDTH = senaryo.arac.LANE_WIDTH;
            kontrolcu = YanalCBF(ayarlar);

        elseif strcmpi(k_kod, 'smc')
            % Gercek zemin rijitligi (senaryo.arac.CAF) kontrolcuye bilerek verilmez
            smc_ayarlar.arac_kutlesi          = senaryo.arac.M;
            smc_ayarlar.on_dingil_mesafesi    = senaryo.arac.LF;
            smc_ayarlar.arka_dingil_mesafesi  = senaryo.arac.LR;
            smc_ayarlar.ornekleme_zamani      = dt;
            smc_ayarlar.maks_direksiyon_acisi = senaryo.arac.maks_direksiyon_acisi;
            smc_ayarlar.min_direksiyon_acisi  = senaryo.arac.min_direksiyon_acisi;
            smc_ayarlar.maks_direksiyon_hizi  = senaryo.arac.maks_direksiyon_hizi;
            kontrolcu = YanalSMC(smc_ayarlar);
            boylamasina_cbf = BoylamasinaCBF(senaryo.arac);

        else
            error('Kontrolcu kurulumu eksik: %s', k_kod);
        end

        % Ortak Arac Modelini ve Otonom Planlayiciyi Olustur
        adim_sayisi = floor(senaryo.simulasyon_suresi / dt);
        arac = AracModel(senaryo.arac);
        arac.durum_ayarla(senaryo.ego_baslangic(1), senaryo.ego_baslangic(2), ...
                          senaryo.ego_baslangic(3), senaryo.ego_baslangic(4));
        arac.gecmis_temizle(adim_sayisi);
        karar_planlayici = OtonomKararPlanlayici();

        hist_x     = zeros(adim_sayisi, 1);
        hist_y     = zeros(adim_sayisi, 1);
        hist_time  = zeros(adim_sayisi, 1);
        hist_ey    = zeros(adim_sayisi, 1);
        hist_ev    = zeros(adim_sayisi, 1);
        hist_delta = zeros(adim_sayisi, 1);
        hist_ay    = zeros(adim_sayisi, 1);
        hist_risk  = zeros(adim_sayisi, 1);
        hist_sure  = zeros(adim_sayisi, 1);
        carpilanlar = {};

        surr_veh  = senaryo.cevre_araclar;

        % Simülasyon Dongusu
        for step = 1:adim_sayisi
            t = (step - 1) * dt;

            % 1. Ortak Otonom Karar & Dinamik Waypoint Ureteci
            [referans_yol_guncel, hedef_hiz_guncel, karar_bilgi] = ...
                karar_planlayici.karar_ve_waypoint_uret( ...
                    arac, senaryo.referans_yol, senaryo.hedef_hiz, senaryo.engeller, surr_veh);

            % 2. Kontrol adimi
            if ~strcmpi(k_kod, 'cbf')
                [delta, bilgi] = kontrolcu.kontrol_hesapla(arac.struct_al(), referans_yol_guncel, hedef_hiz_guncel);
                engeller = [];
                if isfield(senaryo, 'engeller'); engeller = senaryo.engeller; end
                [a_boy, cbf_boy_bilgi] = boylamasina_cbf.kontrol_hesapla(arac.struct_al(), hedef_hiz_guncel, engeller, surr_veh);
                bilgi.a_opt = a_boy;
                bilgi.cbf_boy = cbf_boy_bilgi;
            else
                [delta, bilgi] = kontrolcu.kontrol_hesapla(arac.struct_al(), referans_yol_guncel, hedef_hiz_guncel, surr_veh);
                a_boy = bilgi.a_opt;
            end

            hiz_hatasi = hedef_hiz_guncel - arac.vx;

            % 3. Risk Puani Hesabi
            r_lane = abs(bilgi.yanal_hata) / (senaryo.arac.LANE_WIDTH / 2);
            r_slip = abs(arac.ay) / (0.85 * 9.81);
            ttc_min = 10.0;
            tum_eng = [];
            if isfield(senaryo, 'engeller') && ~isempty(senaryo.engeller); tum_eng = senaryo.engeller; end
            if ~isempty(surr_veh); tum_eng = [tum_eng, surr_veh]; end
            if ~isempty(tum_eng)
                for e_i = 1:length(tum_eng)
                    d_x = tum_eng(e_i).x - arac.x;
                    v_rel = arac.vx - tum_eng(e_i).v;
                    if d_x > 0 && abs(tum_eng(e_i).y - arac.y) < senaryo.arac.LANE_WIDTH/1.5 && v_rel > 0.1
                        ttc_val = d_x / v_rel;
                        if ttc_val < ttc_min; ttc_min = ttc_val; end
                    end
                end
            end
            r_ttc = max(0, 1.0 - (ttc_min / 4.0));
            risk_puani = 100 * (0.40 * min(r_lane, 1.0) + 0.35 * min(r_slip, 1.0) + 0.25 * r_ttc);

            % 4. Ortak Arac Modeli Uzerinden Adim Ilerletme (Plant Dinamik Modeli)
            [ay_anlik, dvx, dvy, dr] = arac.adim_ilerlet(delta, a_boy, dt, bilgi.yanal_hata, hiz_hatasi, risk_puani, step);

            % 5. Cevre araclar (Dinamik Kinematik)
            if ~isempty(surr_veh)
                for sv_i = 1:length(surr_veh)
                    psi_sv = 0.0;
                    if isfield(surr_veh(sv_i), 'psi'); psi_sv = surr_veh(sv_i).psi; end
                    surr_veh(sv_i).x = surr_veh(sv_i).x + surr_veh(sv_i).v * cos(psi_sv) * dt;
                    surr_veh(sv_i).y = surr_veh(sv_i).y + surr_veh(sv_i).v * sin(psi_sv) * dt;
                end
            end

            % 6. Carpisma Kontrolu
            carpilanlar = carpisma_guncelle(carpilanlar, arac, senaryo.engeller);
            carpilanlar = carpisma_guncelle(carpilanlar, arac, surr_veh);

            % Kayit (direksiyon: komut degil, plant'e uygulanan aci)
            hist_time(step)  = t;
            hist_x(step)     = arac.x;
            hist_y(step)     = arac.y;
            hist_ey(step)    = bilgi.yanal_hata;
            hist_ev(step)    = hiz_hatasi;
            hist_delta(step) = arac.delta;
            hist_ay(step)    = ay_anlik;
            hist_risk(step)  = risk_puani;
            hist_sure(step)  = bilgi.hesaplama_suresi;
        end

        % Matematiksel Metrikler
        m_ey_max     = max(abs(hist_ey));
        m_ey_min     = min(abs(hist_ey));
        m_ey_mean    = mean(abs(hist_ey));
        m_ey_rms     = sqrt(mean(hist_ey.^2));

        m_ev_max     = max(abs(hist_ev));
        m_ev_rms     = sqrt(mean(hist_ev.^2));

        d_deg        = hist_delta * 180 / pi;
        m_delta_max  = max(abs(d_deg));
        m_delta_rms  = sqrt(mean(d_deg.^2));

        dd_deg       = (diff(hist_delta) / dt) * 180 / pi;
        m_ddelta_max = max(abs(dd_deg));

        m_ay_max     = max(abs(hist_ay)) / 9.81;
        m_risk_max   = max(hist_risk);
        m_risk_mean  = mean(hist_risk);
        m_sure_mean  = mean(hist_sure) * 1000;
        m_carpisma   = length(carpilanlar);

        fprintf('Bitti (|e_y|_max = %.3fm, RMS = %.3fm, |delta|_max = %.2f deg, Risk_max = %.0f, Carpisma = %d)\n', ...
            m_ey_max, m_ey_rms, m_delta_max, m_risk_max, m_carpisma);

        % Diziye Ekle
        tbl_senaryo{end+1, 1}   = s_kod;
        tbl_kontrolcu{end+1, 1} = upper(k_kod);
        tbl_ey_max(end+1, 1)    = m_ey_max;
        tbl_ey_min(end+1, 1)    = m_ey_min;
        tbl_ey_mean(end+1, 1)   = m_ey_mean;
        tbl_ey_rms(end+1, 1)    = m_ey_rms;
        tbl_ev_max(end+1, 1)    = m_ev_max;
        tbl_ev_rms(end+1, 1)    = m_ev_rms;
        tbl_delta_max(end+1, 1) = m_delta_max;
        tbl_delta_rms(end+1, 1) = m_delta_rms;
        tbl_ddelta_max(end+1, 1)= m_ddelta_max;
        tbl_ay_max(end+1, 1)    = m_ay_max;
        tbl_risk_max(end+1, 1)  = m_risk_max;
        tbl_risk_mean(end+1, 1) = m_risk_mean;
        tbl_sure_mean(end+1, 1) = m_sure_mean;
        tbl_carpisma(end+1, 1)  = m_carpisma;

        % =================================================================
        % GORSEL CIKTI: senaryo_adi_yanalkontrolcu.png
        % =================================================================
        fig_tekil = figure('Name', sprintf('%s_%s', s_kod, lower(k_kod)), ...
                           'Position', [100, 100, 950, 750], 'Visible', 'off');

        subplot(4, 1, 1);
        plot(senaryo.referans_yol(:, 1), senaryo.referans_yol(:, 2), 'k--', 'LineWidth', 1.5, 'DisplayName', 'Referans');
        hold on;
        plot(hist_x, hist_y, 'r-', 'LineWidth', 2.0, 'DisplayName', sprintf('Ego (%s)', upper(k_kod)));
        grid on; title(sprintf('%s - [%s] Yörünge Takibi', senaryo.baslik, upper(k_kod)));
        xlabel('X [m]'); ylabel('Y [m]'); legend('Location', 'best');

        subplot(4, 1, 2);
        yyaxis left;
        plot(hist_time, hist_ey, 'm-', 'LineWidth', 1.5);
        ylabel('Yanal Hata e_y [m]');
        yyaxis right;
        plot(hist_time, hist_ev, 'Color', [0, 0.5, 0.8], 'LineWidth', 1.5);
        ylabel('Hız Hatası e_v [m/s]');
        grid on; title(sprintf('Yanal ve Boylamasına Hatalar (RMS e_y = %.3f m)', m_ey_rms));

        subplot(4, 1, 3);
        plot(hist_time, d_deg, 'b-', 'LineWidth', 1.5);
        hold on;
        yline(senaryo.arac.maks_direksiyon_acisi*180/pi, 'r--');
        yline(-senaryo.arac.maks_direksiyon_acisi*180/pi, 'r--');
        grid on; ylabel('\delta [\circ]'); title(sprintf('Direksiyon Açısı (Maks: %.2f\\circ, Hız: %.1f\\circ/s)', m_delta_max, m_ddelta_max));

        subplot(4, 1, 4);
        plot(hist_time, hist_risk, 'Color', [0.85, 0.2, 0.1], 'LineWidth', 1.5);
        hold on; yline(25, 'g--'); yline(60, 'r--');
        grid on; xlabel('Zaman [s]'); ylabel('Risk (0-100)');
        title(sprintf('Bileşik Risk Puanı (Maks: %.1f, Ort: %.1f)', m_risk_max, m_risk_mean));

        cikti_dizin = fullfile(mevcut_dizin, 'cikti');
        if ~exist(cikti_dizin, 'dir'); mkdir(cikti_dizin); end
        dosya_adi = fullfile(cikti_dizin, sprintf('%s_%s.png', s_kod, lower(k_kod)));
        saveas(fig_tekil, dosya_adi);
        close(fig_tekil);
    end
end

benchmark_suresi = toc(tic_benchmark);
fprintf('\nTüm benchmark testleri tamamlandı! (Geçen Süre: %.2f s)\n\n', benchmark_suresi);

%% 4. KARSILASTIRMA TABLOSUNUN YAZDIRILMASI
karsilastirma_tablosu = table(tbl_senaryo, tbl_kontrolcu, tbl_ey_max, tbl_ey_min, tbl_ey_mean, tbl_ey_rms, ...
    tbl_ev_max, tbl_ev_rms, tbl_delta_max, tbl_delta_rms, tbl_ddelta_max, tbl_ay_max, tbl_risk_max, tbl_risk_mean, tbl_sure_mean, tbl_carpisma, ...
    'VariableNames', {'Senaryo', 'Kontrolcu', 'ey_maks_m', 'ey_min_m', 'ey_mean_m', 'ey_rms_m', ...
                      'ev_maks_ms', 'ev_rms_ms', 'delta_maks_deg', 'delta_rms_deg', 'ddelta_maks_degs', ...
                      'ay_maks_g', 'Risk_maks', 'Risk_mean', 'Sure_ms', 'Carpisma'});

fprintf('===============================================================================================================================\n');
fprintf('                                              KARSILASTIRMALI BENCHMARK TABLOSU                                               \n');
fprintf('===============================================================================================================================\n');
disp(karsilastirma_tablosu);
fprintf('===============================================================================================================================\n\n');

%% 5. OZET KARSILASTIRMA GRAFIGI
fig_ozet = figure('Name', 'Kontrolcu Karsilastirma Ozeti', 'Position', [80, 80, 1100, 750], 'Visible', 'off');

% 1. Maksimum Yanal Hatalar
subplot(2, 2, 1);
bar_data_ey = reshape(tbl_ey_max, length(aktif_kontrolculer), length(senaryo_listesi))';
bar(bar_data_ey);
set(gca, 'XTickLabel', {'S1: Geyik', 'S2: Islak', 'S3: Makas', 'S4: Viraj', 'S5: Sikan'});
ylabel('|e_y|_{maks} [m]'); title('Maksimum Yanal Sapma Hatası');
legend(aktif_kontrolculer, 'Location', 'northeast'); grid on;

% 2. RMS Yanal Hatalar
subplot(2, 2, 2);
bar_data_rms = reshape(tbl_ey_rms, length(aktif_kontrolculer), length(senaryo_listesi))';
bar(bar_data_rms);
set(gca, 'XTickLabel', {'S1: Geyik', 'S2: Islak', 'S3: Makas', 'S4: Viraj', 'S5: Sikan'});
ylabel('e_{y,rms} [m]'); title('RMS Yanal Takip Hatası');
legend(aktif_kontrolculer, 'Location', 'northeast'); grid on;

% 3. Maksimum Direksiyon Acisi
subplot(2, 2, 3);
bar_data_delta = reshape(tbl_delta_max, length(aktif_kontrolculer), length(senaryo_listesi))';
bar(bar_data_delta);
yline(25, 'r--', 'DisplayName', 'Açı Sınırı');
set(gca, 'XTickLabel', {'S1: Geyik', 'S2: Islak', 'S3: Makas', 'S4: Viraj', 'S5: Sikan'});
ylabel('|\delta|_{maks} [\circ]'); title('Maksimum Direksiyon Açısı');
legend(aktif_kontrolculer, 'Location', 'northeast'); grid on;

% 4. Maksimum Risk Puanı
subplot(2, 2, 4);
bar_data_risk = reshape(tbl_risk_max, length(aktif_kontrolculer), length(senaryo_listesi))';
bar(bar_data_risk);
yline(60, 'r--', 'DisplayName', 'Kritik Risk Sınırı');
set(gca, 'XTickLabel', {'S1: Geyik', 'S2: Islak', 'S3: Makas', 'S4: Viraj', 'S5: Sikan'});
ylabel('Risk Puanı (0-100)'); title('Maksimum Risk Puanı Değerlendirmesi');
legend(aktif_kontrolculer, 'Location', 'northeast'); grid on;

ozet_png = fullfile(cikti_dizin, 'karsilastirma_ozeti.png');
saveas(fig_ozet, ozet_png);
close(fig_ozet);
fprintf('Genel karsilastirma ozet grafigi kaydedildi: %s\n\n', ozet_png);
