% TEST.M - MKM 505E Tum Yanal Kontrolculerin 4 Senaryoda Karsilastirmali Testi.
%
% Bu script, aktif tum yanal kontrolculeri 4 farkli otoyol sollama senaryosunda
% (S1: Nominal, S2: Yuksek Hiz, S3: Yagmurlu Zemin, S4: Acil Kacinma) kosturur.
% Hem matematiksel metrikleri (max, min, mean, rms) ve cikti/ PNG grafiklerini
% hesaplar hem de sonunda makale tablo, CSV, MAT ve sekillerini (paper_outputs/)
% uretir.
%
% MKM 505E - Gelismis Kontrol Yontemleri (Donem Projesi)

clc;
clear;
close all;

fprintf('========================================================================================\n');
fprintf(' MKM 505E: TUM YANAL KONTROLCULERIN 4 SENARYODA KARSILASTIRMALI BENCHMARK TESTI\n');
fprintf('========================================================================================\n\n');

%% 1. YOLLARI EKLE
mevcut_dizin = fileparts(mfilename('fullpath'));
if isempty(mevcut_dizin); mevcut_dizin = pwd; end

addpath(mevcut_dizin);
proje_yollari();

%% 2. KONTROLCU VE SENARYO LISTESI
tum_kontrolculer = {'mpc', 'cbf', 'lqr', 'ndi', 'smc'};
[senaryo_listesi, ~, senaryo_kisa_kodlari] = senaryo_katalogu();

% Aktif kontrolculeri tespit et
aktif_kontrolculer = {};
for i = 1:length(tum_kontrolculer)
    k_ad = tum_kontrolculer{i};
    switch k_ad
        case 'mpc'
            if exist('mpc_controller', 'file') == 2; aktif_kontrolculer{end+1} = k_ad; end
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
B               = struct();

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

        sim = SurusSimulasyonu(senaryo,k_kod);
        dt = sim.dt;
        hist_sure = zeros(sim.adim_sayisi,1);
        hist_risk = zeros(sim.adim_sayisi,1);
        for step = 1:sim.adim_sayisi
            adim = sim.ilerlet(step);
            hist_sure(step) = adim.sure;
            hist_risk(step) = adim.risk;
        end
        arac = sim.arac;
        hist_time = arac.hist_t;
        hist_x = arac.hist_x;
        hist_y = arac.hist_y;
        hist_ey = arac.hist_ey;
        hist_ev = arac.hist_ev;
        hist_delta = arac.hist_delta;
        hist_ay = arac.hist_ay;
        carpilanlar = sim.carpilanlar;

        % Makale benchmark yapisi icin tam sonuc kaydi
        B.(senaryo.kisa_kod).(upper(k_kod)) = sollama_sonucu(sim, upper(k_kod));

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
        plot(sim.referans_yolu(:,1), sim.referans_yolu(:,2), 'k--', 'LineWidth', 1.5, 'DisplayName', 'Referans');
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
set(gca, 'XTickLabel', senaryo_listesi);
ylabel('|e_y|_{maks} [m]'); title('Maksimum Yanal Sapma Hatası');
legend(aktif_kontrolculer, 'Location', 'northeast'); grid on;

% 2. RMS Yanal Hatalar
subplot(2, 2, 2);
bar_data_rms = reshape(tbl_ey_rms, length(aktif_kontrolculer), length(senaryo_listesi))';
bar(bar_data_rms);
set(gca, 'XTickLabel', senaryo_listesi);
ylabel('e_{y,rms} [m]'); title('RMS Yanal Takip Hatası');
legend(aktif_kontrolculer, 'Location', 'northeast'); grid on;

% 3. Maksimum Direksiyon Acisi
subplot(2, 2, 3);
bar_data_delta = reshape(tbl_delta_max, length(aktif_kontrolculer), length(senaryo_listesi))';
bar(bar_data_delta);
yline(15, 'r--', 'DisplayName', 'Açı Sınırı');
set(gca, 'XTickLabel', senaryo_listesi);
ylabel('|\delta|_{maks} [\circ]'); title('Maksimum Direksiyon Açısı');
legend(aktif_kontrolculer, 'Location', 'northeast'); grid on;

% 4. Maksimum Risk Puanı
subplot(2, 2, 4);
bar_data_risk = reshape(tbl_risk_max, length(aktif_kontrolculer), length(senaryo_listesi))';
bar(bar_data_risk);
yline(60, 'r--', 'DisplayName', 'Kritik Risk Sınırı');
set(gca, 'XTickLabel', senaryo_listesi);
ylabel('Risk Puanı (0-100)'); title('Maksimum Risk Puanı Değerlendirmesi');
legend(aktif_kontrolculer, 'Location', 'northeast'); grid on;

ozet_png = fullfile(cikti_dizin, 'karsilastirma_ozeti.png');
saveas(fig_ozet, ozet_png);
close(fig_ozet);
fprintf('Genel karsilastirma ozet grafigi kaydedildi: %s\n\n', ozet_png);

%% 6. MAKALE BENCHMARK CIKTILARI (paper_outputs/)
makale_adaylari = {'LQR', 'NDI', 'MPC', 'SMC'};
makale_kontrolculer = {};
for i = 1:numel(makale_adaylari)
    if any(strcmpi(aktif_kontrolculer, makale_adaylari{i}))
        makale_kontrolculer{end+1} = makale_adaylari{i}; %#ok<AGROW>
    end
end
makale_dizin = fullfile(mevcut_dizin, 'paper_outputs');
[makale_tablosu, B] = makale_ciktilari_uret(B, makale_kontrolculer, senaryo_kisa_kodlari, makale_dizin);
