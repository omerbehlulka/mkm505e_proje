function [tablo, kayitlar] = smc_deneme(senaryo_nolari, smc_ayarlari, gorsel_dizini)
% SMC_DENEME YanalSMC ve YanalMPC kontrolculerini ayni dongude karsilastirir.
%
%   tablo = smc_deneme()                      % Tum senaryolar, varsayilan kazanclar
%   tablo = smc_deneme([1 2], struct('K', 2)) % Secili senaryolar, kazanc degisikligi
%   smc_deneme(1:4, struct(), 'klasor')       % Grafikleri ekrana degil klasore kaydeder
%   smc_deneme({'kuru25', 'islak25', 'kuru30', 'islak30'}) % Gurbuzluk testleri
%
% Girdiler:
%   senaryo_nolari : Senaryo numaralari ya da numara ve test adlarindan olusan hucre
%                    dizisi (varsayilan: 1:4). Test adlari senaryo_yukle icinde tanimlidir.
%   smc_ayarlari   : YanalSMC varsayilanlarinin ustune yazilacak alanlar
%   gorsel_dizini  : Grafiklerin kaydedilecegi klasor (bos ise ekranda acilir)
%
% Ciktilar:
%   tablo    : Senaryo ve kontrolcu basina metrik tablosu
%   kayitlar : Zaman serileri (senaryo x kontrolcu struct dizisi)
%
% Iki kontrolcu de ortak BoylamasinaCBF ve OtonomKararPlanlayici ile calisir.
% Direksiyon metrikleri komut degil, plant'e uygulanan aci uzerinden hesaplanir.
% test.m ve cikti/ klasorune dokunmaz.
%
% MKM 505E - Gelismis Kontrol Yontemleri (Donem Projesi)

    if nargin < 1; senaryo_nolari = []; end
    if nargin < 2 || isempty(smc_ayarlari); smc_ayarlari = struct(); end
    if nargin < 3; gorsel_dizini = ''; end

    kok_dizin = fileparts(fileparts(mfilename('fullpath')));
    addpath(kok_dizin);
    proje_yollari();

    if isempty(senaryo_nolari); senaryo_nolari = 1:numel(senaryo_katalogu()); end
    if isnumeric(senaryo_nolari); senaryo_nolari = num2cell(senaryo_nolari); end

    kontrolcu_kodlari = {'smc', 'mpc'};
    satirlar = {};

    for s_idx = 1:length(senaryo_nolari)
        senaryo = senaryo_yukle(senaryo_nolari{s_idx});
        for k_idx = 1:length(kontrolcu_kodlari)
            k_kod = kontrolcu_kodlari{k_idx};
            sim = SurusSimulasyonu(senaryo,k_kod,smc_ayarlari);
            kayit = simulasyon_kos(sim,k_kod);
            kayitlar(s_idx, k_idx) = kayit; %#ok<AGROW>
            satirlar(end+1, :) = metrik_satiri(kayit, senaryo, sim.dt); %#ok<AGROW>
        end
        grafik_ciz(kayitlar(s_idx, :), senaryo, gorsel_dizini);
    end

    tablo = cell2table(satirlar, 'VariableNames', {'Senaryo', 'Kontrolcu', 'ey_maks_m', 'ey_rms_m', ...
        'delta_maks_deg', 'ddelta_maks_degs', 'E_delta', 'ay_maks_g', 'vx_min_ms', 'Carpisma', 'Sure_ms'});
    disp(tablo);
end

function senaryo = senaryo_yukle(secim)
    % Gurbuzluk testleri senaryo1 yolunu engelsiz kullanir: repodaki senaryo2'de engel freni
    % hizi dusurdugu icin model belirsizligi yeterince zorlanmaz. Senaryo dosyalari degismez.
    if isnumeric(secim)
        senaryo = feval(sprintf('senaryo%d', secim));
        return;
    end

    switch secim
        case 'kuru25';  C = 150000; v = 25.0; sure = 24.0;
        case 'islak25'; C = 70000;  v = 25.0; sure = 24.0;
        case 'kuru30';  C = 150000; v = 30.0; sure = 20.0; % 650 m yol bitmeden durur
        case 'islak30'; C = 70000;  v = 30.0; sure = 20.0;
        otherwise
            error('Bilinmeyen test: %s. Gecerli: kuru25, islak25, kuru30, islak30', secim);
    end

    senaryo = senaryo1();
    senaryo.kod_adi = secim;
    senaryo.baslik = sprintf('Gurbuzluk Testi: %.0f m/s, C = %.0f kN/rad', v, C / 1000);
    senaryo.arac.CAF = C;
    senaryo.arac.CAR = C;
    senaryo.hedef_hiz = v;
    senaryo.ego_baslangic(4) = v;
    senaryo.simulasyon_suresi = sure;
    senaryo.engeller = [];
end

function kayit = simulasyon_kos(sim,k_kod)
    hist_sure = zeros(sim.adim_sayisi,1);
    hist_s = nan(sim.adim_sayisi,1);
    for k = 1:sim.adim_sayisi
        adim = sim.ilerlet(k);
        hist_sure(k) = adim.sure;
        if isfield(adim.info,'s'); hist_s(k) = adim.info.s; end
    end
    arac = sim.arac;
    carpilanlar = sim.carpilanlar;
    kayit = struct('kod', k_kod, 't', arac.hist_t, 'x', arac.hist_x, 'y', arac.hist_y, ...
        'ey', arac.hist_ey, 'delta', arac.hist_delta, 'ay', arac.hist_ay, 'vx', arac.hist_vx, ...
        's', hist_s, 'sure', hist_sure, 'carpilanlar', {carpilanlar});
end

function satir = metrik_satiri(kayit, senaryo, dt)
    delta_deg = kayit.delta * 180 / pi;
    satir = {senaryo.kod_adi, upper(kayit.kod), ...
        max(abs(kayit.ey)), sqrt(mean(kayit.ey.^2)), ...
        max(abs(delta_deg)), max(abs(diff(delta_deg))) / dt, ...
        sum(kayit.delta.^2) * dt, max(abs(kayit.ay)) / 9.81, ...
        min(kayit.vx), length(kayit.carpilanlar), mean(kayit.sure) * 1000};
end

function grafik_ciz(kayitlar, senaryo, gorsel_dizini)
    kaydet = ~isempty(gorsel_dizini);
    gorunurluk = 'on';
    if kaydet; gorunurluk = 'off'; end

    fig = figure('Name', sprintf('%s: SMC - MPC', senaryo.kod_adi), ...
                 'Position', [100, 100, 950, 750], 'Visible', gorunurluk);
    alanlar = {'ey', 'delta', 'vx', 's'};
    etiketler = {'e_y [m]', '\delta [\circ]', 'v_x [m/s]', 's [m/s]'};
    carpanlar = [1, 180/pi, 1, 1];

    for a = 1:length(alanlar)
        subplot(4, 1, a);
        hold on; grid on;
        for k = 1:length(kayitlar)
            seri = kayitlar(k).(alanlar{a}) * carpanlar(a);
            if all(isnan(seri)); continue; end
            plot(kayitlar(k).t, seri, 'LineWidth', 1.2, 'DisplayName', upper(kayitlar(k).kod));
        end
        ylabel(etiketler{a});
        legend('Location', 'best');
    end
    xlabel('Zaman [s]');
    subplot(4, 1, 1);
    title(senaryo.baslik);

    if kaydet
        if ~exist(gorsel_dizini, 'dir'); mkdir(gorsel_dizini); end
        saveas(fig, fullfile(gorsel_dizini, sprintf('%s_smc_mpc.png', senaryo.kod_adi)));
        close(fig);
    end
end
