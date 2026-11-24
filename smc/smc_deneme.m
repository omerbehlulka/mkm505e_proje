function [tablo, kayitlar] = smc_deneme(senaryo_nolari, smc_ayarlari, gorsel_dizini)
% SMC_DENEME YanalSMC ve YanalMPC kontrolculerini ayni dongude karsilastirir.
%
%   tablo = smc_deneme()                      % Tum senaryolar, varsayilan kazanclar
%   tablo = smc_deneme([1 2], struct('K', 2)) % Secili senaryolar, kazanc degisikligi
%   smc_deneme(1:5, struct(), 'klasor')       % Grafikleri ekrana degil klasore kaydeder
%   smc_deneme({'kuru25', 'islak25', 'kuru30', 'islak30'}) % Gurbuzluk testleri
%
% Girdiler:
%   senaryo_nolari : Senaryo numaralari ya da numara ve test adlarindan olusan hucre
%                    dizisi (varsayilan: 1:5). Test adlari senaryo_yukle icinde tanimlidir.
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

    if nargin < 1 || isempty(senaryo_nolari); senaryo_nolari = 1:5; end
    if nargin < 2 || isempty(smc_ayarlari); smc_ayarlari = struct(); end
    if nargin < 3; gorsel_dizini = ''; end

    kok_dizin = fileparts(fileparts(mfilename('fullpath')));
    addpath(kok_dizin);
    addpath(fullfile(kok_dizin, 'utils'));
    addpath(fullfile(kok_dizin, 'mpc'));
    addpath(fullfile(kok_dizin, 'cbf'));
    addpath(fullfile(kok_dizin, 'smc'));

    if isnumeric(senaryo_nolari); senaryo_nolari = num2cell(senaryo_nolari); end

    kontrolcu_kodlari = {'smc', 'mpc'};
    dt = 0.05;
    satirlar = {};

    for s_idx = 1:length(senaryo_nolari)
        senaryo = senaryo_yukle(senaryo_nolari{s_idx});
        for k_idx = 1:length(kontrolcu_kodlari)
            k_kod = kontrolcu_kodlari{k_idx};
            kontrolcu = kontrolcu_olustur(k_kod, senaryo, smc_ayarlari, dt);
            kayit = simulasyon_kos(kontrolcu, k_kod, senaryo, dt);
            kayitlar(s_idx, k_idx) = kayit; %#ok<AGROW>
            satirlar(end+1, :) = metrik_satiri(kayit, senaryo, dt); %#ok<AGROW>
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
    senaryo.baslik = sprintf('Engelsiz Gurbuzluk Testi: %.0f m/s, C = %.0f kN/rad', v, C / 1000);
    senaryo.arac.CAF = C;
    senaryo.arac.CAR = C;
    senaryo.hedef_hiz = v;
    senaryo.ego_baslangic(4) = v;
    senaryo.simulasyon_suresi = sure;
    senaryo.engeller = [];
end

function kontrolcu = kontrolcu_olustur(k_kod, senaryo, smc_ayarlari, dt)
    % Gercek zemin rijitligi (senaryo.arac.CAF) kontrolculere bilerek verilmez.
    ortak = struct('ornekleme_zamani', dt, ...
        'maks_direksiyon_acisi', senaryo.arac.maks_direksiyon_acisi, ...
        'min_direksiyon_acisi', senaryo.arac.min_direksiyon_acisi, ...
        'maks_direksiyon_hizi', senaryo.arac.maks_direksiyon_hizi, ...
        'arac_kutlesi', senaryo.arac.M, ...
        'on_dingil_mesafesi', senaryo.arac.LF, ...
        'arka_dingil_mesafesi', senaryo.arac.LR);

    switch k_kod
        case 'smc'
            alanlar = fieldnames(smc_ayarlari);
            for i = 1:length(alanlar)
                ortak.(alanlar{i}) = smc_ayarlari.(alanlar{i});
            end
            kontrolcu = YanalSMC(ortak);
        case 'mpc'
            % test.m ile ayni MPC ayarlari
            ortak.eylemsizlik_momenti_z = senaryo.arac.IZ;
            ortak.on_lastik_rijitligi   = 150000.0;
            ortak.arka_lastik_rijitligi = 150000.0;
            ortak.tahmin_ufku           = 15;
            ortak.kontrol_ufku          = 5;
            ortak.durum_agirlik_matrisi_Q = diag([3.5, 0.3, 10.0, 0.8]);
            ortak.kontrol_agirlik_matrisi_R = 2.0;
            ortak.kontrol_degisim_agirlik_matrisi_R_delta = 150.0;
            ortak.yumusatma_katsayisi   = 0.80;
            kontrolcu = YanalMPC(ortak);
        otherwise
            error('Bilinmeyen kontrolcu: %s', k_kod);
    end
end

function kayit = simulasyon_kos(kontrolcu, k_kod, senaryo, dt)
    adim_sayisi = floor(senaryo.simulasyon_suresi / dt);

    arac = AracModel(senaryo.arac);
    arac.durum_ayarla(senaryo.ego_baslangic(1), senaryo.ego_baslangic(2), ...
                      senaryo.ego_baslangic(3), senaryo.ego_baslangic(4));
    arac.gecmis_temizle(adim_sayisi);

    karar_planlayici = OtonomKararPlanlayici();
    boylamasina_cbf = BoylamasinaCBF(senaryo.arac);
    engeller = senaryo.engeller;
    surr_veh = senaryo.cevre_araclar;

    hist_sure = zeros(adim_sayisi, 1);
    hist_s    = nan(adim_sayisi, 1);
    carpilanlar = {};

    for step = 1:adim_sayisi
        [yol, hedef_hiz, ~] = karar_planlayici.karar_ve_waypoint_uret( ...
            arac, senaryo.referans_yol, senaryo.hedef_hiz, engeller, surr_veh);

        [delta, bilgi] = kontrolcu.kontrol_hesapla(arac.struct_al(), yol, hedef_hiz);
        [a_boy, ~] = boylamasina_cbf.kontrol_hesapla(arac.struct_al(), hedef_hiz, engeller, surr_veh);

        arac.adim_ilerlet(delta, a_boy, dt, bilgi.yanal_hata, hedef_hiz - arac.vx, 0.0, step);

        for i = 1:length(surr_veh)
            surr_veh(i).x = surr_veh(i).x + surr_veh(i).v * cos(surr_veh(i).psi) * dt;
            surr_veh(i).y = surr_veh(i).y + surr_veh(i).v * sin(surr_veh(i).psi) * dt;
        end

        carpilanlar = carpisma_guncelle(carpilanlar, arac, engeller);
        carpilanlar = carpisma_guncelle(carpilanlar, arac, surr_veh);

        hist_sure(step) = bilgi.hesaplama_suresi;
        if isfield(bilgi, 's'); hist_s(step) = bilgi.s; end
    end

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
