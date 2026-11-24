function senaryo = senaryo1()
% SENARYO1 - Kritik Yuksek Hizli Uzun Geyik Testi (ISO 3888-2 DLC @ 90 km/h)
%
% Senaryo Tanımı:
%   90 km/h (25 m/s) yüksek hızda seyrederken 650 metrelik pist boyunca aniden beliren
%   ardışık engellerden acil kaçınma manevraları (Çift Şerit Değiştirme + İkincil Kaçınma).
%
% Zorluk Dinamiği:
%   0.4g - 0.6g yanal ivme altında eyleyici açısal hız sınırları (slew rate) ve
%   yüksek hızda sürekli savrulma (yaw overshoot) kontrolü.
%
% MKM 505E - Gelismis Kontrol Yontemleri (Donem Projesi)

    dx = 0.5;

    senaryo.no = 1;
    senaryo.kod_adi = 'senaryo1';
    senaryo.baslik = 'Kritik Yuksek Hizli Uzun Geyik Testi (ISO 3888-2 DLC @ 90 km/h)';
    senaryo.tanim = ['90 km/h yuksek hizda 650 m uzunlugunda parkurda ardisik ', ...
                     'engellere karsi cift serit degistirme ve stabilizasyon manevrasi.'];

    senaryo.hedef_hiz = 25.0; % 25 m/s = 90 km/h
    senaryo.simulasyon_suresi = 24.0; % 24 saniye uzun simulasyon

    % Arac ve Zemin Parametreleri
    senaryo.arac.LF = 1.11;
    senaryo.arac.LR = 1.74;
    senaryo.arac.L_FC = 2.15;
    senaryo.arac.L_RC = 2.77;
    senaryo.arac.W_LC = 0.93;
    senaryo.arac.W_RC = 0.93;
    senaryo.arac.M = 1650;
    senaryo.arac.IZ = 3234;
    senaryo.arac.CAF = 150000;
    senaryo.arac.CAR = 150000;
    senaryo.arac.A_L = 0.3 * 9.81;
    senaryo.arac.LANE_WIDTH = 3.5;
    senaryo.arac.maks_direksiyon_acisi = 25 * pi / 180;
    senaryo.arac.min_direksiyon_acisi = -25 * pi / 180;
    senaryo.arac.maks_direksiyon_hizi = 40 * pi / 180;

    % 650 Metrelik Uzun Yörünge Geometrisi
    X = (0 : dx : 650)';
    Y = zeros(size(X));

    % Manevra 1: x in [50, 120] -> Sol seride gecis (y=3.5)
    % Manevra 2: x in [180, 250] -> Sag seride donus (y=0.0)
    % Manevra 3: x in [350, 420] -> Sag seride kacinma (y=-3.5)
    % Manevra 4: x in [480, 550] -> Merkez seride donus (y=0.0)
    for k = 1:length(X)
        xk = X(k);
        if xk < 50
            Y(k) = 0.0;
        elseif xk < 120
            s = (xk - 50) / 70;
            Y(k) = 3.5 * (10*s^3 - 15*s^4 + 6*s^5);
        elseif xk < 180
            Y(k) = 3.5;
        elseif xk < 250
            s = (xk - 180) / 70;
            Y(k) = 3.5 - 3.5 * (10*s^3 - 15*s^4 + 6*s^5);
        elseif xk < 350
            Y(k) = 0.0;
        elseif xk < 420
            s = (xk - 350) / 70;
            Y(k) = -3.5 * (10*s^3 - 15*s^4 + 6*s^5);
        elseif xk < 480
            Y(k) = -3.5;
        elseif xk < 550
            s = (xk - 480) / 70;
            Y(k) = -3.5 + 3.5 * (10*s^3 - 15*s^4 + 6*s^5);
        else
            Y(k) = 0.0;
        end
    end

    dY = gradient(Y, dx);
    d2Y = gradient(dY, dx);
    Psi = atan(dY);
    C = d2Y ./ ((1 + dY.^2).^(1.5));
    R = 1 ./ (abs(C) + 1e-5);
    senaryo.referans_yol = [X, Y, Psi, R, C];

    % 3 Seritli Test Parkuru Koridoru ve Serit Cizgileri
    X_yol = (0 : dx : 650)';
    senaryo.yol_sol_sinir = [X_yol,  5.25 * ones(size(X_yol))];
    senaryo.yol_sag_sinir = [X_yol, -5.25 * ones(size(X_yol))];
    senaryo.serit_cizgileri = {
        [X_yol,  1.75 * ones(size(X_yol))], ... % Sol - Orta serit ayirici cizgi
        [X_yol, -1.75 * ones(size(X_yol))]      % Orta - Sag serit ayirici cizgi
    };

    senaryo.ego_baslangic = [0.0, 0.0, 0.0, senaryo.hedef_hiz];

    % Engeller (Orta Seritteki Statik Ariza Araclari)
    % Manevra baslangicindan 60 m ileride: arac buraya vardiginda komsu seride gecmis olur
    senaryo.engeller(1) = struct('x', 110.0, 'y', 0.0, 'psi', 0.0, 'v', 0.0, 'ad', 'Arıza Aracı 1');
    senaryo.engeller(2) = struct('x', 410.0, 'y', 0.0, 'psi', 0.0, 'v', 0.0, 'ad', 'Arıza Aracı 2');
    senaryo.cevre_araclar = [];
end
