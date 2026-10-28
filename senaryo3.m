function senaryo = senaryo3()
% SENARYO3 - Yuksek Hizli Otoyol Coklu Arac Slalom ve Makas (750 m Uzun Parkur)
%
% Senaryo Tanımı:
%   80 km/h (22 m/s) hızda 3 şeritli otoyolda seyrederken 6 çevre aracının arasından
%   750 metrelik parkurda ardışık ve kesintisiz makas manevraları.
%
% Zorluk Dinamiği:
%   Sürekli yön değiştiren eyleyici torkları, çevre araç takip mesafesi koordinasyonu
%   ve dinamik trafik içinde akıcı şerit takibi.
%
% MKM 505E - Gelismis Kontrol Yontemleri (Donem Projesi)

    dx = 0.5;

    senaryo.no = 3;
    senaryo.kod_adi = 'senaryo3';
    senaryo.baslik = 'Yuksek Hizli Coklu Arac Slalom ve Otoyol Makas (750 m)';
    senaryo.tanim = ['6 cevre araci arasinda 750 m boyunca ardisik makas ', ...
                     've serit degistirme ile yuksek hizli otoyol trafigi.'];

    senaryo.hedef_hiz = 22.0; % 22 m/s = 80 km/h
    senaryo.simulasyon_suresi = 32.0; % 32 saniye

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

    % 750 Metrelik Uzun Yol (4 Ardisik Serit Gecisi)
    X = (0 : dx : 750)';
    Y = zeros(size(X));
    for k = 1:length(X)
        xk = X(k);
        if xk < 30
            Y(k) = -3.5;
        elseif xk < 110
            s = (xk - 30) / 80;
            Y(k) = -3.5 + 7.0 * (10*s^3 - 15*s^4 + 6*s^5); % Sagdan Sola (+3.5)
        elseif xk < 190
            Y(k) = 3.5;
        elseif xk < 260
            s = (xk - 190) / 70;
            Y(k) = 3.5 - 3.5 * (10*s^3 - 15*s^4 + 6*s^5); % Soldan Merkeze (0.0)
        elseif xk < 340
            Y(k) = 0.0;
        elseif xk < 410
            s = (xk - 340) / 70;
            Y(k) = 0.0 - 3.5 * (10*s^3 - 15*s^4 + 6*s^5); % Merkezden Saga (-3.5)
        elseif xk < 490
            Y(k) = -3.5;
        elseif xk < 560
            s = (xk - 490) / 70;
            Y(k) = -3.5 + 3.5 * (10*s^3 - 15*s^4 + 6*s^5); % Sagdan Merkeze (0.0)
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

    % 3 Seritli Duz Otoyol Koridoru ve Serit Cizgileri
    X_yol = (0 : dx : 750)';
    senaryo.yol_sol_sinir = [X_yol,  5.25 * ones(size(X_yol))];
    senaryo.yol_sag_sinir = [X_yol, -5.25 * ones(size(X_yol))];
    senaryo.serit_cizgileri = {
        [X_yol,  1.75 * ones(size(X_yol))], ... % Sol - Orta serit ayirici cizgi
        [X_yol, -1.75 * ones(size(X_yol))]      % Orta - Sag serit ayirici cizgi
    };

    senaryo.ego_baslangic = [0.0, -3.5, 0.0, senaryo.hedef_hiz];

    % 6 Cevre Araci Trafik Konfigürasyonu (3 Seritte Dogru Konumlandirilmis)
    senaryo.cevre_araclar(1) = struct('x', 50.0,  'y', -3.5, 'psi', 0.0, 'v', 12.0, 'v_target', 12.0, 'a', 0, 'vy', 0, 'ad', 'Sedan (Mavi)');
    senaryo.cevre_araclar(2) = struct('x', 130.0, 'y',  0.0, 'psi', 0.0, 'v', 16.0, 'v_target', 16.0, 'a', 0, 'vy', 0, 'ad', 'Sedan (Gümüş)');
    senaryo.cevre_araclar(3) = struct('x', 210.0, 'y',  3.5, 'psi', 0.0, 'v', 17.0, 'v_target', 17.0, 'a', 0, 'vy', 0, 'ad', 'SUV (Bakır)');
    senaryo.cevre_araclar(4) = struct('x', 360.0, 'y',  0.0, 'psi', 0.0, 'v', 18.0, 'v_target', 18.0, 'a', 0, 'vy', 0, 'ad', 'Sedan (Füme)');
    senaryo.cevre_araclar(5) = struct('x', 460.0, 'y', -3.5, 'psi', 0.0, 'v', 15.0, 'v_target', 15.0, 'a', 0, 'vy', 0, 'ad', 'Hatchback (Yeşil)');
    senaryo.cevre_araclar(6) = struct('x', 580.0, 'y',  3.5, 'psi', 0.0, 'v', 19.0, 'v_target', 19.0, 'a', 0, 'vy', 0, 'ad', 'Spor (Altın)');
    senaryo.engeller = [];
end
