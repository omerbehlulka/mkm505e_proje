function senaryo = senaryo2()
% SENARYO2 - Islak / Kaygan Zeminde Uzun Acil Kacinma (Model Belirsizligi)
%
% Senaryo Tanımı:
%   65 km/h (18 m/s) hızda 500 metrelik ıslak/kaygan zemin boyunca ardışık kaçınma.
%   Lastik rijitliği %50'den fazla düşüktür (Caf=Car=70000 N/rad).
%
% Zorluk Dinamiği:
%   Kontrolcünün nominal modeli kuru zemin varsayarken gerçek zemin kaygandır.
%   Model uyumsuzluğu (mismatch) altında uzun süreli stabilite ve salınım sönümleme.
%
% MKM 505E - Gelismis Kontrol Yontemleri (Donem Projesi)

    dx = 0.5;

    senaryo.no = 2;
    senaryo.kod_adi = 'senaryo2';
    senaryo.baslik = 'Islak/Kaygan Zeminde Uzun Acil Kacinma (Model Belirsizligi)';
    senaryo.tanim = ['Islak kaygan zeminde 500 m boyunca model belirsizligi ', ...
                     'altinda ardisik kacinma ve yanal salinim kontrolu.'];

    senaryo.hedef_hiz = 18.0; % 18 m/s = 65 km/h
    senaryo.simulasyon_suresi = 26.0;

    senaryo.arac.LF = 1.11;
    senaryo.arac.LR = 1.74;
    senaryo.arac.L_FC = 2.15;
    senaryo.arac.L_RC = 2.77;
    senaryo.arac.W_LC = 0.93;
    senaryo.arac.W_RC = 0.93;
    senaryo.arac.M = 1650;
    senaryo.arac.IZ = 3234;
    % DÜŞÜK SÜRTÜNME: Islak zemin lastik katsayıları
    senaryo.arac.CAF = 70000;
    senaryo.arac.CAR = 70000;
    senaryo.arac.A_L = 0.3 * 9.81;
    senaryo.arac.LANE_WIDTH = 3.5;
    senaryo.arac.maks_direksiyon_acisi = 25 * pi / 180;
    senaryo.arac.min_direksiyon_acisi = -25 * pi / 180;
    senaryo.arac.maks_direksiyon_hizi = 40 * pi / 180;

    % 500 Metrelik Uzun Yol
    X = (0 : dx : 500)';
    Y = zeros(size(X));
    for k = 1:length(X)
        xk = X(k);
        if xk < 30
            Y(k) = -3.5;
        elseif xk < 100
            s = (xk - 30) / 70;
            Y(k) = -3.5 + 3.5 * (10*s^3 - 15*s^4 + 6*s^5); % Sagdan Merkeze (0.0)
        elseif xk < 180
            Y(k) = 0.0;
        elseif xk < 250
            s = (xk - 180) / 70;
            Y(k) = 0.0 + 3.5 * (10*s^3 - 15*s^4 + 6*s^5); % Merkezden Sola (3.5)
        elseif xk < 330
            Y(k) = 3.5;
        elseif xk < 400
            s = (xk - 330) / 70;
            Y(k) = 3.5 - 3.5 * (10*s^3 - 15*s^4 + 6*s^5); % Soldan Merkeze (0.0)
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

    % 3 Seritli Islak Test Yolu Koridoru ve Serit Cizgileri
    X_yol = (0 : dx : 500)';
    senaryo.yol_sol_sinir = [X_yol,  5.25 * ones(size(X_yol))];
    senaryo.yol_sag_sinir = [X_yol, -5.25 * ones(size(X_yol))];
    senaryo.serit_cizgileri = {
        [X_yol,  1.75 * ones(size(X_yol))], ... % Sol - Orta serit cizgisi
        [X_yol, -1.75 * ones(size(X_yol))]      % Orta - Sag serit cizgisi
    };

    senaryo.ego_baslangic = [0.0, -3.5, 0.0, senaryo.hedef_hiz];

    % Engeller (Statik): Manevra baslangicindan 65 m ileride, arac komsu seride gecmis olur
    senaryo.engeller(1) = struct('x', 95.0,  'y', -3.5, 'psi', 0.0, 'v', 0.0, 'ad', 'Duran Araç 1');
    senaryo.engeller(2) = struct('x', 245.0, 'y',  0.0, 'psi', 0.0, 'v', 0.0, 'ad', 'Duran Araç 2');
    senaryo.cevre_araclar = [];
end
