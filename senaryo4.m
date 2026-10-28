function senaryo = senaryo4()
% SENARYO4 - Yuksek Hizli Uzun Viraj Icinde Acil Serit Degistirme
%
% Senaryo Tanımı:
%   72 km/h (20 m/s) hızda R = 150 m yarıçaplı geniş otoyol virajında merkezkaç
%   ivmesi altında seyrederken viraj içinde duran engele karşı şerit değiştirme
%   ve viraj çıkışı stabilizasyonu (550 m toplam yol).
%
% Zorluk Dinamiği:
%   Viraj eğrilik ileri beslemesi (delta_ff) ile şerit değiştirme torkunun üst üste binmesi,
%   asimetrik direksiyon doyması ve viraj çıkışı karşı savrulma kontrolü.
%
% MKM 505E - Gelismis Kontrol Yontemleri (Donem Projesi)

    dx = 0.5;

    senaryo.no = 4;
    senaryo.kod_adi = 'senaryo4';
    senaryo.baslik = 'Yuksek Hizli Genis Viraj Icinde Acil Serit Degistirme (550 m)';
    senaryo.tanim = ['R = 150 m genis virajda merkezcil ivme altindayken ', ...
                     'viraj ici engele karsi ic seritten dis seride acil kacis ve viraj cikisi.'];

    senaryo.hedef_hiz = 20.0; % 20 m/s = 72 km/h
    senaryo.simulasyon_suresi = 26.0; % 26 saniye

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

    % Yol Geometrisi: 50 m duz giris, 350 m viraj (R = 150 m), 150 m duz cikis
    R_viraj = 150.0;
    x_giris = 50.0;
    yay_uzunlugu = 350.0;
    x_cikis = 150.0;
    s_vektoru = (0 : dx : (x_giris + yay_uzunlugu + x_cikis))';

    X = zeros(size(s_vektoru));
    Y = zeros(size(s_vektoru));
    Psi = zeros(size(s_vektoru));
    C = zeros(size(s_vektoru));

    for k = 1:length(s_vektoru)
        sk = s_vektoru(k);
        if sk <= x_giris
            X(k) = sk;
            Y(k) = 0.0;
            Psi(k) = 0.0;
            C(k) = 0.0;
        elseif sk <= x_giris + yay_uzunlugu
            s_viraj = sk - x_giris;
            teta = s_viraj / R_viraj;
            
            % Viraj icinde serit degisimi (s_viraj = 50 m ile 120 m arasi)
            d_lane = 0.0;
            if s_viraj >= 50 && s_viraj <= 120
                norm_s = (s_viraj - 50) / 70;
                d_lane = 3.5 * (10*norm_s^3 - 15*norm_s^4 + 6*norm_s^5);
            elseif s_viraj > 120
                d_lane = 3.5;
            end

            R_efektif = R_viraj + d_lane;
            X(k) = x_giris + R_efektif * sin(teta);
            Y(k) = R_efektif * (1 - cos(teta));
            Psi(k) = mod(teta + pi, 2*pi) - pi;
            C(k) = 1.0 / R_efektif;
        else
            % Viraj cikisi teget duz yol
            s_cikis = sk - (x_giris + yay_uzunlugu);
            teta_son = yay_uzunlugu / R_viraj;
            R_son = R_viraj + 3.5;
            x_son = x_giris + R_son * sin(teta_son);
            y_son = R_son * (1 - cos(teta_son));
            
            X(k) = x_son + s_cikis * cos(teta_son);
            Y(k) = y_son + s_cikis * sin(teta_son);
            Psi(k) = mod(teta_son + pi, 2*pi) - pi;
            C(k) = 0.0;
        end
    end

    R_dizi = 1 ./ (abs(C) + 1e-5);
    senaryo.referans_yol = [X, Y, Psi, R_dizi, C];

    % Virajli Otoyol Koridoru ve Serit Cizgileri
    w_sol = 5.25;
    w_sag = 3.50;
    senaryo.yol_sol_sinir = [X - w_sol * sin(Psi), Y + w_sol * cos(Psi)];
    senaryo.yol_sag_sinir = [X + w_sag * sin(Psi), Y - w_sag * cos(Psi)];
    senaryo.serit_cizgileri = {
        [X + 0.0 * sin(Psi), Y + 0.0 * cos(Psi)] % Merkez serit kesikli cizgisi
    };

    senaryo.ego_baslangic = [0.0, 0.0, 0.0, senaryo.hedef_hiz];

    % Viraj ici engel (Viraj teget acisina gore dogru yonlendirilmis)
    idx_eng = min(round((x_giris + 45) / dx), length(X));
    senaryo.engeller(1) = struct('x', X(idx_eng), 'y', Y(idx_eng), 'psi', Psi(idx_eng), 'v', 0.0, 'ad', 'Viraj İçi Arıza');
    senaryo.cevre_araclar = [];
end
