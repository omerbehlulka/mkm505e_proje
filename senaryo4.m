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

    % Taban cizgi ic seridin merkezidir (X0, Y0, Psi0); d_lane saga, yani dis seride kaymadir
    X0 = zeros(size(s_vektoru));
    Y0 = zeros(size(s_vektoru));
    Psi0 = zeros(size(s_vektoru));
    d_lane = zeros(size(s_vektoru));
    teta_son = yay_uzunlugu / R_viraj;

    for k = 1:length(s_vektoru)
        sk = s_vektoru(k);
        if sk <= x_giris
            X0(k) = sk;
        elseif sk <= x_giris + yay_uzunlugu
            s_viraj = sk - x_giris;
            teta = s_viraj / R_viraj;
            X0(k) = x_giris + R_viraj * sin(teta);
            Y0(k) = R_viraj * (1 - cos(teta));
            Psi0(k) = teta;

            % Viraj icinde serit degisimi (s_viraj = 50 m ile 120 m arasi)
            if s_viraj >= 50 && s_viraj <= 120
                norm_s = (s_viraj - 50) / 70;
                d_lane(k) = 3.5 * (10*norm_s^3 - 15*norm_s^4 + 6*norm_s^5);
            elseif s_viraj > 120
                d_lane(k) = 3.5;
            end
        else
            % Viraj cikisi teget duz yol
            s_cikis = sk - (x_giris + yay_uzunlugu);
            X0(k) = x_giris + R_viraj * sin(teta_son) + s_cikis * cos(teta_son);
            Y0(k) = R_viraj * (1 - cos(teta_son)) + s_cikis * sin(teta_son);
            Psi0(k) = teta_son;
            d_lane(k) = 3.5;
        end
    end

    % Referans yol: taban cizgiden saga dogru d_lane kadar paralel kayma
    X = X0 + d_lane .* sin(Psi0);
    Y = Y0 - d_lane .* cos(Psi0);
    dX = gradient(X);
    dY = gradient(Y);
    Psi = atan2(dY, dX);
    C = gradient(unwrap(Psi)) ./ hypot(dX, dY);
    R_dizi = 1 ./ (abs(C) + 1e-5);
    senaryo.referans_yol = [X, Y, Psi, R_dizi, C];

    % Virajli Otoyol Koridoru ve Serit Cizgileri (iki serit, taban cizgiye gore sabit)
    w_sol = 1.75;
    w_sag = 5.25;
    w_ayirici = 1.75;
    senaryo.yol_sol_sinir = [X0 - w_sol * sin(Psi0), Y0 + w_sol * cos(Psi0)];
    senaryo.yol_sag_sinir = [X0 + w_sag * sin(Psi0), Y0 - w_sag * cos(Psi0)];
    senaryo.serit_cizgileri = {
        [X0 + w_ayirici * sin(Psi0), Y0 - w_ayirici * cos(Psi0)] % Ic - dis serit kesikli cizgisi
    };

    senaryo.ego_baslangic = [0.0, 0.0, 0.0, senaryo.hedef_hiz];

    % Ic seritte viraj ici engel: manevra baslangicindan 60 m ileride, arac dis seride gecmis olur
    idx_eng = round((x_giris + 110) / dx) + 1;
    senaryo.engeller(1) = struct('x', X0(idx_eng), 'y', Y0(idx_eng), 'psi', Psi0(idx_eng), 'v', 0.0, 'ad', 'Viraj İçi Arıza');
    senaryo.cevre_araclar = [];
end
