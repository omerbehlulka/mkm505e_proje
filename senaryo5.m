function senaryo = senaryo5()
% SENARYO5 - Uzun Parkurlu Agresif S-Virajlari (Chicane) ve Rezonans Testi
%
% Senaryo Tanımı:
%   65 km/h (18 m/s) hızda 600 metrelik uzun parkurda 100 m dalga boylu ve 1.8 m genlikli
%   ardışık 4 tam periyotluk (400 m) S-virajlarında yüksek frekanslı yön değişimi.
%
% Zorluk Dinamiği:
%   Kontrolcünün bant genişliği (bandwidth), faz gecikmesi ve direksiyon açısal
%   hız doyumu (slew rate saturation, 40 deg/s) uzun süreli yanal salınım rezonansında zorlanır.
%
% MKM 505E - Gelismis Kontrol Yontemleri (Donem Projesi)

    dx = 0.5;

    senaryo.no = 5;
    senaryo.kod_adi = 'senaryo5';
    senaryo.baslik = 'Uzun Parkurlu Agresif S-Virajlari (Chicane) ve Rezonans Testi';
    senaryo.tanim = ['Ardisik 4 periyotluk uzun S-virajlari ile kontrolcunun bant genisligi, ', ...
                     'faz gecikmesi ve eyleyici doyum dinamigi test edilir.'];

    senaryo.hedef_hiz = 18.0; % 18 m/s = 65 km/h
    senaryo.simulasyon_suresi = 28.0; % 28 saniye uzun simulasyon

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

    % 600 Metrelik Uzun Parkur
    X = (0 : dx : 600)';
    Y = zeros(size(X));
    dalga_boyu = 100.0; % 100 m dalga boyu
    genlik = 1.8;       % 1.8 m yanal salinim genligi
    gecis_boyu = 50.0;  % Giris ve cikista genligin yumusakca degistigi mesafe

    for k = 1:length(X)
        xk = X(k);
        if xk >= 50 && xk <= (50 + 4 * dalga_boyu)
            s_x = xk - 50;
            u = min(min(s_x, 4 * dalga_boyu - s_x) / gecis_boyu, 1);
            Y(k) = genlik * u^3 * (10 - 15*u + 6*u^2) * sin(2 * pi * s_x / dalga_boyu);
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

    % Chicane Pisti Yol Koridoru
    w_pist = 4.0;
    senaryo.yol_sol_sinir = [X - w_pist * sin(Psi), Y + w_pist * cos(Psi)];
    senaryo.yol_sag_sinir = [X + w_pist * sin(Psi), Y - w_pist * cos(Psi)];
    senaryo.serit_cizgileri = {
        [X, Y] % Pist merkez cizgisi
    };

    senaryo.ego_baslangic = [0.0, 0.0, 0.0, senaryo.hedef_hiz];
    senaryo.engeller = [];
    senaryo.cevre_araclar = [];
end
