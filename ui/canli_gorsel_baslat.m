function gorsel = canli_gorsel_baslat(senaryo, kontrolcu_adi)
% CANLI_GORSEL_BASLAT main.m ve test.m icin gelismis 3D Chase Camera ve telemetri arayuzunu baslatir.
%
% Pencere 1:
%   - Ust Panel (ax_3d): 3D Arkadan Takip (Chase Camera) Gercek Zamanli Plot
%     (Perspektif kamera, 3D yol yuzeyi, dinamik yonlendirilen tekerlekler, gercekci cevre araclar)
%   - Alt Panel (ax_2d): 2D Kusbakisi Genel Guzergah ve Yol Takip Plotu
%
% Pencere 2:
%   - Canli Yanal Hata, Hiz Hatasi, Direksiyon Acisi ve Risk Puani Paneli
%
% MKM 505E - Gelismis Kontrol Yontemleri (Donem Projesi)

    ekran = get(groot, 'ScreenSize');
    W = ekran(3);
    H = ekran(4);

    yardimci = arac_gorsel_yardimcisi();

    % =====================================================================
    % PENCERE 1: 3D CHASE CAMERA & 2D KUSBAKISI GORSELLESTIRME
    % =====================================================================
    fig_yol = figure('Name', sprintf('3D Chase Camera & Yol Takibi - [%s] - %s', upper(kontrolcu_adi), senaryo.baslik), ...
                     'Position', [15, 60, floor(W*0.52), floor(H*0.86)], ...
                     'Color', [0.12, 0.14, 0.17], 'NumberTitle', 'off');

    % ---------------------------------------------------------------------
    % 1.1 UST PANEL: 3D ARKADAN TAKIP (CHASE) KAMERA GORUNUMU
    % ---------------------------------------------------------------------
    ax_3d = subplot('Position', [0.08, 0.44, 0.88, 0.50], 'Parent', fig_yol);
    hold(ax_3d, 'on'); grid(ax_3d, 'on'); axis(ax_3d, 'equal');
    set(ax_3d, 'Color', [0.16, 0.19, 0.23], ...
               'XColor', [0.7, 0.75, 0.8], 'YColor', [0.7, 0.75, 0.8], 'ZColor', [0.7, 0.75, 0.8], ...
               'GridColor', [0.35, 0.40, 0.48], 'GridAlpha', 0.5);

    % ---------------------------------------------------------------------
    % 1.2 ALT PANEL: 2D KUSBAKISI GENEL YOL VE ARAC TAKIBI
    % ---------------------------------------------------------------------
    ax_2d = subplot('Position', [0.08, 0.08, 0.88, 0.28], 'Parent', fig_yol);
    hold(ax_2d, 'on'); grid(ax_2d, 'on'); axis(ax_2d, 'equal');
    set(ax_2d, 'Color', [0.16, 0.19, 0.23], ...
               'XColor', [0.7, 0.75, 0.8], 'YColor', [0.7, 0.75, 0.8], ...
               'GridColor', [0.35, 0.40, 0.48], 'GridAlpha', 0.5);

    % 3D & 2D Yol Seritleri ve Yuzeyini Ciz
    yol_tutucu = yardimci.yol_ciz(ax_3d, ax_2d, senaryo);

    % 3D ve 2D Ego Yörünge Izi
    h_3d_iz = plot3(ax_3d, NaN, NaN, NaN, 'r-', 'LineWidth', 2.2, 'DisplayName', 'Ego Yörünge');
    h_2d_iz = plot(ax_2d, NaN, NaN, 'r-', 'LineWidth', 1.8, 'DisplayName', 'Ego Yörünge');

    % Ego Arac Modelini Olustur (Metalik Kırmızı)
    ego_model = yardimci.arac_olustur(ax_3d, ax_2d, [0.88, 0.12, 0.15], 'Ego Araç', true);

    % 2D Yon Oku
    h_2d_ok = plot(ax_2d, [NaN, NaN], [NaN, NaN], 'y-', 'LineWidth', 2.0, 'HandleVisibility', 'off');

    % Statik Engelleri Olustur
    h_engeller = [];
    if isfield(senaryo, 'engeller') && ~isempty(senaryo.engeller)
        for i = 1:length(senaryo.engeller)
            h_engeller = [h_engeller; yardimci.engel_olustur(ax_3d, ax_2d, senaryo.engeller(i))];
        end
    end

    % Cevre Araclari Olustur (Farkli Gercekci Govde Renkleriyle)
    h_cevre_araclar = [];
    if isfield(senaryo, 'cevre_araclar') && ~isempty(senaryo.cevre_araclar)
        renkler = {[0.12, 0.45, 0.85], [0.82, 0.85, 0.90], [0.85, 0.42, 0.12], ...
                   [0.25, 0.28, 0.32], [0.15, 0.65, 0.35], [0.92, 0.72, 0.10]};
        for i = 1:length(senaryo.cevre_araclar)
            c_idx = mod(i-1, length(renkler)) + 1;
            sv = senaryo.cevre_araclar(i);
            ad = sprintf('Trafik %d', i);
            if isfield(sv, 'ad') && ~isempty(sv.ad); ad = sv.ad; end
            m_sv = yardimci.arac_olustur(ax_3d, ax_2d, renkler{c_idx}, ad, false);
            % Baslangic konumuna yerlestir
            psi_sv = 0.0;
            if isfield(sv, 'psi'); psi_sv = sv.psi; end
            yardimci.arac_guncelle(m_sv, sv.x, sv.y, psi_sv, 0.0, 0.15, sprintf('[%d] %.0f km/h', i, sv.v * 3.6));
            h_cevre_araclar = [h_cevre_araclar; m_sv];
        end
    end

    xlabel(ax_3d, 'X [m]', 'Color', [0.8, 0.85, 0.9]);
    ylabel(ax_3d, 'Y [m]', 'Color', [0.8, 0.85, 0.9]);
    zlabel(ax_3d, 'Z [m]', 'Color', [0.8, 0.85, 0.9]);
    title(ax_3d, sprintf('3D Arkadan Takip (Chase Camera) - [%s]', upper(kontrolcu_adi)), ...
          'Color', 'w', 'FontSize', 11, 'FontWeight', 'bold');

    xlabel(ax_2d, 'X Konumu [m]', 'Color', [0.8, 0.85, 0.9], 'FontSize', 9);
    ylabel(ax_2d, 'Y Konumu [m]', 'Color', [0.8, 0.85, 0.9], 'FontSize', 9);
    title(ax_2d, '2D Kuşbakışı Güzergâh Takibi', 'Color', 'w', 'FontSize', 10, 'FontWeight', 'bold');

    % =====================================================================
    % PENCERE 2: DETAYLI CANLI TELEMETRI VE RISK PANELI
    % =====================================================================
    fig_telemetri = figure('Name', sprintf('Canli Analiz ve Risk Paneli - [%s]', upper(kontrolcu_adi)), ...
                           'Position', [floor(W*0.52) + 25, 60, floor(W*0.45), floor(H*0.86)], ...
                           'Color', 'w', 'NumberTitle', 'off');

    t_son = senaryo.simulasyon_suresi;

    % 1. Direksiyon Acisi
    ax_steer = subplot(4, 1, 1, 'Parent', fig_telemetri);
    hold(ax_steer, 'on'); grid(ax_steer, 'on');
    max_d_deg = senaryo.arac.maks_direksiyon_acisi * 180 / pi;
    yline(ax_steer, max_d_deg, 'r--', 'LineWidth', 1.2, 'DisplayName', '+\delta_{maks}');
    yline(ax_steer, -max_d_deg, 'r--', 'LineWidth', 1.2, 'DisplayName', '-\delta_{maks}');
    yline(ax_steer, 0, 'k:', 'LineWidth', 0.8, 'HandleVisibility', 'off');
    h_steer = plot(ax_steer, NaN, NaN, 'b-', 'LineWidth', 1.8, 'DisplayName', '\delta(t)');
    xlim(ax_steer, [0, t_son]); ylim(ax_steer, [-max_d_deg * 1.15, max_d_deg * 1.15]);
    ylabel(ax_steer, '\delta [\circ]', 'FontSize', 10, 'FontWeight', 'bold');
    title(ax_steer, 'Direksiyon Açısı Kontrolü (\delta)', 'FontSize', 11, 'FontWeight', 'bold');
    legend(ax_steer, 'Location', 'northeast');

    % 2. Yanal Hata
    ax_hata = subplot(4, 1, 2, 'Parent', fig_telemetri);
    hold(ax_hata, 'on'); grid(ax_hata, 'on');
    yline(ax_hata, 0, 'k:', 'LineWidth', 0.8, 'HandleVisibility', 'off');
    h_hata = plot(ax_hata, NaN, NaN, 'm-', 'LineWidth', 1.8, 'DisplayName', 'e_y(t)');
    xlim(ax_hata, [0, t_son]);
    ylabel(ax_hata, 'e_y [m]', 'FontSize', 10, 'FontWeight', 'bold');
    title(ax_hata, 'Yanal Takip Hatası (e_y)', 'FontSize', 11, 'FontWeight', 'bold');

    % 3. Hiz Hatasi
    ax_hiz = subplot(4, 1, 3, 'Parent', fig_telemetri);
    hold(ax_hiz, 'on'); grid(ax_hiz, 'on');
    yline(ax_hiz, 0, 'k:', 'LineWidth', 0.8, 'HandleVisibility', 'off');
    h_hiz_hata = plot(ax_hiz, NaN, NaN, 'Color', [0, 0.5, 0.8], 'LineWidth', 1.8, 'DisplayName', 'e_v(t)');
    xlim(ax_hiz, [0, t_son]);
    ylabel(ax_hiz, 'e_v [m/s]', 'FontSize', 10, 'FontWeight', 'bold');
    title(ax_hiz, 'Boylamasına Hız Hatası (e_v = v_{hedef} - v_x)', 'FontSize', 11, 'FontWeight', 'bold');

    % 4. Risk Puani (0 - 100)
    ax_risk = subplot(4, 1, 4, 'Parent', fig_telemetri);
    hold(ax_risk, 'on'); grid(ax_risk, 'on');
    yline(ax_risk, 25, 'g--', 'LineWidth', 1.2, 'DisplayName', 'Güvenli (25)');
    yline(ax_risk, 60, 'r--', 'LineWidth', 1.2, 'DisplayName', 'Kritik (60)');
    h_risk = plot(ax_risk, NaN, NaN, 'Color', [0.85, 0.2, 0.1], 'LineWidth', 1.8, 'DisplayName', 'Risk Puanı');
    xlim(ax_risk, [0, t_son]); ylim(ax_risk, [0, 100]);
    ylabel(ax_risk, 'Risk (0-100)', 'FontSize', 10, 'FontWeight', 'bold');
    xlabel(ax_risk, 'Zaman [s]', 'FontSize', 10, 'FontWeight', 'bold');
    title(ax_risk, 'Anlık Güvenlik ve Risk Puanı', 'FontSize', 11, 'FontWeight', 'bold');
    legend(ax_risk, 'Location', 'northeast');

    % Tutucu Yapisi
    gorsel = struct();
    gorsel.yol_tutucu = yol_tutucu;
    gorsel.fig_yol       = fig_yol;
    gorsel.ax_3d         = ax_3d;
    gorsel.ax_2d         = ax_2d;
    gorsel.h_3d_iz       = h_3d_iz;
    gorsel.h_2d_iz       = h_2d_iz;
    gorsel.h_2d_ok       = h_2d_ok;
    gorsel.ego_model     = ego_model;
    gorsel.h_cevre_arac  = h_cevre_araclar;
    gorsel.h_engeller    = h_engeller;
    gorsel.yardimci      = yardimci;

    % Geriye donuk alan uyumlulugu
    gorsel.ax_yol        = ax_2d;
    gorsel.h_ego         = ego_model.h_2d_body;
    gorsel.h_3d_body     = ego_model.h_3d_body;
    gorsel.h_3d_cabin    = ego_model.h_3d_cabin;
    gorsel.h_3d_wheels   = ego_model.h_3d_wheels;
    gorsel.h_3d_farlar   = ego_model.h_3d_farlar;
    gorsel.h_3d_stoplar  = ego_model.h_3d_stoplar;
    gorsel.h_2d_body     = ego_model.h_2d_body;
    gorsel.h_2d_cabin    = ego_model.h_2d_cabin;
    gorsel.h_2d_wf1      = ego_model.h_2d_wf1;
    gorsel.h_2d_wf2      = ego_model.h_2d_wf2;
    gorsel.h_iz          = h_2d_iz;

    gorsel.fig_telemetri = fig_telemetri;
    gorsel.ax_steer      = ax_steer;
    gorsel.h_steer       = h_steer;
    gorsel.ax_hata       = ax_hata;
    gorsel.h_hata        = h_hata;
    gorsel.ax_hiz        = ax_hiz;
    gorsel.h_hiz_hata    = h_hiz_hata;
    gorsel.ax_risk       = ax_risk;
    gorsel.h_risk        = h_risk;
end
