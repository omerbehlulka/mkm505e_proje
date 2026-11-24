function h = arac_gorsel_yardimcisi()
    % ARAC_GORSEL_YARDIMCISI 3D Chase Camera ve 2D kusbakisi gorsellestirmede
    % hem ego arac hem de cevre araclar icin gercekci, yonlendirilmis ve yuksek kaliteli
    % arac modelleri ve yol seritleri olusturma fonksiyon paketidir.
    %
    % MKM 505E - Gelismis Mekatronik Kontrol Yontemleri (Donem Projesi)

    h.arac_olustur   = @arac_olustur_ic;
    h.arac_guncelle  = @arac_guncelle_ic;
    h.yol_ciz        = @yol_ciz_ic;
    h.engel_olustur  = @engel_olustur_ic;
    h.engel_guncelle = @engel_guncelle_ic;
end

%% =========================================================================
% 1. ARAC GRAFIK NESNELERINI ILKLENDIRME (3D & 2D)
% =========================================================================
function model = arac_olustur_ic(ax_3d, ax_2d, renk_govde, etiket, is_ego)
    if nargin < 5; is_ego = false; end
    f_box = [1 2 6 5; 2 3 7 6; 3 4 8 7; 4 1 5 8; 5 6 7 8; 1 2 3 4];

    model = struct();
    model.is_ego = is_ego;
    model.renk_govde = renk_govde;

    % --- 3D NESNELER ---
    % Govde (Chassis)
    model.h_3d_body = patch('Parent', ax_3d, 'Vertices', zeros(8, 3), 'Faces', f_box, ...
                            'FaceColor', renk_govde, 'EdgeColor', [0.15, 0.15, 0.15], ...
                            'LineWidth', 1.1, 'FaceAlpha', 0.95);

    % Kabin & Karartilmis Camlar (Cabin & Tinted Windows)
    model.h_3d_cabin = patch('Parent', ax_3d, 'Vertices', zeros(8, 3), 'Faces', f_box, ...
                             'FaceColor', [0.14, 0.18, 0.25], 'EdgeColor', [0.08, 0.10, 0.15], ...
                             'LineWidth', 1.0, 'FaceAlpha', 0.88);

    % 4 Dinamik Tekerlek
    model.h_3d_wheels = gobjects(4, 1);
    for w_i = 1:4
        model.h_3d_wheels(w_i) = patch('Parent', ax_3d, 'Vertices', zeros(8, 3), 'Faces', f_box, ...
                                       'FaceColor', [0.12, 0.12, 0.14], 'EdgeColor', [0.7, 0.7, 0.75], ...
                                       'LineWidth', 0.9, 'FaceAlpha', 1.0);
    end

    % 3D On Farlar ve Arka Stop Lambalari
    model.h_3d_farlar = plot3(ax_3d, [NaN, NaN], [NaN, NaN], [NaN, NaN], 'yo', ...
                              'MarkerSize', 7, 'MarkerFaceColor', [1.0, 1.0, 0.65], 'LineWidth', 1.1);
    model.h_3d_stoplar = plot3(ax_3d, [NaN, NaN], [NaN, NaN], [NaN, NaN], 'ro', ...
                               'MarkerSize', 6, 'MarkerFaceColor', [1.0, 0.15, 0.15], 'LineWidth', 1.1);

    % --- 2D NESNELER ---
    model.h_2d_body  = patch(ax_2d, 'XData', [], 'YData', [], ...
                             'FaceColor', renk_govde, 'EdgeColor', 'w', 'LineWidth', 1.1, ...
                             'FaceAlpha', 0.90, 'HandleVisibility', 'off');

    model.h_2d_cabin = patch(ax_2d, 'XData', [], 'YData', [], ...
                             'FaceColor', [0.14, 0.18, 0.25], 'EdgeColor', [0.4, 0.5, 0.6], ...
                             'LineWidth', 0.8, 'FaceAlpha', 0.85, 'HandleVisibility', 'off');

    model.h_2d_wf1   = patch(ax_2d, 'XData', [], 'YData', [], ...
                             'FaceColor', [0.12, 0.12, 0.14], 'EdgeColor', [0.8, 0.8, 0.8], ...
                             'LineWidth', 0.8, 'HandleVisibility', 'off');
    model.h_2d_wf2   = patch(ax_2d, 'XData', [], 'YData', [], ...
                             'FaceColor', [0.12, 0.12, 0.14], 'EdgeColor', [0.8, 0.8, 0.8], ...
                             'LineWidth', 0.8, 'HandleVisibility', 'off');

    model.h_2d_txt   = text(ax_2d, 0, 0, etiket, 'Color', 'w', 'FontWeight', 'bold', ...
                            'FontSize', 8, 'HorizontalAlignment', 'center', ...
                            'BackgroundColor', [0.1, 0.12, 0.16, 0.7], 'Clipping', 'on');
end

%% =========================================================================
% 2. ARAC MODELI ANLIK GUNCELLEME (3D & 2D)
% =========================================================================
function arac_guncelle_ic(model, x, y, psi, delta, z0, text_str)
    if nargin < 5 || isempty(delta); delta = 0.0; end
    if nargin < 6 || isempty(z0); z0 = 0.15; end
    if nargin < 7; text_str = ''; end

    % Boyutlar
    lf = 2.15; lr = 2.65; w = 0.92; h_base = 0.55;
    R = [cos(psi), -sin(psi); sin(psi), cos(psi)];

    % 1. 3D Govde Vertices
    v_b = [ lf,  w, z0;
            lf, -w, z0;
           -lr, -w, z0;
           -lr,  w, z0;
            lf,  w, z0 + h_base;
            lf, -w, z0 + h_base;
           -lr, -w, z0 + h_base;
           -lr,  w, z0 + h_base];
    v_b_rot = (R * v_b(:, 1:2)')';
    set(model.h_3d_body, 'Vertices', [v_b_rot(:, 1) + x, v_b_rot(:, 2) + y, v_b(:, 3)]);

    % 2. 3D Kabin Vertices
    v_c = [ 0.95,  0.78, z0 + h_base;
            0.95, -0.78, z0 + h_base;
           -1.55, -0.78, z0 + h_base;
           -1.55,  0.78, z0 + h_base;
            0.40,  0.70, z0 + h_base + 0.62;
            0.40, -0.70, z0 + h_base + 0.62;
           -0.80, -0.70, z0 + h_base + 0.62;
           -0.80,  0.70, z0 + h_base + 0.62];
    v_c_rot = (R * v_c(:, 1:2)')';
    set(model.h_3d_cabin, 'Vertices', [v_c_rot(:, 1) + x, v_c_rot(:, 2) + y, v_c(:, 3)]);

    % 3. 4 Dinamik Tekerlek
    hubs = [ 1.11,  0.88, 1;   % On Sol (FL)
             1.11, -0.88, 1;   % On Sag (FR)
            -1.74,  0.88, 0;   % Arka Sol (RL)
            -1.74, -0.88, 0];  % Arka Sag (RR)

    w_box = [ 0.35,  0.11, 0.0;   0.35, -0.11, 0.0;  -0.35, -0.11, 0.0;  -0.35,  0.11, 0.0;
              0.35,  0.11, 0.64;  0.35, -0.11, 0.64; -0.35, -0.11, 0.64; -0.35,  0.11, 0.64];

    for i = 1:4
        if hubs(i, 3) == 1
            steer = psi + delta;
        else
            steer = psi;
        end
        Rw = [cos(steer), -sin(steer); sin(steer), cos(steer)];
        w_rot = (Rw * w_box(:, 1:2)')';
        hub_w = R * [hubs(i, 1); hubs(i, 2)];
        set(model.h_3d_wheels(i), 'Vertices', ...
            [w_rot(:, 1) + hub_w(1) + x, w_rot(:, 2) + hub_w(2) + y, w_box(:, 3) + 0.02]);
    end

    % 4. Farlar ve Stoplar
    hl_local = [lf,  0.62, z0 + 0.35; lf, -0.62, z0 + 0.35];
    hl_rot = (R * hl_local(:, 1:2)')';
    set(model.h_3d_farlar, 'XData', hl_rot(:, 1) + x, 'YData', hl_rot(:, 2) + y, 'ZData', hl_local(:, 3));

    tl_local = [-lr,  0.62, z0 + 0.40; -lr, -0.62, z0 + 0.40];
    tl_rot = (R * tl_local(:, 1:2)')';
    set(model.h_3d_stoplar, 'XData', tl_rot(:, 1) + x, 'YData', tl_rot(:, 2) + y, 'ZData', tl_local(:, 3));

    % 5. 2D Kusbakisi Guncelle
    pts_2d_body = [ lf, 0.70; lf - 0.25, w; -lr + 0.35, w; -lr, 0.75;
                   -lr, -0.75; -lr + 0.35, -w; lf - 0.25, -w; lf, -0.70];
    pts_b_rot = (R * pts_2d_body')';
    set(model.h_2d_body, 'XData', pts_b_rot(:, 1) + x, 'YData', pts_b_rot(:, 2) + y);

    pts_2d_cab = [ 0.85, 0.70; -1.50, 0.70; -1.50, -0.70; 0.85, -0.70];
    pts_c_rot = (R * pts_2d_cab')';
    set(model.h_2d_cabin, 'XData', pts_c_rot(:, 1) + x, 'YData', pts_c_rot(:, 2) + y);

    % 2D On Tekerlekler
    w_2d = [0.35, 0.11; 0.35, -0.11; -0.35, -0.11; -0.35, 0.11];
    R_steer = [cos(psi + delta), -sin(psi + delta); sin(psi + delta), cos(psi + delta)];
    hub_fl = R * [1.11; 0.88];
    w_fl_rot = (R_steer * w_2d')';
    set(model.h_2d_wf1, 'XData', w_fl_rot(:, 1) + hub_fl(1) + x, 'YData', w_fl_rot(:, 2) + hub_fl(2) + y);

    hub_fr = R * [1.11; -0.88];
    w_fr_rot = (R_steer * w_2d')';
    set(model.h_2d_wf2, 'XData', w_fr_rot(:, 1) + hub_fr(1) + x, 'YData', w_fr_rot(:, 2) + hub_fr(2) + y);

    % Etiket metni
    if ~isempty(text_str)
        set(model.h_2d_txt, 'Position', [x, y + 2.0, 0], 'String', text_str);
    else
        set(model.h_2d_txt, 'Position', [x, y + 2.0, 0]);
    end
end

%% =========================================================================
% 3. YOL VE SERIT GORSELLERINI CIZDIRME (3D & 2D)
% =========================================================================
function yol_tutuculari = yol_ciz_ic(ax_3d, ax_2d, senaryo)
    yol_tutuculari = struct();

    % Referans Yol Bilgisi
    X_ref = senaryo.referans_yol(:, 1);
    Y_ref = senaryo.referans_yol(:, 2);
    Psi_ref = senaryo.referans_yol(:, 3);

    % Fiziksel Yol Sinirlari
    if isfield(senaryo, 'yol_sol_sinir') && ~isempty(senaryo.yol_sol_sinir)
        xl_3d = senaryo.yol_sol_sinir(:, 1);
        yl_3d = senaryo.yol_sol_sinir(:, 2);
        xr_3d = senaryo.yol_sag_sinir(:, 1);
        yr_3d = senaryo.yol_sag_sinir(:, 2);
    else
        w_road = 3.5 * 1.8;
        xl_3d = X_ref - w_road * sin(Psi_ref);
        yl_3d = Y_ref + w_road * cos(Psi_ref);
        xr_3d = X_ref + w_road * sin(Psi_ref);
        yr_3d = Y_ref - w_road * cos(Psi_ref);
    end
    zr_3d = zeros(size(xl_3d));

    % --- 3D ASFALT YUZEYI ---
    yol_tutuculari.surf_3d = surf(ax_3d, [xl_3d, xr_3d]', [yl_3d, yr_3d]', [zr_3d, zr_3d]', ...
                                  'FaceColor', [0.22, 0.24, 0.27], 'EdgeColor', 'none', 'FaceAlpha', 0.98);

    % 3D Sol ve Sag Surekli Sinir Cizgileri (Solid White Edge Lines)
    yol_tutuculari.h_3d_edge_l = plot3(ax_3d, xl_3d, yl_3d, zr_3d + 0.02, 'w-', 'LineWidth', 2.0);
    yol_tutuculari.h_3d_edge_r = plot3(ax_3d, xr_3d, yr_3d, zr_3d + 0.02, 'w-', 'LineWidth', 2.0);

    % 3D Ic Kesikli Serit Cizgileri (Dashed Lane Dividers)
    if isfield(senaryo, 'serit_cizgileri') && ~isempty(senaryo.serit_cizgileri)
        for s_i = 1:length(senaryo.serit_cizgileri)
            cizgi = senaryo.serit_cizgileri{s_i};
            plot3(ax_3d, cizgi(:, 1), cizgi(:, 2), zeros(size(cizgi(:, 1))) + 0.02, ...
                  'w--', 'LineWidth', 1.6);
        end
    end

    % 3D Hedef Kilavuz Rota (Glowing Cyan Guide Trajectory)
    yol_tutuculari.h_3d_ref = plot3(ax_3d, X_ref, Y_ref, zr_3d + 0.03, 'c-.', ...
                                    'LineWidth', 1.8, 'DisplayName', 'Hedef Rota');

    % --- 2D KUSBAKISI YOL ---
    plot(ax_2d, xl_3d, yl_3d, 'w-', 'LineWidth', 1.4, 'HandleVisibility', 'off');
    plot(ax_2d, xr_3d, yr_3d, 'w-', 'LineWidth', 1.4, 'HandleVisibility', 'off');

    if isfield(senaryo, 'serit_cizgileri') && ~isempty(senaryo.serit_cizgileri)
        for s_i = 1:length(senaryo.serit_cizgileri)
            cizgi = senaryo.serit_cizgileri{s_i};
            plot(ax_2d, cizgi(:, 1), cizgi(:, 2), 'w--', 'LineWidth', 1.2, 'HandleVisibility', 'off');
        end
    end

    plot(ax_2d, X_ref, Y_ref, 'c-.', 'LineWidth', 1.6, 'DisplayName', 'Hedef Rota');
end

%% =========================================================================
% 4. STATIK ENGEL / ARIZA ARACI GORSELLERI
% =========================================================================
function h_eng = engel_olustur_ic(ax_3d, ax_2d, eng)
    f_box = [1 2 6 5; 2 3 7 6; 3 4 8 7; 4 1 5 8; 5 6 7 8; 1 2 3 4];
    h_eng = struct();

    psi_e = 0.0;
    if isfield(eng, 'psi'); psi_e = eng.psi; end
    R = [cos(psi_e), -sin(psi_e); sin(psi_e), cos(psi_e)];

    % 3D Engel Kutusu (Turuncu-Siyah Guvenlik Bariyeri / Ariza Araci)
    l_e = 1.4; w_e = 0.95; h_e = 1.25;
    v_local = [ l_e,  w_e, 0.0;
                l_e, -w_e, 0.0;
               -l_e, -w_e, 0.0;
               -l_e,  w_e, 0.0;
                l_e,  w_e, h_e;
                l_e, -w_e, h_e;
               -l_e, -w_e, h_e;
               -l_e,  w_e, h_e];
    v_rot = (R * v_local(:, 1:2)')';
    v_final = [v_rot(:, 1) + eng.x, v_rot(:, 2) + eng.y, v_local(:, 3)];

    h_eng.h_3d = patch('Parent', ax_3d, 'Vertices', v_final, 'Faces', f_box, ...
                       'FaceColor', [0.95, 0.42, 0.08], 'EdgeColor', [0.1, 0.1, 0.1], ...
                       'LineWidth', 1.2, 'FaceAlpha', 0.92);

    % Clipping: gorus sinirlari disindaki nesnelerin yazilari eksenden tasmaz
    h_eng.h_3d_txt = text(ax_3d, eng.x, eng.y, 2.0, eng.ad, 'Color', 'y', 'FontWeight', 'bold', ...
                          'FontSize', 9, 'HorizontalAlignment', 'center', 'Clipping', 'on');

    % 2D Kusbakisi
    p_local = [l_e, w_e; l_e, -w_e; -l_e, -w_e; -l_e, w_e];
    p_rot = (R * p_local')';
    h_eng.h_2d = patch(ax_2d, 'XData', p_rot(:, 1) + eng.x, 'YData', p_rot(:, 2) + eng.y, ...
                       'FaceColor', [0.95, 0.42, 0.08], 'EdgeColor', 'w', 'LineWidth', 1.1);

    h_eng.h_2d_txt = text(ax_2d, eng.x, eng.y + 1.8, eng.ad, 'Color', [1.0, 0.6, 0.1], ...
                          'FontWeight', 'bold', 'FontSize', 8, 'HorizontalAlignment', 'center', 'Clipping', 'on');
end

function engel_guncelle_ic(h_eng, eng)
    psi_e = 0.0;
    if isfield(eng, 'psi'); psi_e = eng.psi; end
    R = [cos(psi_e), -sin(psi_e); sin(psi_e), cos(psi_e)];

    l_e = 1.4; w_e = 0.95; h_e = 1.25;
    v_local = [ l_e,  w_e, 0.0;   l_e, -w_e, 0.0;  -l_e, -w_e, 0.0;  -l_e,  w_e, 0.0;
                l_e,  w_e, h_e;   l_e, -w_e, h_e;  -l_e, -w_e, h_e;  -l_e,  w_e, h_e];
    v_rot = (R * v_local(:, 1:2)')';
    set(h_eng.h_3d, 'Vertices', [v_rot(:, 1) + eng.x, v_rot(:, 2) + eng.y, v_local(:, 3)]);
    set(h_eng.h_3d_txt, 'Position', [eng.x, eng.y, 2.0]);

    p_local = [l_e, w_e; l_e, -w_e; -l_e, -w_e; -l_e, w_e];
    p_rot = (R * p_local')';
    set(h_eng.h_2d, 'XData', p_rot(:, 1) + eng.x, 'YData', p_rot(:, 2) + eng.y);
    set(h_eng.h_2d_txt, 'Position', [eng.x, eng.y + 1.8, 0]);
end
