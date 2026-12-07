function h = arac_gorsel_yardimcisi()
    % ARAC_GORSEL_YARDIMCISI Yuksek performansli (hgtransform GPU donusumlu)
    % 3D Chase Camera ve 2D kusbakisi arac/yol gorsellestirme paketi.
    %
    % MKM 505E - Gelismis Mekatronik Kontrol Yontemleri (Donem Projesi)

    h.arac_olustur    = @arac_olustur_ic;
    h.arac_guncelle   = @arac_guncelle_ic;
    h.arac_gorunurluk = @arac_gorunurluk_ic;
    h.yol_ciz         = @yol_ciz_ic;
    h.engel_olustur   = @engel_olustur_ic;
    h.engel_guncelle  = @engel_guncelle_ic;
end

%% =========================================================================
% 1. ARAC GRAFIK NESNELERINI ILKLENDIRME (hgtransform ile tek matris guncelleme)
% =========================================================================
function model = arac_olustur_ic(ax_3d, ax_2d, renk_govde, etiket, is_ego, alpha_deger)
    if nargin < 5; is_ego = false; end
    if nargin < 6 || isempty(alpha_deger); alpha_deger = 1.0; end
    f_box = [1 2 6 5; 2 3 7 6; 3 4 8 7; 4 1 5 8; 5 6 7 8; 1 2 3 4];

    model = struct();
    model.is_ego = is_ego;
    model.renk_govde = renk_govde;
    model.son_metin = etiket;
    model.txt_y_offset = 2.0;

    hayalet = alpha_deger < 0.85;
    if hayalet
        kenar_3d    = min(1.0, renk_govde * 1.15);
        kenar_2d    = min(1.0, renk_govde * 1.15);
        alpha_govde = alpha_deger;
        alpha_kabin = min(0.55, alpha_deger * 0.85);
        alpha_teker = min(0.75, alpha_deger + 0.15);
    else
        % Tam opak mod: OpenGL hizli z-buffer yolunu kullanir (sifir alpha sorting)
        kenar_3d    = [0.15, 0.15, 0.15];
        kenar_2d    = 'w';
        alpha_govde = 1.0;
        alpha_kabin = 1.0;
        alpha_teker = 1.0;
    end

    % Boyutlar (yerel arac koordinatlari)
    lf = 2.15; lr = 2.65; w = 0.92; z0 = 0.15; h_base = 0.55;

    % --- 3D HGTRANSFORM HIERARSISI ---
    model.tf_3d = hgtransform('Parent', ax_3d, 'HandleVisibility', 'off');

    v_b = [ lf,  w, z0;
            lf, -w, z0;
           -lr, -w, z0;
           -lr,  w, z0;
            lf,  w, z0 + h_base;
            lf, -w, z0 + h_base;
           -lr, -w, z0 + h_base;
           -lr,  w, z0 + h_base];
    model.h_3d_body = patch('Parent', model.tf_3d, 'Vertices', v_b, 'Faces', f_box, ...
                            'FaceColor', renk_govde, 'EdgeColor', kenar_3d, ...
                            'LineWidth', 1.1, 'FaceAlpha', alpha_govde, 'HandleVisibility', 'off');

    v_c = [ 0.95,  0.78, z0 + h_base;
            0.95, -0.78, z0 + h_base;
           -1.55, -0.78, z0 + h_base;
           -1.55,  0.78, z0 + h_base;
            0.40,  0.70, z0 + h_base + 0.62;
            0.40, -0.70, z0 + h_base + 0.62;
           -0.80, -0.70, z0 + h_base + 0.62;
           -0.80,  0.70, z0 + h_base + 0.62];
    model.h_3d_cabin = patch('Parent', model.tf_3d, 'Vertices', v_c, 'Faces', f_box, ...
                             'FaceColor', [0.16, 0.21, 0.28], 'EdgeColor', [0.08, 0.10, 0.15], ...
                             'LineWidth', 0.9, 'FaceAlpha', alpha_kabin, 'HandleVisibility', 'off');

    % Tekerlek geometrisi (yerel merkezde)
    w_box = [ 0.35,  0.11, 0.02;  0.35, -0.11, 0.02; -0.35, -0.11, 0.02; -0.35,  0.11, 0.02;
              0.35,  0.11, 0.66;  0.35, -0.11, 0.66; -0.35, -0.11, 0.66; -0.35,  0.11, 0.66];

    % Arka tekerlekler (govdeye sabit -> ekstra matris yok)
    v_rl = [w_box(:,1) - 1.74, w_box(:,2) + 0.88, w_box(:,3)];
    v_rr = [w_box(:,1) - 1.74, w_box(:,2) - 0.88, w_box(:,3)];
    patch('Parent', model.tf_3d, 'Vertices', v_rl, 'Faces', f_box, ...
          'FaceColor', [0.12, 0.12, 0.14], 'EdgeColor', [0.65, 0.65, 0.70], ...
          'LineWidth', 0.7, 'FaceAlpha', alpha_teker, 'HandleVisibility', 'off');
    patch('Parent', model.tf_3d, 'Vertices', v_rr, 'Faces', f_box, ...
          'FaceColor', [0.12, 0.12, 0.14], 'EdgeColor', [0.65, 0.65, 0.70], ...
          'LineWidth', 0.7, 'FaceAlpha', alpha_teker, 'HandleVisibility', 'off');

    % On tekerlekler (ego icin direksiyonla donen alt transform)
    model.tf_3d_fl = hgtransform('Parent', model.tf_3d, 'Matrix', makehgtform('translate', [1.11,  0.88, 0]), 'HandleVisibility', 'off');
    model.tf_3d_fr = hgtransform('Parent', model.tf_3d, 'Matrix', makehgtform('translate', [1.11, -0.88, 0]), 'HandleVisibility', 'off');
    patch('Parent', model.tf_3d_fl, 'Vertices', w_box, 'Faces', f_box, ...
          'FaceColor', [0.12, 0.12, 0.14], 'EdgeColor', [0.65, 0.65, 0.70], ...
          'LineWidth', 0.7, 'FaceAlpha', alpha_teker, 'HandleVisibility', 'off');
    patch('Parent', model.tf_3d_fr, 'Vertices', w_box, 'Faces', f_box, ...
          'FaceColor', [0.12, 0.12, 0.14], 'EdgeColor', [0.65, 0.65, 0.70], ...
          'LineWidth', 0.7, 'FaceAlpha', alpha_teker, 'HandleVisibility', 'off');

    % Farlar ve Stoplar (govdeye sabit)
    plot3(model.tf_3d, [lf, lf], [0.62, -0.62], [z0+0.35, z0+0.35], 'yo', ...
          'MarkerSize', 5.5, 'MarkerFaceColor', [1.0, 1.0, 0.65], 'LineWidth', 0.9, 'HandleVisibility', 'off');
    plot3(model.tf_3d, [-lr, -lr], [0.62, -0.62], [z0+0.40, z0+0.40], 'ro', ...
          'MarkerSize', 5.0, 'MarkerFaceColor', [1.0, 0.15, 0.15], 'LineWidth', 0.9, 'HandleVisibility', 'off');

    % --- 2D HGTRANSFORM HIERARSISI ---
    model.tf_2d = hgtransform('Parent', ax_2d, 'HandleVisibility', 'off');

    pts_2d_body = [ lf, 0.70; lf - 0.25, w; -lr + 0.35, w; -lr, 0.75;
                   -lr, -0.75; -lr + 0.35, -w; lf - 0.25, -w; lf, -0.70];
    model.h_2d_body = patch('Parent', model.tf_2d, 'XData', pts_2d_body(:,1), 'YData', pts_2d_body(:,2), ...
                            'FaceColor', renk_govde, 'EdgeColor', kenar_2d, 'LineWidth', 1.2, ...
                            'FaceAlpha', alpha_govde, 'HandleVisibility', 'off');

    pts_2d_cab = [ 0.85, 0.70; -1.50, 0.70; -1.50, -0.70; 0.85, -0.70];
    model.h_2d_cabin = patch('Parent', model.tf_2d, 'XData', pts_2d_cab(:,1), 'YData', pts_2d_cab(:,2), ...
                             'FaceColor', [0.16, 0.21, 0.28], 'EdgeColor', [0.4, 0.5, 0.6], ...
                             'LineWidth', 0.8, 'FaceAlpha', alpha_kabin, 'HandleVisibility', 'off');

    w_2d = [0.35, 0.11; 0.35, -0.11; -0.35, -0.11; -0.35, 0.11];
    model.tf_2d_fl = hgtransform('Parent', model.tf_2d, 'Matrix', makehgtform('translate', [1.11,  0.88, 0]), 'HandleVisibility', 'off');
    model.tf_2d_fr = hgtransform('Parent', model.tf_2d, 'Matrix', makehgtform('translate', [1.11, -0.88, 0]), 'HandleVisibility', 'off');
    patch('Parent', model.tf_2d_fl, 'XData', w_2d(:,1), 'YData', w_2d(:,2), ...
          'FaceColor', [0.12, 0.12, 0.14], 'EdgeColor', [0.8, 0.8, 0.8], ...
          'LineWidth', 0.7, 'FaceAlpha', alpha_teker, 'HandleVisibility', 'off');
    patch('Parent', model.tf_2d_fr, 'XData', w_2d(:,1), 'YData', w_2d(:,2), ...
          'FaceColor', [0.12, 0.12, 0.14], 'EdgeColor', [0.8, 0.8, 0.8], ...
          'LineWidth', 0.7, 'FaceAlpha', alpha_teker, 'HandleVisibility', 'off');

    % Opak arka planli etiket (RGBA alpha yerine 3-elemanli renk: cok daha hizli)
    model.h_2d_txt = text(ax_2d, 0, 0, etiket, 'Color', 'w', 'FontWeight', 'bold', ...
                          'FontSize', 8, 'HorizontalAlignment', 'center', ...
                          'BackgroundColor', [0.10, 0.12, 0.16], 'Clipping', 'on', ...
                          'HandleVisibility', 'off');
end

function arac_gorunurluk_ic(model, gorunur)
    if islogical(gorunur) || isnumeric(gorunur)
        if gorunur; vis = 'on'; else; vis = 'off'; end
    else
        vis = gorunur;
    end
    set(model.tf_3d,    'Visible', vis);
    set(model.tf_2d,    'Visible', vis);
    set(model.h_2d_txt, 'Visible', vis);
end

%% =========================================================================
% 2. ARAC MODELI ANLIK GUNCELLEME (Sadece 4x4 donusum matrisi!)
% =========================================================================
function arac_guncelle_ic(model, x, y, psi, delta, z0, text_str)
    if nargin < 5 || isempty(delta); delta = 0.0; end
    if nargin < 6 || isempty(z0); z0 = 0.15; end
    if nargin < 7; text_str = ''; end

    cp = cos(psi); sp = sin(psi);
    M = [cp, -sp, 0, x;
         sp,  cp, 0, y;
          0,   0, 1, z0 - 0.15;
          0,   0, 0, 1];
    set(model.tf_3d, 'Matrix', M);

    M2 = M; M2(3, 4) = 0;
    set(model.tf_2d, 'Matrix', M2);

    % On tekerlek direksiyon acisi (yalnizca anlamli degisim varsa)
    if model.is_ego || abs(delta) > 1e-4
        cd = cos(delta); sd = sin(delta);
        Mfl = [cd, -sd, 0, 1.11; sd, cd, 0,  0.88; 0, 0, 1, 0; 0, 0, 0, 1];
        Mfr = [cd, -sd, 0, 1.11; sd, cd, 0, -0.88; 0, 0, 1, 0; 0, 0, 0, 1];
        set(model.tf_3d_fl, 'Matrix', Mfl);
        set(model.tf_3d_fr, 'Matrix', Mfr);
        set(model.tf_2d_fl, 'Matrix', Mfl);
        set(model.tf_2d_fr, 'Matrix', Mfr);
    end

    y_off = model.txt_y_offset;
    if ~isempty(text_str) && ~strcmp(text_str, model.son_metin)
        set(model.h_2d_txt, 'Position', [x, y + y_off, 0], 'String', text_str);
    else
        set(model.h_2d_txt, 'Position', [x, y + y_off, 0]);
    end
end

%% =========================================================================
% 3. YOL VE SERIT GORSELLERINI CIZDIRME (Duz yolda 2 nokta, tam opak)
% =========================================================================
function yol_tutuculari = yol_ciz_ic(ax_3d, ax_2d, senaryo)
    yol_tutuculari = struct();

    X_ref = senaryo.referans_yol(:, 1);
    Y_ref = senaryo.referans_yol(:, 2);
    Psi_ref = senaryo.referans_yol(:, 3);

    if isfield(senaryo, 'yol_sol_sinir') && ~isempty(senaryo.yol_sol_sinir)
        xl = senaryo.yol_sol_sinir(:, 1);
        yl = senaryo.yol_sol_sinir(:, 2);
        xr = senaryo.yol_sag_sinir(:, 1);
        yr = senaryo.yol_sag_sinir(:, 2);
    else
        w_road = 3.5 * 1.8;
        xl = X_ref - w_road * sin(Psi_ref);
        yl = Y_ref + w_road * cos(Psi_ref);
        xr = X_ref + w_road * sin(Psi_ref);
        yr = Y_ref - w_road * cos(Psi_ref);
    end

    % Duz yolda 2000 nokta yerine yalnizca baslangic-bitis (1000x hizlanma)
    duz_yol = (max(abs(yl - yl(1))) < 1e-6) && (max(abs(yr - yr(1))) < 1e-6);
    if duz_yol
        xl_s = [xl(1); xl(end)]; yl_s = [yl(1); yl(end)];
        xr_s = [xr(1); xr(end)]; yr_s = [yr(1); yr(end)];
    else
        adim = max(1, floor(numel(xl) / 120));
        idx  = unique([1:adim:numel(xl), numel(xl)]);
        xl_s = xl(idx); yl_s = yl(idx);
        xr_s = xr(idx); yr_s = yr(idx);
    end
    zr_s = zeros(size(xl_s));

    % --- 3D ASFALT YUZEYI (Tam opak: FaceAlpha = 1.0) ---
    if duz_yol
        yol_tutuculari.surf_3d = patch('Parent', ax_3d, ...
            'XData', [xl_s(1), xl_s(2), xr_s(2), xr_s(1)], ...
            'YData', [yl_s(1), yl_s(2), yr_s(2), yr_s(1)], ...
            'ZData', [0, 0, 0, 0], ...
            'FaceColor', [0.22, 0.24, 0.27], 'EdgeColor', 'none', ...
            'FaceAlpha', 1.0, 'HandleVisibility', 'off');
    else
        yol_tutuculari.surf_3d = surf(ax_3d, [xl_s, xr_s]', [yl_s, yr_s]', [zr_s, zr_s]', ...
            'FaceColor', [0.22, 0.24, 0.27], 'EdgeColor', 'none', ...
            'FaceAlpha', 1.0, 'HandleVisibility', 'off');
    end

    yol_tutuculari.h_3d_edge_l = plot3(ax_3d, xl_s, yl_s, zr_s + 0.02, 'w-', ...
                                       'LineWidth', 2.0, 'HandleVisibility', 'off');
    yol_tutuculari.h_3d_edge_r = plot3(ax_3d, xr_s, yr_s, zr_s + 0.02, 'w-', ...
                                       'LineWidth', 2.0, 'HandleVisibility', 'off');

    if isfield(senaryo, 'serit_cizgileri') && ~isempty(senaryo.serit_cizgileri)
        for s_i = 1:length(senaryo.serit_cizgileri)
            cizgi = senaryo.serit_cizgileri{s_i};
            if max(abs(cizgi(:,2) - cizgi(1,2))) < 1e-6
                cx = [cizgi(1,1); cizgi(end,1)]; cy = [cizgi(1,2); cizgi(end,2)];
            else
                cx = cizgi(:,1); cy = cizgi(:,2);
            end
            plot3(ax_3d, cx, cy, zeros(size(cx)) + 0.02, 'w--', ...
                  'LineWidth', 1.6, 'HandleVisibility', 'off');
        end
    end

    if duz_yol
        xr_ref = [X_ref(1); X_ref(end)]; yr_ref = [Y_ref(1); Y_ref(end)];
    else
        xr_ref = X_ref; yr_ref = Y_ref;
    end
    yol_tutuculari.h_3d_ref = plot3(ax_3d, xr_ref, yr_ref, zeros(size(xr_ref)) + 0.03, 'c-.', ...
                                    'LineWidth', 1.8, 'DisplayName', 'Hedef Rota');

    % --- 2D KUSBAKISI YOL ---
    plot(ax_2d, xl_s, yl_s, 'w-', 'LineWidth', 1.4, 'HandleVisibility', 'off');
    plot(ax_2d, xr_s, yr_s, 'w-', 'LineWidth', 1.4, 'HandleVisibility', 'off');

    if isfield(senaryo, 'serit_cizgileri') && ~isempty(senaryo.serit_cizgileri)
        for s_i = 1:length(senaryo.serit_cizgileri)
            cizgi = senaryo.serit_cizgileri{s_i};
            if max(abs(cizgi(:,2) - cizgi(1,2))) < 1e-6
                cx = [cizgi(1,1); cizgi(end,1)]; cy = [cizgi(1,2); cizgi(end,2)];
            else
                cx = cizgi(:,1); cy = cizgi(:,2);
            end
            plot(ax_2d, cx, cy, 'w--', 'LineWidth', 1.2, 'HandleVisibility', 'off');
        end
    end

    yol_tutuculari.h_2d_ref = plot(ax_2d, xr_ref, yr_ref, 'c-.', 'LineWidth', 1.6, 'DisplayName', 'Hedef Rota');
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

    l_e = 1.4; w_e = 0.95; h_e = 1.25;
    v_local = [ l_e,  w_e, 0.0;  l_e, -w_e, 0.0; -l_e, -w_e, 0.0; -l_e,  w_e, 0.0;
                l_e,  w_e, h_e;  l_e, -w_e, h_e; -l_e, -w_e, h_e; -l_e,  w_e, h_e];
    v_rot = (R * v_local(:, 1:2)')';
    v_final = [v_rot(:, 1) + eng.x, v_rot(:, 2) + eng.y, v_local(:, 3)];

    h_eng.h_3d = patch('Parent', ax_3d, 'Vertices', v_final, 'Faces', f_box, ...
                       'FaceColor', [0.95, 0.42, 0.08], 'EdgeColor', [0.1, 0.1, 0.1], ...
                       'LineWidth', 1.2, 'FaceAlpha', 1.0, 'HandleVisibility', 'off');

    h_eng.h_3d_txt = text(ax_3d, eng.x, eng.y, 2.0, eng.ad, 'Color', 'y', 'FontWeight', 'bold', ...
                          'FontSize', 9, 'HorizontalAlignment', 'center', 'Clipping', 'on', ...
                          'HandleVisibility', 'off');

    p_local = [l_e, w_e; l_e, -w_e; -l_e, -w_e; -l_e, w_e];
    p_rot = (R * p_local')';
    h_eng.h_2d = patch(ax_2d, 'XData', p_rot(:, 1) + eng.x, 'YData', p_rot(:, 2) + eng.y, ...
                       'FaceColor', [0.95, 0.42, 0.08], 'EdgeColor', 'w', 'LineWidth', 1.1, ...
                       'HandleVisibility', 'off');

    h_eng.h_2d_txt = text(ax_2d, eng.x, eng.y + 1.8, eng.ad, 'Color', [1.0, 0.6, 0.1], ...
                          'FontWeight', 'bold', 'FontSize', 8, 'HorizontalAlignment', 'center', ...
                          'Clipping', 'on', 'HandleVisibility', 'off');
end

function engel_guncelle_ic(h_eng, eng)
    psi_e = 0.0;
    if isfield(eng, 'psi'); psi_e = eng.psi; end
    R = [cos(psi_e), -sin(psi_e); sin(psi_e), cos(psi_e)];

    l_e = 1.4; w_e = 0.95; h_e = 1.25;
    v_local = [ l_e,  w_e, 0.0;  l_e, -w_e, 0.0; -l_e, -w_e, 0.0; -l_e,  w_e, 0.0;
                l_e,  w_e, h_e;  l_e, -w_e, h_e; -l_e, -w_e, h_e; -l_e,  w_e, h_e];
    v_rot = (R * v_local(:, 1:2)')';
    set(h_eng.h_3d, 'Vertices', [v_rot(:, 1) + eng.x, v_rot(:, 2) + eng.y, v_local(:, 3)]);
    set(h_eng.h_3d_txt, 'Position', [eng.x, eng.y, 2.0]);

    p_local = [l_e, w_e; l_e, -w_e; -l_e, -w_e; -l_e, w_e];
    p_rot = (R * p_local')';
    set(h_eng.h_2d, 'XData', p_rot(:, 1) + eng.x, 'YData', p_rot(:, 2) + eng.y);
    set(h_eng.h_2d_txt, 'Position', [eng.x, eng.y + 1.8, 0]);
end
