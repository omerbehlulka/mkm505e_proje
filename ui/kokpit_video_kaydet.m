function dosya_yolu = kokpit_video_kaydet(senaryo_kodu, kontrolcu_kodu, dosya_yolu, ayarlar)
% KOKPIT_VIDEO_KAYDET Kokpiti arka planda (kasmadan) MP4 video olarak kaydeder.
%
% Kullanim:
%   kokpit_video_kaydet()                         % S1, 4 kontrolcu hayalet -> cikti/kokpit_senaryo1_hepsi.mp4
%   kokpit_video_kaydet('senaryo1', 'hepsi')      % 4 kontrolcu (MPC+NDI+LQR+SMC) es zamanli hayalet video
%   kokpit_video_kaydet('senaryo4', 'mpc')        % Tekli S4 MPC videosu
%   kokpit_video_kaydet('senaryo3', 'hepsi', 's3.mp4', struct('adim_atla', 1))
%
% Ayarlar (opsiyonel struct):
%   gorunur    : Hangi kontrolculerin cizilecegi (mantiksal vektor, orn [1 1 0 1])
%   adim_atla  : Her kac simulasyon adiminda 1 kare alinacagi (varsayilan: 2 -> 10 FPS, 1 -> 20 FPS)
%   genislik   : Video genisligi px (varsayilan: 1280)
%   yukseklik  : Video yuksekligi px (varsayilan: 720)
%   kalite     : MPEG-4 kalite 0-100 (varsayilan: 92)
%   gorunur_pencere : true ise pencereyi gostererek getframe ile daha hizli yakalar (varsayilan: false)
%
% MKM 505E - Gelismis Kontrol Yontemleri (Donem Projesi)

    if nargin < 1 || isempty(senaryo_kodu); senaryo_kodu = 'senaryo1'; end
    if nargin < 2 || isempty(kontrolcu_kodu); kontrolcu_kodu = 'hepsi'; end
    if nargin < 3; dosya_yolu = ''; end
    if nargin < 4 || isempty(ayarlar); ayarlar = struct(); end

    ui_dizin = fileparts(mfilename('fullpath'));
    kok_dizin = fileparts(ui_dizin);
    if ~exist(fullfile(kok_dizin, 'AracModel.m'), 'file'); kok_dizin = ui_dizin; end
    addpath(kok_dizin);
    proje_yollari();

    if isnumeric(senaryo_kodu); senaryo_kodu = sprintf('senaryo%d', senaryo_kodu); end
    switch upper(char(senaryo_kodu))
        case 'S1'; senaryo_kodu = 'senaryo1';
        case 'S2'; senaryo_kodu = 'senaryo2';
        case 'S3'; senaryo_kodu = 'senaryo3';
        case 'S4'; senaryo_kodu = 'senaryo4';
    end
    if strcmpi(kontrolcu_kodu, 'all'); kontrolcu_kodu = 'hepsi'; end

    if isempty(dosya_yolu)
        cikti_dizin = fullfile(kok_dizin, 'cikti');
        if ~exist(cikti_dizin, 'dir'); mkdir(cikti_dizin); end
        dosya_yolu = fullfile(cikti_dizin, sprintf('kokpit_%s_%s.mp4', lower(senaryo_kodu), lower(kontrolcu_kodu)));
    end

    adim_atla = 2;
    if isfield(ayarlar, 'adim_atla') && ~isempty(ayarlar.adim_atla); adim_atla = max(1, round(ayarlar.adim_atla)); end
    W = 1280; H = 720; kalite = 92; gorunur_pencere = false;
    if isfield(ayarlar, 'genislik');  W = ayarlar.genislik; end
    if isfield(ayarlar, 'yukseklik'); H = ayarlar.yukseklik; end
    if isfield(ayarlar, 'kalite');    kalite = ayarlar.kalite; end
    if isfield(ayarlar, 'gorunur_pencere'); gorunur_pencere = logical(ayarlar.gorunur_pencere); end

    senaryo = feval(senaryo_kodu);
    if strcmpi(kontrolcu_kodu, 'hepsi')
        kodlar = {'mpc', 'ndi', 'lqr', 'smc'};
    else
        kodlar = {lower(kontrolcu_kodu)};
    end
    n_ctrl = numel(kodlar);
    gorunur = true(1, n_ctrl);
    if isfield(ayarlar, 'gorunur') && numel(ayarlar.gorunur) == n_ctrl
        gorunur = logical(ayarlar.gorunur(:)');
    end
    if ~any(gorunur); gorunur(1) = true; end

    % =========================================================================
    % 1. ON-SIMULASYON (Tum adimlari hizlica hesapla)
    % =========================================================================
    fprintf('[VIDEO] On-simulasyon calisiyor: %s | [%s]...\n', senaryo.baslik, strjoin(upper(kodlar), ', '));
    t_sim0 = tic;
    sim_list = cell(1, n_ctrl);
    trafik_gecmis = cell(1, 0);
    karar_gecmis  = cell(1, 0);
    ana_idx = find(gorunur, 1, 'first');

    for c_i = 1:n_ctrl
        sim = SurusSimulasyonu(senaryo, kodlar{c_i});
        n_adim = sim.adim_sayisi;
        if c_i == ana_idx
            trafik_gecmis = cell(1, n_adim);
            karar_gecmis  = cell(1, n_adim);
        end
        for k = 1:n_adim
            adim = sim.ilerlet(k);
            if c_i == ana_idx
                trafik_gecmis{k} = sim.trafik;
                karar_gecmis{k}  = adim.karar.aciklama;
            end
        end
        sim_list{c_i} = sim;
    end
    dt = sim_list{1}.dt;
    n_adim = sim_list{1}.adim_sayisi;
    fprintf('[VIDEO] Simulasyon tamamlandi (%.2f s). Kareler olusturuluyor...\n', toc(t_sim0));

    % =========================================================================
    % 2. SAF-EKSENLI HAFIF VIDEO FIGURU (uicontrol yok -> uyarisiz & cok hizli)
    % =========================================================================
    vis_str = 'off';
    if gorunur_pencere; vis_str = 'on'; end
    fig = figure('Name', 'Kokpit Video Kaydi', 'NumberTitle', 'off', ...
                 'Units', 'pixels', 'Position', [60, 60, W, H], ...
                 'Color', [0.10, 0.12, 0.15], 'MenuBar', 'none', 'ToolBar', 'none', ...
                 'InvertHardcopy', 'off', 'Visible', vis_str);
    temizlik = onCleanup(@() fig_kapat(fig));

    % Ust HUD seridi (pure axes text - sifir uicontrol gecikmesi)
    ax_hud = axes('Parent', fig, 'Position', [0.01, 0.935, 0.98, 0.055], ...
                  'Color', [0.14, 0.17, 0.22], 'XColor', 'none', 'YColor', 'none', ...
                  'XLim', [0, 1], 'YLim', [0, 1], 'HitTest', 'off');
    hud_txt = text(ax_hud, 0.5, 0.5, '', 'Color', [0.92, 0.96, 1.0], ...
                   'FontWeight', 'bold', 'FontSize', 10, 'HorizontalAlignment', 'center');

    % 3D Chase Camera (uipanel ile tam dikdortgen kirpma)
    pnl_3d = uipanel('Parent', fig, 'Position', [0.015, 0.33, 0.545, 0.595], ...
                     'Title', ' 3D Arkadan Takip (Chase Camera) ', ...
                     'TitlePosition', 'centertop', 'FontWeight', 'bold', 'FontSize', 10, ...
                     'ForegroundColor', 'w', 'BackgroundColor', [0.13, 0.16, 0.20], ...
                     'BorderType', 'line', 'HighlightColor', [0.28, 0.34, 0.42]);
    ax_3d = axes('Parent', pnl_3d, 'Position', [0.02, 0.04, 0.96, 0.92]);
    hold(ax_3d, 'on'); grid(ax_3d, 'on');
    daspect(ax_3d, [1, 1, 1]);
    camproj(ax_3d, 'perspective');
    set(ax_3d, 'Color', [0.13, 0.16, 0.20], 'ClippingStyle', 'rectangle', 'SortMethod', 'depth', ...
               'XColor', [0.65, 0.70, 0.76], 'YColor', [0.65, 0.70, 0.76], 'ZColor', [0.65, 0.70, 0.76], ...
               'GridColor', [0.30, 0.35, 0.42], 'GridAlpha', 0.40);
    camup(ax_3d, [0, 0, 1]); camva(ax_3d, 48);
    ylim(ax_3d, [-10.5, 10.5]); zlim(ax_3d, [-0.5, 10.0]);

    % 2D Kusbakisi
    pnl_2d = uipanel('Parent', fig, 'Position', [0.570, 0.33, 0.415, 0.595], ...
                     'Title', ' 2D Kuşbakışı Güzergâh Takibi ', ...
                     'TitlePosition', 'centertop', 'FontWeight', 'bold', 'FontSize', 10, ...
                     'ForegroundColor', 'w', 'BackgroundColor', [0.13, 0.16, 0.20], ...
                     'BorderType', 'line', 'HighlightColor', [0.28, 0.34, 0.42]);
    ax_2d = axes('Parent', pnl_2d, 'Position', [0.09, 0.13, 0.88, 0.82]);
    hold(ax_2d, 'on'); grid(ax_2d, 'on');
    set(ax_2d, 'Color', [0.13, 0.16, 0.20], 'ClippingStyle', 'rectangle', ...
               'XColor', [0.65, 0.70, 0.76], 'YColor', [0.65, 0.70, 0.76], ...
               'GridColor', [0.30, 0.35, 0.42], 'GridAlpha', 0.45);
    xlabel(ax_2d, 'X [m]', 'Color', [0.75, 0.8, 0.85], 'FontSize', 9);
    ylabel(ax_2d, 'Y [m]', 'Color', [0.75, 0.8, 0.85], 'FontSize', 9);
    ylim(ax_2d, [-9.0, 9.0]);

    % Alt Telemetri Eksenleri (On-simulasyondan bilinen optimum sabit Y-limitleri)
    max_d_deg = senaryo.arac.maks_direksiyon_acisi * 180 / pi;
    d_max_all = 0; ey_max_all = 0; r_max_all = 0;
    for c_i = 1:n_ctrl
        if ~gorunur(c_i); continue; end
        a_m = sim_list{c_i}.arac;
        d_max_all  = max(d_max_all,  max(abs(a_m.hist_delta)) * 180 / pi);
        ey_max_all = max(ey_max_all, max(abs(a_m.hist_ey)));
        r_max_all  = max(r_max_all,  max(a_m.hist_risk));
    end
    d_lim  = max(2.0, min(max_d_deg * 1.15, ceil(d_max_all * 1.25 * 2) / 2));
    ey_lim = max(0.12, ceil(ey_max_all * 1.25 * 20) / 20);
    r_lim  = max(30, min(100, ceil(r_max_all * 1.20 / 5) * 5));

    ax_d = axes('Parent', fig, 'Position', [0.045, 0.065, 0.275, 0.210], ...
                'Color', [0.14, 0.16, 0.20], 'XColor', [0.7, 0.75, 0.8], 'YColor', [0.7, 0.75, 0.8]);
    hold(ax_d, 'on'); grid(ax_d, 'on');
    xlim(ax_d, [0, senaryo.simulasyon_suresi]); ylim(ax_d, [-d_lim, d_lim]);
    yline(ax_d, 0, ':', 'Color', [0.5, 0.55, 0.6], 'HandleVisibility', 'off');
    yline(ax_d,  max_d_deg, 'r--', 'HandleVisibility', 'off');
    yline(ax_d, -max_d_deg, 'r--', 'HandleVisibility', 'off');
    ylabel(ax_d, '\delta [\circ]', 'Color', 'w'); xlabel(ax_d, 'Zaman [s]', 'Color', 'w');
    title(ax_d, sprintf('Direksiyon Açısı (\\delta) | Limit: \\pm%.0f\\circ', max_d_deg), 'Color', 'w', 'FontSize', 9);

    ax_e = axes('Parent', fig, 'Position', [0.370, 0.065, 0.275, 0.210], ...
                'Color', [0.14, 0.16, 0.20], 'XColor', [0.7, 0.75, 0.8], 'YColor', [0.7, 0.75, 0.8]);
    hold(ax_e, 'on'); grid(ax_e, 'on');
    xlim(ax_e, [0, senaryo.simulasyon_suresi]); ylim(ax_e, [-ey_lim, ey_lim]);
    yline(ax_e, 0, ':', 'Color', [0.5, 0.55, 0.6], 'HandleVisibility', 'off');
    ylabel(ax_e, 'e_y [m]', 'Color', 'w'); xlabel(ax_e, 'Zaman [s]', 'Color', 'w');
    title(ax_e, 'Yanal Takip Hatası (e_y)', 'Color', 'w', 'FontSize', 9);

    ax_r = axes('Parent', fig, 'Position', [0.695, 0.065, 0.285, 0.210], ...
                'Color', [0.14, 0.16, 0.20], 'XColor', [0.7, 0.75, 0.8], 'YColor', [0.7, 0.75, 0.8]);
    hold(ax_r, 'on'); grid(ax_r, 'on');
    xlim(ax_r, [0, senaryo.simulasyon_suresi]); ylim(ax_r, [0, r_lim]);
    yline(ax_r, 25, 'g--', 'HandleVisibility', 'off');
    yline(ax_r, 60, 'r--', 'HandleVisibility', 'off');
    ylabel(ax_r, 'Risk (0-100)', 'Color', 'w'); xlabel(ax_r, 'Zaman [s]', 'Color', 'w');
    title(ax_r, 'Bileşik Güvenlik & Risk Puanı', 'Color', 'w', 'FontSize', 9);

    % =========================================================================
    % 3. SAHNE NESNELERI
    % =========================================================================
    yardimci = arac_gorsel_yardimcisi();
    yol_tutucu = yardimci.yol_ciz(ax_3d, ax_2d, senaryo);

    hayalet_mod = sum(gorunur) > 1;
    alpha_ego = 1.0;
    if hayalet_mod; alpha_ego = 0.45; end
    etiket_ofset = [1.9, -1.9, 3.1, -3.1];

    h_3d_iz = gobjects(1, n_ctrl); h_2d_iz = gobjects(1, n_ctrl);
    h_d = gobjects(1, n_ctrl); h_e = gobjects(1, n_ctrl); h_r = gobjects(1, n_ctrl);
    ego_modelleri = cell(1, n_ctrl);

    for c_i = 1:n_ctrl
        if ~gorunur(c_i); continue; end
        st = vid_kontrolcu_stili(kodlar{c_i});
        h_3d_iz(c_i) = plot3(ax_3d, NaN, NaN, NaN, 'Color', st.renk, 'LineStyle', st.ls, 'LineWidth', 2.0, 'DisplayName', st.ad);
        h_2d_iz(c_i) = plot(ax_2d, NaN, NaN, 'Color', st.renk, 'LineStyle', st.ls, 'LineWidth', 1.8, 'DisplayName', st.ad);
        h_d(c_i)     = plot(ax_d, NaN, NaN, 'Color', st.renk, 'LineStyle', st.ls, 'LineWidth', 1.7, 'DisplayName', st.ad);
        h_e(c_i)     = plot(ax_e, NaN, NaN, 'Color', st.renk, 'LineStyle', st.ls, 'LineWidth', 1.7, 'DisplayName', st.ad);
        h_r(c_i)     = plot(ax_r, NaN, NaN, 'Color', st.renk, 'LineStyle', st.ls, 'LineWidth', 1.7, 'DisplayName', st.ad);

        m_ego = yardimci.arac_olustur(ax_3d, ax_2d, st.renk, st.ad, true, alpha_ego);
        if hayalet_mod
            m_ego.txt_y_offset = etiket_ofset(mod(c_i - 1, numel(etiket_ofset)) + 1);
            set(m_ego.h_2d_txt, 'Color', st.renk, 'FontSize', 7.5);
        end
        ego_modelleri{c_i} = m_ego;
    end

    % Cevre trafik araclari (tam opak)
    n_sv = numel(senaryo.cevre_araclar);
    sv_modelleri = cell(1, n_sv);
    renkler = {[0.25, 0.50, 0.78], [0.76, 0.80, 0.85], [0.72, 0.48, 0.25], ...
               [0.36, 0.40, 0.46], [0.28, 0.58, 0.46], [0.80, 0.68, 0.22]};
    for i = 1:n_sv
        sv = senaryo.cevre_araclar(i);
        m_sv = yardimci.arac_olustur(ax_3d, ax_2d, renkler{mod(i-1, numel(renkler))+1}, ...
            sprintf('[%d]', i), false, 1.0);
        sv_modelleri{i} = m_sv;
    end

    % Legend'lar (AutoUpdate off)
    for ax_c = [ax_3d, ax_2d, ax_d, ax_e, ax_r]
        lg = legend(ax_c, 'Orientation', 'horizontal', 'Location', 'north');
        set(lg, 'Color', [0.11, 0.14, 0.18], 'TextColor', 'w', 'EdgeColor', [0.35, 0.42, 0.50], ...
                'FontSize', 8, 'AutoUpdate', 'off');
    end

    % =========================================================================
    % 4. KARE KARE MP4 KAYDI
    % =========================================================================
    w_eski = warning('off', 'all');
    w_temizlik = onCleanup(@() warning(w_eski)); %#ok<NASGU>

    vw = VideoWriter(dosya_yolu, 'MPEG-4');
    vw.FrameRate = round(1 / (adim_atla * dt));
    vw.Quality   = kalite;
    open(vw);
    vw_temizlik = onCleanup(@() vw_kapat(vw)); %#ok<NASGU>

    kare_indisleri = 1:adim_atla:n_adim;
    if kare_indisleri(end) ~= n_adim; kare_indisleri(end+1) = n_adim; end
    toplam_kare = numel(kare_indisleri);

    t_vid0 = tic;
    sim_ana = sim_list{ana_idx};
    arac_ana = sim_ana.arac;

    for idx_k = 1:toplam_kare
        k = kare_indisleri(idx_k);
        t_k = arac_ana.hist_t(k);
        x0  = arac_ana.hist_x(k);
        y0  = arac_ana.hist_y(k);
        psi = arac_ana.hist_psi(k);

        % Hedef rota (sollama referansi)
        sollama_yolu_ciz(yol_tutucu, sim_ana.referans_yolu(1:k, :));

        % Ego araclar ve egriler
        ey_parca = {};
        for c_i = 1:n_ctrl
            if ~gorunur(c_i); continue; end
            am = sim_list{c_i}.arac;
            st = vid_kontrolcu_stili(kodlar{c_i});
            yardimci.arac_guncelle(ego_modelleri{c_i}, am.hist_x(k), am.hist_y(k), ...
                am.hist_psi(k), am.hist_delta(k), 0.15, st.ad);
            set(h_3d_iz(c_i), 'XData', am.hist_x(1:k), 'YData', am.hist_y(1:k), ...
                              'ZData', zeros(k,1) + 0.04 + 0.015*(c_i-1));
            set(h_2d_iz(c_i), 'XData', am.hist_x(1:k), 'YData', am.hist_y(1:k));
            set(h_d(c_i), 'XData', am.hist_t(1:k), 'YData', am.hist_delta(1:k) * 180 / pi);
            set(h_e(c_i), 'XData', am.hist_t(1:k), 'YData', am.hist_ey(1:k));
            set(h_r(c_i), 'XData', am.hist_t(1:k), 'YData', am.hist_risk(1:k));
            ey_parca{end+1} = sprintf('%s:%.2fm', st.ad, am.hist_ey(k)); %#ok<AGROW>
        end

        % Trafik araclari
        sv_list = trafik_gecmis{k};
        for i = 1:n_sv
            sv = sv_list(i);
            if abs(sv.x - x0) <= 150
                yardimci.arac_guncelle(sv_modelleri{i}, sv.x, sv.y, 0.0, 0.0, 0.15, ...
                    sprintf('[%d] %.0f km/h', i, sv.v * 3.6));
            end
        end

        % Kamera ve eksen takibi
        campos(ax_3d, [x0 - 16.5*cos(psi), y0 - 16.5*sin(psi), 6.5]);
        camtarget(ax_3d, [x0 + 34.0*cos(psi), y0 + 34.0*sin(psi), 0.6]);
        xlim(ax_3d, [x0 - 25, x0 + 135]);
        xlim(ax_2d, [x0 - 18, x0 + 68]);

        % Ust HUD metni
        set(hud_txt, 'String', sprintf('%s  |  t = %.2f / %.0f s  |  v = %.1f km/h  |  FSM: %s  |  e_y: %s', ...
            senaryo.kisa_kod, t_k, senaryo.simulasyon_suresi, arac_ana.hist_v(k)*3.6, ...
            karar_gecmis{k}, strjoin(ey_parca, '  ')));

        if gorunur_pencere
            drawnow;
            fr = getframe(fig);
            writeVideo(vw, fr);
        else
            img = print(fig, '-RGBImage', '-r96');
            if size(img, 1) ~= H || size(img, 2) ~= W
                img = boyut_uyarla(img, H, W);
            end
            writeVideo(vw, img);
        end

        if mod(idx_k, 50) == 0 || idx_k == toplam_kare
            fprintf('  [VIDEO] %d/%d kare (%.0f%%) - %.1f s\n', idx_k, toplam_kare, 100*idx_k/toplam_kare, toc(t_vid0));
        end
    end

    fprintf('[VIDEO] Tamamlandi: %s (Toplam %.1f s, %d kare @ %d FPS)\n', ...
        dosya_yolu, toc(t_vid0), toplam_kare, vw.FrameRate);
end

function stil = vid_kontrolcu_stili(kod)
    switch lower(kod)
        case 'mpc'; stil = struct('renk', [0.95, 0.42, 0.12], 'ls', '-',  'ad', 'MPC');
        case 'ndi'; stil = struct('renk', [0.42, 0.85, 0.24], 'ls', '-.', 'ad', 'NDI');
        case 'lqr'; stil = struct('renk', [0.18, 0.62, 1.00], 'ls', '-',  'ad', 'LQR');
        case 'smc'; stil = struct('renk', [0.92, 0.26, 0.62], 'ls', '--', 'ad', 'SMC');
        case 'cbf'; stil = struct('renk', [0.72, 0.45, 0.98], 'ls', ':',  'ad', 'CBF');
        otherwise;  stil = struct('renk', [0.90, 0.20, 0.20], 'ls', '-',  'ad', upper(kod));
    end
end

function img_out = boyut_uyarla(img, H, W)
    % MPEG-4 cift boyut ister; ilk kareye gore sabitlemek icin kirp/doldur
    [h0, w0, ch] = size(img);
    img_out = zeros(H, W, ch, 'uint8');
    hc = min(h0, H); wc = min(w0, W);
    img_out(1:hc, 1:wc, :) = img(1:hc, 1:wc, :);
end

function fig_kapat(f)
    if ~isempty(f) && isgraphics(f); delete(f); end
end

function vw_kapat(vw)
    try; close(vw); catch; end
end
