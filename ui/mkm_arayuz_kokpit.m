function varargout = mkm_arayuz_kokpit(varsayilan_senaryo, varsayilan_kontrolcu, otomatik_oynat, maksimum_adim)
% MKM_ARAYUZ - Otonom Arac Yanal Kontrol Kokpiti ve Gelismis Simulasyon Arayuzu.
%
% Bu interaktif arayuz;
%   - 4 farkli otoyol sollama senaryosu (S1-S4) arasinda aninda gecis,
%   - Tekli kontrolcu (MPC, CBF, LQR, NDI, SMC) veya 4 kontrolcu es zamanli
%     hayalet karsilastirma ('hepsi': MPC + NDI + LQR + SMC),
%   - Legend uzerinden tiklayarak herhangi bir kontrolcuyu anlik acip/kapatma,
%   - Oynatma hizi ayari (0.25x, 0.5x, 1.0x, 2.0x, MAX),
%   - Oynat, Duraklat, Adim ve Sifirla butonlari,
%   - Genis gorus acili 3D Chase Camera, 2D Kusbakisi ve dinamik Y-eksenli telemetri sunar.
%
% Parametreler:
%   varsayilan_senaryo   : 'senaryo1'..'senaryo4' (varsayilan: 'senaryo1')
%   varsayilan_kontrolcu : 'mpc', 'cbf', 'lqr', 'ndi', 'smc' veya 'hepsi' (varsayilan: 'mpc')
%   otomatik_oynat       : true / false (varsayilan: false)
%   maksimum_adim        : Belirli adim sonra durdurma (testler icin, varsayilan: Inf)
%
% MKM 505E - Gelismis Kontrol Yontemleri (Donem Projesi)

    if nargin < 1 || isempty(varsayilan_senaryo); varsayilan_senaryo = 'senaryo1'; end
    if nargin < 2 || isempty(varsayilan_kontrolcu); varsayilan_kontrolcu = 'mpc'; end
    if nargin < 3 || isempty(otomatik_oynat); otomatik_oynat = false; end
    if nargin < 4 || isempty(maksimum_adim); maksimum_adim = Inf; end

    % Modul yollarini ekle
    ui_dizin = fileparts(mfilename('fullpath'));
    if isempty(ui_dizin); ui_dizin = pwd; end
    kok_dizin = fileparts(ui_dizin);
    if ~exist(fullfile(kok_dizin, 'AracModel.m'), 'file')
        kok_dizin = ui_dizin;
    end

    addpath(ui_dizin);
    addpath(kok_dizin);
    proje_yollari();

    % Ekran boyutlari ve ana pencere
    ekran = get(groot, 'ScreenSize');
    W = min(1560, floor(ekran(3) * 0.96));
    H = min(940,  floor(ekran(4) * 0.92));
    pos_x = max(10, floor((ekran(3) - W) / 2));
    pos_y = max(30, floor((ekran(4) - H) / 2));

    fig = figure('Name', 'MKM 505E: Otonom Arac Kontrol Kokpiti (3D Chase & Telemetri)', ...
                 'NumberTitle', 'off', ...
                 'Position', [pos_x, pos_y, W, H], ...
                 'WindowState', 'maximized', ...
                 'Color', [0.10, 0.12, 0.15], ...
                 'MenuBar', 'none', ...
                 'ToolBar', 'figure', ...
                 'CloseRequestFcn', @pencere_kapat_cb);

    % =========================================================================
    % 1. UST KONTROL PANELI (RIBBON TOOLBAR)
    % =========================================================================
    pnl_kontrol = uipanel('Parent', fig, ...
                          'Position', [0.01, 0.905, 0.98, 0.088], ...
                          'BackgroundColor', [0.14, 0.17, 0.22], ...
                          'BorderType', 'line', 'HighlightColor', [0.25, 0.30, 0.38]);

    % 1.1 Senaryo Secimi
    uicontrol('Parent', pnl_kontrol, 'Style', 'text', ...
              'Units', 'normalized', 'Position', [0.008, 0.56, 0.12, 0.36], ...
              'String', 'Sürüş Senaryosu:', 'FontWeight', 'bold', 'FontSize', 9, ...
              'ForegroundColor', [0.8, 0.85, 0.9], 'BackgroundColor', [0.14, 0.17, 0.22], ...
              'HorizontalAlignment', 'left');

    [senaryo_kodlari, senaryo_etiketleri] = senaryo_katalogu();
    popup_senaryo = uicontrol('Parent', pnl_kontrol, 'Style', 'popupmenu', ...
                              'Units', 'normalized', 'Position', [0.008, 0.12, 0.175, 0.42], ...
                              'String', senaryo_etiketleri, ...
                              'FontSize', 9, 'BackgroundColor', [0.22, 0.26, 0.33], ...
                              'ForegroundColor', 'w', 'Callback', @senaryo_degisti_cb);

    if isnumeric(varsayilan_senaryo)
        varsayilan_senaryo = sprintf('senaryo%d', varsayilan_senaryo);
    end
    s_val = find(strcmpi(varsayilan_senaryo, senaryo_kodlari), 1);
    if isempty(s_val); s_val = 1; varsayilan_senaryo = senaryo_kodlari{1}; end
    set(popup_senaryo, 'Value', s_val);

    % 1.2 Yanal Kontrolcu Secimi + 4 Kontrolcu Hayalet Dugmesi
    uicontrol('Parent', pnl_kontrol, 'Style', 'text', ...
              'Units', 'normalized', 'Position', [0.190, 0.56, 0.12, 0.36], ...
              'String', 'Yanal Kontrolcü:', 'FontWeight', 'bold', 'FontSize', 9, ...
              'ForegroundColor', [0.8, 0.85, 0.9], 'BackgroundColor', [0.14, 0.17, 0.22], ...
              'HorizontalAlignment', 'left');

    kontrolcu_etiketleri = { ...
        'MPC (Model Predictive Control)', ...
        'CBF (Control Barrier Functions)', ...
        'LQR (Linear Quadratic Regulator)', ...
        'NDI (Nonlinear Dynamic Inversion)', ...
        'SMC (Sliding Mode Control)', ...
        '4 Kontrolcü (Hayalet: MPC+NDI+LQR+SMC)'};
    kontrolcu_kodlari = {'mpc', 'cbf', 'lqr', 'ndi', 'smc', 'hepsi'};

    popup_kontrolcu = uicontrol('Parent', pnl_kontrol, 'Style', 'popupmenu', ...
                                'Units', 'normalized', 'Position', [0.190, 0.12, 0.155, 0.42], ...
                                'String', kontrolcu_etiketleri, ...
                                'FontSize', 9, 'BackgroundColor', [0.22, 0.26, 0.33], ...
                                'ForegroundColor', 'w', 'Callback', @kontrolcu_degisti_cb);

    if strcmpi(varsayilan_kontrolcu, 'all'); varsayilan_kontrolcu = 'hepsi'; end
    k_val = find(strcmpi(varsayilan_kontrolcu, kontrolcu_kodlari), 1);
    if isempty(k_val); k_val = 1; varsayilan_kontrolcu = 'mpc'; end
    set(popup_kontrolcu, 'Value', k_val);

    btn_hayalet = uicontrol('Parent', pnl_kontrol, 'Style', 'togglebutton', ...
                            'Units', 'normalized', 'Position', [0.348, 0.14, 0.062, 0.72], ...
                            'String', '4 Kontrolcü', 'FontWeight', 'bold', 'FontSize', 8.5, ...
                            'Tag', 'btn_hayalet', ...
                            'Value', double(strcmpi(varsayilan_kontrolcu, 'hepsi')), ...
                            'TooltipString', 'MPC, NDI, LQR ve SMC hayaletlerini eş zamanlı izle (Legend ile aç/kapat)', ...
                            'ForegroundColor', 'w', 'Callback', @hayalet_mod_cb);
    hayalet_buton_stili_guncelle(btn_hayalet);

    % 1.3 Oynatma ve Video Kayit Butonlari
    btn_oynat = uicontrol('Parent', pnl_kontrol, 'Style', 'pushbutton', ...
                          'Units', 'normalized', 'Position', [0.414, 0.14, 0.060, 0.72], ...
                          'String', '▶ Oynat', 'FontWeight', 'bold', 'FontSize', 8.5, ...
                          'Tag', 'btn_oynat', ...
                          'BackgroundColor', [0.15, 0.55, 0.35], 'ForegroundColor', 'w', ...
                          'Callback', @oynat_cb);

    btn_duraklat = uicontrol('Parent', pnl_kontrol, 'Style', 'pushbutton', ...
                             'Units', 'normalized', 'Position', [0.477, 0.14, 0.056, 0.72], ...
                             'String', '⏸ Duraklat', 'FontWeight', 'bold', 'FontSize', 8.5, ...
                             'Tag', 'btn_duraklat', ...
                             'BackgroundColor', [0.75, 0.50, 0.10], 'ForegroundColor', 'w', ...
                             'Callback', @duraklat_cb);

    btn_adim = uicontrol('Parent', pnl_kontrol, 'Style', 'pushbutton', ...
                         'Units', 'normalized', 'Position', [0.536, 0.14, 0.044, 0.72], ...
                         'String', '⏯ Adım', 'FontWeight', 'bold', 'FontSize', 8.5, ...
                         'Tag', 'btn_adim', ...
                         'BackgroundColor', [0.25, 0.30, 0.40], 'ForegroundColor', 'w', ...
                         'Callback', @adim_cb);

    btn_sifirla = uicontrol('Parent', pnl_kontrol, 'Style', 'pushbutton', ...
                            'Units', 'normalized', 'Position', [0.583, 0.14, 0.044, 0.72], ...
                            'String', '🔄 Sıfırla', 'FontWeight', 'bold', 'FontSize', 8.5, ...
                            'Tag', 'btn_sifirla', ...
                            'BackgroundColor', [0.65, 0.20, 0.20], 'ForegroundColor', 'w', ...
                            'Callback', @sifirla_cb);

    btn_video = uicontrol('Parent', pnl_kontrol, 'Style', 'pushbutton', ...
                          'Units', 'normalized', 'Position', [0.630, 0.14, 0.052, 0.72], ...
                          'String', '🎬 Video', 'FontWeight', 'bold', 'FontSize', 8.5, ...
                          'Tag', 'btn_video', ...
                          'TooltipString', 'Kasmadan arka planda MP4 video olarak kaydet (cikti/)', ...
                          'BackgroundColor', [0.16, 0.42, 0.68], 'ForegroundColor', 'w', ...
                          'Callback', @video_kaydet_cb);

    % 1.4 Oynatma Hizi Ayari (Slider ve Hiz Butonlari)
    txt_hiz = uicontrol('Parent', pnl_kontrol, 'Style', 'text', ...
                        'Units', 'normalized', 'Position', [0.688, 0.56, 0.135, 0.36], ...
                        'String', 'Oynatma Hızı: 1.00x (Gerçek Zamanlı)', 'FontWeight', 'bold', ...
                        'FontSize', 8.2, 'ForegroundColor', [0.4, 0.9, 1.0], ...
                        'BackgroundColor', [0.14, 0.17, 0.22], 'HorizontalAlignment', 'left');

    slider_hiz = uicontrol('Parent', pnl_kontrol, 'Style', 'slider', ...
                           'Units', 'normalized', 'Position', [0.688, 0.15, 0.135, 0.35], ...
                           'Min', 0.1, 'Max', 3.0, 'Value', 1.0, ...
                           'BackgroundColor', [0.20, 0.24, 0.30], ...
                           'Callback', @slider_hiz_cb);

    uicontrol('Parent', pnl_kontrol, 'Style', 'pushbutton', ...
              'Units', 'normalized', 'Position', [0.826, 0.14, 0.032, 0.72], ...
              'String', '0.25x', 'FontSize', 8, 'BackgroundColor', [0.20, 0.25, 0.32], ...
              'ForegroundColor', 'w', 'Callback', @(~,~) hiz_ayar_fonk(0.25));

    uicontrol('Parent', pnl_kontrol, 'Style', 'pushbutton', ...
              'Units', 'normalized', 'Position', [0.860, 0.14, 0.032, 0.72], ...
              'String', '0.5x', 'FontSize', 8, 'BackgroundColor', [0.20, 0.25, 0.32], ...
              'ForegroundColor', 'w', 'Callback', @(~,~) hiz_ayar_fonk(0.50));

    uicontrol('Parent', pnl_kontrol, 'Style', 'pushbutton', ...
              'Units', 'normalized', 'Position', [0.894, 0.14, 0.032, 0.72], ...
              'String', '1.0x', 'FontSize', 8, 'BackgroundColor', [0.20, 0.25, 0.32], ...
              'ForegroundColor', 'w', 'Callback', @(~,~) hiz_ayar_fonk(1.00));

    uicontrol('Parent', pnl_kontrol, 'Style', 'pushbutton', ...
              'Units', 'normalized', 'Position', [0.928, 0.14, 0.032, 0.72], ...
              'String', '2.0x', 'FontSize', 8, 'BackgroundColor', [0.20, 0.25, 0.32], ...
              'ForegroundColor', 'w', 'Callback', @(~,~) hiz_ayar_fonk(2.00));

    uicontrol('Parent', pnl_kontrol, 'Style', 'pushbutton', ...
              'Units', 'normalized', 'Position', [0.962, 0.14, 0.032, 0.72], ...
              'String', 'MAX', 'FontWeight', 'bold', 'FontSize', 8, ...
              'BackgroundColor', [0.45, 0.25, 0.55], 'ForegroundColor', 'w', ...
              'Callback', @(~,~) hiz_ayar_fonk(999.0));

    % =========================================================================
    % 2. DIJITAL HUD / KPI TELEMETRI KARTLARI
    % =========================================================================
    pnl_hud = uipanel('Parent', fig, ...
                      'Position', [0.01, 0.855, 0.98, 0.044], ...
                      'BackgroundColor', [0.12, 0.15, 0.19], ...
                      'BorderType', 'none');

    card_zaman = uicontrol('Parent', pnl_hud, 'Style', 'text', ...
                           'Units', 'normalized', 'Position', [0.00, 0.05, 0.195, 0.90], ...
                           'String', 'SÜRE: 0.00 s / 0.0 s (0%)', 'FontWeight', 'bold', ...
                           'FontSize', 9, 'ForegroundColor', [0.9, 0.9, 0.9], ...
                           'BackgroundColor', [0.15, 0.18, 0.24]);

    card_hiz = uicontrol('Parent', pnl_hud, 'Style', 'text', ...
                         'Units', 'normalized', 'Position', [0.200, 0.05, 0.185, 0.90], ...
                         'String', 'HIZ: 0.0 km/h', 'FontWeight', 'bold', ...
                         'FontSize', 9, 'ForegroundColor', [0.4, 0.85, 1.0], ...
                         'BackgroundColor', [0.15, 0.18, 0.24]);

    card_hata = uicontrol('Parent', pnl_hud, 'Style', 'text', ...
                          'Units', 'normalized', 'Position', [0.390, 0.05, 0.235, 0.90], ...
                          'String', 'YANAL HATA: 0.000 m', 'FontWeight', 'bold', ...
                          'FontSize', 9, 'ForegroundColor', [1.0, 0.6, 0.9], ...
                          'BackgroundColor', [0.15, 0.18, 0.24]);

    card_steer = uicontrol('Parent', pnl_hud, 'Style', 'text', ...
                           'Units', 'normalized', 'Position', [0.630, 0.05, 0.180, 0.90], ...
                           'String', 'DİREKSİYON: 0.00°', 'FontWeight', 'bold', ...
                           'FontSize', 9, 'ForegroundColor', [0.95, 0.85, 0.3], ...
                           'BackgroundColor', [0.15, 0.18, 0.24]);

    card_risk = uicontrol('Parent', pnl_hud, 'Style', 'text', ...
                          'Units', 'normalized', 'Position', [0.815, 0.05, 0.185, 0.90], ...
                          'String', 'RİSK: 0 / 100 [ GÜVENLİ ]', 'FontWeight', 'bold', ...
                          'FontSize', 9, 'ForegroundColor', [0.3, 0.95, 0.5], ...
                          'BackgroundColor', [0.15, 0.18, 0.24]);

    % =========================================================================
    % 3. GORSELLESTIRME EKSENLERI (3D CHASE CAMERA & 2D KUSBAKISI)
    % =========================================================================
    % 3D ekseni uipanel icine alinarak perspektif tasmasi kesin olarak kesilir
    pnl_3d = uipanel('Parent', fig, ...
                     'Position', [0.015, 0.315, 0.545, 0.530], ...
                     'Title', ' 3D Arkadan Takip (Chase Camera) — Legend ile Kontrolcü Aç/Kapat ', ...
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
    camup(ax_3d, [0, 0, 1]);
    camva(ax_3d, 48);
    ylim(ax_3d, [-10.5, 10.5]);
    zlim(ax_3d, [-0.5, 10.0]);
    xlabel(ax_3d, 'X [m]', 'Color', [0.75, 0.8, 0.85]);
    ylabel(ax_3d, 'Y [m]', 'Color', [0.75, 0.8, 0.85]);
    zlabel(ax_3d, 'Z [m]', 'Color', [0.75, 0.8, 0.85]);

    pnl_2d = uipanel('Parent', fig, ...
                     'Position', [0.570, 0.315, 0.415, 0.530], ...
                     'Title', ' 2D Kuşbakışı Güzergâh Takibi (Şeritler & Hayaletler) ', ...
                     'TitlePosition', 'centertop', 'FontWeight', 'bold', 'FontSize', 10, ...
                     'ForegroundColor', 'w', 'BackgroundColor', [0.13, 0.16, 0.20], ...
                     'BorderType', 'line', 'HighlightColor', [0.28, 0.34, 0.42]);

    ax_2d = axes('Parent', pnl_2d, 'Position', [0.09, 0.13, 0.88, 0.82]);
    hold(ax_2d, 'on'); grid(ax_2d, 'on');
    set(ax_2d, 'Color', [0.13, 0.16, 0.20], 'ClippingStyle', 'rectangle', ...
               'XColor', [0.65, 0.70, 0.76], 'YColor', [0.65, 0.70, 0.76], ...
               'GridColor', [0.30, 0.35, 0.42], 'GridAlpha', 0.45);
    xlabel(ax_2d, 'X Konumu [m]', 'Color', [0.75, 0.8, 0.85], 'FontSize', 9);
    ylabel(ax_2d, 'Y Konumu [m]', 'Color', [0.75, 0.8, 0.85], 'FontSize', 9);
    ylim(ax_2d, [-9.0, 9.0]);

    % =========================================================================
    % 4. CANLI TELEMETRI ZAMAN SERILERI (ALT PANEL — DINAMIK Y-EKSENLI)
    % =========================================================================
    ax_tel_delta = axes('Parent', fig, 'Position', [0.042, 0.055, 0.278, 0.195]);
    hold(ax_tel_delta, 'on'); grid(ax_tel_delta, 'on');
    set(ax_tel_delta, 'Color', [0.14, 0.16, 0.20], 'XColor', [0.7, 0.75, 0.8], 'YColor', [0.7, 0.75, 0.8]);
    ylabel(ax_tel_delta, '\delta [\circ]', 'Color', 'w', 'FontWeight', 'bold');
    xlabel(ax_tel_delta, 'Zaman [s]', 'Color', 'w');
    title(ax_tel_delta, 'Direksiyon Açısı Kontrolü (\delta)', 'Color', 'w', 'FontSize', 9);

    ax_tel_hata = axes('Parent', fig, 'Position', [0.368, 0.055, 0.278, 0.195]);
    hold(ax_tel_hata, 'on'); grid(ax_tel_hata, 'on');
    set(ax_tel_hata, 'Color', [0.14, 0.16, 0.20], 'XColor', [0.7, 0.75, 0.8], 'YColor', [0.7, 0.75, 0.8]);
    ylabel(ax_tel_hata, 'e_y [m]', 'Color', 'w', 'FontWeight', 'bold');
    xlabel(ax_tel_hata, 'Zaman [s]', 'Color', 'w');
    title(ax_tel_hata, 'Yanal Takip Hatası (e_y)', 'Color', 'w', 'FontSize', 9);

    ax_tel_risk = axes('Parent', fig, 'Position', [0.695, 0.055, 0.285, 0.195]);
    hold(ax_tel_risk, 'on'); grid(ax_tel_risk, 'on');
    set(ax_tel_risk, 'Color', [0.14, 0.16, 0.20], 'XColor', [0.7, 0.75, 0.8], 'YColor', [0.7, 0.75, 0.8]);
    ylabel(ax_tel_risk, 'Risk (0-100)', 'Color', 'w', 'FontWeight', 'bold');
    xlabel(ax_tel_risk, 'Zaman [s]', 'Color', 'w');
    title(ax_tel_risk, 'Bileşik Güvenlik & Risk Puanı', 'Color', 'w', 'FontSize', 9);

    % =========================================================================
    % 5. UYGULAMA DURUM YAPISI (STATE INITIALIZATION)
    % =========================================================================
    state = struct();
    state.calisiyor           = otomatik_oynat;
    state.tek_adim            = false;
    state.sifirla             = false;
    state.sifirla_sonra_oynat = false;
    state.kapatildi           = false;
    state.hiz_carpani         = 1.0;
    state.senaryo_kodu        = varsayilan_senaryo;
    state.kontrolcu_kodu      = varsayilan_kontrolcu;
    if strcmpi(varsayilan_kontrolcu, 'hepsi')
        state.son_tekli_kontrolcu = 'mpc';
    else
        state.son_tekli_kontrolcu = lower(varsayilan_kontrolcu);
    end
    state.adim                = 1;
    state.dt                  = 0.05;
    state.toplam_adim         = 1;
    state.gorunur             = true;
    state.aktif_kodlar        = {lower(varsayilan_kontrolcu)};

    if otomatik_oynat
        set(btn_oynat, 'String', '▶ Oynatılıyor', 'BackgroundColor', [0.10, 0.70, 0.30]);
    end

    gorseller = struct();
    gorseller.ax_3d        = ax_3d;
    gorseller.ax_2d        = ax_2d;
    gorseller.ax_tel_delta = ax_tel_delta;
    gorseller.ax_tel_hata  = ax_tel_hata;
    gorseller.ax_tel_risk  = ax_tel_risk;
    gorseller.hud_zaman    = card_zaman;
    gorseller.hud_hiz      = card_hiz;
    gorseller.hud_hata     = card_hata;
    gorseller.hud_steer    = card_steer;
    gorseller.hud_risk     = card_risk;
    gorseller.btn_oynat    = btn_oynat;
    gorseller.legend_cb    = @legend_tikla_cb;

    % Ilk senaryoyu ve kontrolcu(ler)i yukle
    [senaryo, sim_list, ego_list, gorseller, state] = senaryo_ve_kontrolcu_yukle( ...
        varsayilan_senaryo, varsayilan_kontrolcu, gorseller, state);

    setappdata(fig, 'state', state);
    setappdata(fig, 'gorseller', gorseller);
    setappdata(fig, 'senaryo', senaryo);
    setappdata(fig, 'ego_list', ego_list);

    % =========================================================================
    % 6. OPTIMIZE ANA SIMULASYON VE OYNATMA DONGUSU (Gercek zamanli kare atlama)
    % =========================================================================
    son_cizim_tic = tic;
    sim_birikim   = 0.0;
    while isvalid(fig) && ~state.kapatildi
        state = getappdata(fig, 'state');

        if state.sifirla
            state.sifirla = false;
            state.calisiyor = state.sifirla_sonra_oynat;
            state.sifirla_sonra_oynat = false;
            sim_birikim = 0.0;
            son_cizim_tic = tic;
            if state.calisiyor
                set(btn_oynat, 'String', '▶ Oynuyor', 'BackgroundColor', [0.10, 0.70, 0.30]);
            else
                set(btn_oynat, 'String', '▶ Oynat', 'BackgroundColor', [0.15, 0.55, 0.35]);
            end
            [senaryo, sim_list, ego_list, gorseller, state] = senaryo_ve_kontrolcu_yukle( ...
                state.senaryo_kodu, state.kontrolcu_kodu, gorseller, state);
            setappdata(fig, 'state', state);
            setappdata(fig, 'gorseller', gorseller);
            setappdata(fig, 'senaryo', senaryo);
            setappdata(fig, 'ego_list', ego_list);
            drawnow;
            continue;
        end

        if state.calisiyor || state.tek_adim
            t_frame_start = tic;
            tek = state.tek_adim;
            if tek
                state.tek_adim = false;
                setappdata(fig, 'state', state);
            end

            k = state.adim;
            if k <= state.toplam_adim
                % Gercek zamanli hiz koruma: cizim gecikirse kasmamak icin 1..4 adim birden ilerle
                if tek || isfinite(maksimum_adim)
                    adim_adedi = 1;
                elseif state.hiz_carpani >= 500.0
                    adim_adedi = min(6, state.toplam_adim - k + 1);
                else
                    gecen = toc(son_cizim_tic);
                    son_cizim_tic = tic;
                    sim_birikim = sim_birikim + min(gecen, 0.25) * state.hiz_carpani;
                    adim_adedi = max(1, min(4, floor(sim_birikim / state.dt)));
                    if sim_birikim >= state.dt
                        sim_birikim = sim_birikim - adim_adedi * state.dt;
                    end
                    adim_adedi = min(adim_adedi, state.toplam_adim - k + 1);
                end

                n_ctrl = numel(sim_list);
                adim_list = cell(1, n_ctrl);
                ego_list  = cell(1, n_ctrl);
                for rep = 1:adim_adedi
                    k_cur = k + rep - 1;
                    for c_i = 1:n_ctrl
                        adim_list{c_i} = sim_list{c_i}.ilerlet(k_cur);
                    end
                    if k_cur >= maksimum_adim; break; end
                end
                k_son = min(k + adim_adedi - 1, maksimum_adim);
                t_son = (k_son - 1) * state.dt;
                for c_i = 1:n_ctrl
                    ego_list{c_i} = sim_list{c_i}.arac.struct_al();
                end

                ana_idx = birincil_indeks_bul(state.gorunur);
                state.arac          = sim_list{ana_idx}.arac;
                state.surr_vehicles = sim_list{ana_idx}.trafik;
                state.carpilanlar   = sim_list{ana_idx}.carpilanlar;

                if sim_list{ana_idx}.sollama
                    sollama_yolu_ciz(gorseller.yol_tutucu, sim_list{ana_idx}.referans_yolu(1:k_son, :));
                end

                gorseller = arayuz_grafik_guncelle( ...
                    gorseller, ego_list, adim_list, sim_list, k_son, t_son, senaryo, state);

                state.adim = k_son + 1;
                setappdata(fig, 'state', state);
                setappdata(fig, 'gorseller', gorseller);
                setappdata(fig, 'ego_list', ego_list);

                drawnow limitrate;

                if k_son >= maksimum_adim
                    break;
                end

                t_elapsed = toc(t_frame_start);
                if ~tek && state.hiz_carpani < 500.0
                    target_dt = (adim_adedi * state.dt) / state.hiz_carpani;
                    if target_dt > t_elapsed + 0.005
                        pause(target_dt - t_elapsed);
                    end
                end
            else
                state.calisiyor = false;
                set(btn_oynat, 'String', '▶ Tekrar', 'BackgroundColor', [0.20, 0.50, 0.70]);
                setappdata(fig, 'state', state);
                drawnow;
            end
        else
            son_cizim_tic = tic;
            sim_birikim   = 0.0;
            pause(0.04);
        end
    end

    if nargout > 0; varargout{1} = fig; end
    if nargout > 1; varargout{2} = state; end

    % =========================================================================
    % CALLBACK FONKSIYONLARI
    % =========================================================================
    function oynat_cb(~, ~)
        st = getappdata(fig, 'state');
        if st.adim > st.toplam_adim
            st.sifirla = true;
            st.sifirla_sonra_oynat = true;
        else
            st.calisiyor = true;
        end
        set(btn_oynat, 'String', '▶ Oynatılıyor', 'BackgroundColor', [0.10, 0.70, 0.30]);
        setappdata(fig, 'state', st);
    end

    function duraklat_cb(~, ~)
        st = getappdata(fig, 'state');
        st.calisiyor = false;
        set(btn_oynat, 'String', '▶ Devam Et', 'BackgroundColor', [0.15, 0.55, 0.35]);
        setappdata(fig, 'state', st);
    end

    function adim_cb(~, ~)
        st = getappdata(fig, 'state');
        st.calisiyor = false;
        st.tek_adim = true;
        set(btn_oynat, 'String', '▶ Devam Et', 'BackgroundColor', [0.15, 0.55, 0.35]);
        setappdata(fig, 'state', st);
    end

    function sifirla_cb(~, ~)
        st = getappdata(fig, 'state');
        st.sifirla = true;
        setappdata(fig, 'state', st);
    end

    function slider_hiz_cb(src, ~)
        val = get(src, 'Value');
        st = getappdata(fig, 'state');
        st.hiz_carpani = val;
        setappdata(fig, 'state', st);
        if abs(val - 1.0) < 0.05
            set(txt_hiz, 'String', 'Oynatma Hızı: 1.00x (Gerçek Zamanlı)');
        elseif val < 1.0
            set(txt_hiz, 'String', sprintf('Oynatma Hızı: %.2fx (Ağır Çekim)', val));
        else
            set(txt_hiz, 'String', sprintf('Oynatma Hızı: %.2fx (Hızlı)', val));
        end
    end

    function hiz_ayar_fonk(yeni_hiz)
        st = getappdata(fig, 'state');
        st.hiz_carpani = yeni_hiz;
        setappdata(fig, 'state', st);
        if yeni_hiz >= 999.0
            set(slider_hiz, 'Value', 3.0);
            set(txt_hiz, 'String', 'Oynatma Hızı: MAKSİMUM (Sınırsız)');
        else
            set(slider_hiz, 'Value', min(max(yeni_hiz, 0.1), 3.0));
            if abs(yeni_hiz - 1.0) < 0.05
                set(txt_hiz, 'String', 'Oynatma Hızı: 1.00x (Gerçek Zamanlı)');
            elseif yeni_hiz < 1.0
                set(txt_hiz, 'String', sprintf('Oynatma Hızı: %.2fx (Ağır Çekim)', yeni_hiz));
            else
                set(txt_hiz, 'String', sprintf('Oynatma Hızı: %.2fx (Hızlı)', yeni_hiz));
            end
        end
    end

    function senaryo_degisti_cb(src, ~)
        val = get(src, 'Value');
        st = getappdata(fig, 'state');
        st.senaryo_kodu = senaryo_kodlari{val};
        st.sifirla = true;
        setappdata(fig, 'state', st);
    end

    function kontrolcu_degisti_cb(src, ~)
        val = get(src, 'Value');
        st = getappdata(fig, 'state');
        yeni_kod = kontrolcu_kodlari{val};
        st.kontrolcu_kodu = yeni_kod;
        if ~strcmpi(yeni_kod, 'hepsi')
            st.son_tekli_kontrolcu = yeni_kod;
        end
        set(btn_hayalet, 'Value', double(strcmpi(yeni_kod, 'hepsi')));
        hayalet_buton_stili_guncelle(btn_hayalet);
        st.sifirla = true;
        setappdata(fig, 'state', st);
    end

    function hayalet_mod_cb(src, ~)
        st = getappdata(fig, 'state');
        aktif = logical(get(src, 'Value'));
        if aktif
            st.kontrolcu_kodu = 'hepsi';
        else
            st.kontrolcu_kodu = st.son_tekli_kontrolcu;
        end
        idx_p = find(strcmpi(st.kontrolcu_kodu, kontrolcu_kodlari), 1);
        if ~isempty(idx_p); set(popup_kontrolcu, 'Value', idx_p); end
        hayalet_buton_stili_guncelle(src);
        st.sifirla = true;
        setappdata(fig, 'state', st);
    end

    function legend_tikla_cb(~, event)
        % Herhangi bir plot legend'ina tiklaninca ilgili kontrolcuyu tum eksenlerde ac/kapat
        st   = getappdata(fig, 'state');
        grs  = getappdata(fig, 'gorseller');
        sen  = getappdata(fig, 'senaryo');
        egos = getappdata(fig, 'ego_list');

        peer = event.Peer;
        if isempty(peer) || ~isgraphics(peer); return; end
        ud = get(peer, 'UserData');

        if ischar(ud) && strcmp(ud, 'hedef_rota')
            if strcmp(get(peer, 'Visible'), 'on'); vis = 'off'; else; vis = 'on'; end
            if isfield(grs.yol_tutucu, 'h_3d_ref') && isgraphics(grs.yol_tutucu.h_3d_ref)
                set(grs.yol_tutucu.h_3d_ref, 'Visible', vis);
            end
            if isfield(grs.yol_tutucu, 'h_2d_ref') && isgraphics(grs.yol_tutucu.h_2d_ref)
                set(grs.yol_tutucu.h_2d_ref, 'Visible', vis);
            end
            return;
        end

        if isnumeric(ud) && isscalar(ud) && ud >= 1 && ud <= numel(st.gorunur)
            st.gorunur(ud) = ~st.gorunur(ud);
            kontrolcu_gorunurluk_uygula(grs, ud, st.gorunur(ud));
            k_guncel = max(1, min(st.adim - 1, st.toplam_adim));
            if st.gorunur(ud) && ~isempty(egos) && numel(egos) >= ud
                eg = egos{ud};
                st_c = kontrolcu_stili_al(st.aktif_kodlar{ud});
                etiket = st_c.ad;
                if numel(egos) == 1; etiket = sprintf('Ego (%s)', st_c.ad); end
                grs.yardimci.arac_guncelle(grs.ego_modelleri(ud), eg.x, eg.y, eg.psi, eg.delta, 0.15, etiket);
                set(grs.h_2d_ok(ud), 'XData', [eg.x, eg.x + 4.2*cos(eg.psi)], 'YData', [eg.y, eg.y + 4.2*sin(eg.psi)]);
                if k_guncel > 1 && isfield(eg, 'hist_x') && numel(eg.hist_x) >= k_guncel
                    idx_g = 1:k_guncel;
                    set(grs.h_3d_iz(ud), 'XData', eg.hist_x(idx_g), 'YData', eg.hist_y(idx_g), 'ZData', zeros(k_guncel,1) + 0.04 + 0.015*(ud-1));
                    set(grs.h_2d_iz(ud), 'XData', eg.hist_x(idx_g), 'YData', eg.hist_y(idx_g));
                    set(grs.h_tel_steer(ud), 'XData', eg.hist_t(idx_g), 'YData', eg.hist_delta(idx_g)*180/pi);
                    set(grs.h_tel_hata(ud),  'XData', eg.hist_t(idx_g), 'YData', eg.hist_ey(idx_g));
                    set(grs.h_tel_risk(ud),  'XData', eg.hist_t(idx_g), 'YData', eg.hist_risk(idx_g));
                end
            end
            grs = telemetri_ylim_guncelle(grs, egos, k_guncel, sen, st.gorunur);
            setappdata(fig, 'state', st);
            setappdata(fig, 'gorseller', grs);
            drawnow limitrate;
        end
    end

    function video_kaydet_cb(src, ~)
        st = getappdata(fig, 'state');
        st.calisiyor = false;
        setappdata(fig, 'state', st);
        set(src, 'Enable', 'off', 'String', 'Kaydediyor...');
        set(card_zaman, 'String', 'VIDEO KAYDEDİLİYOR... (Lütfen bekleyin)');
        drawnow;
        try
            dosya = kokpit_video_kaydet(st.senaryo_kodu, st.kontrolcu_kodu, '', ...
                struct('gorunur', st.gorunur, 'adim_atla', 2));
            set(card_zaman, 'String', sprintf('VIDEO HAZIR: %s', dosya));
        catch ME
            warning('Video kayit hatasi: %s', ME.message);
            set(card_zaman, 'String', 'VIDEO HATASI (Komut penceresine bakin)');
        end
        if isgraphics(src)
            set(src, 'Enable', 'on', 'String', '🎬 Video');
        end
    end

    function pencere_kapat_cb(src, ~)
        st = getappdata(fig, 'state');
        if ~isempty(st); st.kapatildi = true; setappdata(fig, 'state', st); end
        delete(src);
    end
end

function hayalet_buton_stili_guncelle(btn)
    if get(btn, 'Value') == 1
        set(btn, 'BackgroundColor', [0.52, 0.24, 0.72], 'String', '4 Kontrolcü ✓');
    else
        set(btn, 'BackgroundColor', [0.22, 0.27, 0.36], 'String', '4 Kontrolcü');
    end
end

function idx = birincil_indeks_bul(gorunur)
    idx = find(gorunur, 1, 'first');
    if isempty(idx); idx = 1; end
end

function stil = kontrolcu_stili_al(kod)
    switch lower(kod)
        case 'mpc'; stil = struct('renk', [0.95, 0.42, 0.12], 'ls', '-',  'ad', 'MPC');
        case 'ndi'; stil = struct('renk', [0.42, 0.85, 0.24], 'ls', '-.', 'ad', 'NDI');
        case 'lqr'; stil = struct('renk', [0.18, 0.62, 1.00], 'ls', '-',  'ad', 'LQR');
        case 'smc'; stil = struct('renk', [0.92, 0.26, 0.62], 'ls', '--', 'ad', 'SMC');
        case 'cbf'; stil = struct('renk', [0.72, 0.45, 0.98], 'ls', ':',  'ad', 'CBF');
        otherwise;  stil = struct('renk', [0.90, 0.20, 0.20], 'ls', '-',  'ad', upper(kod));
    end
end

function kontrolcu_gorunurluk_uygula(gorseller, c_i, gorunur)
    if gorunur; vis = 'on'; else; vis = 'off'; end
    gorseller.yardimci.arac_gorunurluk(gorseller.ego_modelleri(c_i), vis);
    set(gorseller.h_3d_iz(c_i),     'Visible', vis);
    set(gorseller.h_2d_iz(c_i),     'Visible', vis);
    set(gorseller.h_2d_ok(c_i),     'Visible', vis);
    set(gorseller.h_tel_steer(c_i), 'Visible', vis);
    set(gorseller.h_tel_hata(c_i),  'Visible', vis);
    set(gorseller.h_tel_risk(c_i),  'Visible', vis);
end

% =============================================================================
% YARDIMCI FONKSIYON: SENARYO VE KONTROLCU(LER) ILKLENDIRME
% =============================================================================
function [senaryo, sim_list, ego_list, gorseller, state] = senaryo_ve_kontrolcu_yukle(s_ad, k_ad, gorseller, state)
    senaryo = feval(s_ad);
    state.senaryo_kodu   = s_ad;
    state.kontrolcu_kodu = k_ad;
    state.carpilanlar    = {};
    state.adim           = 1;

    if strcmpi(k_ad, 'hepsi')
        kodlar = {'mpc', 'ndi', 'lqr', 'smc'};
    else
        kodlar = {lower(k_ad)};
    end
    n_ctrl = numel(kodlar);
    state.aktif_kodlar = kodlar;
    state.gorunur      = true(1, n_ctrl);

    sim_list = cell(1, n_ctrl);
    ego_list = cell(1, n_ctrl);
    for c_i = 1:n_ctrl
        sim_list{c_i} = SurusSimulasyonu(senaryo, kodlar{c_i});
        ego_list{c_i} = sim_list{c_i}.arac.struct_al();
    end

    state.dt            = sim_list{1}.dt;
    state.toplam_adim   = sim_list{1}.adim_sayisi;
    state.arac          = sim_list{1}.arac;
    state.surr_vehicles = sim_list{1}.trafik;

    gorseller = arayuz_grafik_olustur(gorseller, senaryo, ego_list, kodlar);
    arayuz_grafik_guncelle(gorseller, ego_list, [], sim_list, 1, 0.0, senaryo, state);
end

% =============================================================================
% YARDIMCI FONKSIYON: GRAFIK SAHNELERININ ILK KURULUMU
% =============================================================================
function gorseller = arayuz_grafik_olustur(gorseller, senaryo, ego_list, kodlar)
    % Onceki legend ve nesneleri temizle
    legend(gorseller.ax_3d, 'off');
    legend(gorseller.ax_2d, 'off');
    legend(gorseller.ax_tel_delta, 'off');
    legend(gorseller.ax_tel_hata, 'off');
    legend(gorseller.ax_tel_risk, 'off');

    delete(allchild(gorseller.ax_3d));
    delete(allchild(gorseller.ax_2d));
    delete(allchild(gorseller.ax_tel_delta));
    delete(allchild(gorseller.ax_tel_hata));
    delete(allchild(gorseller.ax_tel_risk));

    yardimci = arac_gorsel_yardimcisi();
    gorseller.yardimci = yardimci;

    n_ctrl = numel(kodlar);
    hayalet_mod = n_ctrl > 1;
    alpha_ego = 0.94;
    if hayalet_mod; alpha_ego = 0.42; end

    % 1. Yol ve Serit Cizgilerini Ciz (3D & 2D)
    gorseller.yol_tutucu = yardimci.yol_ciz(gorseller.ax_3d, gorseller.ax_2d, senaryo);
    set(gorseller.yol_tutucu.h_3d_ref, 'UserData', 'hedef_rota');
    set(gorseller.yol_tutucu.h_2d_ref, 'UserData', 'hedef_rota');

    % 2. Ego Arac Modelleri & Yorunge Izleri (Tekli veya 4 Hayalet)
    gorseller.h_3d_iz = gobjects(1, n_ctrl);
    gorseller.h_2d_iz = gobjects(1, n_ctrl);
    gorseller.h_2d_ok = gobjects(1, n_ctrl);
    etiket_ofsetleri  = [1.9, -1.9, 3.1, -3.1];

    ego_modelleri = [];
    for c_i = 1:n_ctrl
        st = kontrolcu_stili_al(kodlar{c_i});
        gorseller.h_3d_iz(c_i) = plot3(gorseller.ax_3d, NaN, NaN, NaN, ...
            'Color', st.renk, 'LineStyle', st.ls, 'LineWidth', 2.2, ...
            'DisplayName', st.ad, 'UserData', c_i);
        gorseller.h_2d_iz(c_i) = plot(gorseller.ax_2d, NaN, NaN, ...
            'Color', st.renk, 'LineStyle', st.ls, 'LineWidth', 1.9, ...
            'DisplayName', st.ad, 'UserData', c_i);
        gorseller.h_2d_ok(c_i) = plot(gorseller.ax_2d, [NaN, NaN], [NaN, NaN], ...
            'Color', st.renk, 'LineWidth', 1.8, 'HandleVisibility', 'off');

        etiket = st.ad;
        if ~hayalet_mod; etiket = sprintf('Ego (%s)', st.ad); end
        m_ego = yardimci.arac_olustur(gorseller.ax_3d, gorseller.ax_2d, st.renk, etiket, true, alpha_ego);
        if hayalet_mod
            m_ego.txt_y_offset = etiket_ofsetleri(mod(c_i - 1, numel(etiket_ofsetleri)) + 1);
            set(m_ego.h_2d_txt, 'Color', st.renk, 'FontSize', 7.5);
        else
            m_ego.txt_y_offset = 2.0;
        end
        if isempty(ego_modelleri)
            ego_modelleri = m_ego;
        else
            ego_modelleri(c_i) = m_ego; %#ok<AGROW>
        end
    end
    gorseller.ego_modelleri = ego_modelleri;
    gorseller.ego_model     = ego_modelleri(1);

    % 3. 3D & 2D Statik Engeller
    gorseller.h_engeller = [];
    if isfield(senaryo, 'engeller') && ~isempty(senaryo.engeller)
        for i = 1:length(senaryo.engeller)
            gorseller.h_engeller = [gorseller.h_engeller; yardimci.engel_olustur(gorseller.ax_3d, gorseller.ax_2d, senaryo.engeller(i))];
        end
    end

    % 4. 3D & 2D Cevre Trafik Araclari (Tam opak -> en hizli GPU yolu)
    gorseller.h_cevre_arac = [];
    if isfield(senaryo, 'cevre_araclar') && ~isempty(senaryo.cevre_araclar)
        renkler = {[0.25, 0.50, 0.78], [0.76, 0.80, 0.85], [0.72, 0.48, 0.25], ...
                   [0.36, 0.40, 0.46], [0.28, 0.58, 0.46], [0.80, 0.68, 0.22]};
        for i = 1:length(senaryo.cevre_araclar)
            c_idx = mod(i - 1, length(renkler)) + 1;
            sv = senaryo.cevre_araclar(i);
            ad = sprintf('Trafik %d', i);
            if isfield(sv, 'ad') && ~isempty(sv.ad); ad = sv.ad; end
            m_sv = yardimci.arac_olustur(gorseller.ax_3d, gorseller.ax_2d, renkler{c_idx}, ad, false, 1.0);
            psi_sv = 0.0;
            if isfield(sv, 'psi'); psi_sv = sv.psi; end
            yardimci.arac_guncelle(m_sv, sv.x, sv.y, psi_sv, 0.0, 0.15, sprintf('[%d] %.0f km/h', i, sv.v * 3.6));
            if isempty(gorseller.h_cevre_arac)
                gorseller.h_cevre_arac = m_sv;
            else
                gorseller.h_cevre_arac(i) = m_sv; %#ok<AGROW>
            end
        end
    end

    % 5. Telemetri Limit Cizgileri ve Kontrolcu Egrileri
    t_son = senaryo.simulasyon_suresi;
    max_d_deg = senaryo.arac.maks_direksiyon_acisi * 180 / pi;

    yline(gorseller.ax_tel_delta,  max_d_deg, 'r--', 'LineWidth', 1.0, 'HandleVisibility', 'off');
    yline(gorseller.ax_tel_delta, -max_d_deg, 'r--', 'LineWidth', 1.0, 'HandleVisibility', 'off');
    yline(gorseller.ax_tel_delta,  0,         ':',   'Color', [0.5, 0.55, 0.6], 'LineWidth', 0.8, 'HandleVisibility', 'off');
    xlim(gorseller.ax_tel_delta, [0, t_son]);
    ylim(gorseller.ax_tel_delta, [-2.5, 2.5]);
    gorseller.son_ylim_d = 2.5;
    title(gorseller.ax_tel_delta, sprintf('Direksiyon Açısı (\\delta) | Limit: \\pm%.0f\\circ', max_d_deg), ...
          'Color', 'w', 'FontSize', 9);

    yline(gorseller.ax_tel_hata, 0, ':', 'Color', [0.5, 0.55, 0.6], 'LineWidth', 0.8, 'HandleVisibility', 'off');
    xlim(gorseller.ax_tel_hata, [0, t_son]);
    ylim(gorseller.ax_tel_hata, [-0.25, 0.25]);
    gorseller.son_ylim_e = 0.25;

    yline(gorseller.ax_tel_risk, 25, 'g--', 'LineWidth', 1.0, 'HandleVisibility', 'off');
    yline(gorseller.ax_tel_risk, 60, 'r--', 'LineWidth', 1.0, 'HandleVisibility', 'off');
    xlim(gorseller.ax_tel_risk, [0, t_son]);
    ylim(gorseller.ax_tel_risk, [0, 30]);
    gorseller.son_ylim_r = 30;

    gorseller.h_tel_steer = gobjects(1, n_ctrl);
    gorseller.h_tel_hata  = gobjects(1, n_ctrl);
    gorseller.h_tel_risk  = gobjects(1, n_ctrl);

    for c_i = 1:n_ctrl
        st = kontrolcu_stili_al(kodlar{c_i});
        gorseller.h_tel_steer(c_i) = plot(gorseller.ax_tel_delta, NaN, NaN, ...
            'Color', st.renk, 'LineStyle', st.ls, 'LineWidth', 1.7, ...
            'DisplayName', st.ad, 'UserData', c_i);
        gorseller.h_tel_hata(c_i) = plot(gorseller.ax_tel_hata, NaN, NaN, ...
            'Color', st.renk, 'LineStyle', st.ls, 'LineWidth', 1.7, ...
            'DisplayName', st.ad, 'UserData', c_i);
        gorseller.h_tel_risk(c_i) = plot(gorseller.ax_tel_risk, NaN, NaN, ...
            'Color', st.renk, 'LineStyle', st.ls, 'LineWidth', 1.7, ...
            'DisplayName', st.ad, 'UserData', c_i);
    end

    % 6. Interaktif Senkronize Legend'lar (Tiklayinca tum eksenlerde ac/kapat)
    gorseller.lgd_3d    = legend_kur(gorseller.ax_3d,        gorseller.legend_cb, 'north',     'horizontal');
    gorseller.lgd_2d    = legend_kur(gorseller.ax_2d,        gorseller.legend_cb, 'north',     'horizontal');
    gorseller.lgd_delta = legend_kur(gorseller.ax_tel_delta, gorseller.legend_cb, 'northeast', 'horizontal');
    gorseller.lgd_hata  = legend_kur(gorseller.ax_tel_hata,  gorseller.legend_cb, 'northeast', 'horizontal');
    gorseller.lgd_risk  = legend_kur(gorseller.ax_tel_risk,  gorseller.legend_cb, 'northeast', 'horizontal');
end

function lgd = legend_kur(ax, cb, loc, orient)
    lgd = legend(ax, 'Location', loc, 'Orientation', orient);
    set(lgd, 'Color', [0.11, 0.14, 0.18], 'TextColor', 'w', ...
             'EdgeColor', [0.35, 0.42, 0.50], 'FontSize', 8, ...
             'AutoUpdate', 'off', 'ItemHitFcn', cb);
end

% =============================================================================
% YARDIMCI FONKSIYON: HER ADIMDA OPTIMIZE GRAFIK GUNCELLENMESI
% =============================================================================
function gorseller = arayuz_grafik_guncelle(gorseller, ego_list, adim_list, sim_list, k, t, senaryo, state)
    yardimci = gorseller.yardimci;
    n_ctrl   = numel(ego_list);
    ana_idx  = birincil_indeks_bul(state.gorunur);
    ego_ana  = ego_list{ana_idx};
    idx_gecmis = 1:k;

    % 1. Yalnizca gorunur ego araclarini guncelle (gizli olanlari atla)
    for c_i = 1:n_ctrl
        if ~state.gorunur(c_i); continue; end
        eg = ego_list{c_i};
        st = kontrolcu_stili_al(state.aktif_kodlar{c_i});
        etiket = st.ad;
        if n_ctrl == 1; etiket = sprintf('Ego (%s)', st.ad); end
        yardimci.arac_guncelle(gorseller.ego_modelleri(c_i), eg.x, eg.y, eg.psi, eg.delta, 0.15, etiket);

        set(gorseller.h_2d_ok(c_i), 'XData', [eg.x, eg.x + 4.2 * cos(eg.psi)], ...
                                    'YData', [eg.y, eg.y + 4.2 * sin(eg.psi)]);
        if isfield(eg, 'hist_x') && length(eg.hist_x) >= k && k > 1
            z_iz = zeros(k, 1) + 0.04 + 0.015 * (c_i - 1);
            set(gorseller.h_3d_iz(c_i), 'XData', eg.hist_x(idx_gecmis), 'YData', eg.hist_y(idx_gecmis), 'ZData', z_iz);
            set(gorseller.h_2d_iz(c_i), 'XData', eg.hist_x(idx_gecmis), 'YData', eg.hist_y(idx_gecmis));
        end
    end

    % 2. Dinamik 3D Chase Kamera (Sabit camup/camva/ylim/zlim acilista kurulu)
    x0  = ego_ana.x;
    y0  = ego_ana.y;
    psi = ego_ana.psi;

    d_cam = 16.5; h_cam = 6.5; d_ahead = 34.0; h_tgt = 0.6;
    campos(gorseller.ax_3d, [x0 - d_cam * cos(psi), y0 - d_cam * sin(psi), h_cam]);
    camtarget(gorseller.ax_3d, [x0 + d_ahead * cos(psi), y0 + d_ahead * sin(psi), h_tgt]);
    xlim(gorseller.ax_3d, [x0 - 25, x0 + 135]);
    xlim(gorseller.ax_2d, [x0 - 18, x0 + 68]);

    % 3. Cevre Trafik Araclarini Guncelle (Yalnizca gorus menzilindekiler)
    surr_vehicles = sim_list{ana_idx}.trafik;
    if ~isempty(surr_vehicles) && isfield(gorseller, 'h_cevre_arac') && ~isempty(gorseller.h_cevre_arac)
        for i = 1:min(length(surr_vehicles), length(gorseller.h_cevre_arac))
            sv = surr_vehicles(i);
            if abs(sv.x - x0) > 155; continue; end
            psi_sv = 0.0;
            if isfield(sv, 'psi'); psi_sv = sv.psi; end
            yardimci.arac_guncelle(gorseller.h_cevre_arac(i), sv.x, sv.y, psi_sv, 0.0, 0.15, ...
                sprintf('[%d] %.0f km/h', i, sv.v * 3.6));
        end
    end

    % 4. Telemetri Serileri + Yalnizca Degisince Guncellenen Y-Limitleri
    if k > 1
        for c_i = 1:n_ctrl
            if ~state.gorunur(c_i); continue; end
            eg = ego_list{c_i};
            if isfield(eg, 'hist_t') && length(eg.hist_t) >= k
                t_g = eg.hist_t(idx_gecmis);
                set(gorseller.h_tel_steer(c_i), 'XData', t_g, 'YData', eg.hist_delta(idx_gecmis) * 180 / pi);
                set(gorseller.h_tel_hata(c_i),  'XData', t_g, 'YData', eg.hist_ey(idx_gecmis));
                set(gorseller.h_tel_risk(c_i),  'XData', t_g, 'YData', eg.hist_risk(idx_gecmis));
            end
        end
        gorseller = telemetri_ylim_guncelle(gorseller, ego_list, k, senaryo, state.gorunur);
    end

    % 5. HUD Kartlari
    yuzde = (t / senaryo.simulasyon_suresi) * 100;
    set(gorseller.hud_zaman, 'String', sprintf('SÜRE: %.2f s / %.1f s (%%%.0f)', t, senaryo.simulasyon_suresi, yuzde));
    set(gorseller.hud_hiz,   'String', sprintf('HIZ: %.1f km/h (Hedef: %.1f)', ego_ana.v * 3.6, senaryo.hedef_hiz * 3.6));

    ey_ana = 0.0; risk_ana = 0.0; karar_metni = '';
    if ~isempty(adim_list) && numel(adim_list) >= ana_idx && ~isempty(adim_list{ana_idx})
        ey_ana   = adim_list{ana_idx}.ey;
        risk_ana = ego_ana.hist_risk(k);
        if isfield(adim_list{ana_idx}, 'karar') && isfield(adim_list{ana_idx}.karar, 'aciklama')
            karar_metni = sprintf(' | %s', adim_list{ana_idx}.karar.aciklama);
        end
    end

    if n_ctrl > 1
        % Hayalet karsilastirma modunda gorunur kontrolculerin anlik e_y ozeti
        parcalar = {};
        for c_i = 1:n_ctrl
            if state.gorunur(c_i)
                ey_c = 0.0;
                if ~isempty(adim_list) && ~isempty(adim_list{c_i}); ey_c = adim_list{c_i}.ey; end
                st = kontrolcu_stili_al(state.aktif_kodlar{c_i});
                parcalar{end+1} = sprintf('%s:%.2f', st.ad(1), ey_c); %#ok<AGROW>
            end
        end
        if isempty(parcalar); ozet = 'Tümü Gizli'; else; ozet = strjoin(parcalar, ' '); end
        set(gorseller.hud_hata,  'String', sprintf('e_y [m]: %s', ozet));
        st_ana = kontrolcu_stili_al(state.aktif_kodlar{ana_idx});
        set(gorseller.hud_steer, 'String', sprintf('[%s] δ: %.2f° (Limit ±%.0f°)', ...
            st_ana.ad, ego_ana.delta * 180 / pi, senaryo.arac.maks_direksiyon_acisi * 180 / pi));
    else
        if isfield(ego_ana, 'hist_ey') && length(ego_ana.hist_ey) >= k
            ey_max = max(abs(ego_ana.hist_ey(idx_gecmis)));
        else
            ey_max = abs(ey_ana);
        end
        set(gorseller.hud_hata,  'String', sprintf('YANAL HATA: %.3f m (Maks: %.3f m)', ey_ana, ey_max));
        set(gorseller.hud_steer, 'String', sprintf('DİREKSİYON: %.2f° (Limit: ±%.0f°)', ...
            ego_ana.delta * 180 / pi, senaryo.arac.maks_direksiyon_acisi * 180 / pi));
    end

    carpilanlar = sim_list{ana_idx}.carpilanlar;
    if ~isempty(carpilanlar)
        set(gorseller.hud_risk, 'String', sprintf('RİSK: %.0f / 100 [ ÇARPIŞMA: %s ]', risk_ana, strjoin(carpilanlar, ', ')), ...
            'ForegroundColor', [1.0, 0.3, 0.3]);
    elseif risk_ana < 25.0
        set(gorseller.hud_risk, 'String', sprintf('RİSK: %.0f / 100 [ GÜVENLİ%s ]', risk_ana, karar_metni), ...
            'ForegroundColor', [0.3, 0.95, 0.5]);
    elseif risk_ana < 60.0
        set(gorseller.hud_risk, 'String', sprintf('RİSK: %.0f / 100 [ DİNAMİK%s ]', risk_ana, karar_metni), ...
            'ForegroundColor', [1.0, 0.85, 0.2]);
    else
        set(gorseller.hud_risk, 'String', sprintf('RİSK: %.0f / 100 [ KRİTİK%s ]', risk_ana, karar_metni), ...
            'ForegroundColor', [1.0, 0.3, 0.3]);
    end
end

function gorseller = telemetri_ylim_guncelle(gorseller, ego_list, k, senaryo, gorunur)
    if k < 2 || isempty(ego_list); return; end
    idx = 1:k;
    max_d_deg = senaryo.arac.maks_direksiyon_acisi * 180 / pi;

    d_max = 0; ey_max = 0; r_max = 0;
    for c_i = 1:numel(ego_list)
        if ~gorunur(c_i); continue; end
        eg = ego_list{c_i};
        if isfield(eg, 'hist_delta') && numel(eg.hist_delta) >= k
            d_max  = max(d_max,  max(abs(eg.hist_delta(idx))) * 180 / pi);
            ey_max = max(ey_max, max(abs(eg.hist_ey(idx))));
            r_max  = max(r_max,  max(eg.hist_risk(idx)));
        end
    end

    % Yalnizca limit gercekten degistiginde ylim cagir (her karede eksen yeniden cizilmez)
    d_lim = max(2.0, min(max_d_deg * 1.15, ceil(d_max * 1.35 * 2) / 2));
    if ~isfield(gorseller, 'son_ylim_d') || abs(d_lim - gorseller.son_ylim_d) > 1e-6
        ylim(gorseller.ax_tel_delta, [-d_lim, d_lim]);
        gorseller.son_ylim_d = d_lim;
    end

    ey_lim = max(0.12, ceil(ey_max * 1.35 * 20) / 20);
    if ~isfield(gorseller, 'son_ylim_e') || abs(ey_lim - gorseller.son_ylim_e) > 1e-6
        ylim(gorseller.ax_tel_hata, [-ey_lim, ey_lim]);
        gorseller.son_ylim_e = ey_lim;
    end

    r_lim = max(30, min(100, ceil(r_max * 1.25 / 5) * 5));
    if ~isfield(gorseller, 'son_ylim_r') || abs(r_lim - gorseller.son_ylim_r) > 1e-6
        ylim(gorseller.ax_tel_risk, [0, r_lim]);
        gorseller.son_ylim_r = r_lim;
    end
end
