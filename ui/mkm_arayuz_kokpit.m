function varargout = mkm_arayuz_kokpit(varsayilan_senaryo, varsayilan_kontrolcu, otomatik_oynat, maksimum_adim)
% MKM_ARAYUZ - Otonom Arac Yanal Kontrol Kokpiti ve Gelismis Simulasyon Arayuzu.
%
% Bu interaktif arayuz;
%   - 5 farkli zorlu surus senaryosu arasinda aninda gecis,
%   - Yanal kontrolcu secimi (MPC, CBF, SMC ve yakinda LQR, NDI),
%   - Oynatma hizi ayari (0.25x Agir Cekim, 0.5x, 1.0x Gercek Zamanli, 2.0x, Maksimum Hiz),
%   - Oynat (Play), Duraklat (Pause), Adim Adim (Step) ve Sifirla (Reset) butonlari,
%   - 3D Arkadan Takip (Chase Camera) ve 2D Kusbakisi yol gorunumu,
%   - Dinamik direksiyon acisiyla donen on tekerleklere sahip gercekci 3D arac modeli,
%   - Anlik dijital HUD telemetri kartlari ve senkronize zaman serisi grafiklerini sunar.
%
% Parametreler:
%   varsayilan_senaryo   : 'senaryo1'..'senaryo5' (varsayilan: 'senaryo1')
%   varsayilan_kontrolcu : 'mpc', 'cbf' veya 'smc' (varsayilan: 'mpc')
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
    kok_dizin = fileparts(ui_dizin); % mkm_proje
    if ~exist(fullfile(kok_dizin, 'AracModel.m'), 'file')
        kok_dizin = ui_dizin; % Eger zaten kok dizindeyse
    end

    addpath(ui_dizin);
    addpath(kok_dizin);
    addpath(fullfile(kok_dizin, 'utils'));
    addpath(fullfile(kok_dizin, 'mpc'));
    addpath(fullfile(kok_dizin, 'cbf'));
    addpath(fullfile(kok_dizin, 'lqr'));
    addpath(fullfile(kok_dizin, 'ndi'));
    addpath(fullfile(kok_dizin, 'smc'));
    addpath(fullfile(kok_dizin, 'cikti'));

    % Ekran boyutlari ve ana pencere
    ekran = get(groot, 'ScreenSize');
    W = min(1440, floor(ekran(3) * 0.96));
    H = min(900,  floor(ekran(4) * 0.92));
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
                          'Position', [0.01, 0.89, 0.98, 0.10], ...
                          'BackgroundColor', [0.14, 0.17, 0.22], ...
                          'BorderType', 'line', 'HighlightColor', [0.25, 0.30, 0.38]);

    % 1.1 Senaryo Secimi
    uicontrol('Parent', pnl_kontrol, 'Style', 'text', ...
              'Units', 'normalized', 'Position', [0.01, 0.55, 0.08, 0.35], ...
              'String', 'Sürüş Senaryosu:', 'FontWeight', 'bold', 'FontSize', 9, ...
              'ForegroundColor', [0.8, 0.85, 0.9], 'BackgroundColor', [0.14, 0.17, 0.22], ...
              'HorizontalAlignment', 'left');

    senaryo_etiketleri = { ...
        'S1: Kritik Geyik Testi (650m @ 90 km/h)', ...
        'S2: Islak Zemin Model Belirsizligi (500m @ 65 km/h)', ...
        'S3: Otoyol Coklu Arac Slalom (750m @ 80 km/h)', ...
        'S4: Genis Viraj Ici Kacinma (550m @ 72 km/h)', ...
        'S5: Uzun Agresif Chicane Rezonans (600m @ 65 km/h)'};

    popup_senaryo = uicontrol('Parent', pnl_kontrol, 'Style', 'popupmenu', ...
                              'Units', 'normalized', 'Position', [0.01, 0.12, 0.20, 0.42], ...
                              'String', senaryo_etiketleri, ...
                              'FontSize', 9, 'BackgroundColor', [0.22, 0.26, 0.33], ...
                              'ForegroundColor', 'w', 'Callback', @senaryo_degisti_cb);

    % Varsayilan index
    switch lower(varsayilan_senaryo)
        case 'senaryo1'; set(popup_senaryo, 'Value', 1);
        case 'senaryo2'; set(popup_senaryo, 'Value', 2);
        case 'senaryo3'; set(popup_senaryo, 'Value', 3);
        case 'senaryo4'; set(popup_senaryo, 'Value', 4);
        case 'senaryo5'; set(popup_senaryo, 'Value', 5);
        otherwise;       set(popup_senaryo, 'Value', 1);
    end

    % 1.2 Yanal Kontrolcu Secimi
    uicontrol('Parent', pnl_kontrol, 'Style', 'text', ...
              'Units', 'normalized', 'Position', [0.22, 0.55, 0.09, 0.35], ...
              'String', 'Yanal Kontrolcü:', 'FontWeight', 'bold', 'FontSize', 9, ...
              'ForegroundColor', [0.8, 0.85, 0.9], 'BackgroundColor', [0.14, 0.17, 0.22], ...
              'HorizontalAlignment', 'left');

    kontrolcu_etiketleri = { ...
        'MPC (Model Predictive Control)', ...
        'CBF (Control Barrier Functions)', ...
        '[LQR - Gelecek Faz]', ...
        '[NDI - Gelecek Faz]', ...
        'SMC (Sliding Mode Control)'};

    popup_kontrolcu = uicontrol('Parent', pnl_kontrol, 'Style', 'popupmenu', ...
                                'Units', 'normalized', 'Position', [0.22, 0.12, 0.15, 0.42], ...
                                'String', kontrolcu_etiketleri, ...
                                'FontSize', 9, 'BackgroundColor', [0.22, 0.26, 0.33], ...
                                'ForegroundColor', 'w', 'Callback', @kontrolcu_degisti_cb);

    if strcmpi(varsayilan_kontrolcu, 'cbf')
        set(popup_kontrolcu, 'Value', 2);
    elseif strcmpi(varsayilan_kontrolcu, 'smc')
        set(popup_kontrolcu, 'Value', 5);
    else
        set(popup_kontrolcu, 'Value', 1);
    end

    % 1.3 Oynatma Butonlari
    btn_oynat = uicontrol('Parent', pnl_kontrol, 'Style', 'pushbutton', ...
                          'Units', 'normalized', 'Position', [0.38, 0.15, 0.065, 0.70], ...
                          'String', '▶ Oynat', 'FontWeight', 'bold', 'FontSize', 10, ...
                          'Tag', 'btn_oynat', ...
                          'BackgroundColor', [0.15, 0.55, 0.35], 'ForegroundColor', 'w', ...
                          'Callback', @oynat_cb);

    btn_duraklat = uicontrol('Parent', pnl_kontrol, 'Style', 'pushbutton', ...
                             'Units', 'normalized', 'Position', [0.45, 0.15, 0.065, 0.70], ...
                             'String', '⏸ Duraklat', 'FontWeight', 'bold', 'FontSize', 10, ...
                             'Tag', 'btn_duraklat', ...
                             'BackgroundColor', [0.75, 0.50, 0.10], 'ForegroundColor', 'w', ...
                             'Callback', @duraklat_cb);

    btn_adim = uicontrol('Parent', pnl_kontrol, 'Style', 'pushbutton', ...
                         'Units', 'normalized', 'Position', [0.52, 0.15, 0.055, 0.70], ...
                         'String', '⏯ Adım', 'FontWeight', 'bold', 'FontSize', 9, ...
                         'Tag', 'btn_adim', ...
                         'BackgroundColor', [0.25, 0.30, 0.40], 'ForegroundColor', 'w', ...
                         'Callback', @adim_cb);

    btn_sifirla = uicontrol('Parent', pnl_kontrol, 'Style', 'pushbutton', ...
                            'Units', 'normalized', 'Position', [0.58, 0.15, 0.055, 0.70], ...
                            'String', '🔄 Sıfırla', 'FontWeight', 'bold', 'FontSize', 9, ...
                            'Tag', 'btn_sifirla', ...
                            'BackgroundColor', [0.65, 0.20, 0.20], 'ForegroundColor', 'w', ...
                            'Callback', @sifirla_cb);

    % 1.4 Oynatma Hizi Ayari (Slider ve Hiz Butonlari)
    txt_hiz = uicontrol('Parent', pnl_kontrol, 'Style', 'text', ...
                        'Units', 'normalized', 'Position', [0.65, 0.55, 0.16, 0.35], ...
                        'String', 'Oynatma Hızı: 1.00x (Gerçek Zamanlı)', 'FontWeight', 'bold', ...
                        'FontSize', 9, 'ForegroundColor', [0.4, 0.9, 1.0], ...
                        'BackgroundColor', [0.14, 0.17, 0.22], 'HorizontalAlignment', 'left');

    slider_hiz = uicontrol('Parent', pnl_kontrol, 'Style', 'slider', ...
                           'Units', 'normalized', 'Position', [0.65, 0.15, 0.16, 0.35], ...
                           'Min', 0.1, 'Max', 3.0, 'Value', 1.0, ...
                           'BackgroundColor', [0.20, 0.24, 0.30], ...
                           'Callback', @slider_hiz_cb);

    % Hiz Onayari Butonlari
    uicontrol('Parent', pnl_kontrol, 'Style', 'pushbutton', ...
              'Units', 'normalized', 'Position', [0.82, 0.15, 0.032, 0.70], ...
              'String', '0.25x', 'FontSize', 8, 'BackgroundColor', [0.20, 0.25, 0.32], ...
              'ForegroundColor', 'w', 'Callback', @(~,~) hiz_ayar_fonk(0.25));

    uicontrol('Parent', pnl_kontrol, 'Style', 'pushbutton', ...
              'Units', 'normalized', 'Position', [0.855, 0.15, 0.032, 0.70], ...
              'String', '0.5x', 'FontSize', 8, 'BackgroundColor', [0.20, 0.25, 0.32], ...
              'ForegroundColor', 'w', 'Callback', @(~,~) hiz_ayar_fonk(0.50));

    uicontrol('Parent', pnl_kontrol, 'Style', 'pushbutton', ...
              'Units', 'normalized', 'Position', [0.890, 0.15, 0.032, 0.70], ...
              'String', '1.0x', 'FontSize', 8, 'BackgroundColor', [0.20, 0.25, 0.32], ...
              'ForegroundColor', 'w', 'Callback', @(~,~) hiz_ayar_fonk(1.00));

    uicontrol('Parent', pnl_kontrol, 'Style', 'pushbutton', ...
              'Units', 'normalized', 'Position', [0.925, 0.15, 0.032, 0.70], ...
              'String', '2.0x', 'FontSize', 8, 'BackgroundColor', [0.20, 0.25, 0.32], ...
              'ForegroundColor', 'w', 'Callback', @(~,~) hiz_ayar_fonk(2.00));

    uicontrol('Parent', pnl_kontrol, 'Style', 'pushbutton', ...
              'Units', 'normalized', 'Position', [0.960, 0.15, 0.032, 0.70], ...
              'String', 'MAX', 'FontWeight', 'bold', 'FontSize', 8, ...
              'BackgroundColor', [0.45, 0.25, 0.55], 'ForegroundColor', 'w', ...
              'Callback', @(~,~) hiz_ayar_fonk(999.0));

    % =========================================================================
    % 2. DIJITAL HUD / KPI TELEMETRI KARTLARI
    % =========================================================================
    pnl_hud = uipanel('Parent', fig, ...
                      'Position', [0.01, 0.835, 0.98, 0.05], ...
                      'BackgroundColor', [0.12, 0.15, 0.19], ...
                      'BorderType', 'none');

    card_zaman = uicontrol('Parent', pnl_hud, 'Style', 'text', ...
                           'Units', 'normalized', 'Position', [0.00, 0.05, 0.20, 0.90], ...
                           'String', 'SÜRE: 0.00 s / 0.0 s (0%)', 'FontWeight', 'bold', ...
                           'FontSize', 9, 'ForegroundColor', [0.9, 0.9, 0.9], ...
                           'BackgroundColor', [0.15, 0.18, 0.24]);

    card_hiz = uicontrol('Parent', pnl_hud, 'Style', 'text', ...
                         'Units', 'normalized', 'Position', [0.205, 0.05, 0.19, 0.90], ...
                         'String', 'HIZ: 0.0 km/h', 'FontWeight', 'bold', ...
                         'FontSize', 9, 'ForegroundColor', [0.4, 0.85, 1.0], ...
                         'BackgroundColor', [0.15, 0.18, 0.24]);

    card_hata = uicontrol('Parent', pnl_hud, 'Style', 'text', ...
                          'Units', 'normalized', 'Position', [0.400, 0.05, 0.22, 0.90], ...
                          'String', 'YANAL HATA: 0.000 m (Maks: 0.000 m)', 'FontWeight', 'bold', ...
                          'FontSize', 9, 'ForegroundColor', [1.0, 0.6, 0.9], ...
                          'BackgroundColor', [0.15, 0.18, 0.24]);

    card_steer = uicontrol('Parent', pnl_hud, 'Style', 'text', ...
                           'Units', 'normalized', 'Position', [0.625, 0.05, 0.18, 0.90], ...
                           'String', 'DİREKSİYON: 0.00°', 'FontWeight', 'bold', ...
                           'FontSize', 9, 'ForegroundColor', [0.95, 0.85, 0.3], ...
                           'BackgroundColor', [0.15, 0.18, 0.24]);

    card_risk = uicontrol('Parent', pnl_hud, 'Style', 'text', ...
                          'Units', 'normalized', 'Position', [0.810, 0.05, 0.19, 0.90], ...
                          'String', 'RİSK: 0 / 100 [ GÜVENLİ ]', 'FontWeight', 'bold', ...
                          'FontSize', 9, 'ForegroundColor', [0.3, 0.95, 0.5], ...
                          'BackgroundColor', [0.15, 0.18, 0.24]);

    % =========================================================================
    % 3. GORSELLESTIRME EKSENLERI (3D CHASE CAMERA & 2D KUSBAKISI)
    % =========================================================================
    % 3.1 Sol Panel: 3D Arkadan Takip (Chase Camera)
    ax_3d = axes('Parent', fig, 'Position', [0.03, 0.33, 0.58, 0.49]);
    hold(ax_3d, 'on'); grid(ax_3d, 'on'); axis(ax_3d, 'equal');
    set(ax_3d, 'Color', [0.14, 0.16, 0.20], ...
               'XColor', [0.6, 0.65, 0.7], 'YColor', [0.6, 0.65, 0.7], 'ZColor', [0.6, 0.65, 0.7], ...
               'GridColor', [0.30, 0.35, 0.42], 'GridAlpha', 0.5);
    xlabel(ax_3d, 'X [m]', 'Color', [0.75, 0.8, 0.85]);
    ylabel(ax_3d, 'Y [m]', 'Color', [0.75, 0.8, 0.85]);
    zlabel(ax_3d, 'Z [m]', 'Color', [0.75, 0.8, 0.85]);
    title(ax_3d, '3D Arkadan Takip (Chase Camera) Gerçek Zamanlı Plot', ...
          'Color', 'w', 'FontSize', 11, 'FontWeight', 'bold');

    % 3.2 Sag Panel: 2D Kusbakisi Genel Guzergah Haritasi
    ax_2d = axes('Parent', fig, 'Position', [0.65, 0.33, 0.33, 0.49]);
    hold(ax_2d, 'on'); grid(ax_2d, 'on'); axis(ax_2d, 'equal');
    set(ax_2d, 'Color', [0.14, 0.16, 0.20], ...
               'XColor', [0.6, 0.65, 0.7], 'YColor', [0.6, 0.65, 0.7], ...
               'GridColor', [0.30, 0.35, 0.42], 'GridAlpha', 0.5);
    xlabel(ax_2d, 'X Konumu [m]', 'Color', [0.75, 0.8, 0.85], 'FontSize', 9);
    ylabel(ax_2d, 'Y Konumu [m]', 'Color', [0.75, 0.8, 0.85], 'FontSize', 9);
    title(ax_2d, '2D Kuşbakışı Güzergâh Takibi', ...
          'Color', 'w', 'FontSize', 11, 'FontWeight', 'bold');

    % =========================================================================
    % 4. CANLI TELEMETRI ZAMAN SERILERI (ALT PANEL)
    % =========================================================================
    % 4.1 Direksiyon Acisi Plotu
    ax_tel_delta = axes('Parent', fig, 'Position', [0.04, 0.06, 0.28, 0.21]);
    hold(ax_tel_delta, 'on'); grid(ax_tel_delta, 'on');
    set(ax_tel_delta, 'Color', [0.14, 0.16, 0.20], 'XColor', [0.7, 0.75, 0.8], 'YColor', [0.7, 0.75, 0.8]);
    ylabel(ax_tel_delta, '\delta [\circ]', 'Color', 'w', 'FontWeight', 'bold');
    xlabel(ax_tel_delta, 'Zaman [s]', 'Color', 'w');
    title(ax_tel_delta, 'Direksiyon Açısı Kontrolü (\delta)', 'Color', 'w', 'FontSize', 9);

    % 4.2 Yanal Hata Plotu
    ax_tel_hata = axes('Parent', fig, 'Position', [0.36, 0.06, 0.28, 0.21]);
    hold(ax_tel_hata, 'on'); grid(ax_tel_hata, 'on');
    set(ax_tel_hata, 'Color', [0.14, 0.16, 0.20], 'XColor', [0.7, 0.75, 0.8], 'YColor', [0.7, 0.75, 0.8]);
    ylabel(ax_tel_hata, 'e_y [m]', 'Color', 'w', 'FontWeight', 'bold');
    xlabel(ax_tel_hata, 'Zaman [s]', 'Color', 'w');
    title(ax_tel_hata, 'Yanal Takip Hatası (e_y)', 'Color', 'w', 'FontSize', 9);

    % 4.3 Risk Puani Plotu
    ax_tel_risk = axes('Parent', fig, 'Position', [0.68, 0.06, 0.29, 0.21]);
    hold(ax_tel_risk, 'on'); grid(ax_tel_risk, 'on');
    set(ax_tel_risk, 'Color', [0.14, 0.16, 0.20], 'XColor', [0.7, 0.75, 0.8], 'YColor', [0.7, 0.75, 0.8]);
    ylabel(ax_tel_risk, 'Risk (0-100)', 'Color', 'w', 'FontWeight', 'bold');
    xlabel(ax_tel_risk, 'Zaman [s]', 'Color', 'w');
    title(ax_tel_risk, 'Bileşik Güvenlik & Risk Puanı', 'Color', 'w', 'FontSize', 9);

    % =========================================================================
    % 5. UYGULAMA DURUM YAPISI (STATE INITIALIZATION)
    % =========================================================================
    state = struct();
    state.calisiyor        = otomatik_oynat; % Play/Pause durumu
    state.tek_adim         = false;          % Step durumu
    state.sifirla          = false;          % Reset flag
    state.sifirla_sonra_oynat = false;       % Sifirlamadan sonra oynatmaya devam et (Tekrar)
    state.kapatildi        = false;          % Figure kapatilma flag
    state.hiz_carpani      = 1.0;            % Oynatma hiz katsayisi
    state.senaryo_kodu     = varsayilan_senaryo;
    state.kontrolcu_kodu   = varsayilan_kontrolcu;
    state.adim             = 1;
    state.dt               = 0.05;
    state.toplam_adim      = 1;

    if otomatik_oynat
        set(btn_oynat, 'String', '▶ Oynatılıyor', 'BackgroundColor', [0.10, 0.70, 0.30]);
    end

    % Gorsel nesne tutuculari (Handles)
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

    % Ilk senaryoyu ve kontrolcuyu yukle
    [senaryo, kontrolcu, ego, gorseller, state] = senaryo_ve_kontrolcu_yukle( ...
        varsayilan_senaryo, varsayilan_kontrolcu, gorseller, state);

    % State'i figure icine kaydet
    setappdata(fig, 'state', state);

    % =========================================================================
    % 6. OPTIMIZE ANA SIMULASYON VE OYNATMA DONGUSU
    % =========================================================================
    while isvalid(fig) && ~state.kapatildi
        % State'i oku
        state = getappdata(fig, 'state');

        % Sifirla istegi varsa
        if state.sifirla
            state.sifirla = false;
            state.calisiyor = state.sifirla_sonra_oynat;
            state.sifirla_sonra_oynat = false;
            if state.calisiyor
                set(btn_oynat, 'String', '▶ Oynatılıyor', 'BackgroundColor', [0.10, 0.70, 0.30]);
            else
                set(btn_oynat, 'String', '▶ Oynat', 'BackgroundColor', [0.15, 0.55, 0.35]);
            end
            [senaryo, kontrolcu, ego, gorseller, state] = senaryo_ve_kontrolcu_yukle( ...
                state.senaryo_kodu, state.kontrolcu_kodu, gorseller, state);
            setappdata(fig, 'state', state);
            drawnow;
            continue;
        end

        % Oynatiliyor veya tek adim tetiklenmis ise
        if state.calisiyor || state.tek_adim
            t_step_start = tic;

            if state.tek_adim
                state.tek_adim = false;
                setappdata(fig, 'state', state);
            end

            k = state.adim;
            t = (k - 1) * state.dt;

            if k <= state.toplam_adim
                % 1. Ortak Otonom Karar & Dinamik Waypoint Ureteci
                [referans_yol_guncel, hedef_hiz_guncel, karar_bilgi] = ...
                    state.karar_planlayici.karar_ve_waypoint_uret( ...
                        state.arac, senaryo.referans_yol, senaryo.hedef_hiz, senaryo.engeller, state.surr_vehicles);

                % 2. Yanal & Boylamasina Kontrol Adimi
                if ~strcmpi(state.kontrolcu_kodu, 'cbf')
                    [delta, bilgi] = kontrolcu.kontrol_hesapla(state.arac.struct_al(), referans_yol_guncel, hedef_hiz_guncel);
                    % Boylamasina Guvenlik ve Hiz Kontrolcusu (CBF-CLF-QP)
                    engeller = [];
                    if isfield(senaryo, 'engeller'); engeller = senaryo.engeller; end
                    [a_boy, cbf_info] = state.boylamasina_cbf.kontrol_hesapla(state.arac.struct_al(), hedef_hiz_guncel, engeller, state.surr_vehicles);
                    bilgi.a_opt = a_boy;
                    bilgi.cbf_info = cbf_info;
                else
                    [delta, bilgi] = kontrolcu.kontrol_hesapla(state.arac.struct_al(), referans_yol_guncel, hedef_hiz_guncel, state.surr_vehicles);
                    if isfield(bilgi, 'a_opt')
                        a_boy = bilgi.a_opt;
                    else
                        hiz_hatasi_tmp = hedef_hiz_guncel - state.arac.vx;
                        a_boy = max(min(1.0 * hiz_hatasi_tmp, senaryo.arac.A_L), -senaryo.arac.A_L);
                    end
                end

                % 3. Boylamasina Hiz Hatasi & Risk Puani
                hiz_hatasi = hedef_hiz_guncel - state.arac.vx;
                r_lane = abs(bilgi.yanal_hata) / (senaryo.arac.LANE_WIDTH / 2);
                r_slip = abs(state.arac.ay) / (0.85 * 9.81);
                ttc_min = 10.0;
                tum_eng = [];
                if isfield(senaryo, 'engeller') && ~isempty(senaryo.engeller); tum_eng = senaryo.engeller; end
                if ~isempty(state.surr_vehicles); tum_eng = [tum_eng, state.surr_vehicles]; end
                if ~isempty(tum_eng)
                    for e_i = 1:length(tum_eng)
                        d_x = tum_eng(e_i).x - state.arac.x;
                        v_rel = state.arac.vx - tum_eng(e_i).v;
                        if d_x > 0 && abs(tum_eng(e_i).y - state.arac.y) < senaryo.arac.LANE_WIDTH/1.5 && v_rel > 0.1
                            ttc_val = d_x / v_rel;
                            if ttc_val < ttc_min; ttc_min = ttc_val; end
                        end
                    end
                end
                r_ttc = max(0, 1.0 - (ttc_min / 4.0));
                risk_puani = 100 * (0.40 * min(r_lane, 1.0) + 0.35 * min(r_slip, 1.0) + 0.25 * r_ttc);

                % Nesneyle ortusme aninda risk en yuksek seviyededir
                if ~isempty(carpisma_guncelle({}, state.arac, tum_eng)); risk_puani = 100; end
                state.carpilanlar = carpisma_guncelle(state.carpilanlar, state.arac, tum_eng);

                % Benchmark yolu sabitken serit manevrasi kararlari yolu degistirmez
                if ~state.karar_planlayici.dinamik_waypoint_uret_aktif && ismember(karar_bilgi.karar, {'SOLLAMA_SOL', 'SAGA_DONUS'})
                    karar_bilgi.aciklama = 'Yol Takibi';
                end

                % 4. Ortak Arac Modeli Uzerinden Adim Ilerletme (Plant Simulation)
                [ay_anlik, dvx, dvy, dr] = state.arac.adim_ilerlet(delta, a_boy, state.dt, bilgi.yanal_hata, hiz_hatasi, risk_puani, k);
                ego = state.arac.struct_al();

                % 5. Cevre Araclarin Hareketi (Dinamik ve Dogru Kinematik)
                if ~isempty(state.surr_vehicles)
                    for sv_i = 1:length(state.surr_vehicles)
                        psi_sv = 0.0;
                        if isfield(state.surr_vehicles(sv_i), 'psi'); psi_sv = state.surr_vehicles(sv_i).psi; end
                        state.surr_vehicles(sv_i).x = state.surr_vehicles(sv_i).x + state.surr_vehicles(sv_i).v * cos(psi_sv) * state.dt;
                        state.surr_vehicles(sv_i).y = state.surr_vehicles(sv_i).y + state.surr_vehicles(sv_i).v * sin(psi_sv) * state.dt;
                    end
                end

                % 6. Optimize Grafik Guncelleme
                gorseller = arayuz_grafik_guncelle(gorseller, ego, k, t, delta, bilgi.yanal_hata, ...
                    hiz_hatasi, risk_puani, state.surr_vehicles, senaryo, karar_bilgi, state.carpilanlar);

                % Adimi arttir
                state.adim = k + 1;
                setappdata(fig, 'state', state);

                if k >= maksimum_adim
                    break;
                end

                % 6. Hassas Oynatma Hizi Zamanlamasi (Clock Compensation)
                t_elapsed = toc(t_step_start);
                if state.hiz_carpani < 500.0 % MAX degilse
                    target_dt = state.dt / state.hiz_carpani;
                    if target_dt > t_elapsed
                        pause(target_dt - t_elapsed);
                    else
                        drawnow limitrate;
                    end
                else
                    if mod(k, 3) == 0; drawnow limitrate; end
                end
            else
                % Parkur sonuna ulasildi
                state.calisiyor = false;
                set(btn_oynat, 'String', '▶ Tekrar', 'BackgroundColor', [0.20, 0.50, 0.70]);
                setappdata(fig, 'state', state);
                drawnow;
            end
        else
            % Duraklatilmis durum: CPU tuketimini sifira indiren uyku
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
            % Parkur bitmisse bastan baslat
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
        st.senaryo_kodu = sprintf('senaryo%d', val);
        st.sifirla = true;
        setappdata(fig, 'state', st);
    end

    function kontrolcu_degisti_cb(src, ~)
        val = get(src, 'Value');
        st = getappdata(fig, 'state');
        switch val
            case 1
                st.kontrolcu_kodu = 'mpc';
                st.sifirla = true;
                setappdata(fig, 'state', st);
            case 2
                st.kontrolcu_kodu = 'cbf';
                st.sifirla = true;
                setappdata(fig, 'state', st);
            case 5
                st.kontrolcu_kodu = 'smc';
                st.sifirla = true;
                setappdata(fig, 'state', st);
            otherwise
                errordlg('Seçilen kontrolcü (LQR, NDI) gelecek fazlar için ayrılmıştır. Lütfen çalışan MPC, CBF veya SMC kontrolcüsünü seçiniz.', ...
                         'Kontrolcü Henüz Hazır Değil');
                if strcmpi(st.kontrolcu_kodu, 'cbf')
                    set(src, 'Value', 2);
                elseif strcmpi(st.kontrolcu_kodu, 'smc')
                    set(src, 'Value', 5);
                else
                    set(src, 'Value', 1);
                end
        end
    end

    function pencere_kapat_cb(src, ~)
        st = getappdata(src, 'state');
        if ~isempty(st); st.kapatildi = true; setappdata(src, 'state', st); end
        delete(src);
    end
end

% =============================================================================
% YARDIMCI FONKSIYON: SENARYO VE KONTROLCU ILKLENDIRME
% =============================================================================
function [senaryo, kontrolcu, ego, gorseller, state] = senaryo_ve_kontrolcu_yukle(s_ad, k_ad, gorseller, state)
    % Senaryo nesnesini al
    senaryo = feval(s_ad);
    state.senaryo_kodu = s_ad;
    state.kontrolcu_kodu = k_ad;
    state.surr_vehicles = senaryo.cevre_araclar;
    state.carpilanlar = {};
    state.toplam_adim = floor(senaryo.simulasyon_suresi / state.dt);
    state.adim = 1;

    % Ortak Arac Modelini Olustur
    arac = AracModel(senaryo.arac);
    arac.durum_ayarla(senaryo.ego_baslangic(1), senaryo.ego_baslangic(2), ...
                      senaryo.ego_baslangic(3), senaryo.ego_baslangic(4));
    arac.gecmis_temizle(state.toplam_adim);
    state.arac = arac;

    % Ortak Otonom Karar ve Waypoint Planlayicisini Olustur
    state.karar_planlayici = OtonomKararPlanlayici();

    ego = arac.struct_al();

    % Kontrolcuyu olustur
    if strcmpi(k_ad, 'mpc')
        mpc_ayarlar.arac_kutlesi          = senaryo.arac.M;
        mpc_ayarlar.eylemsizlik_momenti_z = senaryo.arac.IZ;
        mpc_ayarlar.on_dingil_mesafesi    = senaryo.arac.LF;
        mpc_ayarlar.arka_dingil_mesafesi  = senaryo.arac.LR;
        mpc_ayarlar.on_lastik_rijitligi   = 150000.0; % Nominal model kuru asfalt kabul edilir
        mpc_ayarlar.arka_lastik_rijitligi = 150000.0;
        mpc_ayarlar.ornekleme_zamani      = state.dt;
        mpc_ayarlar.tahmin_ufku           = 15;
        mpc_ayarlar.kontrol_ufku          = 5;
        mpc_ayarlar.durum_agirlik_matrisi_Q = diag([3.5, 0.3, 10.0, 0.8]);
        mpc_ayarlar.kontrol_agirlik_matrisi_R = 2.0;
        mpc_ayarlar.kontrol_degisim_agirlik_matrisi_R_delta = 150.0;
        mpc_ayarlar.yumusatma_katsayisi   = 0.80;
        mpc_ayarlar.maks_direksiyon_acisi = senaryo.arac.maks_direksiyon_acisi;
        mpc_ayarlar.min_direksiyon_acisi  = senaryo.arac.min_direksiyon_acisi;
        mpc_ayarlar.maks_direksiyon_hizi  = senaryo.arac.maks_direksiyon_hizi;
        kontrolcu = YanalMPC(mpc_ayarlar);
        state.boylamasina_cbf = BoylamasinaCBF(senaryo.arac);
    elseif strcmpi(k_ad, 'smc')
        % Gercek zemin rijitligi (senaryo.arac.CAF) kontrolcuye bilerek verilmez
        smc_ayarlar.arac_kutlesi          = senaryo.arac.M;
        smc_ayarlar.on_dingil_mesafesi    = senaryo.arac.LF;
        smc_ayarlar.arka_dingil_mesafesi  = senaryo.arac.LR;
        smc_ayarlar.ornekleme_zamani      = state.dt;
        smc_ayarlar.maks_direksiyon_acisi = senaryo.arac.maks_direksiyon_acisi;
        smc_ayarlar.min_direksiyon_acisi  = senaryo.arac.min_direksiyon_acisi;
        smc_ayarlar.maks_direksiyon_hizi  = senaryo.arac.maks_direksiyon_hizi;
        kontrolcu = YanalSMC(smc_ayarlar);
        state.boylamasina_cbf = BoylamasinaCBF(senaryo.arac);
    elseif strcmpi(k_ad, 'cbf')
        cbf_ayarlar.LF = senaryo.arac.LF;
        cbf_ayarlar.LR = senaryo.arac.LR;
        cbf_ayarlar.L_FC = senaryo.arac.L_FC;
        cbf_ayarlar.L_RC = senaryo.arac.L_RC;
        cbf_ayarlar.W_LC = senaryo.arac.W_LC;
        cbf_ayarlar.W_RC = senaryo.arac.W_RC;
        cbf_ayarlar.M = senaryo.arac.M;
        cbf_ayarlar.IZ = senaryo.arac.IZ;
        cbf_ayarlar.CAF = senaryo.arac.CAF;
        cbf_ayarlar.CAR = senaryo.arac.CAR;
        cbf_ayarlar.LANE_WIDTH = senaryo.arac.LANE_WIDTH;
        kontrolcu = YanalCBF(cbf_ayarlar);
        state.boylamasina_cbf = [];
    else
        error('Kontrolcu kurulumu eksik: %s', k_ad);
    end

    % Eksenleri temizle ve statik grafikleri tek seferde olustur
    gorseller = arayuz_grafik_olustur(gorseller, senaryo, ego, k_ad);
end

% =============================================================================
% YARDIMCI FONKSIYON: GRAFIK SAHNELERININ ILK KURULUMU
% =============================================================================
function gorseller = arayuz_grafik_olustur(gorseller, senaryo, ego, k_ad)
    % cla gizli (HandleVisibility off) cizimleri silmez, onceki kosunun yol ve araclari haritada kalir
    delete(allchild(gorseller.ax_3d));
    delete(allchild(gorseller.ax_2d));
    delete(allchild(gorseller.ax_tel_delta));
    delete(allchild(gorseller.ax_tel_hata));
    delete(allchild(gorseller.ax_tel_risk));

    yardimci = arac_gorsel_yardimcisi();
    gorseller.yardimci = yardimci;

    % 1. Yol ve Serit Cizgilerini Ciz (3D & 2D)
    gorseller.yol_tutucu = yardimci.yol_ciz(gorseller.ax_3d, gorseller.ax_2d, senaryo);

    % 2. 3D ve 2D Ego Yörünge Izi
    gorseller.h_3d_iz = plot3(gorseller.ax_3d, NaN, NaN, NaN, 'r-', 'LineWidth', 2.2, 'DisplayName', 'Ego Yörünge');
    gorseller.h_2d_iz = plot(gorseller.ax_2d, NaN, NaN, 'r-', 'LineWidth', 1.8, 'DisplayName', 'Ego Yörünge');
    gorseller.h_2d_ok = plot(gorseller.ax_2d, [NaN, NaN], [NaN, NaN], 'y-', 'LineWidth', 2.0, 'HandleVisibility', 'off');

    % 3. 3D & 2D Ego Arac Modeli
    gorseller.ego_model = yardimci.arac_olustur(gorseller.ax_3d, gorseller.ax_2d, [0.88, 0.12, 0.15], 'Ego Araç', true);

    % 4. 3D & 2D Statik Engeller
    gorseller.h_engeller = [];
    if isfield(senaryo, 'engeller') && ~isempty(senaryo.engeller)
        for i = 1:length(senaryo.engeller)
            gorseller.h_engeller = [gorseller.h_engeller; yardimci.engel_olustur(gorseller.ax_3d, gorseller.ax_2d, senaryo.engeller(i))];
        end
    end

    % 5. 3D & 2D Cevre Trafik Araclari
    gorseller.h_cevre_arac = [];
    if isfield(senaryo, 'cevre_araclar') && ~isempty(senaryo.cevre_araclar)
        renkler = {[0.12, 0.45, 0.85], [0.82, 0.85, 0.90], [0.85, 0.42, 0.12], ...
                   [0.25, 0.28, 0.32], [0.15, 0.65, 0.35], [0.92, 0.72, 0.10]};
        for i = 1:length(senaryo.cevre_araclar)
            c_idx = mod(i-1, length(renkler)) + 1;
            sv = senaryo.cevre_araclar(i);
            ad = sprintf('Trafik %d', i);
            if isfield(sv, 'ad') && ~isempty(sv.ad); ad = sv.ad; end
            m_sv = yardimci.arac_olustur(gorseller.ax_3d, gorseller.ax_2d, renkler{c_idx}, ad, false);
            psi_sv = 0.0;
            if isfield(sv, 'psi'); psi_sv = sv.psi; end
            yardimci.arac_guncelle(m_sv, sv.x, sv.y, psi_sv, 0.0, 0.15, sprintf('[%d] %.0f km/h', i, sv.v * 3.6));
            gorseller.h_cevre_arac = [gorseller.h_cevre_arac; m_sv];
        end
    end

    % 6. Telemetri Limit Cizgileri
    t_son = senaryo.simulasyon_suresi;
    max_d_deg = senaryo.arac.maks_direksiyon_acisi * 180 / pi;

    yline(gorseller.ax_tel_delta, max_d_deg, 'r--', 'LineWidth', 1.1);
    yline(gorseller.ax_tel_delta, -max_d_deg, 'r--', 'LineWidth', 1.1);
    yline(gorseller.ax_tel_delta, 0, 'k:', 'LineWidth', 0.8);
    gorseller.h_tel_steer = plot(gorseller.ax_tel_delta, NaN, NaN, 'y-', 'LineWidth', 1.6);
    xlim(gorseller.ax_tel_delta, [0, t_son]);
    ylim(gorseller.ax_tel_delta, [-max_d_deg * 1.15, max_d_deg * 1.15]);

    yline(gorseller.ax_tel_hata, 0, 'k:', 'LineWidth', 0.8);
    gorseller.h_tel_hata = plot(gorseller.ax_tel_hata, NaN, NaN, 'm-', 'LineWidth', 1.6);
    xlim(gorseller.ax_tel_hata, [0, t_son]);

    yline(gorseller.ax_tel_risk, 25, 'g--', 'LineWidth', 1.1);
    yline(gorseller.ax_tel_risk, 60, 'r--', 'LineWidth', 1.1);
    gorseller.h_tel_risk = plot(gorseller.ax_tel_risk, NaN, NaN, 'Color', [0.95, 0.35, 0.1], 'LineWidth', 1.6);
    xlim(gorseller.ax_tel_risk, [0, t_son]);
    ylim(gorseller.ax_tel_risk, [0, 100]);

    % Ilk kareyi ciz
    arayuz_grafik_guncelle(gorseller, ego, 1, 0.0, 0.0, 0.0, 0.0, 0.0, senaryo.cevre_araclar, senaryo);
end

% =============================================================================
% YARDIMCI FONKSIYON: HER ADIMDA OPTIMIZE GRAFIK GUNCELLENMESI
% =============================================================================
function gorseller = arayuz_grafik_guncelle(gorseller, ego, k, t, delta, ey, ev, risk, surr_vehicles, senaryo, karar_bilgi, carpilanlar)
    x0  = ego.x;
    y0  = ego.y;
    psi = ego.psi;

    yardimci = gorseller.yardimci;

    % 1. Ego Araci Guncelle (3D & 2D)
    yardimci.arac_guncelle(gorseller.ego_model, x0, y0, psi, delta, 0.15, 'Ego Araç');

    % 2. 2D Yon Oku ve Yörünge Izi
    idx_gecmis = 1:k;
    set(gorseller.h_2d_ok, 'XData', [x0, x0 + 4.0 * cos(psi)], 'YData', [y0, y0 + 4.0 * sin(psi)]);
    if isfield(ego, 'hist_x') && length(ego.hist_x) >= k
        set(gorseller.h_3d_iz, 'XData', ego.hist_x(idx_gecmis), 'YData', ego.hist_y(idx_gecmis), 'ZData', zeros(k, 1) + 0.04);
        set(gorseller.h_2d_iz, 'XData', ego.hist_x(idx_gecmis), 'YData', ego.hist_y(idx_gecmis));
    end

    % 3. Dinamik 3D Chase Kamera
    d_cam = 14.5; h_cam = 4.0; d_ahead = 22.0; h_tgt = 0.8;
    c_pos = [x0 - d_cam * cos(psi), y0 - d_cam * sin(psi), h_cam];
    c_tgt = [x0 + d_ahead * cos(psi), y0 + d_ahead * sin(psi), h_tgt];

    campos(gorseller.ax_3d, c_pos);
    camtarget(gorseller.ax_3d, c_tgt);
    camup(gorseller.ax_3d, [0, 0, 1]);
    camva(gorseller.ax_3d, 42);

    xlim(gorseller.ax_3d, [x0 - 30, x0 + 65]);
    ylim(gorseller.ax_3d, [y0 - 35, y0 + 35]);
    zlim(gorseller.ax_3d, [-0.5, 7.0]);

    xlim(gorseller.ax_2d, [x0 - 35, x0 + 75]);
    ylim(gorseller.ax_2d, [y0 - 28, y0 + 28]);

    % 4. Cevre Trafik Araclarini Guncelle (3D & 2D)
    if ~isempty(surr_vehicles) && isfield(gorseller, 'h_cevre_arac') && ~isempty(gorseller.h_cevre_arac)
        for i = 1:min(length(surr_vehicles), length(gorseller.h_cevre_arac))
            sv = surr_vehicles(i);
            psi_sv = 0.0;
            if isfield(sv, 'psi'); psi_sv = sv.psi; end
            v_sv_kmh = sv.v * 3.6;
            yardimci.arac_guncelle(gorseller.h_cevre_arac(i), sv.x, sv.y, psi_sv, 0.0, 0.15, sprintf('[%d] %.0f km/h', i, v_sv_kmh));
        end
    end

    % 5. Telemetri
    if isfield(ego, 'hist_t') && length(ego.hist_t) >= k
        t_gecmis = ego.hist_t(idx_gecmis);
        set(gorseller.h_tel_steer, 'XData', t_gecmis, 'YData', ego.hist_delta(idx_gecmis) * 180 / pi);
        set(gorseller.h_tel_hata,  'XData', t_gecmis, 'YData', ego.hist_ey(idx_gecmis));
        set(gorseller.h_tel_risk,  'XData', t_gecmis, 'YData', ego.hist_risk(idx_gecmis));
    end

    % 6. HUD Kartlari
    yuzde = (t / senaryo.simulasyon_suresi) * 100;
    set(gorseller.hud_zaman, 'String', sprintf('SÜRE: %.2f s / %.1f s (%%%.0f)', t, senaryo.simulasyon_suresi, yuzde));
    set(gorseller.hud_hiz,   'String', sprintf('HIZ: %.1f km/h (Hedef: %.1f)', ego.v * 3.6, senaryo.hedef_hiz * 3.6));

    if isfield(ego, 'hist_ey') && length(ego.hist_ey) >= k
        ey_max = max(abs(ego.hist_ey(idx_gecmis)));
    else
        ey_max = abs(ey);
    end
    set(gorseller.hud_hata,  'String', sprintf('YANAL HATA: %.3f m (Maks: %.3f m)', ey, ey_max));
    set(gorseller.hud_steer, 'String', sprintf('DİREKSİYON: %.2f° (Limit: ±%.0f°)', delta * 180 / pi, senaryo.arac.maks_direksiyon_acisi * 180 / pi));

    % Karar durumu ve Risk rozeti
    karar_metni = '';
    if nargin >= 11 && ~isempty(karar_bilgi) && isfield(karar_bilgi, 'aciklama')
        karar_metni = sprintf(' | %s', karar_bilgi.aciklama);
    end

    if nargin >= 12 && ~isempty(carpilanlar)
        % Carpisma bir kez olduysa rozet sifirlanana kadar kirmizi kalir
        set(gorseller.hud_risk, 'String', sprintf('RİSK: %.0f / 100 [ ÇARPIŞMA: %s ]', risk, strjoin(carpilanlar, ', ')), ...
            'ForegroundColor', [1.0, 0.3, 0.3]);
    elseif risk < 25.0
        set(gorseller.hud_risk, 'String', sprintf('RİSK: %.0f / 100 [ GÜVENLİ%s ]', risk, karar_metni), ...
            'ForegroundColor', [0.3, 0.95, 0.5]);
    elseif risk < 60.0
        set(gorseller.hud_risk, 'String', sprintf('RİSK: %.0f / 100 [ DİNAMİK%s ]', risk, karar_metni), ...
            'ForegroundColor', [1.0, 0.85, 0.2]);
    else
        set(gorseller.hud_risk, 'String', sprintf('RİSK: %.0f / 100 [ KRİTİK%s ]', risk, karar_metni), ...
            'ForegroundColor', [1.0, 0.3, 0.3]);
    end
end
