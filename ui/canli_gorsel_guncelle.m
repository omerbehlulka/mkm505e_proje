function gorsel = canli_gorsel_guncelle(gorsel, ego, t, delta, yanal_hata, hiz_hatasi, risk_puani, surr_vehicles, params, kamera_takip)
% CANLI_GORSEL_GUNCELLE 3D Chase Camera, 2D yol gorunumu ve telemetri panellerini gunceller.
%
% Parametreler:
%   gorsel        : canli_gorsel_baslat tarafindan olusturulan grafik tutuculari
%   ego           : Arac anlik durumu (AracModel ya da struct)
%   t             : Guncel zaman [s]
%   delta         : Guncel direksiyon acisi [rad]
%   yanal_hata    : Guncel yanal sapma [m]
%   hiz_hatasi    : Guncel boylamasina hiz hatasi [m/s]
%   risk_puani    : Bilesik risk skoru (0 - 100)
%   surr_vehicles : Cevre arac dizisi (varsa)
%   params        : Arac ve yol parametreleri
%   kamera_takip  : 3D chase ve 2D kamera takip acik/kapali (varsayilan true)
%
% MKM 505E - Gelismis Kontrol Yontemleri (Donem Projesi)

    if nargin < 10 || isempty(kamera_takip)
        kamera_takip = true;
    end

    x0  = ego.x;
    y0  = ego.y;
    psi = ego.psi;
    v_kmh = ego.v * 3.6;

    yardimci = arac_gorsel_yardimcisi();

    % =====================================================================
    % 1. EGO ARACIN 3D VE 2D GORSELLERININ GUNCELLENMESI
    % =====================================================================
    if isfield(gorsel, 'ego_model') && ~isempty(gorsel.ego_model)
        yardimci.arac_guncelle(gorsel.ego_model, x0, y0, psi, delta, 0.15, 'Ego Araç');
    end

    % 1.2 2D Yon Oku
    set(gorsel.h_2d_ok, 'XData', [x0, x0 + 4.0 * cos(psi)], ...
                        'YData', [y0, y0 + 4.0 * sin(psi)]);

    % 1.3 3D ve 2D Yörünge Izi
    if isfield(ego, 'hist_x') && ~isempty(ego.hist_x)
        % Bos olmayanlari filtrele
        gecerli_idx = find(ego.hist_t > 0 | (ego.hist_x ~= 0 & ego.hist_y ~= 0));
        if isempty(gecerli_idx); gecerli_idx = 1; end
        hx = ego.hist_x(gecerli_idx);
        hy = ego.hist_y(gecerli_idx);

        set(gorsel.h_3d_iz, 'XData', hx, 'YData', hy, 'ZData', zeros(size(hx)) + 0.04);
        set(gorsel.h_2d_iz, 'XData', hx, 'YData', hy);
    end

    % =====================================================================
    % 2. 3D CHASE CAMERA DINAMIKLERI
    % =====================================================================
    if kamera_takip
        d_cam   = 14.5; % Kamera arkasindaki mesafe [m]
        h_cam   = 4.0;  % Kamera yuksekligi [m]
        d_ahead = 22.0; % Ileri bakis hedef mesafesi [m]
        h_tgt   = 0.8;  % Hedef yuksekligi [m]

        c_pos = [x0 - d_cam * cos(psi), y0 - d_cam * sin(psi), h_cam];
        c_tgt = [x0 + d_ahead * cos(psi), y0 + d_ahead * sin(psi), h_tgt];

        campos(gorsel.ax_3d, c_pos);
        camtarget(gorsel.ax_3d, c_tgt);
        camup(gorsel.ax_3d, [0, 0, 1]);
        camva(gorsel.ax_3d, 42);

        xlim(gorsel.ax_3d, [x0 - 30, x0 + 65]);
        ylim(gorsel.ax_3d, [y0 - 35, y0 + 35]);
        zlim(gorsel.ax_3d, [-0.5, 7.0]);

        % 2D Kamera Takibi
        xlim(gorsel.ax_2d, [x0 - 35, x0 + 75]);
        ylim(gorsel.ax_2d, [y0 - 28, y0 + 28]);
    end

    % 3D HUD Basligi
    title(gorsel.ax_3d, ...
          sprintf('3D Chase Camera | t: %.2f s | Hız: %.1f km/h | e_y: %.3f m | \\delta: %.2f\\circ | Risk: %.0f/100', ...
          t, v_kmh, yanal_hata, delta * 180 / pi, risk_puani), ...
          'Color', 'w', 'FontSize', 11, 'FontWeight', 'bold');

    % =====================================================================
    % 3. CEVRE ARACLARIN (TRAFIK) 3D VE 2D GUNCELLENMESI
    % =====================================================================
    if nargin >= 8 && ~isempty(surr_vehicles) && isfield(gorsel, 'h_cevre_arac') && ~isempty(gorsel.h_cevre_arac)
        sv_sayisi = min(length(surr_vehicles), length(gorsel.h_cevre_arac));
        for i = 1:sv_sayisi
            sv = surr_vehicles(i);
            psi_sv = 0.0;
            if isfield(sv, 'psi'); psi_sv = sv.psi; end
            v_sv_kmh = sv.v * 3.6;
            etiket = sprintf('[%d] %.0f km/h', i, v_sv_kmh);
            yardimci.arac_guncelle(gorsel.h_cevre_arac(i), sv.x, sv.y, psi_sv, 0.0, 0.15, etiket);
        end
    end

    % =====================================================================
    % 4. TELEMETRI GRAFIKLERININ GUNCELLENMESI
    % =====================================================================
    if isfield(ego, 'hist_t') && ~isempty(ego.hist_t)
        gecerli_idx = find(ego.hist_t > 0 | ego.hist_vx > 0);
        if isempty(gecerli_idx); gecerli_idx = 1; end

        set(gorsel.h_steer,    'XData', ego.hist_t(gecerli_idx), 'YData', ego.hist_delta(gecerli_idx) * 180 / pi);
        set(gorsel.h_hata,     'XData', ego.hist_t(gecerli_idx), 'YData', ego.hist_ey(gecerli_idx));
        set(gorsel.h_hiz_hata, 'XData', ego.hist_t(gecerli_idx), 'YData', ego.hist_ev(gecerli_idx));
        set(gorsel.h_risk,     'XData', ego.hist_t(gecerli_idx), 'YData', ego.hist_risk(gecerli_idx));
    end

    drawnow limitrate;
end
