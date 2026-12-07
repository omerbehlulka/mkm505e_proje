function [delta_raw, mem, info] = ndi_controller(ego, ref, params, dt, mem)
% NDI_CONTROLLER Nonlinear Dynamic Inversion (NDI) lateral lane-keeping controller
% Rapor (MKM 505E Slayt 9-12) ile uyumlu cebirsel dinamik tersinme kontrolcusu.

    %% 1. Vehicle Parameters (Nominal model - S3 yagmur testi uyumlu)
    V  = max(ego.vx, 0.5);

    Cf = params.CAF_NOM;
    Cr = params.CAR_NOM;

    m  = params.M;
    lf = params.LF;
    lr = params.LR;

    %% 2. Virtual Control Gains (Kritik Sonumlu Kutup Atama - Slayt 10)
    wn    = 1.5;            % Dogal frekans (rad/s)
    zeta  = 1.0;            % Kritik sonum orani (overshoot = 0)

    Kp    = wn^2;           % 2.25 (Yanal konum hatasi kazanci)
    Kd    = 2 * zeta * wn;  % 3.00 (Yanal hiz hatasi kazanci)
    K_psi = 6.0;            % Yonelim acisi kazanci
    K_r   = 1.5;            % Savrulma hizi (yaw rate) sonumleme kazanci

    %% 3. Global Lateral Velocity & Reference Feedforward
    ydot    = ego.vx * sin(ego.psi) + ego.vy * cos(ego.psi);
    psi_ref = atan(ref.dy / V);
    r_ref   = ref.ddy / (V * (1 + (ref.dy / V)^2));

    e_y   = ego.y - ref.y;
    e_dy  = ydot - ref.dy;
    e_psi = ego.psi - psi_ref;
    e_r   = ego.r - r_ref;

    %% 4. Virtual Control Law (Desired Lateral Acceleration: ay_des = nu)
    nu = ref.ddy - Kp * e_y - Kd * e_dy - K_psi * e_psi - K_r * e_r;

    %% 5. Nonlinear Dynamic Inversion (Arctan lastik kayma dinamikleri korunur)
    % Arka lastik yanal kuvvet kestirimi
    alpha_r_est = -atan((ego.vy - lr * ego.r) / V);
    Fyr_est     = Cr * alpha_r_est;

    % Gerekli on lastik yanal kuvveti (Newton 2. Yasasi tersinmesi)
    Fyf_req = m * nu - Fyr_est;

    % On tekerlek direksiyon acisinin cebirsel cekilmesi (ham radyan cikti)
    alpha_f_comp = atan((ego.vy + lf * ego.r) / V);
    delta_raw    = (Fyf_req / Cf) + alpha_f_comp;

    %% 6. Memory & Diagnostic Outputs
    mem.last_delta_raw = delta_raw;

    info.nu           = nu;
    info.Fyf_req      = Fyf_req;
    info.Fyr_est      = Fyr_est;
    info.alpha_f_comp = alpha_f_comp;
    info.alpha_r_est  = alpha_r_est;
    info.e            = [e_y; e_dy; e_psi; e_r];
    info.gains        = [Kp, Kd, K_psi, K_r];
    info.Vx_design    = V;

end