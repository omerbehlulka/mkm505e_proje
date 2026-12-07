function [delta_raw, mem, info] = mpc_controller(ego, ref, params, dt, mem)
% MPC_CONTROLLER YanalMPC sinifindan uyarlanmis Yanal MPC kontrolcusu.
%   [delta_raw, mem, info] = mpc_controller(ego, ref, params, dt, mem)
%
%   D:\repo\mkm505e_proje\mpc\YanalMPC.m mimarisinin mkm_cbf_deneme_main.m
%   arayuzune uyumlu, bagimsiz (self-contained) fonksiyon surumudur.
%
%   Ozellikler:
%     - 4-DOF dogrusal yanal bisiklet modeli: e = [e_y; e_y_dot; e_psi; e_psi_dot]
%     - Hiza bagli (LPV) Tustin / ZOH ayriklastirma (nominal CAF_NOM, CAR_NOM)
%     - Yogunlastirilmis (condensed) QP formulasyonu (quadprog)
%     - Toplam direksiyon acisi (DELTA_MAX) ve hizi (DELTA_RATE_MAX) kisitlari
%     - Yanal ivme konfor maliyeti (W_ay) ve yumusak konfor kisiti (|ay| <= ay_max)
%     - Egrilik ileri besleme (opsiyonel ref.kappa verildiginde)
%
%   Girdiler:
%     ego    : Arac durum struct'i (x, y, psi, vx, vy, r, v)
%     ref    : Referans filtresi struct'i (y, dy, ddy [, kappa])
%     params : Arac ve kontrol parametreleri struct'i
%     dt     : Ornekleme zamani [s]
%     mem    : Adimlar arasi kalici bellek struct'i
%
%   Ciktilar:
%     delta_raw : Ham on tekerlek direksiyon acisi komutu [rad]
%     mem       : Guncellenmis bellek struct'i
%     info      : Tani, hata vektoru ve QP cozum bilgileri

    t_start = tic;

    %% 1. Arac ve Eyleyici Parametreleri (Nominal Model)
    m  = params.M;
    Iz = params.IZ;
    lf = params.LF;
    lr = params.LR;
    L  = lf + lr;

    if isfield(params, 'CAF_NOM')
        Cf = params.CAF_NOM;
    else
        Cf = params.CAF;
    end
    if isfield(params, 'CAR_NOM')
        Cr = params.CAR_NOM;
    else
        Cr = params.CAR;
    end

    delta_max      = params.DELTA_MAX;
    delta_min      = -params.DELTA_MAX;
    delta_rate_max = params.DELTA_RATE_MAX;

    %% 2. Ayarlanmis (Tuned) MPC Hiperparametreleri
    % S1 (nominal), S2 (30 m/s), S3 (%50 tutunma kaybi) ve S4 (acil iptal)
    % senaryolarinda dusuk takip hatasi, sifir asim, islak zemin gurbuzlugu ve
    % eyleyici doyumu olmadan konforlu surus icin tune edilmistir.
    cfg.Np           = 18;
    cfg.Nc           = 5;
    cfg.Q            = diag([80.0, 1.5, 25.0, 1.5]); % [e_y, e_y_dot, e_psi, e_psi_dot]
    cfg.R            = 10.0;                         % Direksiyon acisi agirligi
    cfg.R_delta      = 150.0;                        % Direksiyon degisim hizi agirligi
    cfg.W_ay         = 0.15;                         % Tahmini yanal ivme konfor agirligi
    cfg.ay_max       = 4.0;                          % Yumusak yanal ivme siniri [m/s^2]
    cfg.rho_ay_slack = 1.0e3;                        % Yumusak kisit gevseklik (slack) cezasi
    cfg.alpha_smooth = 1.0;                          % Ek gecikme filtresi (QP zaten hizi sinirlar)
    cfg.disc_method  = 'zoh';                        % 'zoh' (tam ayriklastirma) veya 'tustin'

    % Opsiyonel disaridan hiperparametre degistirme destegi
    if isfield(mem, 'mpc_cfg') && isstruct(mem.mpc_cfg)
        fnames = fieldnames(mem.mpc_cfg);
        for k = 1:numel(fnames)
            cfg.(fnames{k}) = mem.mpc_cfg.(fnames{k});
        end
    end

    %% 3. Kalici Bellek ve QP Cozucu Ayarlari
    if ~isfield(mem, 'mpc_initialized') || ~mem.mpc_initialized
        mem.mpc_initialized = true;
        mem.mpc_prev_delta  = 0.0;
        mem.mpc_qp_options  = optimoptions('quadprog', ...
            'Display', 'off', ...
            'Algorithm', 'interior-point-convex', ...
            'MaxIterations', 200);
    end

    if isfield(mem, 'delta_applied_prev')
        u_applied_prev = mem.delta_applied_prev;
    else
        u_applied_prev = mem.mpc_prev_delta;
    end

    %% 4. Arac Durumu ve Referans Geometrisi (Frenet Cercevesi)
    vx_safe = max(ego.vx, 0.5);

    y_ref = ref.y;
    if isfield(ref, 'dy')
        dy_ref = ref.dy;
    else
        dy_ref = 0.0;
    end
    if isfield(ref, 'ddy')
        ddy_ref = ref.ddy;
    else
        ddy_ref = 0.0;
    end

    % Referans yonelim ve savrulma hizi (d/dt atan2(dy_ref, vx_safe))
    psi_ref = atan2(dy_ref, vx_safe);
    if isfield(ref, 'kappa') && isfinite(ref.kappa)
        kappa_ref = ref.kappa;
        r_ref     = vx_safe * kappa_ref;
    else
        kappa_ref = 0.0;
        r_ref     = ddy_ref / (vx_safe * (1.0 + (dy_ref / vx_safe)^2));
    end

    %% 5. Hata Vektoru: e = [e_y; e_y_dot; e_psi; e_psi_dot]
    e_y       = (ego.y - y_ref) * cos(psi_ref);
    e_psi     = wrap_angle(ego.psi - psi_ref);
    e_y_dot   = ego.vy * cos(e_psi) + vx_safe * sin(e_psi);
    e_psi_dot = ego.r - r_ref;
    e_vec     = [e_y; e_y_dot; e_psi; e_psi_dot];

    %% 6. Hiza Bagli Surekli ve Ayrik Durum-Uzay Modeli
    [Ac, Bc] = build_continuous_model(vx_safe, m, Iz, lf, lr, Cf, Cr);
    [Ad, Bd] = discretize_model(Ac, Bc, dt, cfg.disc_method);

    %% 7. Yol Egriligi Ileri Besleme Acisi (Feedforward)
    delta_ff = compute_feedforward(kappa_ref, vx_safe, m, lf, lr, L, Cf, Cr);

    %% 8. Yogunlastirilmis (Condensed) QP Kurulumu ve Cozumu
    % Toplam direksiyon u_total = u_fb + delta_ff icin efektif onceki geri besleme:
    u_fb_prev_eff = u_applied_prev - delta_ff;

    % Dogrusal yanal ivme cikti modeli: ay(k) = C_ay * e(k) + D_ay * u_fb(k) + ay_ff
    C_ay  = Ac(2, :);
    D_ay  = Bc(2, 1);
    ay_ff = (vx_safe^2) * kappa_ref;

    [H, f, A_ineq, b_ineq, lb, ub] = build_condensed_qp( ...
        Ad, Bd, e_vec, delta_ff, u_fb_prev_eff, ...
        cfg.Np, cfg.Nc, cfg.Q, cfg.R, cfg.R_delta, ...
        delta_min, delta_max, delta_rate_max, dt, ...
        C_ay, D_ay, ay_ff, cfg.W_ay, cfg.ay_max, cfg.rho_ay_slack);

    n_var = size(H, 1);
    u0 = zeros(n_var, 1);
    u0(1:cfg.Nc) = u_fb_prev_eff;
    u0 = max(min(u0, ub), lb);

    [U_opt, ~, exitflag] = quadprog(H, f, A_ineq, b_ineq, [], [], lb, ub, u0, mem.mpc_qp_options);

    if exitflag > 0 && ~isempty(U_opt) && isfinite(U_opt(1))
        delta_fb = U_opt(1);
        qp_ok    = true;
    else
        % Emniyetli geri cekilme (fallback): onceki uygulanan aciyi koru
        delta_fb = u_applied_prev - delta_ff;
        qp_ok    = false;
    end

    %% 9. Geri Besleme + Ileri Besleme ve Bellek Guncelleme
    delta_unfiltered = delta_fb + delta_ff;
    delta_raw = cfg.alpha_smooth * delta_unfiltered + (1.0 - cfg.alpha_smooth) * u_applied_prev;
    mem.mpc_prev_delta = delta_raw;

    %% 10. Tani Ciktisi
    info = struct();
    info.delta_fb     = delta_fb;
    info.delta_ff     = delta_ff;
    info.delta_raw    = delta_raw;
    info.e            = e_vec;
    info.e_y          = e_y;
    info.e_psi        = e_psi;
    info.psi_ref      = psi_ref;
    info.kappa_ref    = kappa_ref;
    info.ay_pred      = C_ay * e_vec + D_ay * delta_fb + ay_ff;
    info.exitflag     = exitflag;
    info.qp_ok        = qp_ok;
    info.Q            = cfg.Q;
    info.R            = cfg.R;
    info.R_delta      = cfg.R_delta;
    info.W_ay         = cfg.W_ay;
    info.ay_max       = cfg.ay_max;
    info.Np           = cfg.Np;
    info.Nc           = cfg.Nc;
    info.Vx_design    = vx_safe;
    info.solve_ms     = 1000 * toc(t_start);
end

%% =========================================================================
% YEREL YARDIMCI FONKSIYONLAR (YanalMPC.m tabanli)
% =========================================================================

function [Ac, Bc] = build_continuous_model(vx, m, Iz, lf, lr, Cf, Cr)
    % Durumlar: e = [e_y, e_y_dot, e_psi, e_psi_dot]'
    Ac = zeros(4, 4);
    Ac(1, 2) = 1.0;
    Ac(2, 2) = -(Cf + Cr) / (m * vx);
    Ac(2, 3) =  (Cf + Cr) / m;
    Ac(2, 4) = -(lf * Cf - lr * Cr) / (m * vx);
    Ac(3, 4) = 1.0;
    Ac(4, 2) = -(lf * Cf - lr * Cr) / (Iz * vx);
    Ac(4, 3) =  (lf * Cf - lr * Cr) / Iz;
    Ac(4, 4) = -(lf^2 * Cf + lr^2 * Cr) / (Iz * vx);

    Bc = zeros(4, 1);
    Bc(2, 1) = Cf / m;
    Bc(4, 1) = lf * Cf / Iz;
end

function [Ad, Bd] = discretize_model(Ac, Bc, Ts, method)
    n = size(Ac, 1);
    I = eye(n);
    if strcmpi(method, 'tustin')
        lhs = I - 0.5 * Ts * Ac;
        Ad  = lhs \ (I + 0.5 * Ts * Ac);
        Bd  = lhs \ (Bc * Ts);
    else
        E  = expm([Ac, Bc; zeros(1, n + 1)] * Ts);
        Ad = E(1:n, 1:n);
        Bd = E(1:n, n + 1);
    end
end

function delta_ff = compute_feedforward(kappa, vx, m, lf, lr, L, Cf, Cr)
    if abs(kappa) < 1e-6
        delta_ff = 0.0;
        return;
    end
    Kv = (m / L) * (lr / Cf - lf / Cr);
    delta_ff = wrap_angle(atan(L * kappa + Kv * (vx^2) * kappa));
end

function [H, f, A_ineq, b_ineq, lb, ub] = build_condensed_qp( ...
    Ad, Bd, e0, delta_ff, u_prev, Np, Nc, Q, R, R_delta, ...
    delta_min, delta_max, delta_rate_max, Ts, ...
    C_ay, D_ay, ay_ff, W_ay, ay_max, rho_slack)

    nx = size(Ad, 1);
    nu = size(Bd, 2);

    % 1. Tahmin matrisleri: X = M * e0 + K * U
    M = zeros(nx * Np, nx);
    A_pow = cell(Np + 1, 1);
    A_pow{1} = eye(nx);
    for i = 1:Np
        A_pow{i + 1} = A_pow{i} * Ad;
        M((i-1)*nx + 1 : i*nx, :) = A_pow{i + 1};
    end

    K = zeros(nx * Np, nu * Nc);
    for i = 1:Np
        for j = 1:Nc
            if i >= j
                if j < Nc
                    K((i-1)*nx + 1 : i*nx, (j-1)*nu + 1 : j*nu) = A_pow{i - j + 1} * Bd;
                else
                    sum_b = zeros(nx, nu);
                    for m_idx = 0:(i - Nc)
                        sum_b = sum_b + A_pow{m_idx + 1} * Bd;
                    end
                    K((i-1)*nx + 1 : i*nx, (j-1)*nu + 1 : j*nu) = sum_b;
                end
            end
        end
    end

    % 2. Blok agirlik matrisleri
    Q_bar       = kron(eye(Np), Q);
    R_bar       = kron(eye(Nc), R);
    R_delta_bar = kron(eye(Nc), R_delta);

    % 3. Fark matrisi D: Delta_U = D * U - E * u_prev
    D = eye(Nc);
    for i = 2:Nc
        D(i, i - 1) = -1.0;
    end
    E = zeros(Nc, 1);
    E(1, 1) = 1.0;

    % 4. Tahmini yanal ivme matrisi: AY = M_ay * e0 + K_ay * U + ay_ff
    need_ay = (W_ay > 0) || isfinite(ay_max);
    if need_ay
        M_ay = zeros(Np, nx);
        K_ay = zeros(Np, Nc);
        M_ay(1, :) = C_ay;
        K_ay(1, 1) = D_ay;
        for i = 2:Np
            M_ay(i, :) = C_ay * M((i-2)*nx + 1 : (i-1)*nx, :);
            K_ay(i, :) = C_ay * K((i-2)*nx + 1 : (i-1)*nx, :);
            u_col = min(i, Nc);
            K_ay(i, u_col) = K_ay(i, u_col) + D_ay;
        end
        ay_free = M_ay * e0 + ay_ff;
    end

    % 5. Kuadratik maliyet: J = 0.5 * U' * H * U + f' * U
    H_u = 2.0 * (K' * Q_bar * K + R_bar + D' * R_delta_bar * D);
    f_u = 2.0 * (K' * Q_bar * M * e0 - D' * R_delta_bar * E * u_prev);
    if W_ay > 0
        H_u = H_u + 2.0 * W_ay * (K_ay' * K_ay);
        f_u = f_u + 2.0 * W_ay * (K_ay' * ay_free);
    end
    H_u = 0.5 * (H_u + H_u');

    % 6. Toplam direksiyon acisi ve acisal hiz kisitlari
    lb_u = (delta_min - delta_ff) * ones(Nc, 1);
    ub_u = (delta_max - delta_ff) * ones(Nc, 1);

    du_max =  delta_rate_max * Ts;
    du_min = -delta_rate_max * Ts;
    A_rate = [D; -D];
    b_rate = [ du_max * ones(Nc, 1) + E * u_prev; ...
              -du_min * ones(Nc, 1) - E * u_prev];

    % 7. Yumusak yanal ivme konfor kisiti: |ay(k)| <= ay_max + eps_ay
    if isfinite(ay_max)
        H  = blkdiag(H_u, 2.0 * rho_slack);
        f  = [f_u; 0.0];
        lb = [lb_u; 0.0];
        ub = [ub_u; inf];
        A_ay = [ K_ay, -ones(Np, 1); ...
                -K_ay, -ones(Np, 1)];
        b_ay = [ ay_max - ay_free; ...
                 ay_max + ay_free];
        A_ineq = [A_rate, zeros(size(A_rate, 1), 1); A_ay];
        b_ineq = [b_rate; b_ay];
    else
        H      = H_u;
        f      = f_u;
        lb     = lb_u;
        ub     = ub_u;
        A_ineq = A_rate;
        b_ineq = b_rate;
    end
end

function norm_angle = wrap_angle(angle)
    norm_angle = mod(angle + pi, 2*pi) - pi;
    if norm_angle <= -pi
        norm_angle = norm_angle + 2*pi;
    end
end
