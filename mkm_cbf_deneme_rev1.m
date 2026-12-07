function mkm_cbf_deneme()
% AUTONOMOUS LANE CHANGE: DECOUPLED FSM + 2-VAR CBF-CLF-QP + 4-DOF DYNAMIC PLANT
% MKM 505E Proposal Referansli Coklu Sollama ve Guvenlik Senaryosu

% =====================================================================
% 1. KONTROL VE ARAC PARAMETRELERI
% =====================================================================
params.LF   = 1.11;             % Agirlik merkezinden on dingile uzaklik (m)
params.LR   = 1.74;             % Agirlik merkezinden arka dingile uzaklik (m)
params.L_FC = 2.15;             % Aracin fiziksel on uzunlugu (m)
params.L_RC = 2.77;             % Aracin fiziksel arka uzunlugu (m)
params.W_LC = 0.93;             % Aracin sol yarim genisligi (m)
params.W_RC = 0.93;             % Aracin sag yarim genisligi (m)

% 4-DOF Dinamik Bisiklet Modeli Parametreleri
params.M   = 1650;              % Arac kutlesi (kg)
params.IZ  = 3234;              % Savrulma eylemsizlik momenti (kg*m^2)
params.CAF = 150000;            % On lastik kose donus direngenligi (N/rad)
params.CAR = 150000;            % Arka lastik kose donus direngenligi (N/rad)

% Fiziksel Eyleyici ve Guvenlik Sinirlari
params.EPSILON        = 0.5;            % CBF guvenlik faktoru
params.A_L            = 0.3 * 9.81;     % Maksimum boylamsal ivme/frenleme (m/s^2)
params.DELTA_MAX      = 15 * pi / 180;  % Maksimum on tekerlek direksiyon acisi (rad)
params.DELTA_RATE_MAX = 25 * pi / 180;  % Maksimum direksiyon acisal hizi (rad/s)

% Ortak Referans Yumusatma Filtresi Parametreleri (Kritik Sonumlu 2. Derece)
params.REF_OMEGA = 1.1;         % Dogal frekans (rad/s) -> ~4.5 s yumusak gecis
params.REF_ZETA  = 1.0;         % Sonum orani (sifir asim / critically damped)

% Boylamsal CLF ve CBF Parametreleri (2 Degiskenli QP: u_QP = [a; delta_v])
params.ALPHA_V  = 1.7;
params.GAMMA_FC = 1.0;
params.GAMMA_FT = 1.0;
params.GAMMA_BT = 1.0;
params.P_V      = 0.1;

params.LANE_WIDTH = 3.0;        % Serit genisligi (m)

% =====================================================================
% 2. SIMULASYON KURULUMU (COKLU SOLLAMA SENARYOSU)
% =====================================================================
rng(42);
dt       = 0.05;                % Kontrol dongusu ornekleme zamani (20 Hz)
sim_time = 40.0;                % Toplam simulasyon suresi (s)
steps    = floor(sim_time / dt);

% Baslangic: Arac EN SAG SERITTE (y = -3.0 m) baslar
current_lane_y = -params.LANE_WIDTH;

% Ego Arac, Kontrolcu ve Referans Filtresi Baslatma
ego        = create_ego(0, current_lane_y, 0, 14.0);
controller = create_controller(current_lane_y, 22.0, ego.v);
ref        = create_ref_filter(current_lane_y);
delta_prev = 0.0;

% Cevre Araclarin Baslatilmasi (L -> CBF Fren & Bekleme -> L -> Yuksek Hizli R)
% --- SAG SERIT (y = -3.0) ---
surr_vehicles(1) = create_surr(45,  -params.LANE_WIDTH, 11.0); % Ilk sollamayi tetikler
surr_vehicles(2) = create_surr(260, -params.LANE_WIDTH, 13.0);

% --- ORTA SERIT (y = 0.0) ---
surr_vehicles(3) = create_surr(-35, 0.0, 15.0);                % Arkadan gelen arac (bt)
surr_vehicles(4) = create_surr(140, 0.0, 13.5);                % 2. sollamayi & CBF frenini tetikler

% --- SOL SERIT (y = 3.0) ---
surr_vehicles(5) = create_surr(-45, params.LANE_WIDTH, 22.0);  % t~15s'de yanimizdan hizla gecer (e=0 testi)
surr_vehicles(6) = create_surr(380, params.LANE_WIDTH, 22.0);  % Sol seritte hizli arac

fprintf('Simulasyon basliyor... (Coklu Sollama: L -> CBF Fren -> L -> R)\n');

% =====================================================================
% 3. ANA SIMULASYON DONGUSU
% =====================================================================
for step = 1:steps
    t = step * dt;

    % 0. Ust Seviye Otoyol Sollama Karari (Hiz kiysalamali & Cooldown korumali)
    controller.cmd = decide_lane_command(ego, controller, surr_vehicles, t, params);

    % 1. Ust Katman (FSM) ve Boylamsal Guvenlik (2-Degiskenli CBF-CLF-QP)
    [a_opt, target_y, controller] = controller_step(controller, ego, surr_vehicles, t, params);

    % 2. Ortak Referans Yumusatma Filtresi (Step jump etkisini kaldirir)
    ref = update_ref_filter(ref, target_y, dt, params);

    % 3. Yanal Katman (Ileride buraya switch-case ile NDI / LQR / MPC / SMC gelecek)
    delta_opt  = temp_lateral_controller(ego, ref, delta_prev, dt, params);
    delta_prev = delta_opt;

    % 4. Ortak Dinamik Plant Guncellemesi (10 Alt-Adimli RK4 Integrasyonu)
    ego = update_ego(ego, a_opt, delta_opt, ref.y, dt, params, controller.fsm_state);

    % 5. Cevre Araclarin Guncellenmesi (Ego arac farkindaligi dahil)
    surr_vehicles = update_all_surr(surr_vehicles, ego, dt, params);
end

fprintf('Simulasyon tamamlandi. Grafikler ciziliyor...\n');
plot_results(ego, surr_vehicles, dt, params);

fprintf('Animasyon baslatiliyor ve video kaydediliyor...\n');
animate_results(ego, surr_vehicles, dt, params);


end

% =========================================================================
% UST SEVIYE OTOYOL SOLLAMA KARAR MANTIGI (BEHAVIORAL PLANNER)
% =========================================================================

function cmd = decide_lane_command(ego, ctrl, surr_vehicles, t, params)
% Yalnizca ACC durumundayken ve son serit degisiminden en az 2.5 s gectiyse karar ver
cooldown_sec = 2.5;
if ~strcmp(ctrl.fsm_state, 'ACC') || (t - ctrl.last_lc_time) < cooldown_sec
cmd = 0;
return;
end

curr_y          = ctrl.current_lane_y;
lookahead_block = 55.0;  % Onde yavas arac algilama mesafesi (m)
clear_front     = 75.0;  % Sag seride donmek icin on bosluk (m)
clear_rear      = 30.0;  % Sag seride donmek icin arka bosluk (m)

% Mevcut seritteki en yakin on aracin hizini bul
[curr_front_dx, curr_front_v] = get_lane_lead_info(ego, surr_vehicles, curr_y, params);
blocked_ahead = (curr_front_dx < lookahead_block) && (curr_front_v < ctrl.speed_limit - 1.5);

if blocked_ahead
    % Sol serit varsa ve mevcut seritten gercekten daha hizli/aciksa sola gec (L)
    if curr_y < params.LANE_WIDTH - 0.1
        left_y = curr_y + params.LANE_WIDTH;
        [left_dx, left_v] = get_lane_lead_info(ego, surr_vehicles, left_y, params);
        if left_dx > lookahead_block || left_v > (curr_front_v + 2.0)
            cmd = 1;
            return;
        end
    end

    % Sola gecemiyorsak, sag serit mevcut seritten belirgin sekilde daha hizliysa saga gec (R)
    if curr_y > -params.LANE_WIDTH + 0.1
        right_y = curr_y - params.LANE_WIDTH;
        [right_dx, right_v] = get_lane_lead_info(ego, surr_vehicles, right_y, params);
        if right_dx > lookahead_block || right_v > (curr_front_v + 2.0)
            cmd = -1;
            return;
        end
    end
    cmd = 0;

elseif curr_y > 0.1
    % En sol seritteyiz (y = +3.0) ve onumuz acik -> Orta serit tamamen musaitse saga don (R)
    right_y     = curr_y - params.LANE_WIDTH;
    right_clear = true;
    for i = 1:length(surr_vehicles)
        v = surr_vehicles(i);
        if abs(v.y - right_y) < params.LANE_WIDTH / 2
            dx = v.x - ego.x;
            if (dx >= 0 && dx < clear_front) || (dx < 0 && -dx < clear_rear)
                right_clear = false;
                break;
            end
        end
    end

    if right_clear
        cmd = -1;
    else
        cmd = 0;
    end
else
    cmd = 0;
end


end

function [min_dx, lead_v] = get_lane_lead_info(ego, surr_vehicles, lane_y, params)
min_dx = inf;
lead_v = inf;
for i = 1:length(surr_vehicles)
v = surr_vehicles(i);
if abs(v.y - lane_y) < params.LANE_WIDTH / 2
dx = v.x - ego.x;
if dx > 0 && dx < min_dx
min_dx = dx;
lead_v = v.v;
end
end
end
end

% =========================================================================
% EGO ARAC VE 4-DOF DINAMIK BISIKLET MODELI (ALT-ADIMLI RK4)
% =========================================================================

function ego = create_ego(x, y, psi, v)
ego.x   = x;
ego.y   = y;
ego.psi = psi;
ego.vx  = v;
ego.vy  = 0.0;
ego.r   = 0.0;
ego.v   = v;

% Kayit dizileri
ego.hist_x     = []; ego.hist_y     = []; ego.hist_psi   = [];
ego.hist_v     = []; ego.hist_a     = []; ego.hist_delta = [];
ego.hist_vx    = []; ego.hist_vy    = []; ego.hist_r     = [];
ego.hist_ay    = []; ego.hist_yref  = [];
ego.hist_state = {};


end

function ego = update_ego(ego, a, delta, y_ref, dt, params, fsm_state)
% Fiziksel direksiyon acisi doyumu (Actuator Saturation)
delta = max(min(delta, params.DELTA_MAX), -params.DELTA_MAX);

% Anlik yanal ivme hesabi (kayit ve konfor analizi icin)
vx_safe = max(ego.vx, 0.5);
alpha_f = delta - atan((ego.vy + params.LF * ego.r) / vx_safe);
alpha_r = -atan((ego.vy - params.LR * ego.r) / vx_safe);
Fyf     = params.CAF * alpha_f;
Fyr     = params.CAR * alpha_r;
ay_now  = (Fyf * cos(delta) + Fyr) / params.M;

% Tarihce kaydi
ego.hist_x(end+1)     = ego.x;
ego.hist_y(end+1)     = ego.y;
ego.hist_psi(end+1)   = ego.psi;
ego.hist_v(end+1)     = ego.v;
ego.hist_a(end+1)     = a;
ego.hist_delta(end+1) = delta;
ego.hist_vx(end+1)    = ego.vx;
ego.hist_vy(end+1)    = ego.vy;
ego.hist_r(end+1)     = ego.r;
ego.hist_ay(end+1)    = ay_now;
ego.hist_yref(end+1)  = y_ref;
ego.hist_state{end+1} = fsm_state;

% Alt-adimli 4. Derece Runge-Kutta (RK4) Integrasyonu
n_sub  = 10;
dt_sub = dt / n_sub;
state  = [ego.x; ego.y; ego.psi; ego.vx; ego.vy; ego.r];

for k = 1:n_sub
    k1 = vehicle_dynamics(state,                     a, delta, params);
    k2 = vehicle_dynamics(state + 0.5 * dt_sub * k1, a, delta, params);
    k3 = vehicle_dynamics(state + 0.5 * dt_sub * k2, a, delta, params);
    k4 = vehicle_dynamics(state +       dt_sub * k3, a, delta, params);

    state    = state + (dt_sub / 6.0) * (k1 + 2*k2 + 2*k3 + k4);
    state(4) = max(state(4), 0.0); % Geri gitmeyi engelle (vx >= 0)
end

ego.x   = state(1);
ego.y   = state(2);
ego.psi = state(3);
ego.vx  = state(4);
ego.vy  = state(5);
ego.r   = state(6);
ego.v   = sqrt(ego.vx^2 + ego.vy^2);


end

function dstate = vehicle_dynamics(state, a, delta, params)
% Durum vektoru: state = [x; y; psi; vx; vy; r]
psi = state(3);
vx  = state(4);
vy  = state(5);
r   = state(6);

% Dusuk hizlarda tekilligi onlemek icin guvenli hiz siniri
if vx < 0.5
    alpha_f = 0.0;
    alpha_r = 0.0;
else
    alpha_f = delta - atan((vy + params.LF * r) / vx);
    alpha_r = -atan((vy - params.LR * r) / vx);
end

% Yanal lastik kuvvetleri
Fyf = params.CAF * alpha_f;
Fyr = params.CAR * alpha_r;

% Govde ekseninde dinamik hareket denklemleri
dvx = a + r * vy;
dvy = (Fyf * cos(delta) + Fyr) / params.M - r * vx;
dr  = (params.LF * Fyf * cos(delta) - params.LR * Fyr) / params.IZ;

% Global kinematik donusum
dx   = vx * cos(psi) - vy * sin(psi);
dy   = vx * sin(psi) + vy * cos(psi);
dpsi = r;

dstate = [dx; dy; dpsi; dvx; dvy; dr];


end

% =========================================================================
% ORTAK REFERANS YUMUSATMA FILTRESI VE GECICI YANAL KONTROLCU
% =========================================================================

function ref = create_ref_filter(y0)
% 2. dereceden referans filtresi baslangic durumlari
ref.y   = y0;
ref.dy  = 0.0;
ref.ddy = 0.0;
end

function ref = update_ref_filter(ref, target_y, dt, params)
% Kritik sonumlu 2. dereceden filtre: ddy + 2zetawdy + w^2(y - target_y) = 0
w = params.REF_OMEGA;
z = params.REF_ZETA;

ref.ddy = (w^2) * (target_y - ref.y) - 2 * z * w * ref.dy;
ref.dy  = ref.dy + ref.ddy * dt;
ref.y   = ref.y  + ref.dy  * dt;


end

function delta = temp_lateral_controller(ego, ref, delta_prev, dt, params)
% Yumusatilmis referansi takip eden gecici yanal kontrolcu (Placeholder)
vx_safe = max(ego.vx, 1.0);
y_err   = ego.y - ref.y;

% Referans yorunge egiminden gelen ileri beslemeli yonelim acisi (psi_ref)
psi_ref = atan(ref.dy / vx_safe);

% Yanal hata duzeltmesi + referans yonelim
k_y     = 0.8;
psi_des = psi_ref + atan(-k_y * y_err / vx_safe);
psi_des = max(min(psi_des, 0.20), -0.20);

% Yonelim hatasi ve savrulma sonumleme
k_psi     = 0.85;
k_r       = 0.18;
delta_raw = k_psi * (psi_des - ego.psi) - k_r * ego.r;

% Direksiyon acisal hiz siniri (Slew Rate Limit)
max_d_step = params.DELTA_RATE_MAX * dt;
delta      = delta_prev + max(min(delta_raw - delta_prev, max_d_step), -max_d_step);

% Fiziksel direksiyon acisi doyumu (Actuator Saturation)
delta = max(min(delta, params.DELTA_MAX), -params.DELTA_MAX);


end

% =========================================================================
% CEVRE ARACLARIN YONETIMI (EGO ARAC FARKINDALIGI DAHIL)
% =========================================================================

function veh = create_surr(x, y, v_target)
veh.x        = x;
veh.y        = y;
veh.v        = v_target;
veh.v_target = v_target;
veh.a        = 0;
veh.vy       = 0;
veh.hist_x   = [];
veh.hist_y   = [];
end

function surr_vehicles = update_all_surr(surr_vehicles, ego, dt, params)
old_surr = surr_vehicles;
for i = 1:length(surr_vehicles)
veh      = surr_vehicles(i);
front_dx = inf;
front_v  = veh.v_target;

    % 1. Diger cevre araclari kontrol et
    for j = 1:length(old_surr)
        if i ~= j && abs(veh.y - old_surr(j).y) < params.LANE_WIDTH / 2
            dx = old_surr(j).x - veh.x;
            if dx > 0 && dx < front_dx
                front_dx = dx;
                front_v  = old_surr(j).v;
            end
        end
    end

    % 2. Ayni seritteki Ego araci da kontrol et (arkadan carpmayi onler)
    if abs(veh.y - ego.y) < params.LANE_WIDTH / 2
        dx_ego = ego.x - veh.x;
        if dx_ego > 0 && dx_ego < front_dx
            front_dx = dx_ego;
            front_v  = ego.vx;
        end
    end

    % Otomatik takip ve frenleme mantigi
    safe_dist = 8.0 + 1.2 * veh.v;
    if front_dx < safe_dist
        veh.a = -3.0;                         % Carpismayi onleme freni
    elseif front_dx < safe_dist * 2.0
        veh.a = 1.0 * (front_v - veh.v);      % Hiz esitleme
    else
        veh.a = 0.5 * (veh.v_target - veh.v); % Hedef hiza ulasma
    end
    veh.a = max(min(veh.a, 2.0), -4.0);

    veh.v = max(veh.v + veh.a * dt, 0.0);
    veh.hist_x(end+1) = veh.x;
    veh.hist_y(end+1) = veh.y;
    veh.x = veh.x + veh.v * dt;
    veh.y = veh.y + veh.vy * dt;
    surr_vehicles(i) = veh;
end


end

% =========================================================================
% BOYLAMSAL CBF-CLF-QP (2 DEGISKENLI) VE FSM KARAR MEKANIZMASI
% =========================================================================

function ctrl = create_controller(current_y, speed_limit, v0)
ctrl.current_lane_y = current_y;
ctrl.target_lane_y  = current_y;
ctrl.speed_limit    = speed_limit;
ctrl.v_d            = v0;
ctrl.fsm_state      = 'ACC';
ctrl.cmd            = 0;
ctrl.last_lc_time   = -10.0; % Ilk anda bekleme suresi engeli olmasin
end

function [fc, ft, bt] = get_vehicles_of_interest(ego, surr_vehicles, current_y, target_y, params)
fc = []; ft = []; bt = [];
min_dx_fc = inf; min_dx_ft = inf; min_dx_bt = inf;

for i = 1:length(surr_vehicles)
    veh = surr_vehicles(i);
    if abs(veh.y - current_y) < params.LANE_WIDTH / 2
        if veh.x > ego.x && (veh.x - ego.x) < min_dx_fc
            min_dx_fc = veh.x - ego.x;
            fc = veh;
        end
    elseif abs(veh.y - target_y) < params.LANE_WIDTH / 2
        if veh.x >= ego.x && (veh.x - ego.x) < min_dx_ft
            min_dx_ft = veh.x - ego.x;
            ft = veh;
        elseif veh.x < ego.x && (ego.x - veh.x) < min_dx_bt
            min_dx_bt = ego.x - veh.x;
            bt = veh;
        end
    end
end


end

function [A, b] = build_qp(active_cbfs, fc, ft, bt, ego, v_d, params)
% Proposal Slayt 8 ile birebir uyumlu 2 degiskenli QP: u_QP = [a; delta_v]
v       = ego.v;
psi     = ego.psi;
vx_glob = ego.vx * cos(psi) - ego.vy * sin(psi); % Dinamik modelin gercek global X hizi

A_list = [];
b_list = [];

% --- 1. CLF (Hedef Hiz Takibi - Yumusak Kisit) ---
% 2*(v - v_d)*a - delta_v <= -ALPHA_V * (v - v_d)^2
A_list = [A_list; 2 * (v - v_d), -1];
b_list = [b_list; -params.ALPHA_V * (v - v_d)^2];

% --- 2. CBF (Carpisma Onleme Garantisi - Sert Kisitlar) ---
D_min = params.L_FC + params.L_RC;

% Mevcut Seritteki On Arac (fc)
if ismember('fc', active_cbfs) && ~isempty(fc)
    dx_fc = fc.x - ego.x - D_min;
    if v >= fc.v
        h_fc    = dx_fc - (1 + params.EPSILON) * v - ((fc.v - v)^2) / (2 * params.A_L);
        L_f_h   = fc.v - vx_glob - ((fc.v - v) / params.A_L) * fc.a;
        L_g_h_a = ((fc.v - v) / params.A_L) - (1 + params.EPSILON);
    else
        h_fc    = dx_fc - (1 + params.EPSILON) * v;
        L_f_h   = fc.v - vx_glob;
        L_g_h_a = -(1 + params.EPSILON);
    end
    A_list = [A_list; -L_g_h_a, 0];
    b_list = [b_list; params.GAMMA_FC * h_fc + L_f_h];
end

% Hedef Seritteki On Arac (ft)
if ismember('ft', active_cbfs) && ~isempty(ft)
    dx_ft = ft.x - ego.x - D_min;
    if v >= ft.v
        h_ft    = dx_ft - (1 + params.EPSILON) * v - ((ft.v - v)^2) / (2 * params.A_L);
        L_f_h   = ft.v - vx_glob - ((ft.v - v) / params.A_L) * ft.a;
        L_g_h_a = ((ft.v - v) / params.A_L) - (1 + params.EPSILON);
    else
        h_ft    = dx_ft - (1 + params.EPSILON) * v;
        L_f_h   = ft.v - vx_glob;
        L_g_h_a = -(1 + params.EPSILON);
    end
    A_list = [A_list; -L_g_h_a, 0];
    b_list = [b_list; params.GAMMA_FT * h_ft + L_f_h];
end

% Hedef Seritteki Arka Arac (bt)
if ismember('bt', active_cbfs) && ~isempty(bt)
    dx_bt = ego.x - bt.x - D_min;
    if bt.v >= v
        h_bt    = dx_bt - (1 + params.EPSILON) * bt.v - ((bt.v - v)^2) / (2 * params.A_L);
        L_f_h   = vx_glob - bt.v - (1 + params.EPSILON) * bt.a - ((bt.v - v) / params.A_L) * bt.a;
        L_g_h_a = (bt.v - v) / params.A_L;
    else
        h_bt    = dx_bt - (1 + params.EPSILON) * bt.v;
        L_f_h   = vx_glob - bt.v - (1 + params.EPSILON) * bt.a;
        L_g_h_a = 0.0;
    end
    A_list = [A_list; -L_g_h_a, 0];
    b_list = [b_list; params.GAMMA_BT * h_bt + L_f_h];
end

A = A_list;
b = b_list;


end

function [z, fval, exitflag] = solve_qp(A, b, params)
% 2 Degiskenli QP: min 0.5 * a^2 + P_V * delta_v^2
H  = diag([1.0, 2 * params.P_V]);
f  = zeros(2, 1);
lb = [-params.A_L; -inf];
ub = [ params.A_L;  inf];
options = optimoptions('quadprog', 'Display', 'off');
[z, fval, exitflag] = quadprog(H, f, A, b, [], [], lb, ub, zeros(2, 1), options);
end

function [a_opt, target_y, ctrl] = controller_step(ctrl, ego, surr_vehicles, t, params)
% Seride yerlesme sinyali p icin konum + yonelim (psi) + yanal hiz (vy) kontrolu
is_aligned = (abs(ego.psi) < 0.05) && (abs(ego.vy) < 0.3);

if abs(ego.y - ctrl.current_lane_y) < 0.2 && is_aligned
    p = 0;
elseif abs(ego.y - ctrl.target_lane_y) < 0.2 && is_aligned
    p = 1;
else
    p = 0.5;
end

% QP Fizibilite Testi (e in {0, 1})
e = 0;
if strcmp(ctrl.fsm_state, 'ACC') && ctrl.cmd ~= 0
    if ctrl.cmd == 1 && ctrl.current_lane_y < params.LANE_WIDTH - 0.1
        test_target = ctrl.current_lane_y + params.LANE_WIDTH;
        [fc_t, ft_t, bt_t] = get_vehicles_of_interest(ego, surr_vehicles, ctrl.current_lane_y, test_target, params);
        [A_t, b_t] = build_qp({'fc', 'ft', 'bt'}, fc_t, ft_t, bt_t, ego, ctrl.speed_limit, params);
        [~, ~, exitflag_test] = solve_qp(A_t, b_t, params);
        if exitflag_test > 0; e = 1; end
    elseif ctrl.cmd == -1 && ctrl.current_lane_y > -params.LANE_WIDTH + 0.1
        test_target = ctrl.current_lane_y - params.LANE_WIDTH;
        [fc_t, ft_t, bt_t] = get_vehicles_of_interest(ego, surr_vehicles, ctrl.current_lane_y, test_target, params);
        [A_t, b_t] = build_qp({'fc', 'ft', 'bt'}, fc_t, ft_t, bt_t, ego, ctrl.speed_limit, params);
        [~, ~, exitflag_test] = solve_qp(A_t, b_t, params);
        if exitflag_test > 0; e = 1; end
    end
elseif ismember(ctrl.fsm_state, {'L', 'R'})
    [fc_t, ft_t, bt_t] = get_vehicles_of_interest(ego, surr_vehicles, ctrl.current_lane_y, ctrl.target_lane_y, params);
    [A_t, b_t] = build_qp({'fc', 'ft', 'bt'}, fc_t, ft_t, bt_t, ego, ctrl.v_d, params);
    [~, ~, exitflag_test] = solve_qp(A_t, b_t, params);
    if exitflag_test > 0; e = 1; end
end

% FSM DURUM GECISLERI
if strcmp(ctrl.fsm_state, 'ACC')
    target_y    = ctrl.current_lane_y;
    active_cbfs = {'fc'};
    if ctrl.cmd == 1 && e == 1 && ctrl.current_lane_y < params.LANE_WIDTH - 0.1
        ctrl.fsm_state     = 'L';
        ctrl.target_lane_y = ctrl.current_lane_y + params.LANE_WIDTH;
        target_y           = ctrl.target_lane_y;
        active_cbfs        = {'fc', 'ft', 'bt'};
    elseif ctrl.cmd == -1 && e == 1 && ctrl.current_lane_y > -params.LANE_WIDTH + 0.1
        ctrl.fsm_state     = 'R';
        ctrl.target_lane_y = ctrl.current_lane_y - params.LANE_WIDTH;
        target_y           = ctrl.target_lane_y;
        active_cbfs        = {'fc', 'ft', 'bt'};
    end

elseif strcmp(ctrl.fsm_state, 'L')
    target_y    = ctrl.target_lane_y;
    active_cbfs = {'fc', 'ft', 'bt'};
    if e == 0
        ctrl.fsm_state = 'BL';
        target_y       = ctrl.current_lane_y;
        active_cbfs    = {'fc'};
    elseif p == 1
        ctrl.fsm_state      = 'ACC';
        ctrl.v_d            = ctrl.speed_limit;
        ctrl.current_lane_y = ctrl.target_lane_y;
        ctrl.last_lc_time   = t;
        target_y            = ctrl.current_lane_y;
        active_cbfs         = {'fc'};
    end

elseif strcmp(ctrl.fsm_state, 'R')
    target_y    = ctrl.target_lane_y;
    active_cbfs = {'fc', 'ft', 'bt'};
    if e == 0
        ctrl.fsm_state = 'BR';
        target_y       = ctrl.current_lane_y;
        active_cbfs    = {'fc'};
    elseif p == 1
        ctrl.fsm_state      = 'ACC';
        ctrl.v_d            = ctrl.speed_limit;
        ctrl.current_lane_y = ctrl.target_lane_y;
        ctrl.last_lc_time   = t;
        target_y            = ctrl.current_lane_y;
        active_cbfs         = {'fc'};
    end

elseif strcmp(ctrl.fsm_state, 'BL') || strcmp(ctrl.fsm_state, 'BR')
    target_y    = ctrl.current_lane_y;
    active_cbfs = {'fc'};
    if p == 0
        ctrl.fsm_state    = 'ACC';
        ctrl.last_lc_time = t;
    end
end

% Nihai Boylamsal QP Cozumu
[fc_final, ft_final, bt_final] = get_vehicles_of_interest(ego, surr_vehicles, ctrl.current_lane_y, target_y, params);
[A, b] = build_qp(active_cbfs, fc_final, ft_final, bt_final, ego, ctrl.v_d, params);
[z, ~, exitflag] = solve_qp(A, b, params);

if exitflag > 0
    a_opt = z(1);
else
    a_opt = -params.A_L; % Acil durum maksimum frenlemesi
end


end

% =========================================================================
% GRAFIKLER VE ANIMASYON
% =========================================================================

function plot_results(ego, surr_vehicles, dt, params)
time = (0:length(ego.hist_x)-1) * dt;
figure('Name', 'MKM 505E - Decoupled CBF-QP + Dynamic Plant Results', 'Position', [100, 80, 900, 820]);

% 1. Kusbakisi Yorunge + Yumusatilmis Referans
subplot(3, 1, 1);
plot(ego.hist_x, ego.hist_y, 'r-', 'LineWidth', 2, 'DisplayName', 'Ego Vehicle'); hold on;
plot(ego.hist_x, ego.hist_yref, 'c--', 'LineWidth', 1.5, 'DisplayName', 'Smoothed Ref (y_{ref})');

colors = {[0, 0.4470, 0.7410], [0.8500, 0.3250, 0.0980], [0.9290, 0.6940, 0.1250], ...
          [0.4940, 0.1840, 0.5560], [0.4660, 0.6740, 0.1880], [0.3010, 0.7450, 0.9330]};

for i = 1:length(surr_vehicles)
    plot(surr_vehicles(i).hist_x, surr_vehicles(i).hist_y, '--', ...
         'Color', colors{i}, 'LineWidth', 1.2, 'DisplayName', sprintf('Vehicle %d', i));
end

yline(-params.LANE_WIDTH*1.5, 'k-',  'LineWidth', 1,   'HandleVisibility', 'off');
yline(-params.LANE_WIDTH,     'k--', 'LineWidth', 1.2, 'DisplayName', 'Right Lane');
yline(0,                      'k:',  'LineWidth', 1.2, 'DisplayName', 'Center Lane');
yline(params.LANE_WIDTH,      'k--', 'LineWidth', 1.2, 'DisplayName', 'Left Lane');
yline(params.LANE_WIDTH*1.5,  'k-',  'LineWidth', 1,   'HandleVisibility', 'off');

title('Vehicle Trajectories (Bird''s Eye View)');
xlabel('X Position (m)'); ylabel('Y Position (m)');
legend('Location', 'eastoutside'); grid on;
ylim([-params.LANE_WIDTH*2, params.LANE_WIDTH*2]);

% 2. Hiz ve Yanal Ivme Profili
subplot(3, 1, 2);
plot(time, ego.hist_v, 'b-', 'LineWidth', 2, 'DisplayName', 'Total Speed v (m/s)'); hold on;
plot(time, ego.hist_ay, 'm--', 'LineWidth', 1.5, 'DisplayName', 'Lateral Accel a_y (m/s^2)');
title('Ego Vehicle Speed & Lateral Acceleration');
xlabel('Time (s)'); ylabel('m/s & m/s^2');
legend('Location', 'best'); grid on;

% 3. Kontrol Girisleri (Direksiyon Acisi [deg] ve Boylamsal Ivme [m/s^2])
subplot(3, 1, 3);
plot(time, ego.hist_delta * 180 / pi, 'g-', 'LineWidth', 2, 'DisplayName', 'Steering Angle \delta [deg]'); hold on;
plot(time, ego.hist_a, 'r--', 'LineWidth', 1.5, 'DisplayName', 'Longitudinal Accel a_{opt} [m/s^2]');
title('Decoupled Control Inputs (\delta and a_{opt})');
xlabel('Time (s)'); ylabel('deg & m/s^2');
legend('Location', 'best'); grid on;


end

function animate_results(ego, surr_vehicles, dt, params)
figure('Name', 'Autonomous Lane Change Animation', 'Position', [150, 150, 1200, 350]);

video_name = 'Autonomous_Maneuver_Animation.mp4';
v = VideoWriter(video_name, 'MPEG-4');
v.FrameRate = 20;
open(v);

steps  = length(ego.hist_x);
colors = {[0, 0.4470, 0.7410], [0.8500, 0.3250, 0.0980], [0.9290, 0.6940, 0.1250], ...
          [0.4940, 0.1840, 0.5560], [0.4660, 0.6740, 0.1880], [0.3010, 0.7450, 0.9330]};

for k = 1:2:steps
    clf; hold on;

    yline( params.LANE_WIDTH*1.5, 'k-',  'LineWidth', 1);
    yline( params.LANE_WIDTH,     'k--', 'LineWidth', 1.5);
    yline( 0,                     'k:',  'LineWidth', 1.5);
    yline(-params.LANE_WIDTH,     'k--', 'LineWidth', 1.5);
    yline(-params.LANE_WIDTH*1.5, 'k-',  'LineWidth', 1);

    draw_car(ego.hist_x(k), ego.hist_y(k), ego.hist_psi(k), params, 'r');

    for i = 1:length(surr_vehicles)
        draw_car(surr_vehicles(i).hist_x(k), surr_vehicles(i).hist_y(k), 0, params, colors{i});
        text(surr_vehicles(i).hist_x(k), surr_vehicles(i).hist_y(k) + 1.5, num2str(i), ...
             'Color', colors{i}, 'FontWeight', 'bold');
    end

    axis equal;
    xlim([ego.hist_x(k) - 40, ego.hist_x(k) + 160]);
    ylim([-params.LANE_WIDTH*2.5, params.LANE_WIDTH*2.5]);

    title(sprintf('Time: %.2f s | FSM: %s | v: %.1f m/s | \\delta: %.2f deg', ...
          k*dt, ego.hist_state{k}, ego.hist_v(k), ego.hist_delta(k)*180/pi));
    xlabel('X Position (m)'); ylabel('Y Position (m)');
    grid on; drawnow;

    frame = getframe(gcf);
    writeVideo(v, frame);
end

close(v);


end

function draw_car(x, y, psi, params, color)
pts     = [ params.L_FC,  params.W_LC;
-params.L_RC,  params.W_LC;
-params.L_RC, -params.W_RC;
params.L_FC, -params.W_RC];
R       = [cos(psi), -sin(psi); sin(psi), cos(psi)];
rot_pts = (R * pts')';
patch(rot_pts(:,1) + x, rot_pts(:,2) + y, color, ...
'FaceAlpha', 0.6, 'EdgeColor', 'k', 'LineWidth', 1.2);
end