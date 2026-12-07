function [a_opt, target_y, ctrl, qp_ok, h_diag] = sollama_cbf_adimi(ctrl, ego, surr_vehicles, t, params)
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
h_ft_mon = NaN;
if strcmp(ctrl.fsm_state, 'ACC') && ctrl.cmd ~= 0
    if ctrl.cmd == 1 && ctrl.current_lane_y < params.LANE_WIDTH - 0.1
        test_target = ctrl.current_lane_y + params.LANE_WIDTH;
        [fc_t, ft_t, bt_t] = get_vehicles_of_interest(ego, surr_vehicles, ctrl.current_lane_y, test_target, params);
        [A_t, b_t, h_t] = build_qp({'fc', 'ft', 'bt'}, fc_t, ft_t, bt_t, ego, ctrl.speed_limit, params);
        h_ft_mon = h_t.ft;
        [~, ~, exitflag_test] = solve_qp(A_t, b_t, params);
        if exitflag_test > 0; e = 1; end
    elseif ctrl.cmd == -1 && ctrl.current_lane_y > -params.LANE_WIDTH + 0.1
        test_target = ctrl.current_lane_y - params.LANE_WIDTH;
        [fc_t, ft_t, bt_t] = get_vehicles_of_interest(ego, surr_vehicles, ctrl.current_lane_y, test_target, params);
        [A_t, b_t, h_t] = build_qp({'fc', 'ft', 'bt'}, fc_t, ft_t, bt_t, ego, ctrl.speed_limit, params);
        h_ft_mon = h_t.ft;
        [~, ~, exitflag_test] = solve_qp(A_t, b_t, params);
        if exitflag_test > 0; e = 1; end
    end
elseif ismember(ctrl.fsm_state, {'L', 'R'})
    [fc_t, ft_t, bt_t] = get_vehicles_of_interest(ego, surr_vehicles, ctrl.current_lane_y, ctrl.target_lane_y, params);
    [A_t, b_t, h_t] = build_qp({'fc', 'ft', 'bt'}, fc_t, ft_t, bt_t, ego, ctrl.v_d, params);
    h_ft_mon = h_t.ft;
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
[A, b, h_final] = build_qp(active_cbfs, fc_final, ft_final, bt_final, ego, ctrl.v_d, params);
[z, ~, exitflag] = solve_qp(A, b, params);

h_diag.h_min    = h_final.min_active;
h_diag.h_fc     = h_final.fc;
h_diag.h_ft     = h_final.ft;
h_diag.h_bt     = h_final.bt;
h_diag.h_ft_mon = h_ft_mon;

qp_ok = exitflag > 0 && numel(z)==2 && all(isfinite(z));
if qp_ok
    a_opt = z(1);
else
    a_opt = -params.A_L; % Acil durum maksimum frenlemesi
end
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

function [A, b, h_vals] = build_qp(active_cbfs, fc, ft, bt, ego, v_d, params)
% Proposal Slayt 8 ile birebir uyumlu 2 degiskenli QP: u_QP = [a; delta_v]
v       = ego.v;
psi     = ego.psi;
vx_glob = ego.vx * cos(psi) - ego.vy * sin(psi); % Dinamik modelin gercek global X hizi

A_list = [];
b_list = [];
h_vals = struct('fc', NaN, 'ft', NaN, 'bt', NaN, 'min_active', inf);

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
    h_vals.fc = h_fc;
    h_vals.min_active = min(h_vals.min_active, h_fc);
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
    h_vals.ft = h_ft;
    h_vals.min_active = min(h_vals.min_active, h_ft);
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
    h_vals.bt = h_bt;
    h_vals.min_active = min(h_vals.min_active, h_bt);
end

if isinf(h_vals.min_active)
    h_vals.min_active = NaN;
end

A = A_list;
b = b_list;
end

function [z, fval, exitflag] = solve_qp(A, b, params)
% 2 Degiskenli QP: min 0.5 * a^2 + P_V * delta_v^2
H  = diag([1.0, 2 * params.P_V]);
f  = zeros(2, 1);
lb = [-params.A_L; 0];
ub = [ params.A_L;  inf];
options = optimoptions('quadprog', 'Display', 'off');
[z, fval, exitflag] = quadprog(H, f, A, b, [], [], lb, ub, zeros(2, 1), options);
end
