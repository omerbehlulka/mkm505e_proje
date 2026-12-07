function results = sollama_sonucu(sim, arg2, arg3)
% SOLLAMA_SONUCU SurusSimulasyonu kayitlarini makale analiz ve MAT bicimine donusturur.
%   results = sollama_sonucu(sim, controller_type)
%   results = sollama_sonucu(sim, log, controller_type)
if nargin == 2
    log = sim.log;
    controller_type = upper(char(arg2));
else
    log = arg2;
    controller_type = upper(char(arg3));
end

arac = sim.arac;
dt = sim.dt;
ilk = sim.senaryo.ego_baslangic;
alanlar = {'x','y','psi','vx','vy','r','v'};
baslangic = [ilk,0,0,ilk(4)];
for i = 1:numel(alanlar)
    ad = alanlar{i};
    ego.(ad) = arac.(ad);
    h = arac.(['hist_' ad]);
    ego.(['hist_' ad]) = [baslangic(i), h(1:end-1)'];
end
ego.hist_a = arac.hist_ax';
ego.hist_ay = arac.hist_ay';
ego.hist_delta = arac.hist_delta';
ego.hist_yref = log.yref';
if isfield(log, 'fsm_state')
    ego.hist_state = log.fsm_state';
elseif isfield(log, 'state')
    ego.hist_state = log.state';
    log.fsm_state = log.state;
end
if isfield(log, 'yref'); log = rmfield(log, 'yref'); end
if isfield(log, 'state'); log = rmfield(log, 'state'); end

params = sim.senaryo.arac;
for fn = {'rk4_alt_adim','maks_direksiyon_acisi','min_direksiyon_acisi','maks_direksiyon_hizi'}
    if isfield(params, fn{1}); params = rmfield(params, fn{1}); end
end
trafik = sim.trafik;
for fn = {'psi','ad'}
    if isfield(trafik, fn{1}); trafik = rmfield(trafik, fn{1}); end
end

if isfield(sim.senaryo, 'kisa_kod')
    senaryo_kodu = sim.senaryo.kisa_kod;
else
    senaryo_kodu = sim.senaryo.kod_adi;
end

results = struct('ego',ego,'surr_vehicles',trafik,'log',log,'params',params, ...
    'dt',dt,'scenario',senaryo_kodu,'controller_type',controller_type);
results.metrics = compute_all_metrics(ego, log, dt);
end

function m = compute_all_metrics(ego, log, dt)
y     = ego.hist_y(:);
yref  = ego.hist_yref(:);
tgt   = log.target(:);
delta = ego.hist_delta(:);
ay    = ego.hist_ay(:);
vx    = max(ego.hist_vx(:), 0.5);
vy    = ego.hist_vy(:);
r     = ego.hist_r(:);
n     = numel(y);

% --- 1. Temel Metrikler ---
m.RMSE_ref          = sqrt(mean((y - yref).^2));
m.RMSE_target       = sqrt(mean((y - tgt).^2));
m.max_abs_error     = max(abs(y - yref));
m.max_steering_deg  = max(abs(delta)) * 180 / pi;
m.steering_effort   = sum(delta.^2) * dt;
delta_rate_deg      = diff([0; delta]) / dt * 180 / pi;
m.max_rate_deg_s    = max(abs(delta_rate_deg));
m.max_ay            = max(abs(ay));
m.mean_cpu_ms       = mean(log.cpu_ms);
m.max_cpu_ms        = max(log.cpu_ms);
m.qp_failures       = sum(~log.qp_ok);
m.completed_changes = nnz(diff(log.lane));
m.limited_samples   = nnz(abs(log.raw(:) - delta) > 1e-9);

% --- 2. Gecici Hal (Transient) Metrikleri: %OS ve Ts (+-%2 bandi) ---
overshoot_pct = zeros(n, 1);
y_prev_target = y(1);
for k = 1:n
    if k > 1 && abs(tgt(k) - tgt(k-1)) > 1e-6
        y_prev_target = tgt(k-1);
    end
    step_amp = tgt(k) - y_prev_target;
    if abs(step_amp) > 1e-6
        raw_os = ((y(k) - tgt(k)) * sign(step_amp) / abs(step_amp)) * 100;
        overshoot_pct(k) = max(0, raw_os);
    end
end
m.max_overshoot_pct = max(overshoot_pct);

change_starts = [];
if abs(tgt(1) - y(1)) > 0.5
    change_starts(end+1) = 1;
end
idx_changes = find(abs(diff(tgt)) > 0.5) + 1;
change_starts = [change_starts, idx_changes(:)'];

ts_list = [];
for idx = 1:numel(change_starts)
    k0 = change_starts(idx);
    if idx < numel(change_starts)
        k1 = change_starts(idx+1) - 1;
    else
        k1 = n;
    end
    if k0 == 1
        y_start = y(1);
    else
        y_start = tgt(k0 - 1);
    end
    y_end = tgt(k0);
    amp = abs(y_end - y_start);
    if amp < 0.5, continue; end

    states_seg = log.fsm_state(k0:k1);
    was_aborted = any(strcmp(states_seg, 'BL') | strcmp(states_seg, 'BR'));
    if was_aborted, continue; end

    tol = 0.02 * amp;
    seg_err = abs(y(k0:k1) - y_end);
    out_idx = find(seg_err > tol, 1, 'last');
    if isempty(out_idx)
        ts_list(end+1) = 0.0; %#ok<AGROW>
    elseif out_idx < numel(seg_err)
        ts_list(end+1) = out_idx * dt; %#ok<AGROW>
    end
end
if isempty(ts_list)
    m.mean_settling_time_s = NaN;
    m.max_settling_time_s  = NaN;
else
    m.mean_settling_time_s = mean(ts_list);
    m.max_settling_time_s  = max(ts_list);
end

% --- 3. Konfor ve Titresim (Chattering) Metrikleri ---
jerk_y           = diff([ay(1); ay]) / dt;
m.max_jerk_y     = max(abs(jerk_y));
m.rms_jerk_y     = sqrt(mean(jerk_y.^2));
m.rms_rate_deg_s = sqrt(mean(delta_rate_deg.^2));
m.limited_pct    = 100.0 * m.limited_samples / n;

% --- 4. Dinamik Kararlilik Metrikleri (4-DOF) ---
beta_deg             = atan(vy ./ vx) * 180 / pi;
m.max_beta_deg       = max(abs(beta_deg));
m.max_yaw_rate_deg_s = max(abs(r)) * 180 / pi;

% --- 5. Guvenlik ve CBF-QP Dogrulama Metrikleri ---
m.min_clearance_m = min(log.min_dist);
valid_same = log.same_lane_gap(~isnan(log.same_lane_gap));
if isempty(valid_same)
    m.min_same_lane_gap_m = NaN;
else
    m.min_same_lane_gap_m = min(valid_same);
end
valid_h = log.h_min(~isnan(log.h_min));
if isempty(valid_h)
    m.min_h_cbf = NaN;
else
    m.min_h_cbf = min(valid_h);
end
m.collision_free = double(m.min_clearance_m > 0);

is_abort = strcmp(log.fsm_state, 'BL') | strcmp(log.fsm_state, 'BR');
abort_starts = find(diff([false; is_abort(:)]) == 1);
m.abort_events = numel(abort_starts);
if ~isempty(abort_starts)
    k_ab = abort_starts(1);
    k_rec = find(strcmp(log.fsm_state(k_ab:end), 'ACC'), 1, 'first');
    if ~isempty(k_rec)
        m.abort_recovery_time_s = (k_rec - 1) * dt;
    else
        m.abort_recovery_time_s = NaN;
    end
else
    m.abort_recovery_time_s = NaN;
end
end
