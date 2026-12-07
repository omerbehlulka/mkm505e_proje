function trafik = trafik_ilerlet(trafik, ego, dt, senaryo, t, acil_fren)
    if nargin < 5; t = 0.0; end
    if nargin < 6 || isempty(acil_fren)
        acil_fren = struct('triggered',false,'veh_idx',0,'start_t',inf,'dur',0,'accel',0,'min_v',0);
    end
    if isfield(senaryo,'sollama') && senaryo.sollama
        trafik = update_all_surr(trafik, ego, dt, senaryo.arac, t, acil_fren);
    else
        for i = 1:numel(trafik)
            psi = 0;
            if isfield(trafik,'psi'); psi = trafik(i).psi; end
            trafik(i).x = trafik(i).x + trafik(i).v*cos(psi)*dt;
            trafik(i).y = trafik(i).y + trafik(i).v*sin(psi)*dt;
        end
    end
end

function surr_vehicles = update_all_surr(surr_vehicles, ego, dt, params, t, s4)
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

    % S4 acil fren olayi veya standart takip/frenleme mantigi
    if s4.triggered && i == s4.veh_idx && t >= s4.start_t && t <= s4.start_t + s4.dur
        if veh.v > s4.min_v
            veh.a = s4.accel;
        else
            veh.a = 0.0;
        end
    else
        safe_dist = 8.0 + 1.2 * veh.v;
        if front_dx < safe_dist
            veh.a = -3.0;                         % Carpismayi onleme freni
        elseif front_dx < safe_dist * 2.0
            veh.a = 1.0 * (front_v - veh.v);      % Hiz esitleme
        else
            veh.a = 0.5 * (veh.v_target - veh.v); % Hedef hiza ulasma
        end
        veh.a = max(min(veh.a, 2.0), -4.0);
    end

    veh.v = max(veh.v + veh.a * dt, 0.0);
    veh.hist_x(end+1) = veh.x;
    veh.hist_y(end+1) = veh.y;
    veh.x = veh.x + veh.v * dt;
    veh.y = veh.y + veh.vy * dt;
    surr_vehicles(i) = veh;
end
end
