function mkm_cbf_deneme()
    % AUTONOMOUS LANE CHANGE CBF-CLF-QP ALGORITHM (DYNAMIC BICYCLE MODEL)
    
    % % STREAMING_CHUNK: Initializing vehicle and dynamic parameters...
    % CONTROL AND VEHICLE PARAMETERS
    params.LF = 1.11;           % Distance from CoG to the front axle 
    params.LR = 1.74;           % Distance from CoG to the rear axle
    params.L_FC = 2.15;         % Physical vehicle front length 
    params.L_RC = 2.77;         % Physical vehicle rear length
    params.W_LC = 0.93;         % Left width of the vehicle
    params.W_RC = 0.93;         % Right width of the vehicle

    % Dynamic Model Parameters (New additions for MKM 505E)
    params.M = 1650;            % Vehicle mass (kg)
    params.IZ = 3234;           % Yaw moment of inertia (kg*m^2)
    params.CAF = 150000;        % Front tire cornering stiffness (N/rad)
    params.CAR = 150000;        % Rear tire cornering stiffness (N/rad)

    params.EPSILON = 0.5;       % Safety factor
    params.A_L = 0.3 * 9.81;    % Max acceleration/deceleration limit (m/s^2)
    params.BETA_MAX = 15 * pi / 180; % Max kinematic slip angle limit

    % % STREAMING_CHUNK: Setting up CLF/CBF weights and simulation parameters...
    % CLF Weights and CBF Parameters
    params.ALPHA_V = 1.7;
    params.ALPHA_Y = 0.8;
    params.ALPHA_PSI = 12.0;
    params.GAMMA_FC = 1.0;
    params.GAMMA_FT = 1.0;
    params.GAMMA_BT = 1.0;

    params.P_V = 0.1;
    params.P_Y = 15.0;
    params.P_PSI = 400.0;
    params.LANE_WIDTH = 3.0;    % Lane width 
    
    % =====================================================================
    % SIMULATION 
    % =====================================================================
    rng(42); 
    dt = 0.05;
    sim_time = 40.0; 
    steps = floor(sim_time / dt);
    
    % --- START: Vehicle starts from the RIGHTMOST LANE (y = -3.0) ---
    current_lane_y = -params.LANE_WIDTH; 
    
    % % STREAMING_CHUNK: Generating the traffic scenario...
    % Ego Vehicle Initialization 
    ego = create_ego(0, current_lane_y, 0, 14.0);
    controller = create_controller(current_lane_y, 22.0, ego.v); % Will accelerate to 22m/s in the center lane!
    
    % Surrounding Vehicles Initialization    
    % --- RIGHT LANE (y = -3.0) ---
    surr_vehicles(1) = create_surr(40, -params.LANE_WIDTH, 11.0); 
    surr_vehicles(2) = create_surr(150, -params.LANE_WIDTH, 12.0); 
    
    % --- CENTER LANE (y = 0.0) ---
    surr_vehicles(3) = create_surr(-30, 0.0, 15.0);  
    surr_vehicles(4) = create_surr(120, 0.0, 22.0);  
    
    % --- LEFT LANE (y = 3.0) ---
    surr_vehicles(5) = create_surr(20, params.LANE_WIDTH, 16.0);  
    surr_vehicles(6) = create_surr(180, params.LANE_WIDTH, 15.0); 

    fprintf('Simulation starting... Solving CBF-QP FSM with Dynamic Model.\n');
    
    % % STREAMING_CHUNK: Running the main simulation loop...
    for step = 1:steps
        t = step * dt;
        
        if ego.y < -0.1
            controller.cmd = 1;  % If in right lane, move Left 
        elseif ego.y > 0.1
            controller.cmd = -1; % If accidentally drifted to leftmost lane, return Right 
        else
            controller.cmd = 0;  % If in Center Lane, STAY there and ACCELERATE!
        end
        % =====================================================

        [a_opt, beta_opt, controller] = controller_step(controller, ego, surr_vehicles, params);
        % Notice we still solve QP for beta, but update_ego maps it to steering angle (delta) for the dynamic plant.
        ego = update_ego(ego, a_opt, beta_opt, dt, params, controller.fsm_state);
        surr_vehicles = update_all_surr(surr_vehicles, dt, params);
    end

    fprintf('Simulation complete. Plotting results.\n');
    plot_results(ego, surr_vehicles, dt, params);
    
    fprintf('Animation starting and saving to video...\n');
    animate_results(ego, surr_vehicles, dt, params);
end
% =========================================================================
% HELPER FUNCTIONS
% =========================================================================

% % STREAMING_CHUNK: Defining ego vehicle initialization...
function ego = create_ego(x, y, psi, v)
    ego.x = x; ego.y = y; ego.psi = psi;
    % Added new states for dynamic model
    ego.vx = v; ego.vy = 0; ego.r = 0; ego.v = v; 
    
    ego.hist_x = []; ego.hist_y = []; ego.hist_psi = [];
    ego.hist_v = []; ego.hist_a = []; ego.hist_beta = [];
    % Save dynamic states history for potential later analysis
    ego.hist_vx = []; ego.hist_vy = []; ego.hist_r = []; 
    ego.hist_state = {};
end

% % STREAMING_CHUNK: Integrating the Dynamic Bicycle Model equations...
function ego = update_ego(ego, a, beta, dt, params, fsm_state)
    % Map the kinematic CBF output (beta) to the dynamic steering input (delta)
    % This acts as an interface between the high-level CBF planner and the dynamic plant
    delta = beta * (params.LF + params.LR) / params.LR;

    % Save history
    ego.hist_x(end+1) = ego.x;
    ego.hist_y(end+1) = ego.y;
    ego.hist_psi(end+1) = ego.psi;
    ego.hist_v(end+1) = ego.v;
    ego.hist_a(end+1) = a;
    ego.hist_beta(end+1) = beta;
    ego.hist_vx(end+1) = ego.vx;
    ego.hist_vy(end+1) = ego.vy;
    ego.hist_r(end+1) = ego.r;
    ego.hist_state{end+1} = fsm_state;
    
    % Slip Angles (using vx_safe to avoid division by zero at standstill)
    vx_safe = max(ego.vx, 0.1); 
    alpha_f = delta - atan((ego.vy + params.LF * ego.r) / vx_safe);
    alpha_r = -atan((ego.vy - params.LR * ego.r) / vx_safe);

    % Tire Forces (Linear Cornering Stiffness Model)
    Fyf = params.CAF * alpha_f;
    Fyr = params.CAR * alpha_r;

    % Dynamic Equations of Motion (State derivatives)
    dvx = a + ego.r * ego.vy; 
    dvy = (Fyf * cos(delta) + Fyr) / params.M - ego.r * ego.vx;
    dr  = (params.LF * Fyf * cos(delta) - params.LR * Fyr) / params.IZ;

    % Global Kinematics
    dx = ego.vx * cos(ego.psi) - ego.vy * sin(ego.psi);
    dy = ego.vx * sin(ego.psi) + ego.vy * cos(ego.psi);
    dpsi = ego.r;

    % Euler Integration
    ego.x = ego.x + dx * dt;
    ego.y = ego.y + dy * dt;
    ego.psi = ego.psi + dpsi * dt;
    ego.vx = max(ego.vx + dvx * dt, 0); % Prevent negative reversing
    ego.vy = ego.vy + dvy * dt;
    ego.r = ego.r + dr * dt;

    % Total Speed scalar
    ego.v = sqrt(ego.vx^2 + ego.vy^2);
end

% % STREAMING_CHUNK: Managing surrounding traffic behaviors...
function veh = create_surr(x, y, v_target)
    veh.x = x; veh.y = y; 
    veh.v = v_target; veh.v_target = v_target; 
    veh.a = 0; veh.vy = 0; 
    veh.hist_x = []; veh.hist_y = [];
end

function surr_vehicles = update_all_surr(surr_vehicles, dt, params)
    old_surr = surr_vehicles;
    for i = 1:length(surr_vehicles)
        veh = surr_vehicles(i);
        front_dx = inf;
        front_v = veh.v_target;
        for j = 1:length(old_surr)
            if i ~= j && abs(veh.y - old_surr(j).y) < params.LANE_WIDTH/2
                dx = old_surr(j).x - veh.x;
                if dx > 0 && dx < front_dx
                    front_dx = dx;
                    front_v = old_surr(j).v;
                end
            end
        end
        
        % Automatic brake/throttle adjustment to prevent collisions
        safe_dist = 8.0 + 1.2 * veh.v;
        if front_dx < safe_dist
            veh.a = -3.0; % Collision avoidance braking
        elseif front_dx < safe_dist * 2.0
            veh.a = 1.0 * (front_v - veh.v); % Speed matching
        else
            veh.a = 0.5 * (veh.v_target - veh.v); % Reaching target speed
        end
        veh.a = max(min(veh.a, 2.0), -4.0);
        
        veh.v = max(veh.v + veh.a * dt, 0);
        veh.hist_x(end+1) = veh.x;
        veh.hist_y(end+1) = veh.y;
        veh.x = veh.x + veh.v * dt;
        veh.y = veh.y + veh.vy * dt;
        surr_vehicles(i) = veh;
    end
end

function ctrl = create_controller(current_y, speed_limit, v0)
    ctrl.current_lane_y = current_y;
    ctrl.target_lane_y = current_y; % Same as current initially
    ctrl.speed_limit = speed_limit;
    ctrl.v_d = v0;
    ctrl.fsm_state = 'ACC';
    ctrl.cmd = 0; 
end

% =========================================================================
% CONTROL BARRIER FUNCTIONS (CBF) AND FSM LOGIC
% =========================================================================

% % STREAMING_CHUNK: Filtering relevant obstacles for CBF constraints...
function [fc, ft, bt] = get_vehicles_of_interest(ego, surr_vehicles, current_y, target_y, params)
    fc = []; ft = []; bt = [];
    min_dx_fc = inf; min_dx_ft = inf; min_dx_bt = inf;
    for i = 1:length(surr_vehicles)
        veh = surr_vehicles(i);
        if abs(veh.y - current_y) < params.LANE_WIDTH/2
            if veh.x > ego.x && (veh.x - ego.x) < min_dx_fc
                min_dx_fc = veh.x - ego.x;  fc = veh;
            end
        elseif abs(veh.y - target_y) < params.LANE_WIDTH/2
            if veh.x >= ego.x && (veh.x - ego.x) < min_dx_ft
                min_dx_ft = veh.x - ego.x;  ft = veh;
            elseif veh.x < ego.x && (ego.x - veh.x) < min_dx_bt
                min_dx_bt = ego.x - veh.x;  bt = veh;
            end
        end
    end
end

% % STREAMING_CHUNK: Formulating the Quadratic Program (QP) matrices...
function [A, b] = build_qp(active_cbfs, fc, ft, bt, y_l, ego, v_d, params)
    v = ego.v;  psi = ego.psi;  y = ego.y;
    A_list = []; b_list = [];
    
    % --- CLF ---
    A_list = [A_list; 2*(v - v_d), 0, -1, 0, 0];
    b_list = [b_list; -params.ALPHA_V * (v - v_d)^2];
    A_list = [A_list; 0, 2*(y - y_l)*v*cos(psi), 0, -1, 0];
    b_list = [b_list; -params.ALPHA_Y * (y - y_l)^2 - 2*(y - y_l)*v*sin(psi)];
    A_list = [A_list; 0, 2*psi*(v/params.LR), 0, 0, -1];
    b_list = [b_list; -params.ALPHA_PSI * psi^2];
    
    % --- CBF ---
    D_min = params.L_FC + params.L_RC;
    
    if ismember('fc', active_cbfs) && ~isempty(fc)
        dx_fc = fc.x - ego.x - D_min;
        if v >= fc.v
            h_fc = dx_fc - (1 + params.EPSILON)*v - ((fc.v - v)^2) / (2 * params.A_L);
            L_f_h = fc.v - v*cos(psi) - ((fc.v - v)/params.A_L) * fc.a;
            L_g_h_a = ((fc.v - v)/params.A_L) - (1 + params.EPSILON);
        else
            h_fc = dx_fc - (1 + params.EPSILON)*v;
            L_f_h = fc.v - v*cos(psi);
            L_g_h_a = -(1 + params.EPSILON);
        end
        A_list = [A_list; -L_g_h_a, 0, 0, 0, 0];
        b_list = [b_list; params.GAMMA_FC * h_fc + L_f_h];
    end
    
    if ismember('ft', active_cbfs) && ~isempty(ft)
        dx_ft = ft.x - ego.x - D_min;
        if v >= ft.v
            h_ft = dx_ft - (1 + params.EPSILON)*v - ((ft.v - v)^2) / (2 * params.A_L);
            L_f_h = ft.v - v*cos(psi) - ((ft.v - v)/params.A_L) * ft.a;
            L_g_h_a = ((ft.v - v)/params.A_L) - (1 + params.EPSILON);
        else
            h_ft = dx_ft - (1 + params.EPSILON)*v;
            L_f_h = ft.v - v*cos(psi);
            L_g_h_a = -(1 + params.EPSILON);
        end
        A_list = [A_list; -L_g_h_a, 0, 0, 0, 0];
        b_list = [b_list; params.GAMMA_FT * h_ft + L_f_h];
    end
    
    if ismember('bt', active_cbfs) && ~isempty(bt)
        dx_bt = ego.x - bt.x - D_min;
        if bt.v >= v
            h_bt = dx_bt - (1 + params.EPSILON)*bt.v - ((bt.v - v)^2) / (2 * params.A_L);
            L_f_h = v*cos(psi) - bt.v - (1 + params.EPSILON)*bt.a - ((bt.v - v)/params.A_L)*bt.a;
            L_g_h_a = (bt.v - v)/params.A_L;
        else
            h_bt = dx_bt - (1 + params.EPSILON)*bt.v;
            L_f_h = v*cos(psi) - bt.v - (1 + params.EPSILON)*bt.a;
            L_g_h_a = 0;
        end
        A_list = [A_list; -L_g_h_a, 0, 0, 0, 0];
        b_list = [b_list; params.GAMMA_BT * h_bt + L_f_h];
    end
    
    A = A_list; b = b_list;
end

% % STREAMING_CHUNK: Solving the QP subject to actuator bounds...
function [z, fval, exitflag] = solve_qp(A, b, params)
    H = diag([1.0, 10.0, 2*params.P_V, 2*params.P_Y, 2*params.P_PSI]);
    f = zeros(5, 1);
    lb = [-params.A_L; -params.BETA_MAX; -inf; -inf; -inf];
    ub = [params.A_L; params.BETA_MAX;  inf;  inf;  inf];
    options = optimoptions('quadprog', 'Display', 'off');
    [z, fval, exitflag] = quadprog(H, f, A, b, [], [], lb, ub, zeros(5,1), options);
end

% % STREAMING_CHUNK: Evaluating FSM state transitions...
function [a_opt, beta_opt, ctrl] = controller_step(ctrl, ego, surr_vehicles, params)
    % Relevant target lane and lateral p signal
    y_err = ego.y - ctrl.target_lane_y;
    if abs(ego.y - ctrl.current_lane_y) < 0.2
        p = 0;
    elseif abs(y_err) < 0.2
        p = 1;
    else
        p = 0.5;
    end

    e = 0;
    if strcmp(ctrl.fsm_state, 'ACC') && ctrl.cmd ~= 0
        if ctrl.cmd == 1 && ctrl.current_lane_y < params.LANE_WIDTH - 0.1
            test_target = ctrl.current_lane_y + params.LANE_WIDTH;
            [fc_t, ft_t, bt_t] = get_vehicles_of_interest(ego, surr_vehicles, ctrl.current_lane_y, test_target, params);
            [A_t, b_t] = build_qp({'fc', 'ft', 'bt'}, fc_t, ft_t, bt_t, test_target, ego, ctrl.speed_limit, params);
            [~, ~, exitflag_test] = solve_qp(A_t, b_t, params);
            if exitflag_test > 0; e = 1; end
        elseif ctrl.cmd == -1 && ctrl.current_lane_y > -params.LANE_WIDTH + 0.1
            test_target = ctrl.current_lane_y - params.LANE_WIDTH;
            [fc_t, ft_t, bt_t] = get_vehicles_of_interest(ego, surr_vehicles, ctrl.current_lane_y, test_target, params);
            [A_t, b_t] = build_qp({'fc', 'ft', 'bt'}, fc_t, ft_t, bt_t, test_target, ego, ctrl.speed_limit, params);
            [~, ~, exitflag_test] = solve_qp(A_t, b_t, params);
            if exitflag_test > 0; e = 1; end
        end
    elseif ismember(ctrl.fsm_state, {'L', 'R'})
        [fc_t, ft_t, bt_t] = get_vehicles_of_interest(ego, surr_vehicles, ctrl.current_lane_y, ctrl.target_lane_y, params);
        [A_t, b_t] = build_qp({'fc', 'ft', 'bt'}, fc_t, ft_t, bt_t, ctrl.target_lane_y, ego, ctrl.v_d, params);
        [~, ~, exitflag_test] = solve_qp(A_t, b_t, params);
        if exitflag_test > 0; e = 1; end
    end
    
    % FSM STATE TRANSITIONS 
    if strcmp(ctrl.fsm_state, 'ACC')
        target_y = ctrl.current_lane_y;  active_cbfs = {'fc'};
        if ctrl.cmd == 1 && e == 1 && ctrl.current_lane_y < params.LANE_WIDTH - 0.1
            ctrl.fsm_state = 'L';
            ctrl.target_lane_y = ctrl.current_lane_y + params.LANE_WIDTH;
            target_y = ctrl.target_lane_y;  active_cbfs = {'fc', 'ft', 'bt'};
        elseif ctrl.cmd == -1 && e == 1 && ctrl.current_lane_y > -params.LANE_WIDTH + 0.1
            ctrl.fsm_state = 'R';
            ctrl.target_lane_y = ctrl.current_lane_y - params.LANE_WIDTH;
            target_y = ctrl.target_lane_y;  active_cbfs = {'fc', 'ft', 'bt'};
        end
        
    elseif strcmp(ctrl.fsm_state, 'L')
        target_y = ctrl.target_lane_y;  active_cbfs = {'fc', 'ft', 'bt'};
        if e == 0
            ctrl.fsm_state = 'BL';  
            target_y = ctrl.current_lane_y; active_cbfs = {'fc'};           
        elseif p == 1
            ctrl.fsm_state = 'ACC';
            ctrl.v_d = ctrl.speed_limit; % Accelerates to target speed once fully settled in lane
            ctrl.current_lane_y = ctrl.target_lane_y;
            target_y = ctrl.current_lane_y; active_cbfs = {'fc'};
        end
        
    elseif strcmp(ctrl.fsm_state, 'R')
        target_y = ctrl.target_lane_y;  active_cbfs = {'fc', 'ft', 'bt'};
        if e == 0
            ctrl.fsm_state = 'BR';  
            target_y = ctrl.current_lane_y; active_cbfs = {'fc'};           
        elseif p == 1
            ctrl.fsm_state = 'ACC';
            ctrl.current_lane_y = ctrl.target_lane_y;
            target_y = ctrl.current_lane_y; active_cbfs = {'fc'};
        end
        
    elseif strcmp(ctrl.fsm_state, 'BL') || strcmp(ctrl.fsm_state, 'BR')
        target_y = ctrl.current_lane_y; active_cbfs = {'fc'};
        if p == 0
            ctrl.fsm_state = 'ACC';
        end
    end
    
    % Final Solver
    [fc_final, ft_final, bt_final] = get_vehicles_of_interest(ego, surr_vehicles, ctrl.current_lane_y, target_y, params);
    [A, b] = build_qp(active_cbfs, fc_final, ft_final, bt_final, target_y, ego, ctrl.v_d, params);
    [z, ~, exitflag] = solve_qp(A, b, params);
    
    if exitflag > 0
        a_opt = z(1); beta_opt = z(2);
    else
        a_opt = -params.A_L; beta_opt = 0.0;
    end
end

% =========================================================================
% PLOTTING 
% =========================================================================
% % STREAMING_CHUNK: Plotting the simulation results...
function plot_results(ego, surr_vehicles, dt, params)
    time = (0:length(ego.hist_x)-1) * dt;
    figure('Name', 'CBF-QP Autonomous Lane Change - Static Results', 'Position', [100, 100, 800, 800]);
    
    subplot(3, 1, 1);
    plot(ego.hist_x, ego.hist_y, 'r-', 'LineWidth', 2); hold on;
    
    colors = {[0, 0.4470, 0.7410], [0.8500, 0.3250, 0.0980], [0.9290, 0.6940, 0.1250], ...
              [0.4940, 0.1840, 0.5560], [0.4660, 0.6740, 0.1880], [0.3010, 0.7450, 0.9330]};
              
    for i = 1:length(surr_vehicles)
        plot(surr_vehicles(i).hist_x, surr_vehicles(i).hist_y, '--', 'Color', colors{i}, 'LineWidth', 1.5, 'DisplayName', sprintf('Vehicle %d', i));
    end
    
    yline(-params.LANE_WIDTH*1.5, 'k-', 'LineWidth', 1, 'HandleVisibility', 'off'); 
    yline(-params.LANE_WIDTH, 'k--', 'LineWidth', 1.5, 'DisplayName', 'Right Lane');
    yline(0, 'k:', 'LineWidth', 1.5, 'DisplayName', 'Center Lane');
    yline(params.LANE_WIDTH, 'k--', 'LineWidth', 1.5, 'DisplayName', 'Left Lane');
    yline(params.LANE_WIDTH*1.5, 'k-', 'LineWidth', 1, 'HandleVisibility', 'off'); 
    
    title('Vehicle Trajectories (Bird''s Eye View)'); xlabel('X Position (m)'); ylabel('Y Position (m)');
    legend('Ego Vehicle', 'Location', 'eastoutside'); grid on; ylim([-params.LANE_WIDTH*2, params.LANE_WIDTH*2]);
    
    subplot(3, 1, 2);
    plot(time, ego.hist_v, 'b-', 'LineWidth', 2);
    title('Ego Vehicle Speed Profile'); xlabel('Time (s)'); ylabel('Speed (m/s)'); grid on;
    
    subplot(3, 1, 3);
    plot(time, ego.hist_beta, 'g-', 'LineWidth', 2, 'DisplayName', 'Slip Angle (beta) [rad]'); hold on;
    plot(time, ego.hist_a / params.A_L, 'r--', 'LineWidth', 1.5, 'DisplayName', 'Normalized Accel (a/a_{max})');
    title('Control Inputs'); xlabel('Time (s)'); legend; grid on;
end

% % STREAMING_CHUNK: Animating the maneuver...
function animate_results(ego, surr_vehicles, dt, params)
    figure('Name', 'Autonomous Lane Change Animation', 'Position', [150, 150, 1200, 350]);
    
    % ========================================================
    % VIDEO RECORDER 
    % ========================================================
    video_name = 'Autonomous_Maneuver_Animation.mp4';
    v = VideoWriter(video_name, 'MPEG-4');
    v.FrameRate = 20; % Video fluency
    open(v);
    
    steps = length(ego.hist_x);
    colors = {[0, 0.4470, 0.7410], [0.8500, 0.3250, 0.0980], [0.9290, 0.6940, 0.1250], ...
              [0.4940, 0.1840, 0.5560], [0.4660, 0.6740, 0.1880], [0.3010, 0.7450, 0.9330]};
    
    for k = 1:2:steps
        clf; hold on;
        
        yline(params.LANE_WIDTH*1.5, 'k-', 'LineWidth', 1);
        yline(params.LANE_WIDTH, 'k--', 'LineWidth', 1.5);
        yline(0, 'k:', 'LineWidth', 1.5);
        yline(-params.LANE_WIDTH, 'k--', 'LineWidth', 1.5);
        yline(-params.LANE_WIDTH*1.5, 'k-', 'LineWidth', 1);
        
        draw_car(ego.hist_x(k), ego.hist_y(k), ego.hist_psi(k), params, 'r');
        
        for i = 1:length(surr_vehicles)
            draw_car(surr_vehicles(i).hist_x(k), surr_vehicles(i).hist_y(k), 0, params, colors{i});
            text(surr_vehicles(i).hist_x(k), surr_vehicles(i).hist_y(k)+1.5, num2str(i), 'Color', colors{i}, 'FontWeight', 'bold');
        end
        
        axis equal;
        xlim([ego.hist_x(k) - 40, ego.hist_x(k) + 160]); % Cinematic wide angle
        ylim([-params.LANE_WIDTH*2.5, params.LANE_WIDTH*2.5]); 
        
        title(sprintf('Time: %.2f s | FSM State: %s', k*dt, ego.hist_state{k}));
        xlabel('X Position (m)'); ylabel('Y Position (m)');
        grid on; drawnow; 
        frame = getframe(gcf);
        writeVideo(v, frame);
    end
    
    close(v);

end

function draw_car(x, y, psi, params, color)
    pts = [ params.L_FC,  params.W_LC; -params.L_RC,  params.W_LC;
           -params.L_RC, -params.W_RC;  params.L_FC, -params.W_RC];
    R = [cos(psi), -sin(psi); sin(psi),  cos(psi)];
    rot_pts = (R * pts')'; glob_pts_x = rot_pts(:,1) + x; glob_pts_y = rot_pts(:,2) + y;
    patch(glob_pts_x, glob_pts_y, color, 'FaceAlpha', 0.6, 'EdgeColor', 'k', 'LineWidth', 1.2);
end