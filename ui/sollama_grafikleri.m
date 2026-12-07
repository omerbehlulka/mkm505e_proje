function sollama_grafikleri(results, save_video, draw_plots)
if nargin < 2; save_video = false; end
if nargin < 3; draw_plots = true; end
if draw_plots
    plot_results(results.ego, results.surr_vehicles, results.dt, results.params);
    plot_controller_diagnostics(results);
end
if save_video
    animate_results(results.ego, results.surr_vehicles, results.dt, results.params, ...
        results.controller_type, results.scenario);
end
end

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

function animate_results(ego, surr_vehicles, dt, params, controller_type, scenario)
figure('Name', 'Autonomous Lane Change Animation', 'Position', [150, 150, 1200, 350]);

if nargin >= 6 && ~isempty(controller_type) && ~isempty(scenario)
    video_name = sprintf('Animation_%s_%s.mp4', controller_type, scenario);
else
    video_name = 'Autonomous_Maneuver_Animation.mp4';
end
v = VideoWriter(video_name, 'MPEG-4');
v.FrameRate = 1/(2*dt);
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
          (k-1)*dt, ego.hist_state{k}, ego.hist_v(k), ego.hist_delta(k)*180/pi));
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
% =====================================================================
% TEMP ADAPTER -- other controllers are external .m functions
% =====================================================================
function plot_controller_diagnostics(res)
t      = res.log.t(:);
target = res.log.target(:);
raw    = res.log.raw(:);

e     = res.ego;
p     = res.params;
y     = e.hist_y(:);
delta = e.hist_delta(:);
ay    = e.hist_ay(:);

lw = 1.5; % Varsayilan 0.5 cizgi kalinligindan 1 boyut artirildi

% Yuzdesel asim (Overshoot %) hesabi (Asim olmayan yerlerde 0)
overshoot_pct = zeros(size(y));
y_prev_target = y(1);
for k = 1:numel(y)
    if k > 1 && abs(target(k) - target(k-1)) > 1e-6
        y_prev_target = target(k-1);
    end
    step_amp = target(k) - y_prev_target;
    if abs(step_amp) > 1e-6
        raw_os = ((y(k) - target(k)) * sign(step_amp) / abs(step_amp)) * 100;
        overshoot_pct(k) = max(0, raw_os);
    end
end

figure('Name',[res.controller_type ' tracking and actuator diagnostics']);

% 1. Lateral Position (Filtered reference kaldirildi)
subplot(3,2,1);
plot(t, target, '--', 'LineWidth', lw); hold on;
plot(t, y, 'r', 'LineWidth', lw);
legend('Target', 'Actual'); ylabel('y (m)'); grid on;
axis tight; yl = ylim; ylim([yl(1)-3, yl(2)+3]);

% 2. Tracking Error (Target vs Actual)
subplot(3,2,2);
plot(t, y - target, 'LineWidth', lw); hold on;
yline(0, ':', 'LineWidth', lw);
ylabel('Tracking error (m)'); grid on;
axis tight; yl = ylim; ylim([yl(1)-3, yl(2)+3]);

% 3. Steering Angle
subplot(3,2,3);
plot(t, raw*180/pi, '--', 'LineWidth', lw); hold on;
plot(t, delta*180/pi, 'LineWidth', lw);
yline(p.DELTA_MAX*180/pi, ':', 'LineWidth', lw);
yline(-p.DELTA_MAX*180/pi, ':', 'LineWidth', lw);
legend('Raw', 'Applied'); ylabel('Steering (deg)'); grid on;
axis tight; yl = ylim; ylim([yl(1)-3, yl(2)+3]);

% 4. Steering Rate
subplot(3,2,4);
plot(t, diff([0; delta])/res.dt*180/pi, 'LineWidth', lw); hold on;
yline(p.DELTA_RATE_MAX*180/pi, ':', 'LineWidth', lw);
yline(-p.DELTA_RATE_MAX*180/pi, ':', 'LineWidth', lw);
ylabel('Steering rate (deg/s)'); grid on;
axis tight; yl = ylim; ylim([yl(1)-3, yl(2)+3]);

% 5. Overshoot (%)
subplot(3,2,5);
plot(t, overshoot_pct, 'LineWidth', lw);
ylabel('Overshoot (%)'); xlabel('Time (s)'); grid on;
axis tight; yl = ylim; ylim([yl(1)-3, yl(2)+3]);

% 6. Lateral Acceleration
subplot(3,2,6);
plot(t, ay, 'LineWidth', lw);
ylabel('Lateral accel (m/s^2)'); xlabel('Time (s)'); grid on;
axis tight; yl = ylim; ylim([yl(1)-3, yl(2)+3]);

if strcmp(res.controller_type, 'LQR')
    figure('Name', 'LQR gain scheduling');
    subplot(2,1,1);
    plot(t, res.log.K, 'LineWidth', lw);
    legend('K1', 'K2', 'K3', 'K4'); ylabel('Gain'); grid on;
    axis tight; yl = ylim; ylim([yl(1)-3, yl(2)+3]);

    subplot(2,1,2);
    plot(t, res.log.rho, 'LineWidth', lw); hold on;
    yline(1, '--', 'LineWidth', lw);
    ylabel('Spectral radius'); xlabel('Time (s)'); grid on;
    axis tight; yl = ylim; ylim([yl(1)-3, yl(2)+3]);
end
end
