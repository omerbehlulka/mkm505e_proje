function [T, B] = makale_ciktilari_uret(B, controllers, scenarios, out_dir)
% MAKALE_CIKTILARI_URET MKM 505E makale tablo, CSV, MAT ve sekillerini uretir.
%   paper_outputs/ klasorune kaydeder:
%     1. benchmark_all_results.mat
%     2. summary_metrics.csv
%     3. table1_performance.tex
%     4. table2_safety.tex
%     5. fig1_s1_vs_s3_overlay.{png,pdf}
%     6. fig2_s2_high_speed.{png,pdf}
%     7. fig3_s4_emergency_abort.{png,pdf}
%     8. fig4_pareto_tradeoff.{png,pdf}
%     9. fig5_normalized_scores.{png,pdf}

if nargin < 2 || isempty(controllers); controllers = {'LQR', 'NDI', 'MPC', 'SMC'}; end
if nargin < 3 || isempty(scenarios);   scenarios   = {'S1', 'S2', 'S3', 'S4'}; end
if nargin < 4 || isempty(out_dir);     out_dir     = 'paper_outputs'; end

if ~exist(out_dir, 'dir'); mkdir(out_dir); end

% Sabit makale renk paleti ve cizgi stilleri
styles.LQR = struct('color', [0.000, 0.447, 0.741], 'ls', '-',  'marker', 'o');
styles.NDI = struct('color', [0.466, 0.674, 0.188], 'ls', '-.', 'marker', 's');
styles.MPC = struct('color', [0.850, 0.325, 0.098], 'ls', '-',  'marker', '^');
styles.SMC = struct('color', [0.635, 0.078, 0.184], 'ls', '--', 'marker', 'd');
styles.CBF = struct('color', [0.494, 0.184, 0.556], 'ls', ':',  'marker', 'v');

rows = {};
for s = 1:numel(scenarios)
    scen = scenarios{s};
    for c = 1:numel(controllers)
        ctrl = controllers{c};
        res = B.(scen).(ctrl);
        m = res.metrics;

        rows(end+1, :) = {scen, ctrl, ...
            m.RMSE_ref*100, m.RMSE_target, m.max_abs_error*100, ...
            m.max_overshoot_pct, m.mean_settling_time_s, m.max_settling_time_s, ...
            m.max_ay, m.max_jerk_y, m.rms_jerk_y, ...
            m.max_steering_deg, m.max_rate_deg_s, m.rms_rate_deg_s, m.steering_effort, ...
            m.limited_samples, m.limited_pct, ...
            m.max_beta_deg, m.max_yaw_rate_deg_s, ...
            m.mean_cpu_ms, m.max_cpu_ms, ...
            m.completed_changes, m.abort_events, m.abort_recovery_time_s, ...
            m.qp_failures, m.min_clearance_m, m.min_same_lane_gap_m, m.min_h_cbf, m.collision_free}; %#ok<AGROW>
    end
end

col_names = {'Scenario','Controller', ...
    'RMSE_ref_cm','RMSE_target_m','MaxErr_cm', ...
    'MaxOS_pct','MeanTs_s','MaxTs_s', ...
    'MaxAy_ms2','MaxJerk_ms3','RmsJerk_ms3', ...
    'MaxDelta_deg','MaxRate_degs','RmsRate_degs','Effort_rad2s', ...
    'LimSamples','LimPct', ...
    'MaxBeta_deg','MaxYawRate_degs', ...
    'MeanCPU_ms','MaxCPU_ms', ...
    'CompletedLC','Aborts','AbortRec_s', ...
    'QPFailures','MinClear_m','MinSameLane_m','MinH_CBF','CollisionFree'};

T = cell2table(rows, 'VariableNames', col_names);
writetable(T, fullfile(out_dir, 'summary_metrics.csv'));
save(fullfile(out_dir, 'benchmark_all_results.mat'), 'B', 'T', 'controllers', 'scenarios');
fprintf('\n--- MAKALE OZET METRIK TABLOSU ---\n');
disp(T(:, {'Scenario','Controller','RMSE_ref_cm','MaxOS_pct','MeanTs_s','MaxAy_ms2','MaxJerk_ms3','MaxBeta_deg','MeanCPU_ms','MinClear_m'}));

% LaTeX Tablolari (Table 1 & Table 2)
write_latex_table1(T, scenarios, controllers, fullfile(out_dir, 'table1_performance.tex'));
write_latex_table2(T, scenarios, controllers, fullfile(out_dir, 'table2_safety.tex'));

% Makale Grafikleri (Fig 1 - Fig 5)
if isfield(B, 'S1') && isfield(B, 'S3')
    plot_fig1_s1_vs_s3(B, controllers, styles, out_dir);
end
if isfield(B, 'S2')
    plot_fig2_s2_high_speed(B, controllers, styles, out_dir);
end
if isfield(B, 'S4')
    plot_fig3_s4_abort(B, controllers, styles, out_dir);
end
plot_fig4_pareto(T, controllers, scenarios, styles, out_dir);
if any(strcmp(scenarios, 'S3'))
    plot_fig5_normalized(T, controllers, styles, out_dir);
end

fprintf('\n[TAMAMLANDI] Tum makale tablo ve grafikleri "%s" klasorune kaydedildi.\n', out_dir);
end

% =========================================================================
% LATEX TABLO URETICILERI
% =========================================================================

function write_latex_table1(T, scenarios, controllers, filepath)
fid = fopen(filepath, 'w');
fprintf(fid, '%% Otomatik uretilen Makale Tablo 1 (Performans, Konfor ve Hesaplama Yuku)\n');
fprintf(fid, '\\begin{table*}[t]\n\\centering\n\\caption{Quantitative Performance Comparison Across Scenarios S1--S4 (Best values per scenario in \\textbf{bold}).}\n');
fprintf(fid, '\\label{tab:main_comparison}\n\\scriptsize\n\\setlength{\\tabcolsep}{4pt}\n');
fprintf(fid, '\\begin{tabular}{@{}llrrrrrrrrr@{}}\n\\toprule\n');
fprintf(fid, '\\textbf{Scen.} & \\textbf{Ctrl.} & \\textbf{$\\text{RMSE}_{\\text{ref}}$} & \\textbf{Max OS} & \\textbf{$T_s$} & \\textbf{$\\max|a_y|$} & \\textbf{$\\max|j_y|$} & \\textbf{$\\max|\\beta|$} & \\textbf{$E_\\delta$} & \\textbf{Lim.} & \\textbf{CPU} \\\\\n');
fprintf(fid, ' & & (cm) & (\\%%) & (s) & (m/s$^2$) & (m/s$^3$) & (deg) & (rad$^2$s) & (\\%%) & (ms) \\\\\n\\midrule\n');

for s = 1:numel(scenarios)
    scen = scenarios{s};
    sub = T(strcmp(T.Scenario, scen), :);
    best_rmse = min(sub.RMSE_ref_cm);
    best_os   = min(sub.MaxOS_pct);
    best_ts   = min(sub.MeanTs_s);
    best_ay   = min(sub.MaxAy_ms2);
    best_jy   = min(sub.MaxJerk_ms3);
    best_beta = min(sub.MaxBeta_deg);
    best_eff  = min(sub.Effort_rad2s);
    best_lim  = min(sub.LimPct);
    best_cpu  = min(sub.MeanCPU_ms);

    for c = 1:numel(controllers)
        r = sub(strcmp(sub.Controller, controllers{c}), :);
        if c == 1, s_lbl = sprintf('\\textbf{%s}', scen); else, s_lbl = ''; end
        fprintf(fid, '%s & %s & %s & %s & %s & %s & %s & %s & %s & %s & %s \\\\\n', ...
            s_lbl, controllers{c}, ...
            fmt_best(r.RMSE_ref_cm,  best_rmse, '%.2f'), ...
            fmt_best(r.MaxOS_pct,    best_os,   '%.2f'), ...
            fmt_best(r.MeanTs_s,     best_ts,   '%.2f'), ...
            fmt_best(r.MaxAy_ms2,    best_ay,   '%.2f'), ...
            fmt_best(r.MaxJerk_ms3,  best_jy,   '%.1f'), ...
            fmt_best(r.MaxBeta_deg,  best_beta, '%.2f'), ...
            fmt_best(r.Effort_rad2s, best_eff,  '%.4f'), ...
            fmt_best(r.LimPct,       best_lim,  '%.1f'), ...
            fmt_best(r.MeanCPU_ms,   best_cpu,  '%.2f'));
    end
    if s < numel(scenarios), fprintf(fid, '\\midrule\n'); end
end
fprintf(fid, '\\bottomrule\n\\end{tabular}\n\\end{table*}\n');
fclose(fid);
end

function write_latex_table2(T, scenarios, controllers, filepath)
fid = fopen(filepath, 'w');
fprintf(fid, '%% Otomatik uretilen Makale Tablo 2 (Guvenlik ve CBF-QP Dogrulamasi)\n');
fprintf(fid, '\\begin{table}[t]\n\\centering\n\\caption{Safety and CBF-CLF-QP Verification Across Scenarios S1--S4.}\n');
fprintf(fid, '\\label{tab:safety_summary}\n\\scriptsize\n\\setlength{\\tabcolsep}{4pt}\n');
fprintf(fid, '\\begin{tabular}{@{}llrrrrrr@{}}\n\\toprule\n');
fprintf(fid, '\\textbf{Scen.} & \\textbf{Ctrl.} & \\textbf{LC} & \\textbf{Abort} & \\textbf{$T_{\\text{rec}}$ (s)} & \\textbf{QP Fail} & \\textbf{$d_{\\min}$ (m)} & \\textbf{$h_{\\min}$} \\\\\n\\midrule\n');

for s = 1:numel(scenarios)
    scen = scenarios{s};
    sub = T(strcmp(T.Scenario, scen), :);
    for c = 1:numel(controllers)
        r = sub(strcmp(sub.Controller, controllers{c}), :);
        if c == 1, s_lbl = sprintf('\\textbf{%s}', scen); else, s_lbl = ''; end
        if isnan(r.AbortRec_s), rec_str = '--'; else, rec_str = sprintf('%.2f', r.AbortRec_s); end
        fprintf(fid, '%s & %s & %d & %d & %s & %d & %.2f & %.2f \\\\\n', ...
            s_lbl, controllers{c}, r.CompletedLC, r.Aborts, rec_str, r.QPFailures, r.MinClear_m, r.MinH_CBF);
    end
    if s < numel(scenarios), fprintf(fid, '\\midrule\n'); end
end
fprintf(fid, '\\bottomrule\n\\end{tabular}\n\\end{table}\n');
fclose(fid);
end

function s = fmt_best(val, best_val, fmt)
if isnan(val)
    s = '--';
elseif abs(val - best_val) <= 1e-6 * max(1, abs(best_val))
    s = ['\textbf{' sprintf(fmt, val) '}'];
else
    s = sprintf(fmt, val);
end
end

% =========================================================================
% SEKIL 1: S1 (KURU) vs S3 (YAGMURLU) ZOOMLU OVERLAY KARSILASTIRMASI
% =========================================================================

function plot_fig1_s1_vs_s3(B, controllers, styles, out_dir)
fig = figure('Name','Fig 1: S1 vs S3 Overlay','Color','w','Position',[80, 60, 1050, 720],'Visible','off');
ref_res_s1 = B.S1.(controllers{1});
t_zoom = find_maneuver_window(ref_res_s1, 3, [-0.5, 7.5]);

scen_pair = {'S1', 'S3'};
scen_titles = {'S1: Dry Asphalt (C_\alpha = 150 kN/rad)', 'S3: Wet Road — 50% Grip Loss (C_\alpha = 75 kN/rad)'};

for col = 1:2
    sc = scen_pair{col};
    ref_r = B.(sc).(controllers{1});
    t = ref_r.log.t(:);

    subplot(3, 2, col); hold on; grid on;
    plot(t, ref_r.log.target, 'k:', 'LineWidth', 1.0, 'DisplayName', 'Target Lane');
    plot(t, ref_r.ego.hist_yref, 'k--', 'LineWidth', 1.4, 'DisplayName', 'Ref (y_{ref})');
    for c = 1:numel(controllers)
        cn = controllers{c}; r = B.(sc).(cn); st = styles.(cn);
        plot(r.log.t, r.ego.hist_y, 'Color', st.color, 'LineStyle', st.ls, 'LineWidth', 1.8, 'DisplayName', cn);
    end
    xlim(t_zoom); ylim([-0.4, 3.4]);
    title(scen_titles{col}, 'FontWeight', 'bold');
    if col == 1, ylabel('Lateral Pos. y (m)'); end
    if col == 2, legend('Location', 'northeast', 'NumColumns', 2); end

    subplot(3, 2, 2 + col); hold on; grid on;
    yline(0, 'k:', 'LineWidth', 0.9, 'HandleVisibility', 'off');
    for c = 1:numel(controllers)
        cn = controllers{c}; r = B.(sc).(cn); st = styles.(cn);
        err_cm = (r.ego.hist_y(:) - r.ego.hist_yref(:)) * 100;
        plot(r.log.t, err_cm, 'Color', st.color, 'LineStyle', st.ls, 'LineWidth', 1.7, 'DisplayName', cn);
    end
    xlim(t_zoom);
    if col == 1, ylabel('Tracking Error (cm)'); end

    subplot(3, 2, 4 + col); hold on; grid on;
    yline(0, 'k:', 'LineWidth', 0.9, 'HandleVisibility', 'off');
    for c = 1:numel(controllers)
        cn = controllers{c}; r = B.(sc).(cn); st = styles.(cn);
        plot(r.log.t, r.ego.hist_delta * 180/pi, 'Color', st.color, 'LineStyle', st.ls, 'LineWidth', 1.7, 'DisplayName', cn);
    end
    xlim(t_zoom); xlabel('Time (s)');
    if col == 1, ylabel('Steering \delta (deg)'); end
end
save_pub_fig(fig, fullfile(out_dir, 'fig1_s1_vs_s3_overlay'));
close(fig);
end

% =========================================================================
% SEKIL 2: S2 YUKSEK HIZ (30 m/s) DINAMIK KARARLILIK
% =========================================================================

function plot_fig2_s2_high_speed(B, controllers, styles, out_dir)
fig = figure('Name','Fig 2: S2 High-Speed Stability','Color','w','Position',[100, 80, 960, 680],'Visible','off');
ref_r = B.S2.(controllers{1});
t_zoom = find_maneuver_window(ref_r, 3, [-0.5, 7.5]);
p = ref_r.params;

subplot(2,2,1); hold on; grid on;
for c = 1:numel(controllers)
    cn = controllers{c}; r = B.S2.(cn); st = styles.(cn);
    plot(r.log.t, r.ego.hist_delta*180/pi, 'Color', st.color, 'LineStyle', st.ls, 'LineWidth', 1.8, 'DisplayName', cn);
end
xlim(t_zoom); ylabel('Steering Angle \delta (deg)'); title('Steering Angle (S2: 30 m/s)');
legend('Location', 'best');

subplot(2,2,2); hold on; grid on;
yline( p.DELTA_RATE_MAX*180/pi, 'k--', 'LineWidth', 1.1, 'DisplayName', 'Limit (\pm25 deg/s)');
yline(-p.DELTA_RATE_MAX*180/pi, 'k--', 'LineWidth', 1.1, 'HandleVisibility', 'off');
for c = 1:numel(controllers)
    cn = controllers{c}; r = B.S2.(cn); st = styles.(cn);
    rate = diff([0; r.ego.hist_delta(:)]) / r.dt * 180/pi;
    plot(r.log.t, rate, 'Color', st.color, 'LineStyle', st.ls, 'LineWidth', 1.7, 'DisplayName', cn);
end
xlim(t_zoom); ylim([-30, 30]); ylabel('Steering Rate (deg/s)'); title('Actuator Slew Rate');

subplot(2,2,3); hold on; grid on;
for c = 1:numel(controllers)
    cn = controllers{c}; r = B.S2.(cn); st = styles.(cn);
    plot(r.log.t, r.ego.hist_ay, 'Color', st.color, 'LineStyle', st.ls, 'LineWidth', 1.8, 'DisplayName', cn);
end
xlim(t_zoom); xlabel('Time (s)'); ylabel('Lateral Accel a_y (m/s^2)'); title('Lateral Acceleration');

subplot(2,2,4); hold on; grid on;
for c = 1:numel(controllers)
    cn = controllers{c}; r = B.S2.(cn); st = styles.(cn);
    beta_deg = atan(r.ego.hist_vy(:) ./ max(r.ego.hist_vx(:), 0.5)) * 180/pi;
    plot(r.log.t, beta_deg, 'Color', st.color, 'LineStyle', st.ls, 'LineWidth', 1.8, 'DisplayName', cn);
end
xlim(t_zoom); xlabel('Time (s)'); ylabel('Sideslip Angle \beta (deg)'); title('Vehicle Sideslip Angle (4-DOF)');

save_pub_fig(fig, fullfile(out_dir, 'fig2_s2_high_speed'));
close(fig);
end

% =========================================================================
% SEKIL 3: S4 ACIL KACINMA (L -> BL) ANATOMISI
% =========================================================================

function plot_fig3_s4_abort(B, controllers, styles, out_dir)
fig = figure('Name','Fig 3: S4 Emergency Abort','Color','w','Position',[120, 60, 920, 740],'Visible','off');
ref_r = B.S4.(controllers{1});
t_win = [0, 8.0];

is_ab = strcmp(ref_r.log.fsm_state, 'BL') | strcmp(ref_r.log.fsm_state, 'BR');
k_ab  = find(is_ab, 1, 'first');
if isempty(k_ab), t_ab = NaN; else, t_ab = ref_r.log.t(k_ab); end

subplot(3,1,1); hold on; grid on;
plot(ref_r.log.t, ref_r.log.target, 'k:', 'LineWidth', 1.2, 'DisplayName', 'FSM Target');
plot(ref_r.log.t, ref_r.ego.hist_yref, 'k--', 'LineWidth', 1.3, 'DisplayName', 'Smoothed Ref');
for c = 1:numel(controllers)
    cn = controllers{c}; r = B.S4.(cn); st = styles.(cn);
    plot(r.log.t, r.ego.hist_y, 'Color', st.color, 'LineStyle', st.ls, 'LineWidth', 1.9, 'DisplayName', cn);
end
if ~isnan(t_ab)
    xline(t_ab, 'r--', 'LineWidth', 1.3, 'DisplayName', sprintf('Abort Trigger (BL, t=%.2fs)', t_ab));
end
xlim(t_win); ylim([-3.5, 0.5]); ylabel('Lateral Pos. y (m)');
title('S4 Emergency Maneuver Abort (L \rightarrow BL) and Lane Recovery');
legend('Location', 'northeast', 'NumColumns', 2);

subplot(3,1,2); hold on; grid on;
yyaxis left;
plot(ref_r.log.t, ref_r.ego.hist_a, 'b-', 'LineWidth', 1.8, 'DisplayName', 'Longitudinal Accel a_{opt}');
ylabel('a_{opt} (m/s^2)'); ylim([-3.5, 3.5]);
yyaxis right;
plot(ref_r.log.t, ref_r.log.h_ft_mon, 'm-.', 'LineWidth', 1.8, 'DisplayName', 'Target-Lane CBF h_{ft}');
yline(0, 'k:', 'LineWidth', 1.0, 'HandleVisibility', 'off');
ylabel('CBF Barrier h_{ft} (m)');
if ~isnan(t_ab), xline(t_ab, 'r--', 'LineWidth', 1.2, 'HandleVisibility', 'off'); end
xlim(t_win); title('CBF-CLF-QP Braking & Feasibility Trigger (h_{ft})');
legend('Location', 'best');

subplot(3,1,3); hold on; grid on;
yline(0, 'k:', 'LineWidth', 0.9, 'HandleVisibility', 'off');
for c = 1:numel(controllers)
    cn = controllers{c}; r = B.S4.(cn); st = styles.(cn);
    plot(r.log.t, r.ego.hist_delta*180/pi, 'Color', st.color, 'LineStyle', st.ls, 'LineWidth', 1.8, 'DisplayName', cn);
end
if ~isnan(t_ab), xline(t_ab, 'r--', 'LineWidth', 1.2, 'HandleVisibility', 'off'); end
xlim(t_win); xlabel('Time (s)'); ylabel('Steering \delta (deg)');
title('Steering Reversal Response During Emergency Abort');

save_pub_fig(fig, fullfile(out_dir, 'fig3_s4_emergency_abort'));
close(fig);
end

% =========================================================================
% SEKIL 4: PERFORMANS - KONFOR - HIZ PARETO GRAFIGI
% =========================================================================

function plot_fig4_pareto(T, controllers, scenarios, styles, out_dir)
fig = figure('Name','Fig 4: Pareto Trade-Off','Color','w','Position',[140, 90, 900, 560],'Visible','off');
hold on; grid on;
scen_markers = {'o', '^', 's', 'd'};

for c = 1:numel(controllers)
    cn = controllers{c}; st = styles.(cn);
    for s = 1:numel(scenarios)
        sc = scenarios{s};
        r = T(strcmp(T.Controller, cn) & strcmp(T.Scenario, sc), :);
        if isempty(r), continue; end
        if s == 1
            dn = sprintf('%s (CPU: %.2f ms)', cn, mean(T.MeanCPU_ms(strcmp(T.Controller, cn))));
            hv = 'on';
        else
            dn = ''; hv = 'off';
        end
        scatter(r.MaxAy_ms2, r.RMSE_ref_cm, 95, st.color, scen_markers{s}, 'filled', ...
            'MarkerEdgeColor', 'k', 'LineWidth', 0.9, 'DisplayName', dn, 'HandleVisibility', hv);
        text(r.MaxAy_ms2 + 0.06, r.RMSE_ref_cm + 0.12, sprintf('%s-%s', cn, sc), ...
            'FontSize', 8, 'Color', st.color * 0.75);
    end
end

xlabel('Peak Lateral Acceleration max|a_y| (m/s^2)  [Lower = More Comfortable]');
ylabel('Reference Tracking RMSE_{ref} (cm)  [Lower = More Accurate]');
title('Accuracy vs. Ride Comfort Trade-Off Across S1-S4 (Circle: S1, Triangle: S2, Square: S3, Diamond: S4)');
legend('Location', 'northeast');
save_pub_fig(fig, fullfile(out_dir, 'fig4_pareto_tradeoff'));
close(fig);
end

% =========================================================================
% SEKIL 5: 5 EKSENLI NORMALIZE PERFORMANS KARNESI (GRUPLU CUBUK)
% =========================================================================

function plot_fig5_normalized(T, controllers, styles, out_dir)
fig = figure('Name','Fig 5: Normalized Scorecard','Color','w','Position',[160, 100, 920, 520],'Visible','off');
nc = numel(controllers);
raw_vals = zeros(nc, 5);

for c = 1:nc
    cn = controllers{c};
    sub = T(strcmp(T.Controller, cn), :);
    s3  = T(strcmp(T.Controller, cn) & strcmp(T.Scenario, 'S3'), :);
    raw_vals(c, 1) = mean(sub.RMSE_ref_cm);
    raw_vals(c, 2) = mean(sub.MaxAy_ms2);
    raw_vals(c, 3) = s3.RMSE_ref_cm + 2.0 * s3.MaxOS_pct;
    raw_vals(c, 4) = mean(sub.LimPct) + 0.01;
    raw_vals(c, 5) = mean(sub.MeanCPU_ms);
end

scores = zeros(size(raw_vals));
for j = 1:5
    best_v = min(raw_vals(:, j));
    scores(:, j) = 100 * (best_v ./ max(raw_vals(:, j), 1e-6));
end

ax_labels = {'Tracking Accuracy', 'Ride Comfort', 'Wet Robustness (S3)', 'Actuator Margin', 'Compute Speed'};
b = bar(scores', 'grouped'); grid on;
for c = 1:nc
    b(c).FaceColor = styles.(controllers{c}).color;
end
set(gca, 'XTickLabel', ax_labels, 'FontSize', 10);
ylabel('Normalized Score (100 = Best in Category)');
ylim([0, 115]);
title('Overall Multi-Criteria Controller Comparison (S1–S4)');
legend(controllers, 'Location', 'northoutside', 'Orientation', 'horizontal');
save_pub_fig(fig, fullfile(out_dir, 'fig5_normalized_scores'));
close(fig);
end

% =========================================================================
% YARDIMCI FONKSIYONLAR
% =========================================================================

function t_win = find_maneuver_window(res, man_idx, pad)
t   = res.log.t(:);
tgt = res.log.target(:);
y   = res.ego.hist_y(:);
starts = [];
if abs(tgt(1) - y(1)) > 0.5, starts(end+1) = 1; end
starts = [starts, (find(abs(diff(tgt)) > 0.5) + 1)'];
if numel(starts) >= man_idx
    t0 = t(starts(man_idx));
    t_win = [max(0, t0 + pad(1)), min(t(end), t0 + pad(2))];
else
    t_win = [0, t(end)];
end
end

function save_pub_fig(fig, basepath)
if exist('exportgraphics', 'file') == 2
    exportgraphics(fig, [basepath '.png'], 'Resolution', 300);
    exportgraphics(fig, [basepath '.pdf'], 'ContentType', 'vector');
else
    print(fig, [basepath '.png'], '-dpng', '-r300');
    print(fig, [basepath '.pdf'], '-dpdf', '-bestfit');
end
end
