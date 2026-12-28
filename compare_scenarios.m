function cmp = compare_scenarios(scenario_ids, open_window)
% COMPARE_SCENARIOS Loads results/scenarios/<id>/scenario_results.mat for
% multiple scenarios (automatically executing run_scenario if missing),
% prints a multi-scenario engineering comparison table, and saves a 2x2
% publication-grade comparison figure to:
%   results/scenarios/scenario_comparison.png
%
% Usage:
%   cmp = compare_scenarios()
%   cmp = compare_scenarios({'default_1u_leo_512km','3u_sso_earth_obs','iss_400km_high_drag'})
%   cmp = compare_scenarios({'default_1u_leo_512km','3u_sso_earth_obs','iss_400km_high_drag'}, false)
%
% Inputs:
%   scenario_ids - Cell array (or string array) of scenario IDs or JSON paths
%   open_window  - Logical flag to display figure window (default: false)
%
% Output:
%   cmp - Struct with scenario_ids, summaries, table, and figure_path

    project_root = fileparts(mfilename('fullpath'));

    if nargin < 1 || isempty(scenario_ids)
        scenario_ids = { ...
            'default_1u_leo_512km', ...
            '3u_sso_earth_obs', ...
            'iss_400km_high_drag'};
    end
    if isstring(scenario_ids)
        scenario_ids = cellstr(scenario_ids);
    elseif ischar(scenario_ids)
        scenario_ids = {scenario_ids};
    end
    if nargin < 2 || isempty(open_window)
        open_window = false;
    end

    n_scen = numel(scenario_ids);
    datasets = cell(1, n_scen);
    resolved_ids = cell(1, n_scen);

    %% 1. Load Each Scenario Dataset (Auto-Run If Missing)
    for k = 1:n_scen
        [~, ~, ~, scen_meta] = load_scenario(scenario_ids{k});
        sid = scen_meta.id;
        resolved_ids{k} = sid;
        mat_path = fullfile(project_root, 'results', 'scenarios', sid, 'scenario_results.mat');

        if exist(mat_path, 'file') ~= 2
            fprintf('[compare_scenarios] Missing %s — running run_scenario(''%s'')...\n', mat_path, sid);
            run_scenario(sid, struct('make_plots', false, 'open_windows', false, 'run_star_tracker', true));
        end
        datasets{k} = load(mat_path, 'scen', 'params', 'cfg', 'env', 'mekf', 'fdi', 'ctrl', 'st_sim', 'summary');
    end

    %% 2. Build Multi-Scenario Engineering Summary Table
    col_id      = cell(n_scen, 1);
    col_class   = cell(n_scen, 1);
    col_alt     = zeros(n_scen, 1);
    col_inc     = zeros(n_scen, 1);
    col_rho     = zeros(n_scen, 1);
    col_drag    = zeros(n_scen, 1);
    col_mekf_ss = zeros(n_scen, 1);
    col_mekf_ec = zeros(n_scen, 1);
    col_fdi_ft  = zeros(n_scen, 1);
    col_fdi_tpr = zeros(n_scen, 1);
    col_w0      = zeros(n_scen, 1);
    col_w_det   = zeros(n_scen, 1);
    col_nadir   = zeros(n_scen, 1);
    col_hrw     = zeros(n_scen, 1);
    col_st_av   = zeros(n_scen, 1);

    summaries = cell(1, n_scen);
    for k = 1:n_scen
        s = datasets{k}.summary;
        summaries{k} = s;
        col_id{k}      = s.id;
        col_class{k}   = s.spacecraft_class;
        col_alt(k)     = s.alt_km;
        col_inc(k)     = s.inc_deg;
        col_rho(k)     = s.rho_atm_kg_m3;
        col_drag(k)    = s.peak_T_aero_Nm;
        col_mekf_ss(k) = s.mekf_ss_rms_deg;
        col_mekf_ec(k) = s.mekf_ecl_rms_deg;
        col_fdi_ft(k)  = s.fdi_ft_rms_fault_deg;
        col_fdi_tpr(k) = s.fdi_tpr_pct;
        col_w0(k)      = s.ctrl_init_rate_deg_s;
        col_w_det(k)   = s.ctrl_detumble_rate_deg_s;
        col_nadir(k)   = s.ctrl_nadir_ss_err_deg;
        col_hrw(k)     = s.ctrl_max_h_rw_mNms;
        col_st_av(k)   = s.st_avail_pct;
    end

    summary_tbl = table(col_id, col_class, col_alt, col_inc, col_rho, col_drag, ...
        col_mekf_ss, col_mekf_ec, col_fdi_ft, col_fdi_tpr, col_w0, col_w_det, ...
        col_nadir, col_hrw, col_st_av, ...
        'VariableNames', {'ScenarioID', 'Class', 'Alt_km', 'Inc_deg', 'Rho_kgm3', ...
        'PeakDrag_Nm', 'MEKF_SS_deg', 'MEKF_Ecl_deg', 'FDI_FT_RMS_deg', 'FDI_TPR_pct', ...
        'InitRate_degs', 'Detumble_degs', 'NadirSS_deg', 'MaxRW_mNms', 'ST_Avail_pct'});

    %% 3. Print Crisp Console Comparison Table
    fprintf('\n========================================================================================================================================\n');
    fprintf('  MULTI-SCENARIO ADCS ENGINEERING COMPARISON (%d SCENARIOS)\n', n_scen);
    fprintf('========================================================================================================================================\n');
    fprintf('%-22s | %-5s | %6s | %5s | %9s | %9s | %7s | %7s | %7s | %8s | %8s | %8s | %6s\n', ...
        'Scenario ID', 'Class', 'Alt km', 'Inc', 'Rho kg/m3', 'Drag Nm', ...
        'MEKF SS', 'FDI RMS', 'FDI TPR', 'Detumble', 'Nadir SS', 'Max h_rw', 'ST Av%');
    fprintf('----------------------------------------------------------------------------------------------------------------------------------------\n');
    for k = 1:n_scen
        fprintf('%-22s | %-5s | %6.1f | %5.1f | %9.2e | %9.2e | %6.3f° | %6.3f° | %6.1f%% | %6.3f°/s | %7.4f° | %5.2f mNms| %5.1f%%\n', ...
            col_id{k}, col_class{k}, col_alt(k), col_inc(k), col_rho(k), col_drag(k), ...
            col_mekf_ss(k), col_fdi_ft(k), col_fdi_tpr(k), col_w_det(k), col_nadir(k), ...
            col_hrw(k), col_st_av(k));
    end
    fprintf('========================================================================================================================================\n\n');

    %% 4. Generate 2x2 Publication Comparison PNG
    out_dir = fullfile(project_root, 'results', 'scenarios');
    if ~exist(out_dir, 'dir')
        mkdir(out_dir);
    end
    fig_path = fullfile(out_dir, 'scenario_comparison.png');

    vis_mode = 'off';
    if open_window
        vis_mode = 'on';
    end

    % Colorblind-friendly palette for up to 6 scenarios
    colors = [ ...
        0.00, 0.45, 0.74; ... % Blue (1U Baseline)
        0.85, 0.33, 0.10; ... % Vermilion/Orange (3U SSO)
        0.13, 0.55, 0.32; ... % Emerald Green (ISS 408 km)
        0.49, 0.18, 0.56; ... % Purple (Fault Storm)
        0.90, 0.60, 0.05; ... % Gold
        0.00, 0.62, 0.78];    % Cyan

    line_styles = {'-', '-', '-', '--', '-.', ':'};
    short_labels = cell(1, n_scen);
    for k = 1:n_scen
        short_labels{k} = make_short_label(summaries{k});
    end

    f = figure('Name', 'Multi-Scenario ADCS Comparison', 'Color', 'w', ...
        'Position', [40, 50, 1440, 880], 'Visible', vis_mode);
    tl = tiledlayout(f, 2, 2, 'TileSpacing', 'compact', 'Padding', 'compact');
    title(tl, 'Multi-Scenario CubeSat ADCS Engineering Comparison', ...
        'FontWeight', 'bold', 'FontSize', 14);

    t_max_all = 0;
    for k = 1:n_scen
        t_max_all = max(t_max_all, datasets{k}.mekf.t(end));
    end

    % --- Tile 1: MEKF Attitude Estimation Error [deg] ---
    ax1 = nexttile(tl);
    hold(ax1, 'on');
    for k = 1:n_scen
        c = colors(mod(k - 1, size(colors, 1)) + 1, :);
        ls = line_styles{mod(k - 1, numel(line_styles)) + 1};
        d = datasets{k};
        semilogy(ax1, d.mekf.t, max(d.mekf.err_att_deg, 1e-3), ...
            'Color', c, 'LineStyle', ls, 'LineWidth', 1.5, ...
            'DisplayName', sprintf('%s (SS=%.3f^\\circ)', short_labels{k}, d.summary.mekf_ss_rms_deg));
    end
    yline(ax1, 1.0, 'k--', 'LineWidth', 1.1, 'DisplayName', '1.0^\circ Spec');
    hold(ax1, 'off');
    set(ax1, 'YScale', 'log');
    style_axes(ax1, [0, t_max_all]);
    ylim(ax1, [2e-2, 45]);
    xlabel(ax1, 'Time [s]', 'FontSize', 11);
    ylabel(ax1, 'MEKF Attitude Error [deg]', 'FontSize', 11);
    title(ax1, '1. 9-State MEKF Pointing Error (Full Orbit + Eclipse)', 'FontSize', 11.5, 'FontWeight', 'bold');
    legend(ax1, 'Location', 'northeast', 'FontSize', 9, 'Box', 'on');

    % --- Tile 2: Active Control ||omega|| Detumble -> Nadir [deg/s] ---
    ax2 = nexttile(tl);
    hold(ax2, 'on');
    w_peak_all = 0;
    for k = 1:n_scen
        c = colors(mod(k - 1, size(colors, 1)) + 1, :);
        ls = line_styles{mod(k - 1, numel(line_styles)) + 1};
        d = datasets{k};
        w_peak_all = max(w_peak_all, max(d.ctrl.w_norm_deg_s));
        plot(ax2, d.ctrl.t, d.ctrl.w_norm_deg_s, ...
            'Color', c, 'LineStyle', ls, 'LineWidth', 1.6, ...
            'DisplayName', sprintf('%s (%.1f\\rightarrow%.2f^\\circ/s)', ...
                short_labels{k}, d.summary.ctrl_init_rate_deg_s, d.summary.ctrl_detumble_rate_deg_s));
        xline(ax2, d.cfg.ctrl_t_switch, ':', 'Color', c, 'LineWidth', 1.2, ...
            'HandleVisibility', 'off');
    end
    hold(ax2, 'off');
    style_axes(ax2, [0, t_max_all]);
    ylim(ax2, [0, max(1.15 * w_peak_all, 1.0)]);
    xlabel(ax2, 'Time [s]', 'FontSize', 11);
    ylabel(ax2, 'Angular Rate ||\omega|| [deg/s]', 'FontSize', 11);
    title(ax2, '2. Active Control ||\omega||: B-Dot Detumble \rightarrow Nadir Capture', 'FontSize', 11.5, 'FontWeight', 'bold');
    legend(ax2, 'Location', 'northeast', 'FontSize', 9, 'Box', 'on');

    % --- Tile 3: Nadir Pointing Error [deg] ---
    ax3 = nexttile(tl);
    hold(ax3, 'on');
    t_sw_min = inf;
    for k = 1:n_scen
        c = colors(mod(k - 1, size(colors, 1)) + 1, :);
        ls = line_styles{mod(k - 1, numel(line_styles)) + 1};
        d = datasets{k};
        t_sw_min = min(t_sw_min, d.cfg.ctrl_t_switch);
        idx_b = (d.ctrl.t >= d.cfg.ctrl_t_switch);
        semilogy(ax3, d.ctrl.t(idx_b), max(d.ctrl.pointing_err_deg(idx_b), 1e-5), ...
            'Color', c, 'LineStyle', ls, 'LineWidth', 1.6, ...
            'DisplayName', sprintf('%s (SS=%.4f^\\circ)', short_labels{k}, d.summary.ctrl_nadir_ss_err_deg));
    end
    yline(ax3, 0.5, 'k--', 'LineWidth', 1.1, 'DisplayName', '0.5^\circ Spec');
    hold(ax3, 'off');
    set(ax3, 'YScale', 'log');
    x_start = max(0, t_sw_min - 100);
    style_axes(ax3, [x_start, t_max_all]);
    ylim(ax3, [1e-4, 250]);
    xlabel(ax3, 'Time [s] (Phase B Nadir Pointing)', 'FontSize', 11);
    ylabel(ax3, 'Nadir Pointing Error [deg]', 'FontSize', 11);
    title(ax3, '3. Phase B Nadir Pointing Error Convergence', 'FontSize', 11.5, 'FontWeight', 'bold');
    legend(ax3, 'Location', 'northeast', 'FontSize', 9, 'Box', 'on');

    % --- Tile 4: FDI Fault-Window RMS & Peak RW Momentum Bar Chart ---
    ax4 = nexttile(tl);
    x_pos = 1:n_scen;
    bar_w = 0.34;
    fdi_vals = col_fdi_ft;
    fdi_vals(~isfinite(fdi_vals)) = 0.0;
    hrw_vals = col_hrw;

    yyaxis(ax4, 'left');
    hold(ax4, 'on');
    b1 = bar(ax4, x_pos - bar_w / 2, fdi_vals, bar_w, ...
        'FaceColor', [0.00, 0.45, 0.74], 'EdgeColor', [0.00, 0.25, 0.45], ...
        'LineWidth', 0.7, 'DisplayName', 'FDI Fault-Window RMS [deg]');
    ylabel(ax4, 'FDI Fault-Window RMS [deg]', 'FontSize', 11);
    y_left_max = max([fdi_vals(:); 0.5]) * 1.38;
    ylim(ax4, [0, y_left_max]);
    ax4.YColor = [0.00, 0.35, 0.62];

    for k = 1:n_scen
        text(ax4, x_pos(k) - bar_w / 2, fdi_vals(k) + 0.03 * y_left_max, ...
            sprintf('%.2f^\\circ', fdi_vals(k)), ...
            'HorizontalAlignment', 'center', 'VerticalAlignment', 'bottom', ...
            'FontSize', 9.5, 'FontWeight', 'bold', 'Color', [0.00, 0.35, 0.62]);
    end
    hold(ax4, 'off');

    yyaxis(ax4, 'right');
    hold(ax4, 'on');
    b2 = bar(ax4, x_pos + bar_w / 2, hrw_vals, bar_w, ...
        'FaceColor', [0.85, 0.33, 0.10], 'EdgeColor', [0.55, 0.18, 0.04], ...
        'LineWidth', 0.7, 'DisplayName', 'Peak RW Momentum [mN\cdotm\cdots]');
    ylabel(ax4, 'Peak RW Momentum [mN\cdotm\cdots]', 'FontSize', 11);
    y_right_max = max([hrw_vals(:); 1.0]) * 1.38;
    ylim(ax4, [0, y_right_max]);
    ax4.YColor = [0.72, 0.25, 0.05];

    for k = 1:n_scen
        text(ax4, x_pos(k) + bar_w / 2, hrw_vals(k) + 0.03 * y_right_max, ...
            sprintf('%.2f', hrw_vals(k)), ...
            'HorizontalAlignment', 'center', 'VerticalAlignment', 'bottom', ...
            'FontSize', 9.5, 'FontWeight', 'bold', 'Color', [0.72, 0.25, 0.05]);
    end
    hold(ax4, 'off');

    xticks(ax4, x_pos);
    xticklabels(ax4, short_labels);
    xlim(ax4, [0.45, n_scen + 0.55]);
    grid(ax4, 'on');
    ax4.GridAlpha = 0.25;
    ax4.Box = 'on';
    ax4.FontSize = 10;
    title(ax4, '4. FDI Fault-Window RMS & Peak RW Momentum', 'FontSize', 11.5, 'FontWeight', 'bold');
    legend(ax4, [b1, b2], {'FDI Fault-Window RMS [deg]', 'Peak RW Momentum [mN\cdotm\cdots]'}, ...
        'Location', 'northwest', 'FontSize', 9, 'Box', 'on');

    % Use painters output path to ensure crisp dual-axis bar rendering
    % across headless/software-OpenGL environments.
    f.PaperPositionMode = 'auto';
    f.InvertHardcopy = 'off';
    print(f, fig_path, '-dpng', '-r200', '-vector');
    if ~open_window
        close(f);
    end

    fprintf('Saved multi-scenario comparison figure to:\n  %s\n', fig_path);

    cmp = struct( ...
        'scenario_ids', {resolved_ids}, ...
        'summaries',    {summaries}, ...
        'table',        summary_tbl, ...
        'figure_path',  fig_path);
end

%% ========================================================================
%  Local Helper Functions
%  ========================================================================
function style_axes(ax, x_lims)
    xlim(ax, x_lims);
    grid(ax, 'on');
    ax.GridAlpha = 0.25;
    ax.Box = 'on';
    ax.FontSize = 10;
end

function lbl = make_short_label(s)
    switch s.id
        case 'default_1u_leo_512km'
            lbl = '1U LEO 512km';
        case '3u_sso_earth_obs'
            lbl = '3U SSO 600km';
        case 'iss_400km_high_drag'
            lbl = '1U ISS 408km';
        case 'fault_storm_stress'
            lbl = '1U Fault Storm';
        otherwise
            lbl = strrep(s.id, '_', ' ');
    end
end
