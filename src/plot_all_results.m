function fig_files = plot_all_results(params, p1, p2, p3, p4, p5, open_summary_windows)
% PLOT_ALL_RESULTS Generates:
%   - All 35 individual problem PNG figures (P1: 6, P2: 8, P3: 3, P4: 6, P5: 12)
%     rendered off-screen and saved cleanly to results/figures/p1..p5/
%   - 5 organized summary figures saved to results/figures/summary/ and
%     optionally displayed live in MATLAB windows (default: true).

    if nargin < 7
        open_summary_windows = true;
    end

    t = params.t;
    fig_root = params.figures_dir;
    subdirs = {'p1', 'p2', 'p3', 'p4', 'p5', 'summary'};
    for k = 1:numel(subdirs)
        d = fullfile(fig_root, subdirs{k});
        if ~exist(d, 'dir')
            mkdir(d);
        end
    end

    % Clean color palette
    c_blue   = [0.00, 0.45, 0.74];
    c_orange = [0.85, 0.33, 0.10];
    c_green  = [0.13, 0.55, 0.32];
    c_purple = [0.49, 0.18, 0.56];
    c_gray   = [0.25, 0.25, 0.25];
    c_light  = [0.55, 0.76, 0.92];

    fig_files = struct();
    fig_files.individual = cell(1, 35);
    fig_files.summary    = cell(1, 5);
    ind_idx = 0;

    %% =====================================================================
    %  Problem 1: 6 Individual Figures (phi, theta, psi, wx, wy, wz)
    %  =====================================================================
    p1_specs = { ...
        p1.phi,   'Problem 1 - Roll Angle \phi(t)',              '\phi [rad]',      'p1_01_roll_phi.png',   c_blue; ...
        p1.theta, 'Problem 1 - Pitch Angle \theta(t)',           '\theta [rad]',    'p1_02_pitch_theta.png', c_orange; ...
        p1.psi,   'Problem 1 - Yaw Angle \psi(t)',               '\psi [rad]',      'p1_03_yaw_psi.png',    c_green; ...
        p1.wx,    'Problem 1 - Angular Velocity \omega_x(t)',    '\omega_x [rad/s]','p1_04_omega_x.png',    c_blue; ...
        p1.wy,    'Problem 1 - Angular Velocity \omega_y(t)',    '\omega_y [rad/s]','p1_05_omega_y.png',    c_orange; ...
        p1.wz,    'Problem 1 - Angular Velocity \omega_z(t)',    '\omega_z [rad/s]','p1_06_omega_z.png',    c_green};

    for k = 1:size(p1_specs, 1)
        out = fullfile(fig_root, 'p1', p1_specs{k, 4});
        save_single_plot(t, p1_specs{k, 1}, p1_specs{k, 2}, p1_specs{k, 3}, p1_specs{k, 5}, out);
        ind_idx = ind_idx + 1;
        fig_files.individual{ind_idx} = out;
    end

    %% =====================================================================
    %  Problem 2: 8 Individual Figures (q1..q4, q1_dot..q4_dot)
    %  =====================================================================
    p2_specs = { ...
        p2.q1,     'Problem 2 - Quaternion Component q_1(t) (Scalar)',  'q_1 [-]',            'p2_01_q1.png',     c_blue; ...
        p2.q2,     'Problem 2 - Quaternion Component q_2(t)',           'q_2 [-]',            'p2_02_q2.png',     c_orange; ...
        p2.q3,     'Problem 2 - Quaternion Component q_3(t)',           'q_3 [-]',            'p2_03_q3.png',     c_green; ...
        p2.q4,     'Problem 2 - Quaternion Component q_4(t)',           'q_4 [-]',            'p2_04_q4.png',     c_purple; ...
        p2.q1_dot, 'Problem 2 - Quaternion Rate dq_1/dt',               'dq_1/dt [1/s]',      'p2_05_q1_dot.png', c_blue; ...
        p2.q2_dot, 'Problem 2 - Quaternion Rate dq_2/dt',               'dq_2/dt [1/s]',      'p2_06_q2_dot.png', c_orange; ...
        p2.q3_dot, 'Problem 2 - Quaternion Rate dq_3/dt',               'dq_3/dt [1/s]',      'p2_07_q3_dot.png', c_green; ...
        p2.q4_dot, 'Problem 2 - Quaternion Rate dq_4/dt',               'dq_4/dt [1/s]',      'p2_08_q4_dot.png', c_purple};

    for k = 1:size(p2_specs, 1)
        out = fullfile(fig_root, 'p2', p2_specs{k, 4});
        save_single_plot(t, p2_specs{k, 1}, p2_specs{k, 2}, p2_specs{k, 3}, p2_specs{k, 5}, out);
        ind_idx = ind_idx + 1;
        fig_files.individual{ind_idx} = out;
    end

    %% =====================================================================
    %  Problem 3: 3 Individual Figures (p1, p2, p3)
    %  =====================================================================
    p3_specs = { ...
        p3.p1, 'Problem 3 - Modified Rodrigues Parameter p_1(t)', 'p_1 [-]', 'p3_01_p1.png', c_blue; ...
        p3.p2, 'Problem 3 - Modified Rodrigues Parameter p_2(t)', 'p_2 [-]', 'p3_02_p2.png', c_orange; ...
        p3.p3, 'Problem 3 - Modified Rodrigues Parameter p_3(t)', 'p_3 [-]', 'p3_03_p3.png', c_green};

    for k = 1:size(p3_specs, 1)
        out = fullfile(fig_root, 'p3', p3_specs{k, 4});
        save_single_plot(t, p3_specs{k, 1}, p3_specs{k, 2}, p3_specs{k, 3}, p3_specs{k, 5}, out);
        ind_idx = ind_idx + 1;
        fig_files.individual{ind_idx} = out;
    end

    %% =====================================================================
    %  Problem 4: 6 Individual Figures (Hx, Hy, Hz, Hx0, Hy0, Hz0)
    %  =====================================================================
    p4_specs = { ...
        p4.Hx,  'Problem 4 - Earth Magnetic Field H_x(t) (Orbit Frame)',       'H_x [T]',  'p4_01_Hx.png',  c_blue; ...
        p4.Hy,  'Problem 4 - Earth Magnetic Field H_y(t) (Orbit Frame)',       'H_y [T]',  'p4_02_Hy.png',  c_orange; ...
        p4.Hz,  'Problem 4 - Earth Magnetic Field H_z(t) (Orbit Frame)',       'H_z [T]',  'p4_03_Hz.png',  c_green; ...
        p4.Hx0, 'Problem 4 - Magnetic Field Direction Cosine H_{x0}(t)',       'H_{x0} [-]','p4_04_Hx0.png', c_blue; ...
        p4.Hy0, 'Problem 4 - Magnetic Field Direction Cosine H_{y0}(t)',       'H_{y0} [-]','p4_05_Hy0.png', c_orange; ...
        p4.Hz0, 'Problem 4 - Magnetic Field Direction Cosine H_{z0}(t)',       'H_{z0} [-]','p4_06_Hz0.png', c_green};

    for k = 1:size(p4_specs, 1)
        out = fullfile(fig_root, 'p4', p4_specs{k, 4});
        save_single_plot(t, p4_specs{k, 1}, p4_specs{k, 2}, p4_specs{k, 3}, p4_specs{k, 5}, out);
        ind_idx = ind_idx + 1;
        fig_files.individual{ind_idx} = out;
    end

    %% =====================================================================
    %  Problem 5: 12 Individual Figures (6 Direction Cosines + 6 Projections [uT])
    %  =====================================================================
    p5_specs = { ...
        p5.Bm_c(1,:),      'Problem 5 - Measured Magnetometer B_{m,x} (Direction Cosine)',      'B_{m,x} [-]',       'p5_01_Bmc_x.png',      c_blue,   0.6; ...
        p5.Bm_c(2,:),      'Problem 5 - Measured Magnetometer B_{m,y} (Direction Cosine)',      'B_{m,y} [-]',       'p5_02_Bmc_y.png',      c_orange, 0.6; ...
        p5.Bm_c(3,:),      'Problem 5 - Measured Magnetometer B_{m,z} (Direction Cosine)',      'B_{m,z} [-]',       'p5_03_Bmc_z.png',      c_green,  0.6; ...
        p5.Bm_c_star(1,:), 'Problem 5 - Ideal Magnetometer B^*_{m,x} (Direction Cosine)',       'B^*_{m,x} [-]',     'p5_04_Bmc_star_x.png', c_blue,   1.4; ...
        p5.Bm_c_star(2,:), 'Problem 5 - Ideal Magnetometer B^*_{m,y} (Direction Cosine)',       'B^*_{m,y} [-]',     'p5_05_Bmc_star_y.png', c_orange, 1.4; ...
        p5.Bm_c_star(3,:), 'Problem 5 - Ideal Magnetometer B^*_{m,z} (Direction Cosine)',       'B^*_{m,z} [-]',     'p5_06_Bmc_star_z.png', c_green,  1.4; ...
        p5.Bm_p(1,:),      'Problem 5 - Measured Magnetometer B_{m,x} (Projection)',            'B_{m,x} [\muT]',    'p5_07_Bm_x.png',       c_blue,   0.6; ...
        p5.Bm_p(2,:),      'Problem 5 - Measured Magnetometer B_{m,y} (Projection)',            'B_{m,y} [\muT]',    'p5_08_Bm_y.png',       c_orange, 0.6; ...
        p5.Bm_p(3,:),      'Problem 5 - Measured Magnetometer B_{m,z} (Projection)',            'B_{m,z} [\muT]',    'p5_09_Bm_z.png',       c_green,  0.6; ...
        p5.Bm_p_star(1,:), 'Problem 5 - Ideal Magnetometer B^*_{m,x} (Projection)',             'B^*_{m,x} [\muT]',  'p5_10_Bm_star_x.png',  c_blue,   1.4; ...
        p5.Bm_p_star(2,:), 'Problem 5 - Ideal Magnetometer B^*_{m,y} (Projection)',             'B^*_{m,y} [\muT]',  'p5_11_Bm_star_y.png',  c_orange, 1.4; ...
        p5.Bm_p_star(3,:), 'Problem 5 - Ideal Magnetometer B^*_{m,z} (Projection)',             'B^*_{m,z} [\muT]',  'p5_12_Bm_star_z.png',  c_green,  1.4};

    for k = 1:size(p5_specs, 1)
        out = fullfile(fig_root, 'p5', p5_specs{k, 4});
        save_single_plot(t, p5_specs{k, 1}, p5_specs{k, 2}, p5_specs{k, 3}, p5_specs{k, 5}, out, p5_specs{k, 6});
        ind_idx = ind_idx + 1;
        fig_files.individual{ind_idx} = out;
    end

    %% =====================================================================
    %  5 Organized Summary Figures (Displayed in MATLAB + Saved as PNG)
    %  =====================================================================
    vis_mode = 'off';
    if open_summary_windows
        vis_mode = 'on';
    end

    % --- Summary 1: Problem 1 Attitude Dynamics (2x3) ---
    f1 = figure('Name', sprintf('Summary 1: Problem 1 Attitude Dynamics (n=%d)', params.n), ...
                'Color', 'w', 'Position', [60, 120, 1280, 680], 'Visible', vis_mode);
    tl1 = tiledlayout(f1, 2, 3, 'TileSpacing', 'compact', 'Padding', 'compact');
    title(tl1, sprintf('Problem 1: LEO Satellite Attitude Dynamics (n = %d, \\Deltat = %.1f s, N = %d)', ...
        params.n, params.dt, params.N), 'FontWeight', 'bold', 'FontSize', 13);
    for k = 1:6
        ax = nexttile(tl1);
        plot(ax, t, p1_specs{k, 1}, 'Color', p1_specs{k, 5}, 'LineWidth', 1.3);
        grid(ax, 'on'); xlim(ax, [t(1), t(end)]);
        xlabel(ax, 'Time [s]'); ylabel(ax, p1_specs{k, 3});
        title(ax, strrep(p1_specs{k, 2}, 'Problem 1 - ', ''));
    end
    s1 = fullfile(fig_root, 'summary', 'summary_01_p1_attitude_dynamics.png');
    exportgraphics(f1, s1, 'Resolution', 200);
    fig_files.summary{1} = s1;
    if ~open_summary_windows, close(f1); end

    % --- Summary 2: Problem 2 Quaternions & Rates (2x4) ---
    f2 = figure('Name', sprintf('Summary 2: Problem 2 Quaternions (n=%d)', params.n), ...
                'Color', 'w', 'Position', [90, 100, 1380, 680], 'Visible', vis_mode);
    tl2 = tiledlayout(f2, 2, 4, 'TileSpacing', 'compact', 'Padding', 'compact');
    title(tl2, sprintf('Problem 2: Unit Quaternions and Quaternion Rates (n = %d)', params.n), ...
        'FontWeight', 'bold', 'FontSize', 13);
    for k = 1:8
        ax = nexttile(tl2);
        plot(ax, t, p2_specs{k, 1}, 'Color', p2_specs{k, 5}, 'LineWidth', 1.3);
        grid(ax, 'on'); xlim(ax, [t(1), t(end)]);
        xlabel(ax, 'Time [s]'); ylabel(ax, p2_specs{k, 3});
        title(ax, strrep(p2_specs{k, 2}, 'Problem 2 - ', ''));
    end
    s2 = fullfile(fig_root, 'summary', 'summary_02_p2_quaternions.png');
    exportgraphics(f2, s2, 'Resolution', 200);
    fig_files.summary{2} = s2;
    if ~open_summary_windows, close(f2); end

    % --- Summary 3: Problem 3 Modified Rodrigues Parameters (1x3) ---
    f3 = figure('Name', sprintf('Summary 3: Problem 3 MRP (n=%d)', params.n), ...
                'Color', 'w', 'Position', [120, 180, 1280, 420], 'Visible', vis_mode);
    tl3 = tiledlayout(f3, 1, 3, 'TileSpacing', 'compact', 'Padding', 'compact');
    title(tl3, sprintf('Problem 3: Modified Rodrigues Parameters (MRP, n = %d)', params.n), ...
        'FontWeight', 'bold', 'FontSize', 13);
    for k = 1:3
        ax = nexttile(tl3);
        plot(ax, t, p3_specs{k, 1}, 'Color', p3_specs{k, 5}, 'LineWidth', 1.4);
        grid(ax, 'on'); xlim(ax, [t(1), t(end)]);
        xlabel(ax, 'Time [s]'); ylabel(ax, p3_specs{k, 3});
        title(ax, strrep(p3_specs{k, 2}, 'Problem 3 - ', ''));
    end
    s3 = fullfile(fig_root, 'summary', 'summary_03_p3_mrp.png');
    exportgraphics(f3, s3, 'Resolution', 200);
    fig_files.summary{3} = s3;
    if ~open_summary_windows, close(f3); end

    % --- Summary 4: Problem 4 Earth Magnetic Field (2x3) ---
    f4 = figure('Name', sprintf('Summary 4: Problem 4 Earth Magnetic Field (n=%d)', params.n), ...
                'Color', 'w', 'Position', [150, 100, 1280, 680], 'Visible', vis_mode);
    tl4 = tiledlayout(f4, 2, 3, 'TileSpacing', 'compact', 'Padding', 'compact');
    title(tl4, sprintf('Problem 4: Earth Magnetic Field Dipole Model (i = %.1f^\\circ, h = %.0f km)', ...
        params.inc_deg, params.alt_km), 'FontWeight', 'bold', 'FontSize', 13);
    for k = 1:6
        ax = nexttile(tl4);
        plot(ax, t, p4_specs{k, 1}, 'Color', p4_specs{k, 5}, 'LineWidth', 1.3);
        grid(ax, 'on'); xlim(ax, [t(1), t(end)]);
        xlabel(ax, 'Time [s]'); ylabel(ax, p4_specs{k, 3});
        title(ax, strrep(p4_specs{k, 2}, 'Problem 4 - ', ''));
    end
    s4 = fullfile(fig_root, 'summary', 'summary_04_p4_magnetic_field.png');
    exportgraphics(f4, s4, 'Resolution', 200);
    fig_files.summary{4} = s4;
    if ~open_summary_windows, close(f4); end

    % --- Summary 5: Problem 5 Magnetometer Measurements Overlay (2x3) ---
    f5 = figure('Name', sprintf('Summary 5: Problem 5 Magnetometer Measurements (n=%d)', params.n), ...
                'Color', 'w', 'Position', [180, 80, 1320, 700], 'Visible', vis_mode);
    tl5 = tiledlayout(f5, 2, 3, 'TileSpacing', 'compact', 'Padding', 'compact');
    title(tl5, sprintf('Problem 5: Onboard 3-Axis Magnetometer Measurements vs Ideal Body Field (n = %d)', params.n), ...
        'FontWeight', 'bold', 'FontSize', 13);

    axes_names = {'x', 'y', 'z'};
    % Row 1: Direction Cosines
    for j = 1:3
        ax = nexttile(tl5);
        plot(ax, t, p5.Bm_c(j, :), 'Color', c_light, 'LineWidth', 0.5, 'DisplayName', 'Measured B_m');
        hold(ax, 'on');
        plot(ax, t, p5.Bm_c_star(j, :), 'Color', c_gray, 'LineWidth', 1.4, 'DisplayName', 'Ideal B^*_m');
        hold(ax, 'off');
        grid(ax, 'on'); xlim(ax, [t(1), t(end)]);
        xlabel(ax, 'Time [s]'); ylabel(ax, sprintf('B_{m,%s} [-]', axes_names{j}));
        title(ax, sprintf('Direction Cosine (%s-axis, b_c=%.2f)', axes_names{j}, params.b_c(j)));
        if j == 1, legend(ax, 'Location', 'best'); end
    end
    % Row 2: Projections [uT]
    for j = 1:3
        ax = nexttile(tl5);
        plot(ax, t, p5.Bm_p(j, :), 'Color', [0.95, 0.70, 0.55], 'LineWidth', 0.5, 'DisplayName', 'Measured B_m');
        hold(ax, 'on');
        plot(ax, t, p5.Bm_p_star(j, :), 'Color', c_orange, 'LineWidth', 1.4, 'DisplayName', 'Ideal B^*_m');
        hold(ax, 'off');
        grid(ax, 'on'); xlim(ax, [t(1), t(end)]);
        xlabel(ax, 'Time [s]'); ylabel(ax, sprintf('B_{m,%s} [\\muT]', axes_names{j}));
        title(ax, sprintf('Field Projection (%s-axis, b=%.0f \\muT)', axes_names{j}, params.b(j)));
        if j == 1, legend(ax, 'Location', 'best'); end
    end
    s5 = fullfile(fig_root, 'summary', 'summary_05_p5_magnetometer.png');
    exportgraphics(f5, s5, 'Resolution', 200);
    fig_files.summary{5} = s5;
    if ~open_summary_windows, close(f5); end

    fprintf('Saved %d individual PNG figures and %d summary figures under:\n  %s\n', ...
        numel(fig_files.individual), numel(fig_files.summary), fig_root);
end

function save_single_plot(t, y, title_str, ylabel_str, color_rgb, out_path, line_width)
    if nargin < 7
        line_width = 1.4;
    end
    f = figure('Visible', 'off', 'Color', 'w', 'Position', [100, 100, 900, 480]);
    ax = axes(f);
    plot(ax, t, y, 'Color', color_rgb, 'LineWidth', line_width);
    grid(ax, 'on');
    xlim(ax, [t(1), t(end)]);
    xlabel(ax, 'Time [s]', 'FontSize', 11);
    ylabel(ax, ylabel_str, 'FontSize', 11);
    title(ax, title_str, 'FontSize', 12, 'FontWeight', 'bold');
    set(ax, 'FontSize', 10);
    exportgraphics(f, out_path, 'Resolution', 200);
    close(f);
end
