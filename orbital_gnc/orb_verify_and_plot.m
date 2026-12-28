function [report, fig_files] = orb_verify_and_plot(ocfg, missions, open_windows)
% ORB_VERIFY_AND_PLOT Quantitative astrodynamics & 6-DoF coupled propulsion
% verification scorecard + 5 publication-grade 200 DPI PNG figures in
% results/orbital_figures/:
%   1) orb_01_hohmann_transfer.png
%   2) orb_02_deorbit_reentry.png
%   3) orb_03_plane_change_j2_sso.png
%   4) orb_04_electric_spiral_drag.png
%   5) orb_05_6dof_coupling_summary.png
%
% NOTE: All text annotations use exact data coordinates derived from
% xlim/ylim (never Units='normalized' inside tiledlayout).

    if nargin < 3 || isempty(open_windows)
        open_windows = false;
    end

    if ~exist(ocfg.fig_dir, 'dir')
        mkdir(ocfg.fig_dir);
    end

    m1  = missions.m1_hohmann;
    m2  = missions.m2_deorbit;
    m3a = missions.m3_plane_change;
    m3b = missions.m3_j2_sso;
    m4a = missions.m4_electric_spiral;
    m4b = missions.m4_iss_sk;

    %% =====================================================================
    %  1. QUANTITATIVE VERIFICATION SCORECARD (10 ENGINEERING CHECKS)
    %  =====================================================================
    hohmann_sma_err = abs(m1.anal.final_h_sma_km - 650.0);
    max_chem_h_rw   = max([m1.sim.max_h_rw_burn_mNms, m2.sim.max_h_rw_burn_mNms, m3a.sim.max_h_rw_burn_mNms]);
    total_gate_viol = m1.sim.burn_gate_violations + m2.sim.burn_gate_violations + ...
                      m3a.sim.burn_gate_violations + m4a.sim.burn_gate_violations;

    checks = struct('name', {}, 'value', {}, 'limit', {}, 'passed', {});
    checks(1)  = make_check('Hohmann Final SMA Alt (650 +/- 3 km)', ...
        sprintf('%.2f km (err %.2f km)', m1.anal.final_h_sma_km, hohmann_sma_err), ...
        '<= 3.0 km err', hohmann_sma_err <= 3.0);
    checks(2)  = make_check('Hohmann Final Eccentricity', ...
        sprintf('%.5f', m1.anal.final_ecc), '< 0.0100', m1.anal.final_ecc < 0.01);
    checks(3)  = make_check('Tsiolkovsky Propellant Mass Error', ...
        sprintf('%.4f%%', m1.sim.tsiolkovsky_err_pct), '< 0.50%', m1.sim.tsiolkovsky_err_pct < 0.50);
    checks(4)  = make_check('Burn Alignment Gate (< 2.0 deg)', ...
        sprintf('max %.3f deg (%d viol)', max([m1.sim.max_align_burn_deg, ...
        m2.sim.max_align_burn_deg, m3a.sim.max_align_burn_deg]), total_gate_viol), ...
        '<= 2.0 deg, 0 viol', (total_gate_viol == 0) && (m1.sim.max_align_burn_deg <= 2.001));
    checks(5)  = make_check('Retrograde Deorbit Re-entry (< 120 km)', ...
        sprintf('min alt %.2f km (t=%.0f s)', m2.sim.min_alt_km, m2.sim.t_reentry_s), ...
        '< 120.0 km', m2.anal.reentry_ok);
    checks(6)  = make_check('Plane Change Final Inc (84.0 +/- 0.05 deg)', ...
        sprintf('%.4f deg (err %.4f deg)', m3a.anal.final_inc_deg, m3a.anal.inc_err_deg), ...
        '<= 0.05 deg err', m3a.anal.inc_err_deg <= 0.05);
    checks(7)  = make_check('3U SSO J2 Nodal Precession vs Analytical', ...
        sprintf('%.4f vs %.4f deg/d (%.2f%%)', m3b.anal.dOmega_sim_deg_day, ...
        m3b.anal.dOmega_anal_deg_day, m3b.anal.rel_err_pct), ...
        '< 5.0%', m3b.anal.rel_err_pct < 5.0);
    checks(8)  = make_check('12-Orbit Ion Spiral vs Edelbaum dV', ...
        sprintf('%.2f vs %.2f m/s (%.2f%%)', m4a.anal.dv_actual_m_s, ...
        m4a.anal.dv_edelbaum_m_s, m4a.anal.edelbaum_err_pct), ...
        '< 5.0%', m4a.anal.edelbaum_err_pct < 5.0);
    checks(9)  = make_check('ISS 408 km Ion Station-Keeping |dh|', ...
        sprintf('max %.4f km (free %.3f km)', m4b.anal.sk_max_abs_err_km, ...
        m4b.anal.free_decay_km), '< 0.20 km', ...
        (m4b.anal.sk_max_abs_err_km < 0.20) && (m4b.anal.free_decay_km < -0.10));
    checks(10) = make_check('RW Non-Saturated Under 0.75 mNm Offset', ...
        sprintf('peak %.2f / %.1f mNms', max_chem_h_rw, ocfg.rw_h_max * 1e3), ...
        '< 15.0 mNms', max_chem_h_rw < 0.98 * ocfg.rw_h_max * 1e3);

    all_passed = all([checks.passed]);
    report = struct( ...
        'checks',              checks, ...
        'n_passed',            sum([checks.passed]), ...
        'n_total',             numel(checks), ...
        'all_passed',          all_passed, ...
        'max_chem_h_rw_mNms',  max_chem_h_rw, ...
        'total_gate_viol',     total_gate_viol);

    % Print crisp engineering scorecard to MATLAB console
    fprintf('\n=========================================================================================\n');
    fprintf('  PHASE 7: 6-DoF ORBITAL MECHANICS & PROPULSION VERIFICATION SCORECARD (%d/%d PASS)\n', ...
        report.n_passed, report.n_total);
    fprintf('=========================================================================================\n');
    fprintf('  %-44s | %-28s | %-15s | %s\n', 'Engineering Check', 'Measured', 'Requirement', 'Status');
    fprintf('-----------------------------------------------------------------------------------------\n');
    for k = 1:numel(checks)
        if checks(k).passed
            st = 'PASS';
        else
            st = 'FAIL';
        end
        fprintf('  %-44s | %-28s | %-15s | %s\n', ...
            checks(k).name, checks(k).value, checks(k).limit, st);
    end
    fprintf('=========================================================================================\n\n');

    %% =====================================================================
    %  2. PUBLICATION FIGURE PALETTE & OUTPUT SETUP
    %  =====================================================================
    vis_mode = 'off';
    if open_windows
        vis_mode = 'on';
    end

    pal.blue   = [0.00, 0.45, 0.74];
    pal.orange = [0.85, 0.33, 0.10];
    pal.green  = [0.11, 0.56, 0.33];
    pal.purple = [0.49, 0.18, 0.56];
    pal.red    = [0.80, 0.12, 0.16];
    pal.gold   = [0.88, 0.58, 0.04];
    pal.navy   = [0.10, 0.22, 0.48];
    pal.cyan   = [0.00, 0.60, 0.76];
    pal.gray   = [0.35, 0.35, 0.35];
    pal.amber  = [0.99, 0.92, 0.80];
    pal.rose   = [0.98, 0.86, 0.86];
    pal.sky    = [0.87, 0.94, 0.99];
    pal.mint   = [0.86, 0.96, 0.90];

    pngs = cell(1, 5);
    R_E_km = ocfg.R_E_km;

    %% =====================================================================
    %  FIGURE 1: Mission 1 — 2-Burn Hohmann Orbit Raising (512 -> 650 km)
    %  =====================================================================
    pngs{1} = fullfile(ocfg.fig_dir, 'orb_01_hohmann_transfer.png');
    f1 = figure('Name', 'ORB 1: Hohmann Orbit Raising', 'Color', 'w', ...
        'Position', [40, 40, 1440, 880], 'Visible', vis_mode);
    tl1 = tiledlayout(f1, 2, 2, 'TileSpacing', 'compact', 'Padding', 'compact');
    title(tl1, 'ORB 1: 6-DoF Coupled 2-Burn Finite-Thrust Hohmann Transfer (512 \rightarrow 650 km, Chem 0.50 N)', ...
        'FontWeight', 'bold', 'FontSize', 13.5);

    t1_min = m1.sim.t / 60.0;
    burn1_mask = m1.sim.throttle > 0.5;

    % Tile 1: Altitude, Apogee & Perigee
    ax = nexttile(tl1);
    hold(ax, 'on');
    ylim(ax, [495, 678]);
    shade_mask(ax, t1_min, burn1_mask, pal.amber, 0.65);
    plot(ax, t1_min, m1.sim.h_apo_km, '--', 'Color', pal.orange, 'LineWidth', 1.5, 'DisplayName', 'Apogee Alt [km]');
    plot(ax, t1_min, m1.sim.h_peri_km, '-.', 'Color', pal.purple, 'LineWidth', 1.5, 'DisplayName', 'Perigee Alt [km]');
    plot(ax, t1_min, m1.sim.alt_km, '-', 'Color', pal.blue, 'LineWidth', 1.9, 'DisplayName', 'Live Altitude [km]');
    yline(ax, 650.0, ':', 'Color', pal.green, 'LineWidth', 1.4, 'DisplayName', 'Target 650 km');
    hold(ax, 'off');
    style_axes(ax, [0, t1_min(end)]);
    xlabel(ax, 'Mission Time [min]', 'FontSize', 10.5);
    ylabel(ax, 'Altitude [km]', 'FontSize', 10.5);
    title(ax, '1. Osculating Apogee, Perigee & Live Altitude', 'FontSize', 11.5, 'FontWeight', 'bold');
    legend(ax, 'Location', 'southeast', 'FontSize', 8.8, 'Box', 'on');
    add_data_box(ax, 0.02, 0.95, sprintf('Final SMA Alt: %.2f km  |  e = %.5f\nBurn 1 + Burn 2 shaded', ...
        m1.anal.final_h_sma_km, m1.anal.final_ecc), 'left', 'top');

    % Tile 2: In-Plane Transfer Trajectory (Exaggerated Radial Scale for Clarity)
    ax = nexttile(tl1);
    [x_op, y_op] = project_to_orbit_plane(m1.sim.r_eci, m1.sim.v_eci(:, 1));
    r_op_km = sqrt(x_op.^2 + y_op.^2) * 1e-3;
    ang_op  = atan2(y_op, x_op);
    % Map radial altitude cleanly around Earth disk (visual exaggeration 4x above R_E, in 10^3 km)
    exag = 4.0;
    r_vis = (R_E_km + exag * (r_op_km - R_E_km)) * 1e-3;
    xv = r_vis .* cos(ang_op);
    yv = r_vis .* sin(ang_op);
    th_c = linspace(0, 2*pi, 240);
    hold(ax, 'on');
    fill(ax, (R_E_km*1e-3)*cos(th_c), (R_E_km*1e-3)*sin(th_c), [0.80, 0.89, 0.97], ...
        'EdgeColor', pal.navy, 'LineWidth', 1.1, 'DisplayName', 'Earth (R_E = 6.38 Mm)');
    r512 = (R_E_km + exag * 512.0) * 1e-3;
    r650 = (R_E_km + exag * 650.0) * 1e-3;
    plot(ax, r512*cos(th_c), r512*sin(th_c), ':', 'Color', pal.gray, 'LineWidth', 1.1, 'DisplayName', '512 km Initial');
    plot(ax, r650*cos(th_c), r650*sin(th_c), '--', 'Color', pal.green, 'LineWidth', 1.3, 'DisplayName', '650 km Target');
    plot(ax, xv, yv, '-', 'Color', pal.blue, 'LineWidth', 1.8, 'DisplayName', '6-DoF Transfer');
    b_idx = find(burn1_mask);
    if ~isempty(b_idx)
        plot(ax, xv(b_idx), yv(b_idx), '.', 'Color', pal.orange, 'MarkerSize', 10, 'DisplayName', 'Finite Burn Arcs');
    end
    hold(ax, 'off');
    axis(ax, 'equal');
    lim_xy = r650 * 1.12;
    xlim(ax, [-lim_xy, lim_xy]);
    ylim(ax, [-lim_xy, lim_xy]);
    grid(ax, 'on'); ax.GridAlpha = 0.25; ax.Box = 'on'; ax.FontSize = 9.8;
    xlabel(ax, 'In-Plane X [10^3 km]  (4\times radial alt scale)', 'FontSize', 10.5);
    ylabel(ax, 'In-Plane Y [10^3 km]  (4\times radial alt scale)', 'FontSize', 10.5);
    title(ax, '2. Orbital Plane Transfer Geometry (Burn 1 \rightarrow Coast \rightarrow Burn 2)', 'FontSize', 11.5, 'FontWeight', 'bold');
    legend(ax, 'Location', 'northeast', 'FontSize', 8.2, 'Box', 'on');

    % Tile 3: Cumulative Delta-v & Propellant Mass vs Analytical Benchmarks
    ax = nexttile(tl1);
    yyaxis(ax, 'left');
    hold(ax, 'on');
    plot(ax, t1_min, m1.sim.dv_used_m_s, '-', 'Color', pal.blue, 'LineWidth', 1.9, 'DisplayName', '6-DoF \Deltav [m/s]');
    yline(ax, m1.anal.dv_total_m_s, '--', 'Color', pal.navy, 'LineWidth', 1.3, ...
        'DisplayName', sprintf('Vis-Viva %.2f m/s', m1.anal.dv_total_m_s));
    ylabel(ax, 'Cumulative \Deltav [m/s]', 'FontSize', 10.5);
    ylim(ax, [0, max(m1.sim.dv_used_m_s(end), m1.anal.dv_total_m_s) * 1.25]);
    ax.YColor = pal.blue;
    hold(ax, 'off');

    yyaxis(ax, 'right');
    hold(ax, 'on');
    plot(ax, t1_min, m1.sim.m_prop_kg * 1e3, '-', 'Color', pal.orange, 'LineWidth', 1.8, 'DisplayName', 'Propellant Left [g]');
    ylabel(ax, 'Remaining Propellant [g]', 'FontSize', 10.5);
    ylim(ax, [min(m1.sim.m_prop_kg)*1e3 - 15, ocfg.m_prop0_kg*1e3 + 10]);
    ax.YColor = pal.orange;
    hold(ax, 'off');

    style_axes(ax, [0, t1_min(end)]);
    xlabel(ax, 'Mission Time [min]', 'FontSize', 10.5);
    title(ax, '3. Finite-Burn \Deltav & Tsiolkovsky Propellant Consumption', 'FontSize', 11.5, 'FontWeight', 'bold');
    legend(ax, 'Location', 'east', 'FontSize', 8.8, 'Box', 'on');
    yyaxis(ax, 'left');
    add_data_box(ax, 0.02, 0.95, sprintf('Actual \\Deltav: %.2f m/s  (Vis-Viva: %.2f m/s, loss %+.2f%%)\nProp Used: %.2f g  (Tsiolkovsky err: %.4f%%)', ...
        m1.sim.dv_total_m_s, m1.anal.dv_total_m_s, m1.anal.dv_gravity_loss_pct, ...
        m1.sim.m_prop_used_kg * 1e3, m1.sim.tsiolkovsky_err_pct), 'left', 'top');

    % Tile 4: ADCS Burn Alignment Gate (<2 deg) & Throttle Profile (Zoom on Burn 1)
    ax = nexttile(tl1);
    t_zoom_end = min(m1.sim.t(end), max(160.0, m1.sim.burn1_t_end + 35.0));
    zm = m1.sim.t <= t_zoom_end;
    yyaxis(ax, 'left');
    hold(ax, 'on');
    plot(ax, m1.sim.t(zm), m1.sim.align_err_deg(zm), '-', 'Color', pal.purple, 'LineWidth', 1.8, 'DisplayName', 'Thrust Alignment Err [deg]');
    yline(ax, ocfg.burn_align_tol_deg, '--', 'Color', pal.red, 'LineWidth', 1.3, 'DisplayName', '2.0^\circ Burn Gate');
    ylabel(ax, 'Thrust Axis Alignment Error [deg]', 'FontSize', 10.5);
    ylim(ax, [0, max(22.0, max(m1.sim.align_err_deg(zm)) * 1.15)]);
    ax.YColor = pal.purple;
    hold(ax, 'off');

    yyaxis(ax, 'right');
    hold(ax, 'on');
    stairs(ax, m1.sim.t(zm), m1.sim.throttle(zm), '-', 'Color', pal.green, 'LineWidth', 1.7, 'DisplayName', 'Thruster Throttle [0/1]');
    ylabel(ax, 'Thruster Throttle [-]', 'FontSize', 10.5);
    ylim(ax, [-0.1, 1.35]);
    yticks(ax, [0, 1]);
    ax.YColor = pal.green;
    hold(ax, 'off');

    style_axes(ax, [0, t_zoom_end]);
    xlabel(ax, 'Time [s]  (Burn 1 Slew-to-Burn & Ignition Zoom)', 'FontSize', 10.5);
    title(ax, '4. Autonomous < 2.0^\circ ADCS Alignment Gate & Ignition Interlock', 'FontSize', 11.5, 'FontWeight', 'bold');
    legend(ax, 'Location', 'northeast', 'FontSize', 8.8, 'Box', 'on');
    yyaxis(ax, 'left');
    add_data_box(ax, 0.98, 0.68, sprintf('Max Burn Align Err: %.3f^\\circ\nGate Violations: %d', ...
        m1.sim.max_align_burn_deg, m1.sim.burn_gate_violations), 'right', 'top');

    save_fig(f1, pngs{1}, open_windows);

    %% =====================================================================
    %  FIGURE 2: Mission 2 — Controlled Retrograde Deorbit & Re-Entry
    %  =====================================================================
    pngs{2} = fullfile(ocfg.fig_dir, 'orb_02_deorbit_reentry.png');
    f2 = figure('Name', 'ORB 2: Retrograde Deorbit & Re-entry', 'Color', 'w', ...
        'Position', [50, 40, 1440, 880], 'Visible', vis_mode);
    tl2 = tiledlayout(f2, 2, 2, 'TileSpacing', 'compact', 'Padding', 'compact');
    title(tl2, 'ORB 2: Controlled 180^\circ Retrograde Deorbit & Atmospheric Re-Entry (< 120 km Interface)', ...
        'FontWeight', 'bold', 'FontSize', 13.5);

    t2_min = m2.sim.t / 60.0;
    b2_mask = m2.sim.throttle > 0.5;

    % Tile 1: Altitude Plunge & Perigee Drop
    ax = nexttile(tl2);
    hold(ax, 'on');
    ylim(ax, [70, 560]);
    fill(ax, [0, t2_min(end), t2_min(end), 0], [70, 70, 120, 120], pal.rose, ...
        'EdgeColor', 'none', 'FaceAlpha', 0.65, 'DisplayName', 'Re-entry Zone (<120 km)');
    shade_mask(ax, t2_min, b2_mask, pal.amber, 0.55);
    plot(ax, t2_min, m2.sim.h_apo_km, '--', 'Color', pal.gray, 'LineWidth', 1.3, 'DisplayName', 'Apogee Alt [km]');
    plot(ax, t2_min, m2.sim.h_peri_km, '-.', 'Color', pal.orange, 'LineWidth', 1.5, 'DisplayName', 'Osc. Perigee [km]');
    plot(ax, t2_min, m2.sim.alt_km, '-', 'Color', pal.blue, 'LineWidth', 2.0, 'DisplayName', 'Live Altitude [km]');
    yline(ax, 120.0, '--', 'Color', pal.red, 'LineWidth', 1.4, 'DisplayName', '120 km Interface');
    hold(ax, 'off');
    style_axes(ax, [0, t2_min(end)]);
    xlabel(ax, 'Mission Time [min]', 'FontSize', 10.5);
    ylabel(ax, 'Altitude [km]', 'FontSize', 10.5);
    title(ax, '1. Retrograde Burn & Half-Orbit Plunge Below 120 km', 'FontSize', 11.5, 'FontWeight', 'bold');
    legend(ax, 'Location', 'southwest', 'FontSize', 8.5, 'Box', 'on');
    add_data_box(ax, 0.98, 0.95, sprintf('Min Alt Reached: %.2f km\nRe-entry (<120 km): t = %.1f min\n\\Deltav = %.2f m/s (Imp: %.2f m/s)', ...
        m2.sim.min_alt_km, m2.sim.t_reentry_s / 60.0, m2.sim.dv_total_m_s, m2.anal.dv_imp_m_s), 'right', 'top');

    % Tile 2: Deorbit Trajectory Geometry
    ax = nexttile(tl2);
    [x2, y2] = project_to_orbit_plane(m2.sim.r_eci, m2.sim.v_eci(:, 1));
    r2_km = sqrt(x2.^2 + y2.^2) * 1e-3;
    a2    = atan2(y2, x2);
    ex2   = 3.0;
    rv2   = R_E_km + ex2 * (r2_km - R_E_km);
    xv2   = rv2 .* cos(a2);
    yv2   = rv2 .* sin(a2);
    hold(ax, 'on');
    fill(ax, R_E_km*cos(th_c), R_E_km*sin(th_c), [0.80, 0.89, 0.97], ...
        'EdgeColor', pal.navy, 'LineWidth', 1.1, 'DisplayName', 'Earth');
    r120 = R_E_km + ex2 * 120.0;
    r512d = R_E_km + ex2 * 512.0;
    plot(ax, r120*cos(th_c), r120*sin(th_c), '--', 'Color', pal.red, 'LineWidth', 1.4, 'DisplayName', '120 km Atmosphere');
    plot(ax, r512d*cos(th_c), r512d*sin(th_c), ':', 'Color', pal.gray, 'LineWidth', 1.1, 'DisplayName', '512 km Initial');
    plot(ax, xv2, yv2, '-', 'Color', pal.blue, 'LineWidth', 2.0, 'DisplayName', 'Deorbit Trajectory');
    b2i = find(b2_mask);
    if ~isempty(b2i)
        plot(ax, xv2(b2i), yv2(b2i), '.', 'Color', pal.orange, 'MarkerSize', 10, 'DisplayName', 'Retrograde Burn');
    end
    plot(ax, xv2(end), yv2(end), 'p', 'Color', pal.red, 'MarkerFaceColor', pal.red, ...
        'MarkerSize', 10, 'DisplayName', 'Atmospheric Entry');
    hold(ax, 'off');
    axis(ax, 'equal');
    lim2 = r512d * 1.12;
    xlim(ax, [-lim2, lim2]);
    ylim(ax, [-lim2, lim2]);
    grid(ax, 'on'); ax.GridAlpha = 0.25; ax.Box = 'on'; ax.FontSize = 9.8;
    xlabel(ax, 'In-Plane X [km]  (3\times radial alt scale)', 'FontSize', 10.5);
    ylabel(ax, 'In-Plane Y [km]  (3\times radial alt scale)', 'FontSize', 10.5);
    title(ax, '2. Deorbit Ellipse Intercepting Earth Atmosphere', 'FontSize', 11.5, 'FontWeight', 'bold');
    legend(ax, 'Location', 'northeast', 'FontSize', 8.2, 'Box', 'on');

    % Tile 3: Dramatic Atmospheric Drag & Density Spike During Plunge
    ax = nexttile(tl2);
    yyaxis(ax, 'left');
    semilogy(ax, t2_min, max(m2.sim.a_drag_m_s2, 1e-9), '-', 'Color', pal.red, 'LineWidth', 1.9, ...
        'DisplayName', 'Drag Deceleration [m/s^2]');
    ylabel(ax, 'Aerodynamic Drag Accel [m/s^2]', 'FontSize', 10.5);
    ylim(ax, [1e-8, max(m2.sim.a_drag_m_s2) * 5.0]);
    ax.YColor = pal.red;

    yyaxis(ax, 'right');
    semilogy(ax, t2_min, max(m2.sim.rho_atm, 1e-14), '--', 'Color', pal.navy, 'LineWidth', 1.6, ...
        'DisplayName', 'Atmospheric Density \rho [kg/m^3]');
    ylabel(ax, 'Atmospheric Density \rho [kg/m^3]', 'FontSize', 10.5);
    ylim(ax, [1e-13, max(m2.sim.rho_atm) * 5.0]);
    ax.YColor = pal.navy;

    style_axes(ax, [0, t2_min(end)]);
    xlabel(ax, 'Mission Time [min]', 'FontSize', 10.5);
    title(ax, '3. Exponential Atmospheric Density & Re-Entry Drag Spike', 'FontSize', 11.5, 'FontWeight', 'bold');
    legend(ax, 'Location', 'northwest', 'FontSize', 8.8, 'Box', 'on');
    yyaxis(ax, 'left');
    add_data_box(ax, 0.02, 0.72, sprintf('Peak Drag: %.3e m/s^2 (%.2f milli-g)\nDensity Jump: %.0f\\times vs 512 km', ...
        m2.sim.max_drag_m_s2, m2.anal.peak_drag_mg, max(m2.sim.rho_atm) / m2.sim.rho_atm(1)), 'left', 'top');

    % Tile 4: 180-deg Retrograde Slew & Alignment Gate Zoom
    ax = nexttile(tl2);
    tz2 = min(m2.sim.t(end), max(400.0, m2.sim.burn1_t_end + 40.0));
    zm2 = m2.sim.t <= tz2;
    yyaxis(ax, 'left');
    hold(ax, 'on');
    plot(ax, m2.sim.t(zm2), m2.sim.align_err_deg(zm2), '-', 'Color', pal.purple, 'LineWidth', 1.8, ...
        'DisplayName', 'Retrograde Align Err [deg]');
    yline(ax, ocfg.burn_align_tol_deg, '--', 'Color', pal.red, 'LineWidth', 1.3, 'DisplayName', '2.0^\circ Gate');
    ylabel(ax, 'Alignment Error [deg]', 'FontSize', 10.5);
    ylim(ax, [0, 195]);
    ax.YColor = pal.purple;
    hold(ax, 'off');

    yyaxis(ax, 'right');
    stairs(ax, m2.sim.t(zm2), m2.sim.throttle(zm2), '-', 'Color', pal.green, 'LineWidth', 1.7, ...
        'DisplayName', 'Throttle [0/1]');
    ylabel(ax, 'Thruster Throttle [-]', 'FontSize', 10.5);
    ylim(ax, [-0.1, 1.35]);
    yticks(ax, [0, 1]);
    ax.YColor = pal.green;

    style_axes(ax, [0, tz2]);
    xlabel(ax, 'Time [s]  (180^\circ Retrograde Slew & Burn)', 'FontSize', 10.5);
    title(ax, '4. 180^\circ Agile Slew-to-Retrograde & < 2^\circ Ignition Gate', 'FontSize', 11.5, 'FontWeight', 'bold');
    legend(ax, 'Location', 'northeast', 'FontSize', 8.8, 'Box', 'on');
    yyaxis(ax, 'left');
    add_data_box(ax, 0.98, 0.65, sprintf('Burn Start: t = %.1f s\nBurn Dur: %.1f s  |  Prop: %.2f g', ...
        m2.sim.burn1_t_start, m2.sim.burn_time_s, m2.sim.m_prop_used_kg * 1e3), 'right', 'top');

    save_fig(f2, pngs{2}, open_windows);

    %% =====================================================================
    %  FIGURE 3: Mission 3 — Plane Change (+1 deg) & 3U SSO J2 Precession
    %  =====================================================================
    pngs{3} = fullfile(ocfg.fig_dir, 'orb_03_plane_change_j2_sso.png');
    f3 = figure('Name', 'ORB 3: Plane Change & J2 SSO Precession', 'Color', 'w', ...
        'Position', [60, 40, 1440, 880], 'Visible', vis_mode);
    tl3 = tiledlayout(f3, 2, 2, 'TileSpacing', 'compact', 'Padding', 'compact');
    title(tl3, 'ORB 3: Ascending-Node Inclination Plane Change (+1.0^\circ) & 10-Orbit 3U SSO J_2 Nodal Precession', ...
        'FontWeight', 'bold', 'FontSize', 13.5);

    t3a_min = m3a.sim.t / 60.0;
    b3a_mask = m3a.sim.throttle > 0.5;

    % Tile 1: Inclination Plane Change 83 -> 84 deg
    ax = nexttile(tl3);
    hold(ax, 'on');
    ylim(ax, [82.85, 84.20]);
    shade_mask(ax, t3a_min, b3a_mask, pal.amber, 0.65);
    plot(ax, t3a_min, m3a.sim.inc_deg, '-', 'Color', pal.blue, 'LineWidth', 2.0, 'DisplayName', 'Osc. Inclination i [deg]');
    yline(ax, 84.0, '--', 'Color', pal.green, 'LineWidth', 1.4, 'DisplayName', 'Target i = 84.0^\circ');
    yline(ax, 83.0, ':', 'Color', pal.gray, 'LineWidth', 1.1, 'DisplayName', 'Initial i = 83.0^\circ');
    hold(ax, 'off');
    style_axes(ax, [0, t3a_min(end)]);
    xlabel(ax, 'Mission Time [min]', 'FontSize', 10.5);
    ylabel(ax, 'Orbit Inclination i [deg]', 'FontSize', 10.5);
    title(ax, '1. Finite-Burn Ascending-Node Inclination Change (+1.0^\circ)', 'FontSize', 11.5, 'FontWeight', 'bold');
    legend(ax, 'Location', 'southeast', 'FontSize', 8.8, 'Box', 'on');
    add_data_box(ax, 0.02, 0.95, sprintf('Final i = %.4f^\\circ (err = %.4f^\\circ)\n90^\\circ Slew to +h_{hat} -> Burn', ...
        m3a.anal.final_inc_deg, m3a.anal.inc_err_deg), 'left', 'top');

    % Tile 2: Plane Change dV vs 2*v*sin(di/2) & Propellant
    ax = nexttile(tl3);
    yyaxis(ax, 'left');
    hold(ax, 'on');
    plot(ax, t3a_min, m3a.sim.dv_used_m_s, '-', 'Color', pal.blue, 'LineWidth', 1.9, 'DisplayName', '6-DoF \Deltav [m/s]');
    yline(ax, m3a.anal.dv_imp_m_s, '--', 'Color', pal.navy, 'LineWidth', 1.4, ...
        'DisplayName', sprintf('Impulsive 2v sin(\\Deltai/2) = %.2f m/s', m3a.anal.dv_imp_m_s));
    ylabel(ax, 'Cumulative \Deltav [m/s]', 'FontSize', 10.5);
    ylim(ax, [0, max(m3a.sim.dv_total_m_s, m3a.anal.dv_imp_m_s) * 1.25]);
    ax.YColor = pal.blue;
    hold(ax, 'off');

    yyaxis(ax, 'right');
    plot(ax, t3a_min, m3a.sim.m_prop_kg * 1e3, '-', 'Color', pal.orange, 'LineWidth', 1.8, 'DisplayName', 'Remaining Prop [g]');
    ylabel(ax, 'Remaining Propellant [g]', 'FontSize', 10.5);
    ylim(ax, [min(m3a.sim.m_prop_kg)*1e3 - 15, ocfg.m_prop0_kg*1e3 + 10]);
    ax.YColor = pal.orange;

    style_axes(ax, [0, t3a_min(end)]);
    xlabel(ax, 'Mission Time [min]', 'FontSize', 10.5);
    title(ax, '2. Out-of-Plane \Deltav Penalty & Tsiolkovsky Fuel Budget', 'FontSize', 11.5, 'FontWeight', 'bold');
    legend(ax, 'Location', 'east', 'FontSize', 8.5, 'Box', 'on');
    yyaxis(ax, 'left');
    add_data_box(ax, 0.02, 0.95, sprintf('Actual \\Deltav: %.2f m/s (finite loss: %+.2f%%)\nProp Used: %.2f g  |  Tsiol err: %.4f%%', ...
        m3a.sim.dv_total_m_s, m3a.anal.dv_penalty_pct, m3a.sim.m_prop_used_kg*1e3, m3a.sim.tsiolkovsky_err_pct), 'left', 'top');

    % Tile 3: 10-Orbit 3U SSO J2 Nodal Precession vs Analytical
    ax = nexttile(tl3);
    t3b_hr   = m3b.sim.t / 3600.0;
    dOm_sim  = m3b.anal.raan_unwrapped_deg - m3b.anal.raan_unwrapped_deg(1);
    dOm_anal = m3b.anal.dOmega_anal_deg_day * (m3b.sim.t / 86400.0);
    hold(ax, 'on');
    plot(ax, t3b_hr, dOm_sim, '-', 'Color', pal.blue, 'LineWidth', 1.8, 'DisplayName', '6-DoF Cowell (J_2+J_3+J_4)');
    plot(ax, t3b_hr, dOm_anal, '--', 'Color', pal.red, 'LineWidth', 1.6, ...
        'DisplayName', sprintf('Analytical J_2 (%.4f^\\circ/day)', m3b.anal.dOmega_anal_deg_day));
    plot(ax, m3b.anal.node_t_s / 3600.0, m3b.anal.node_raan_deg - m3b.anal.raan_unwrapped_deg(1), ...
        'o', 'Color', pal.green, 'MarkerFaceColor', pal.green, 'MarkerSize', 5, 'DisplayName', 'Ascending Nodes');
    hold(ax, 'off');
    style_axes(ax, [0, t3b_hr(end)]);
    ylim(ax, [-0.03, max(dOm_sim(end), dOm_anal(end)) * 1.18]);
    xlabel(ax, 'Elapsed Time [hours]  (10 Orbits, 3U SSO 600 km / 97.8^\circ)', 'FontSize', 10.5);
    ylabel(ax, 'RAAN Drift \Delta\Omega [deg]', 'FontSize', 10.5);
    title(ax, '3. 3U Sun-Synchronous J_2 Nodal Precession Validation', 'FontSize', 11.5, 'FontWeight', 'bold');
    legend(ax, 'Location', 'northwest', 'FontSize', 8.5, 'Box', 'on');
    add_data_box(ax, 0.98, 0.08, sprintf('Sim: %+.4f^\\circ/day\nAnal: %+.4f^\\circ/day\nErr: %.2f%%  (SSO ref: 0.9856^\\circ/d)', ...
        m3b.anal.dOmega_sim_deg_day, m3b.anal.dOmega_anal_deg_day, m3b.anal.rel_err_pct), 'right', 'bottom');

    % Tile 4: J2 Short-Period Oblateness Ripples vs Conserved Energy SMA
    ax = nexttile(tl3);
    yyaxis(ax, 'left');
    hold(ax, 'on');
    plot(ax, t3b_hr, m3b.sim.sma_km - R_E_km, '-', 'Color', pal.cyan, 'LineWidth', 1.2, 'DisplayName', 'Osculating SMA Alt [km]');
    plot(ax, t3b_hr, m3b.sim.h_energy_km, '-', 'Color', pal.navy, 'LineWidth', 2.0, 'DisplayName', 'J_2-Compensated Mean Alt [km]');
    ylabel(ax, 'Semi-Major Axis Altitude [km]', 'FontSize', 10.5);
    ax.YColor = pal.navy;
    hold(ax, 'off');

    yyaxis(ax, 'right');
    plot(ax, t3b_hr, m3b.sim.ecc * 1e3, '-', 'Color', pal.orange, 'LineWidth', 1.2, 'DisplayName', 'Osc. Eccentricity [\times10^{-3}]');
    ylabel(ax, 'Osculating Eccentricity [\times10^{-3}]', 'FontSize', 10.5);
    ylim(ax, [0, max(m3b.sim.ecc)*1e3 * 1.45]);
    ax.YColor = pal.orange;

    style_axes(ax, [0, t3b_hr(end)]);
    xlabel(ax, 'Elapsed Time [hours]  (10 SSO Orbits)', 'FontSize', 10.5);
    title(ax, '4. J_2/J_3/J_4 Short-Period Osculating vs Energy-Mean Altitude', 'FontSize', 11.5, 'FontWeight', 'bold');
    legend(ax, 'Location', 'northeast', 'FontSize', 8.5, 'Box', 'on');

    save_fig(f3, pngs{3}, open_windows);

    %% =====================================================================
    %  FIGURE 4: Mission 4 — Electric Ion Spiral & ISS 408 km Station-Keeping
    %  =====================================================================
    pngs{4} = fullfile(ocfg.fig_dir, 'orb_04_electric_spiral_drag.png');
    f4 = figure('Name', 'ORB 4: Electric Ion Spiral & ISS Drag SK', 'Color', 'w', ...
        'Position', [70, 40, 1440, 880], 'Visible', vis_mode);
    tl4 = tiledlayout(f4, 2, 2, 'TileSpacing', 'compact', 'Padding', 'compact');
    title(tl4, 'ORB 4: Low-Thrust Electric Ion Spiral (5 mN, I_{sp}=1500 s) & ISS 408 km Drag Station-Keeping', ...
        'FontWeight', 'bold', 'FontSize', 13.5);

    t4a_hr = m4a.sim.t / 3600.0;

    % Tile 1: 12-Orbit Ion Spiral Altitude Climb & Near-Circular Eccentricity
    ax = nexttile(tl4);
    yyaxis(ax, 'left');
    hold(ax, 'on');
    plot(ax, t4a_hr, m4a.sim.alt_km, '-', 'Color', pal.cyan, 'LineWidth', 1.2, 'DisplayName', 'Instantaneous Alt [km]');
    plot(ax, t4a_hr, m4a.sim.h_energy_km, '-', 'Color', pal.blue, 'LineWidth', 2.0, 'DisplayName', 'Mean Spiral Alt [km]');
    ylabel(ax, 'Orbit Altitude [km]', 'FontSize', 10.5);
    ylim(ax, [min(m4a.sim.alt_km) - 25, max(m4a.sim.alt_km) + 60]);
    ax.YColor = pal.blue;
    hold(ax, 'off');

    yyaxis(ax, 'right');
    plot(ax, t4a_hr, m4a.sim.ecc * 1e3, '-', 'Color', pal.orange, 'LineWidth', 1.4, 'DisplayName', 'Eccentricity [\times10^{-3}]');
    ylabel(ax, 'Eccentricity [\times10^{-3}]', 'FontSize', 10.5);
    ylim(ax, [0, max(m4a.sim.ecc)*1e3 * 1.8]);
    ax.YColor = pal.orange;

    style_axes(ax, [0, t4a_hr(end)]);
    xlabel(ax, 'Elapsed Time [hours]  (12 Orbits Continuous Ion Thrust)', 'FontSize', 10.5);
    title(ax, sprintf('1. 12-Orbit Electric Ion Spiral Climb (512 \\rightarrow %.0f km)', m4a.anal.h_end_km), ...
        'FontSize', 11.5, 'FontWeight', 'bold');
    legend(ax, 'Location', 'northwest', 'FontSize', 8.5, 'Box', 'on');
    yyaxis(ax, 'left');
    add_data_box(ax, 0.02, 0.72, sprintf('Altitude Gain: +%.1f km\nMax Eccentricity: %.4f\nXenon Used: %.2f g', ...
        m4a.anal.dh_gain_km, m4a.anal.max_ecc, m4a.anal.m_prop_used_g), 'left', 'top');

    % Tile 2: Edelbaum Analytical Comparison
    ax = nexttile(tl4);
    r_curve = ocfg.R_E + m4a.sim.h_energy_km * 1e3;
    dv_edel_curve = sqrt(ocfg.mu / r_curve(1)) - sqrt(ocfg.mu ./ r_curve);
    yyaxis(ax, 'left');
    hold(ax, 'on');
    plot(ax, t4a_hr, m4a.sim.dv_used_m_s, '-', 'Color', pal.blue, 'LineWidth', 2.0, 'DisplayName', '6-DoF Ion \Deltav [m/s]');
    plot(ax, t4a_hr, dv_edel_curve, '--', 'Color', pal.red, 'LineWidth', 1.7, 'DisplayName', 'Edelbaum \surd(\mu/r_1)-\surd(\mu/r_2)');
    ylabel(ax, 'Cumulative \Deltav [m/s]', 'FontSize', 10.5);
    ylim(ax, [0, max(m4a.sim.dv_used_m_s(end), dv_edel_curve(end)) * 1.2]);
    ax.YColor = pal.blue;
    hold(ax, 'off');

    yyaxis(ax, 'right');
    plot(ax, t4a_hr, (ocfg.m_prop0_kg - m4a.sim.m_prop_kg) * 1e3, ':', 'Color', pal.green, 'LineWidth', 1.8, ...
        'DisplayName', 'Xenon Consumed [g]');
    ylabel(ax, 'Propellant Consumed [g]', 'FontSize', 10.5);
    ylim(ax, [0, m4a.anal.m_prop_used_g * 1.35]);
    ax.YColor = pal.green;

    style_axes(ax, [0, t4a_hr(end)]);
    xlabel(ax, 'Elapsed Time [hours]', 'FontSize', 10.5);
    title(ax, '2. Low-Thrust Ion \Deltav vs Analytical Edelbaum Theory', 'FontSize', 11.5, 'FontWeight', 'bold');
    legend(ax, 'Location', 'northwest', 'FontSize', 8.5, 'Box', 'on');
    yyaxis(ax, 'left');
    add_data_box(ax, 0.98, 0.08, sprintf('Actual \\Deltav: %.2f m/s\nEdelbaum: %.2f m/s\nAgreement Err: %.2f%%', ...
        m4a.anal.dv_actual_m_s, m4a.anal.dv_edelbaum_m_s, m4a.anal.edelbaum_err_pct), 'right', 'bottom');

    % Tile 3: 20-Orbit ISS 408 km Uncontrolled Decay vs Ion Station-Keeping
    ax = nexttile(tl4);
    t4b_orb_f = m4b.free.t / m4b.anal.T_orbit_s;
    t4b_orb_s = m4b.sk.t   / m4b.anal.T_orbit_s;
    hold(ax, 'on');
    y_lo = min(-0.26, min(m4b.anal.dh_free_km) * 1.25);
    y_hi = 0.25;
    fill(ax, [0, t4b_orb_f(end), t4b_orb_f(end), 0], [-0.20, -0.20, 0.20, 0.20], pal.mint, ...
        'EdgeColor', 'none', 'FaceAlpha', 0.45, 'DisplayName', '\pm0.20 km Spec Band');
    plot(ax, t4b_orb_f, m4b.anal.dh_free_km, '-', 'Color', pal.red, 'LineWidth', 1.9, ...
        'DisplayName', sprintf('Uncontrolled Drag (%.3f km)', m4b.anal.free_decay_km));
    plot(ax, t4b_orb_s, m4b.anal.dh_sk_km, '-', 'Color', pal.green, 'LineWidth', 2.0, ...
        'DisplayName', sprintf('Ion Station-Keeping (max %.4f km)', m4b.anal.sk_max_abs_err_km));
    yline(ax, 0.0, ':', 'Color', pal.gray, 'LineWidth', 1.0, 'HandleVisibility', 'off');
    hold(ax, 'off');
    style_axes(ax, [0, t4b_orb_f(end)]);
    ylim(ax, [y_lo, y_hi]);
    xlabel(ax, 'Orbits Elapsed  (ISS 408 km, 51.6^\circ, \rho = 2.83\times10^{-12} kg/m^3)', 'FontSize', 10.5);
    ylabel(ax, 'Mean Altitude Drift \Deltah [km]', 'FontSize', 10.5);
    title(ax, '3. 20-Orbit ISS High-Drag Decay vs Closed-Loop Ion SK', 'FontSize', 11.5, 'FontWeight', 'bold');
    legend(ax, 'Location', 'southwest', 'FontSize', 8.5, 'Box', 'on');
    add_data_box(ax, 0.98, 0.94, sprintf('Deadband: \\pm20 m\nSK Max |\\Deltah|: %.4f km\nFree Decay: %.3f km', ...
        m4b.anal.sk_max_abs_err_km, m4b.anal.free_decay_km), 'right', 'top');

    % Tile 4: ISS Station-Keeping Ion Reboost Pulses & Cumulative dV
    ax = nexttile(tl4);
    yyaxis(ax, 'left');
    plot(ax, t4b_orb_s, m4b.sk.dv_used_m_s, '-', 'Color', pal.blue, 'LineWidth', 2.0, ...
        'DisplayName', 'Station-Keeping \Deltav [m/s]');
    ylabel(ax, 'Cumulative SK \Deltav [m/s]', 'FontSize', 10.5);
    ylim(ax, [0, max(0.05, m4b.anal.sk_dv_m_s * 1.35)]);
    ax.YColor = pal.blue;

    yyaxis(ax, 'right');
    plot(ax, t4b_orb_s, m4b.sk.a_drag_m_s2 * 1e6, '-', 'Color', pal.orange, 'LineWidth', 1.2, ...
        'DisplayName', 'Atmospheric Drag [\mum/s^2]');
    ylabel(ax, 'Drag Deceleration [\mum/s^2]', 'FontSize', 10.5);
    ylim(ax, [0, max(m4b.sk.a_drag_m_s2) * 1e6 * 1.5]);
    ax.YColor = pal.orange;

    style_axes(ax, [0, t4b_orb_s(end)]);
    xlabel(ax, 'Orbits Elapsed  (20 ISS Orbits \approx 30.9 h)', 'FontSize', 10.5);
    title(ax, '4. ISS Drag-Makeup Ion \Deltav Budget & Live Drag Environment', 'FontSize', 11.5, 'FontWeight', 'bold');
    legend(ax, 'Location', 'northwest', 'FontSize', 8.5, 'Box', 'on');
    yyaxis(ax, 'left');
    add_data_box(ax, 0.98, 0.10, sprintf('Total SK \\Deltav: %.3f m/s\nXenon Used: %.1f mg  (Burn: %.0f s)', ...
        m4b.anal.sk_dv_m_s, m4b.anal.sk_prop_mg, m4b.anal.sk_burn_time_s), 'right', 'bottom');

    save_fig(f4, pngs{4}, open_windows);

    %% =====================================================================
    %  FIGURE 5: 6-DoF Coupling (CG-Offset Torque, RW Momentum, Mass/J & Summary)
    %  =====================================================================
    pngs{5} = fullfile(ocfg.fig_dir, 'orb_05_6dof_coupling_summary.png');
    f5 = figure('Name', 'ORB 5: 6-DoF Coupling & Mission Benchmark Summary', 'Color', 'w', ...
        'Position', [80, 40, 1440, 880], 'Visible', vis_mode);
    tl5 = tiledlayout(f5, 2, 2, 'TileSpacing', 'compact', 'Padding', 'compact');
    title(tl5, 'ORB 5: 6-DoF Attitude-Propulsion Coupling (0.75 mN\cdotm Offset Torque, RW Non-Saturation & Summary)', ...
        'FontWeight', 'bold', 'FontSize', 13.5);

    % Tile 1: Thruster CG-Offset Torque vs Active RW Rejection Torque (Hohmann Burn 1)
    ax = nexttile(tl5);
    tz5 = min(m1.sim.t(end), max(150.0, m1.sim.burn1_t_end + 30.0));
    zm5 = m1.sim.t <= tz5;
    hold(ax, 'on');
    plot(ax, m1.sim.t(zm5), m1.sim.T_thr_b(3, zm5) * 1e3, '--', 'Color', pal.red, 'LineWidth', 1.8, ...
        'DisplayName', 'T_{thr,z} CG-Offset (-0.75 mN\cdotm)');
    plot(ax, m1.sim.t(zm5), m1.sim.T_thr_b(2, zm5) * 1e3, '--', 'Color', pal.orange, 'LineWidth', 1.5, ...
        'DisplayName', 'T_{thr,y} CG-Offset (-0.50 mN\cdotm)');
    plot(ax, m1.sim.t(zm5), m1.sim.T_rw(3, zm5) * 1e3, '-', 'Color', pal.blue, 'LineWidth', 1.6, ...
        'DisplayName', 'T_{rw,z} Active Rejection');
    plot(ax, m1.sim.t(zm5), m1.sim.T_rw(2, zm5) * 1e3, '-', 'Color', pal.cyan, 'LineWidth', 1.4, ...
        'DisplayName', 'T_{rw,y} Active Rejection');
    yline(ax,  ocfg.rw_T_max * 1e3, ':', 'Color', pal.gray, 'LineWidth', 1.1, 'DisplayName', '\pm1.0 mN\cdotm RW Limit');
    yline(ax, -ocfg.rw_T_max * 1e3, ':', 'Color', pal.gray, 'LineWidth', 1.1, 'HandleVisibility', 'off');
    hold(ax, 'off');
    style_axes(ax, [0, tz5]);
    ylim(ax, [-1.25, 1.25]);
    xlabel(ax, 'Time [s]  (Hohmann Burn 1)', 'FontSize', 10.5);
    ylabel(ax, 'Torque [mN\cdotm]', 'FontSize', 10.5);
    title(ax, '1. Thruster CG-Offset Disturbance Torque vs Active RW Control', 'FontSize', 11.5, 'FontWeight', 'bold');
    legend(ax, 'Location', 'northeast', 'NumColumns', 2, 'FontSize', 8.0, 'Box', 'on');
    add_data_box(ax, 0.02, 0.08, sprintf('r_{off} = [0, 1.5, -1.0] mm  |  |T_{thr}| = %.3f mN\\cdotm\nBBQ Thrust-Axis Roll balances offset torque!', ...
        m1.sim.max_T_thr_mNm), 'left', 'bottom');

    % Tile 2: 3-Axis Reaction Wheel Momentum Across Full Hohmann Mission
    ax = nexttile(tl5);
    hold(ax, 'on');
    h_lim = ocfg.rw_h_max * 1e3;
    shade_mask(ax, t1_min, burn1_mask, pal.amber, 0.55);
    plot(ax, t1_min, m1.sim.h_rw(1, :) * 1e3, '-', 'Color', pal.blue,   'LineWidth', 1.5, 'DisplayName', 'h_{rw,x}');
    plot(ax, t1_min, m1.sim.h_rw(2, :) * 1e3, '-', 'Color', pal.orange, 'LineWidth', 1.6, 'DisplayName', 'h_{rw,y}');
    plot(ax, t1_min, m1.sim.h_rw(3, :) * 1e3, '-', 'Color', pal.green,  'LineWidth', 1.6, 'DisplayName', 'h_{rw,z}');
    yline(ax,  h_lim, '--', 'Color', pal.red, 'LineWidth', 1.3, 'DisplayName', sprintf('\\pm%.0f mN\\cdotm\\cdots Limit', h_lim));
    yline(ax, -h_lim, '--', 'Color', pal.red, 'LineWidth', 1.3, 'HandleVisibility', 'off');
    hold(ax, 'off');
    style_axes(ax, [0, t1_min(end)]);
    ylim(ax, [-h_lim * 1.18, h_lim * 1.18]);
    xlabel(ax, 'Mission Time [min]  (Hohmann Burn 1 + Coast MTQ Dump + Burn 2)', 'FontSize', 10.5);
    ylabel(ax, 'RW Momentum h_{rw} [mN\cdotm\cdots]', 'FontSize', 10.5);
    title(ax, '2. 3-Axis RW Momentum & MTQ Desaturation (Zero Saturation)', 'FontSize', 11.5, 'FontWeight', 'bold');
    legend(ax, 'Location', 'northeast', 'NumColumns', 2, 'FontSize', 8.5, 'Box', 'on');
    add_data_box(ax, 0.02, 0.08, sprintf('Peak |h_{rw}|: %.2f / %.1f mN\\cdotm\\cdots (%.1f%%)\nPeak across all chem burns: %.2f mN\\cdotm\\cdots', ...
        m1.sim.max_h_rw_mNms, h_lim, 100.0 * m1.sim.max_h_rw_mNms / h_lim, report.max_chem_h_rw_mNms), 'left', 'bottom');

    % Tile 3: Variable Mass & Variable Inertia J(m) Evolution (M1 vs M2 vs M3)
    ax = nexttile(tl5);
    J_m1_x = (ocfg.J_dry_vec(1) + (m1.sim.m_prop_kg / ocfg.m_prop0_kg) * ocfg.J_prop_vec(1)) * 1e3;
    J_m2_x = (ocfg.J_dry_vec(1) + (m2.sim.m_prop_kg / ocfg.m_prop0_kg) * ocfg.J_prop_vec(1)) * 1e3;
    J_m3_x = (ocfg.J_dry_vec(1) + (m3a.sim.m_prop_kg / ocfg.m_prop0_kg) * ocfg.J_prop_vec(1)) * 1e3;
    yyaxis(ax, 'left');
    hold(ax, 'on');
    plot(ax, m1.sim.t / 60.0,  m1.sim.m_total_kg,  '-', 'Color', pal.blue,   'LineWidth', 1.8, 'DisplayName', 'M1 Hohmann Mass [kg]');
    plot(ax, m2.sim.t / 60.0,  m2.sim.m_total_kg,  '-', 'Color', pal.red,    'LineWidth', 1.8, 'DisplayName', 'M2 Deorbit Mass [kg]');
    plot(ax, m3a.sim.t / 60.0, m3a.sim.m_total_kg, '-', 'Color', pal.purple, 'LineWidth', 1.8, 'DisplayName', 'M3 Plane Chg Mass [kg]');
    ylabel(ax, 'Total Spacecraft Mass m(t) [kg]', 'FontSize', 10.5);
    ylim(ax, [1.20, 1.37]);
    ax.YColor = pal.navy;
    hold(ax, 'off');

    yyaxis(ax, 'right');
    hold(ax, 'on');
    plot(ax, m1.sim.t / 60.0,  J_m1_x, '--', 'Color', pal.blue,   'LineWidth', 1.2, 'HandleVisibility', 'off');
    plot(ax, m2.sim.t / 60.0,  J_m2_x, '--', 'Color', pal.red,    'LineWidth', 1.2, 'HandleVisibility', 'off');
    plot(ax, m3a.sim.t / 60.0, J_m3_x, '--', 'Color', pal.purple, 'LineWidth', 1.2, 'DisplayName', 'J_x(m) Dashed [g\cdotm^2]');
    ylabel(ax, 'Variable Inertia J_x(m) [\times10^{-3} kg\cdotm^2]', 'FontSize', 10.5);
    ylim(ax, [1.90, 2.13]);
    ax.YColor = pal.gray;
    hold(ax, 'off');

    style_axes(ax, [0, max([m1.sim.t(end), m2.sim.t(end), m3a.sim.t(end)]) / 60.0]);
    xlabel(ax, 'Mission Time [min]', 'FontSize', 10.5);
    title(ax, '3. Variable Mass m(t) & Variable Inertia J(m) Coupling', 'FontSize', 11.5, 'FontWeight', 'bold');
    legend(ax, 'Location', 'southwest', 'FontSize', 8.5, 'Box', 'on');

    % Tile 4: Astrodynamics Delta-v Verification Bar Chart (Simulated vs Analytical)
    ax = nexttile(tl5);
    cats = {'M1 Hohmann\newline512\rightarrow650km', 'M2 Deorbit\newline512\rightarrow<120km', ...
            'M3 Plane Chg\newline\Deltai = +1.0^\circ', 'M4A Ion Spiral\newline12 Orbits'};
    dv_sim_v  = [m1.sim.dv_total_m_s, m2.sim.dv_total_m_s, m3a.sim.dv_total_m_s, m4a.anal.dv_actual_m_s];
    dv_anal_v = [m1.anal.dv_total_m_s, m2.anal.dv_imp_m_s, m3a.anal.dv_imp_m_s, m4a.anal.dv_edelbaum_m_s];
    x_pos = 1:4;
    bw    = 0.34;
    hold(ax, 'on');
    b_sim = bar(ax, x_pos - bw/2, dv_sim_v, bw, 'FaceColor', pal.blue, ...
        'EdgeColor', pal.navy, 'LineWidth', 0.8, 'DisplayName', '6-DoF Finite-Burn');
    b_anl = bar(ax, x_pos + bw/2, dv_anal_v, bw, 'FaceColor', pal.orange, ...
        'EdgeColor', [0.55, 0.18, 0.04], 'LineWidth', 0.8, 'DisplayName', 'Analytical Theory');
    y_top = max([dv_sim_v, dv_anal_v]) * 1.24;
    for k = 1:4
        text(ax, x_pos(k) - bw/2, dv_sim_v(k) + 0.02 * y_top, sprintf('%.1f', dv_sim_v(k)), ...
            'HorizontalAlignment', 'center', 'VerticalAlignment', 'bottom', ...
            'FontSize', 8.8, 'FontWeight', 'bold', 'Color', pal.navy);
        text(ax, x_pos(k) + bw/2, dv_anal_v(k) + 0.02 * y_top, sprintf('%.1f', dv_anal_v(k)), ...
            'HorizontalAlignment', 'center', 'VerticalAlignment', 'bottom', ...
            'FontSize', 8.8, 'FontWeight', 'bold', 'Color', [0.65, 0.22, 0.05]);
    end
    hold(ax, 'off');
    xticks(ax, x_pos);
    xticklabels(ax, cats);
    xlim(ax, [0.45, 4.55]);
    ylim(ax, [0, y_top]);
    grid(ax, 'on'); ax.GridAlpha = 0.25; ax.Box = 'on'; ax.FontSize = 9.5;
    ylabel(ax, 'Total Mission \Deltav [m/s]', 'FontSize', 10.5);
    title(ax, sprintf('4. Analytical Benchmark Verification (%d/%d Checks PASS)', ...
        report.n_passed, report.n_total), 'FontSize', 11.5, 'FontWeight', 'bold');
    legend(ax, [b_sim, b_anl], {'6-DoF Finite-Burn \Deltav', 'Analytical Theory (Vis-Viva/Edelbaum)'}, ...
        'Location', 'northwest', 'FontSize', 8.5, 'Box', 'on');

    save_fig(f5, pngs{5}, open_windows);

    fig_files = struct('pngs', {pngs});
end

%% ========================================================================
%  LOCAL HELPER FUNCTIONS (DATA-COORDINATE ANNOTATIONS, SHADING & EXPORT)
%  ========================================================================
function c = make_check(name, val_str, lim_str, passed)
    c = struct('name', name, 'value', val_str, 'limit', lim_str, 'passed', logical(passed));
end

function style_axes(ax, x_lims)
    if x_lims(2) > x_lims(1)
        xlim(ax, x_lims);
    end
    grid(ax, 'on');
    ax.GridAlpha = 0.25;
    ax.Box = 'on';
    ax.FontSize = 9.8;
end

function shade_mask(ax, x, mask, color_rgb, alpha_val)
    yl = ylim(ax);
    m  = logical(mask(:)');
    d  = diff([false, m, false]);
    s_idx = find(d == 1);
    e_idx = find(d == -1) - 1;
    for k = 1:numel(s_idx)
        x0 = x(s_idx(k));
        x1 = x(e_idx(k));
        if x1 <= x0
            x1 = x0 + max(1e-3, 0.005 * (x(end) - x(1)));
        end
        patch(ax, [x0, x1, x1, x0], [yl(1), yl(1), yl(2), yl(2)], color_rgb, ...
            'FaceAlpha', alpha_val, 'EdgeColor', 'none', 'HandleVisibility', 'off');
    end
end

function add_data_box(ax, fx, fy, msg, h_align, v_align)
% Places a crisp info box using exact data coordinates derived from xlim/ylim
% (avoids normalized-unit bugs inside MATLAB R2022b tiledlayout).
    xl = xlim(ax);
    yl = ylim(ax);
    if strcmp(ax.XScale, 'log')
        xp = 10^(log10(xl(1)) + fx * (log10(xl(2)) - log10(xl(1))));
    else
        xp = xl(1) + fx * (xl(2) - xl(1));
    end
    if strcmp(ax.YScale, 'log')
        yp = 10^(log10(yl(1)) + fy * (log10(yl(2)) - log10(yl(1))));
    else
        yp = yl(1) + fy * (yl(2) - yl(1));
    end
    text(ax, xp, yp, msg, ...
        'HorizontalAlignment', h_align, 'VerticalAlignment', v_align, ...
        'FontSize', 8.5, 'BackgroundColor', [1.0, 1.0, 1.0, 0.90], ...
        'EdgeColor', [0.65, 0.68, 0.72], 'Margin', 4, 'Color', [0.12, 0.14, 0.18]);
end

function [x_op, y_op] = project_to_orbit_plane(r_eci, v0_eci)
    r0   = r_eci(:, 1);
    e_x  = r0 / norm(r0);
    h0   = cross(r0, v0_eci);
    e_z  = h0 / norm(h0);
    e_y  = cross(e_z, e_x);
    x_op = e_x' * r_eci;
    y_op = e_y' * r_eci;
end

function save_fig(f, png_path, open_windows)
    f.PaperPositionMode = 'auto';
    f.InvertHardcopy    = 'off';
    print(f, png_path, '-dpng', '-r200', '-vector');
    if ~open_windows
        close(f);
    end
end
