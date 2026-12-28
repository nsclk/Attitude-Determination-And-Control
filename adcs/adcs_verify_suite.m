function report = adcs_verify_suite(cfg, env, st, mekf, fdi, ctrl)
% ADCS_VERIFY_SUITE Runs quantitative engineering verification across all
% modules of the Full CubeSat ADCS Engineering Suite and prints a crisp
% PASS/FAIL engineering scorecard.

    p = cfg.base;

    %% 1. Space Environment Verification
    igrf_min_uT    = min(env.B_orb_igrf_mag_uT);
    igrf_max_uT    = max(env.B_orb_igrf_mag_uT);
    igrf_finite    = all(isfinite(env.B_orb_igrf_uT), 'all') && ...
                     all(isfinite(env.B_orb_igrf_mag_uT));
    igrf_range_ok  = (igrf_min_uT >= 20.0) && (igrf_max_uT <= 60.0);
    eclipse_ok     = (env.eclipse_duration >= 500.0) && ...
                     (env.eclipse_duration <= 3000.0);
    dist_finite    = all(isfinite(env.T_gg), 'all') && ...
                     all(isfinite(env.T_aero), 'all') && ...
                     all(isfinite(env.T_srp), 'all') && ...
                     all(isfinite(env.T_res), 'all') && ...
                     all(isfinite(env.T_dist_total), 'all');
    sensors_ok     = all(isfinite(env.sun_body_meas(:, env.in_sunlight)), 'all') && ...
                     all(isnan(env.sun_body_meas(:, env.in_eclipse)), 'all') && ...
                     all(isfinite(env.w_gyro_meas), 'all');

    env_pass = eclipse_ok && igrf_finite && igrf_range_ok && ...
               dist_finite && sensors_ok;

    %% 2. Static Attitude Estimators Verification (TRIAD & QUEST)
    b_orb_unit     = env.B_orb_dip_uT ./ env.B_orb_dip_mag_uT;
    cos_sb         = max(-1.0, min(1.0, sum(env.sun_orb .* b_orb_unit, 1)));
    sin_sb         = sqrt(max(1e-12, 1.0 - cos_sb.^2));
    sun_b_ang_deg  = rad2deg(acos(cos_sb));
    well_cond      = env.in_sunlight & (sun_b_ang_deg >= 20.0);
    well_cond_pct  = 100.0 * sum(well_cond) / max(1, sum(env.in_sunlight));
    min_sb_ang_deg = min(sun_b_ang_deg(env.in_sunlight));

    % Exact 2-vector single-frame Fisher Cramér-Rao Lower Bound (Shuster 1981)
    sig_s_rad    = cfg.sun_sigma_rad;
    sig_b_rad    = p.sigma_m ./ env.B_orb_dip_mag_uT;
    crlb_var     = 1.0 ./ (1.0 / (sig_s_rad^2) + 1.0 ./ (sig_b_rad.^2)) + ...
                   (sig_s_rad^2 + sig_b_rad.^2) ./ (sin_sb.^2);
    crlb_all_deg = rad2deg(sqrt(mean(crlb_var(env.in_sunlight))));

    triad_well_rms_deg = sqrt(mean(st.err_triad_deg(well_cond).^2));
    quest_well_rms_deg = sqrt(mean(st.err_quest_deg(well_cond).^2));
    triad_med_deg      = median(st.err_triad_deg(env.in_sunlight));
    quest_med_deg      = median(st.err_quest_deg(env.in_sunlight));

    quest_lt_triad = (st.quest_rms_deg < st.triad_rms_deg) && ...
                     (quest_well_rms_deg < triad_well_rms_deg);
    well_lt_5deg   = (quest_well_rms_deg < 5.0) && (triad_well_rms_deg < 5.0);
    med_lt_5deg    = (quest_med_deg < 5.0) && (triad_med_deg < 5.0);
    static_ecl_nan = all(isnan(st.err_triad_deg(env.in_eclipse))) && ...
                     all(isnan(st.err_quest_deg(env.in_eclipse))) && ...
                     all(isnan(st.q_triad(:, env.in_eclipse)), 'all') && ...
                     all(isnan(st.q_quest(:, env.in_eclipse)), 'all');
    static_sun_fin = all(isfinite(st.err_triad_deg(env.in_sunlight))) && ...
                     all(isfinite(st.err_quest_deg(env.in_sunlight)));

    static_pass = quest_lt_triad && well_lt_5deg && med_lt_5deg && ...
                  static_ecl_nan && static_sun_fin;

    %% 3. 9-State Multiplicative EKF (MEKF) Verification
    bm_err_vec      = abs(mekf.final_bm_hat(:) - p.b(:));
    max_bm_err_uT   = max(bm_err_vec);
    bg_err_end_vec  = abs(mekf.bg_hat(:, end) - env.bg_true(:, end));
    max_bg_err_rads = max(max(abs(mekf.final_bg_err(:))), max(bg_err_end_vec));
    mekf_q_norm_err = max(abs(sqrt(sum(mekf.q_hat.^2, 1)) - 1.0));

    mekf_ss_ok  = isfinite(mekf.rms_att_ss_deg)  && (mekf.rms_att_ss_deg  < 1.0);
    mekf_ecl_ok = isfinite(mekf.rms_att_ecl_deg) && (mekf.rms_att_ecl_deg < 2.0);
    mekf_bm_ok  = all(isfinite(bm_err_vec)) && (max_bm_err_uT < 0.5);
    mekf_bg_ok  = all(isfinite(mekf.final_bg_err)) && (max_bg_err_rads < 1e-4);
    mekf_q_ok   = (mekf_q_norm_err < 1e-10) && all(isfinite(mekf.err_att_deg));

    mekf_pass = mekf_ss_ok && mekf_ecl_ok && mekf_bm_ok && ...
                mekf_bg_ok && mekf_q_ok;

    %% 4. FDI & Fault-Tolerant MEKF Verification
    fdi_delays_ok = (numel(fdi.detect_delays_s) == 3) && ...
                    all(isfinite(fdi.detect_delays_s)) && ...
                    all(fdi.detect_delays_s >= 0.0) && ...
                    all(fdi.detect_delays_s < 10.0);
    fdi_tpr_ok    = isfinite(fdi.tpr_pct) && (fdi.tpr_pct > 85.0);
    fdi_fpr_ok    = isfinite(fdi.fpr_pct) && (fdi.fpr_pct < 5.0);
    fdi_ratio_ok  = isfinite(fdi.ft_rms_fault_deg) && ...
                    isfinite(fdi.naive_rms_fault_deg) && ...
                    (fdi.ft_rms_fault_deg < 0.5 * fdi.naive_rms_fault_deg);
    fdi_abs_ok    = isfinite(fdi.ft_rms_fault_deg) && ...
                    (fdi.ft_rms_fault_deg < 2.5);

    fdi_pass = fdi_delays_ok && fdi_tpr_ok && fdi_fpr_ok && ...
               fdi_ratio_ok && fdi_abs_ok;

    %% 5. Closed-Loop Active ADCS Control Verification
    init_rate_deg_s = ctrl.w_norm_deg_s(1);
    max_h_rw_abs    = max(abs(ctrl.h_rw(:)));
    max_m_mtq_abs   = max(abs(ctrl.m_mtq(:)));
    max_T_rw_abs    = max(abs(ctrl.T_rw(:)));
    ctrl_q_norm_err = max(abs(sqrt(sum(ctrl.q.^2, 1)) - 1.0));

    ctrl_init_ok     = init_rate_deg_s > 6.0;
    ctrl_detumble_ok = isfinite(ctrl.detumble_final_rate_deg_s) && ...
                       (ctrl.detumble_final_rate_deg_s < 0.5);
    ctrl_nadir_ok    = isfinite(ctrl.nadir_ss_err_deg) && ...
                       (ctrl.nadir_ss_err_deg < 0.5);
    ctrl_rw_h_ok     = max_h_rw_abs  <= cfg.rw_h_max  * (1.0 + 1e-6);
    ctrl_mtq_m_ok    = max_m_mtq_abs <= cfg.mtq_m_max * (1.0 + 1e-6);
    ctrl_rw_T_ok     = max_T_rw_abs  <= cfg.rw_T_max  * (1.0 + 1e-6);
    ctrl_q_ok        = (ctrl_q_norm_err < 1e-10) && ...
                       all(isfinite(ctrl.pointing_err_deg));

    ctrl_pass = ctrl_init_ok && ctrl_detumble_ok && ctrl_nadir_ok && ...
                ctrl_rw_h_ok && ctrl_mtq_m_ok && ctrl_rw_T_ok && ctrl_q_ok;

    %% Assemble Verification Report Struct
    report.env.eclipse_duration_s = env.eclipse_duration;
    report.env.eclipse_pct        = 100.0 * mean(env.in_eclipse);
    report.env.igrf_min_uT        = igrf_min_uT;
    report.env.igrf_max_uT        = igrf_max_uT;
    report.env.igrf_mag_rmse_uT   = env.igrf_mag_rmse_uT;
    report.env.igrf_ang_mean_deg  = mean(env.igrf_dip_ang_deg);
    report.env.peak_T_gg_Nm       = max(sqrt(sum(env.T_gg.^2, 1)));
    report.env.peak_T_aero_Nm     = max(sqrt(sum(env.T_aero.^2, 1)));
    report.env.peak_T_srp_Nm      = max(sqrt(sum(env.T_srp.^2, 1)));
    report.env.peak_T_res_Nm      = max(sqrt(sum(env.T_res.^2, 1)));
    report.env.peak_T_total_Nm    = max(sqrt(sum(env.T_dist_total.^2, 1)));
    report.env.checks = struct( ...
        'eclipse_ok',    eclipse_ok, ...
        'igrf_finite',   igrf_finite, ...
        'igrf_range_ok', igrf_range_ok, ...
        'dist_finite',   dist_finite, ...
        'sensors_ok',    sensors_ok);
    report.env.passed = env_pass;

    report.static.triad_raw_rms_deg  = st.triad_raw_rms_deg;
    report.static.triad_rms_deg      = st.triad_rms_deg;
    report.static.quest_rms_deg      = st.quest_rms_deg;
    report.static.triad_well_rms_deg = triad_well_rms_deg;
    report.static.quest_well_rms_deg = quest_well_rms_deg;
    report.static.triad_med_deg      = triad_med_deg;
    report.static.quest_med_deg      = quest_med_deg;
    report.static.crlb_all_deg       = crlb_all_deg;
    report.static.min_sb_ang_deg     = min_sb_ang_deg;
    report.static.well_cond_pct      = well_cond_pct;
    report.static.triad_time_s       = st.triad_time_s;
    report.static.quest_time_s       = st.quest_time_s;
    report.static.eclipse_pct        = st.eclipse_pct;
    report.static.checks = struct( ...
        'quest_lt_triad', quest_lt_triad, ...
        'well_lt_5deg',   well_lt_5deg, ...
        'med_lt_5deg',    med_lt_5deg, ...
        'static_ecl_nan', static_ecl_nan, ...
        'static_sun_fin', static_sun_fin);
    report.static.passed = static_pass;

    report.mekf.rms_att_sun_deg  = mekf.rms_att_sun_deg;
    report.mekf.rms_att_ecl_deg  = mekf.rms_att_ecl_deg;
    report.mekf.rms_att_ss_deg   = mekf.rms_att_ss_deg;
    report.mekf.final_bm_hat     = mekf.final_bm_hat(:);
    report.mekf.bm_err_vec_uT    = bm_err_vec;
    report.mekf.max_bm_err_uT    = max_bm_err_uT;
    report.mekf.final_bg_err     = mekf.final_bg_err(:);
    report.mekf.max_bg_err_rads  = max_bg_err_rads;
    report.mekf.q_norm_err       = mekf_q_norm_err;
    report.mekf.checks = struct( ...
        'ss_ok',  mekf_ss_ok, ...
        'ecl_ok', mekf_ecl_ok, ...
        'bm_ok',  mekf_bm_ok, ...
        'bg_ok',  mekf_bg_ok, ...
        'q_ok',   mekf_q_ok);
    report.mekf.passed = mekf_pass;

    report.fdi.detect_delays_s     = fdi.detect_delays_s;
    report.fdi.tpr_pct             = fdi.tpr_pct;
    report.fdi.fpr_pct             = fdi.fpr_pct;
    report.fdi.isolation_acc_pct   = fdi.isolation_acc_pct;
    report.fdi.naive_rms_fault_deg = fdi.naive_rms_fault_deg;
    report.fdi.ft_rms_fault_deg    = fdi.ft_rms_fault_deg;
    report.fdi.naive_max_deg       = fdi.naive_max_deg;
    report.fdi.ft_max_deg          = fdi.ft_max_deg;
    report.fdi.checks = struct( ...
        'delays_ok', fdi_delays_ok, ...
        'tpr_ok',    fdi_tpr_ok, ...
        'fpr_ok',    fdi_fpr_ok, ...
        'ratio_ok',  fdi_ratio_ok, ...
        'abs_ok',    fdi_abs_ok);
    report.fdi.passed = fdi_pass;

    report.ctrl.init_rate_deg_s           = init_rate_deg_s;
    report.ctrl.detumble_final_rate_deg_s = ctrl.detumble_final_rate_deg_s;
    report.ctrl.nadir_settling_time_s     = ctrl.nadir_settling_time_s;
    report.ctrl.nadir_ss_err_deg          = ctrl.nadir_ss_err_deg;
    report.ctrl.max_h_rw_mNms             = max_h_rw_abs * 1e3;
    report.ctrl.max_m_mtq_Am2             = max_m_mtq_abs;
    report.ctrl.max_T_rw_mNm              = max_T_rw_abs * 1e3;
    report.ctrl.q_norm_err                = ctrl_q_norm_err;
    report.ctrl.checks = struct( ...
        'init_ok',     ctrl_init_ok, ...
        'detumble_ok', ctrl_detumble_ok, ...
        'nadir_ok',    ctrl_nadir_ok, ...
        'rw_h_ok',     ctrl_rw_h_ok, ...
        'mtq_m_ok',    ctrl_mtq_m_ok, ...
        'rw_T_ok',     ctrl_rw_T_ok, ...
        'q_ok',        ctrl_q_ok);
    report.ctrl.passed = ctrl_pass;

    report.all_passed = env_pass && static_pass && mekf_pass && ...
                        fdi_pass && ctrl_pass;

    %% Print Engineering Scorecard
    fprintf('\n==========================================================================\n');
    fprintf('  FULL CUBESAT ADCS ENGINEERING SUITE -- VERIFICATION SCORECARD (n = %d)\n', p.n);
    fprintf('==========================================================================\n');

    fprintf('\n[1] SPACE ENVIRONMENT & SENSORS                                 [%s]\n', pass_str(env_pass));
    fprintf('    Eclipse duration       : %7.1f s (%.1f%% of orbit)  [500..3000 s]  %s\n', ...
        env.eclipse_duration, report.env.eclipse_pct, pass_str(eclipse_ok));
    fprintf('    IGRF-13 |B| range      : [%5.2f, %5.2f] uT           [20..60 uT]    %s\n', ...
        igrf_min_uT, igrf_max_uT, pass_str(igrf_finite && igrf_range_ok));
    fprintf('    IGRF vs Dipole diff    : RMSE = %.2f uT, mean angle = %.2f deg\n', ...
        env.igrf_mag_rmse_uT, report.env.igrf_ang_mean_deg);
    fprintf('    Peak disturbances      : Total=%.2e (GG=%.2e, Aero=%.2e, SRP=%.2e, Res=%.2e) N*m  %s\n', ...
        report.env.peak_T_total_Nm, report.env.peak_T_gg_Nm, report.env.peak_T_aero_Nm, ...
        report.env.peak_T_srp_Nm, report.env.peak_T_res_Nm, pass_str(dist_finite));

    fprintf('\n[2] STATIC ATTITUDE ESTIMATORS (TRIAD / QUEST)                  [%s]\n', pass_str(static_pass));
    fprintf('    TRIAD (raw biased) RMS : %6.3f deg  (all sunlit)\n', st.triad_raw_rms_deg);
    fprintf('    All sunlit (CRLB %.2f): TRIAD = %5.3f deg, QUEST = %5.3f deg [Q < T]  %s\n', ...
        crlb_all_deg, st.triad_rms_deg, st.quest_rms_deg, pass_str(st.quest_rms_deg < st.triad_rms_deg));
    fprintf('    Well-cond (>=20d, %.1f%%): TRIAD = %5.3f deg, QUEST = %5.3f deg [< 5.0] %s\n', ...
        well_cond_pct, triad_well_rms_deg, quest_well_rms_deg, pass_str(well_lt_5deg && quest_lt_triad));
    fprintf('    Sunlit median error    : TRIAD = %5.3f deg, QUEST = %5.3f deg [< 5.0] %s\n', ...
        triad_med_deg, quest_med_deg, pass_str(med_lt_5deg));
    fprintf('    Min Sun-B angle GDOP   : %5.2f deg | Sunlit finite=%d, Eclipse NaN=%d  %s\n', ...
        min_sb_ang_deg, static_sun_fin, static_ecl_nan, pass_str(static_sun_fin && static_ecl_nan));

    fprintf('\n[3] 9-STATE MULTIPLICATIVE EKF (MEKF)                           [%s]\n', pass_str(mekf_pass));
    fprintf('    Steady-state RMS (>=600s): %5.3f deg (sunlit=%.3f deg) [< 1.0 deg]  %s\n', ...
        mekf.rms_att_ss_deg, mekf.rms_att_sun_deg, pass_str(mekf_ss_ok));
    fprintf('    Eclipse RMS              : %5.3f deg                   [< 2.0 deg]  %s\n', ...
        mekf.rms_att_ecl_deg, pass_str(mekf_ecl_ok));
    fprintf('    Final mag bias bm_hat    : [%.3f, %.3f, %.3f] uT (max err %.3f < 0.5)  %s\n', ...
        mekf.final_bm_hat(1), mekf.final_bm_hat(2), mekf.final_bm_hat(3), ...
        max_bm_err_uT, pass_str(mekf_bm_ok));
    fprintf('    Final gyro bias max err  : %.2e rad/s                  [< 1.0e-4]   %s\n', ...
        max_bg_err_rads, pass_str(mekf_bg_ok));
    fprintf('    Quaternion norm err      : %.2e                        [< 1.0e-10]  %s\n', ...
        mekf_q_norm_err, pass_str(mekf_q_ok));

    fprintf('\n[4] FAULT DETECTION, ISOLATION & FAULT-TOLERANT MEKF (FDI)      [%s]\n', pass_str(fdi_pass));
    fprintf('    Detection delays (F1,2,3): [%.2f, %.2f, %.2f] s        [< 10.0 s]   %s\n', ...
        fdi.detect_delays_s(1), fdi.detect_delays_s(2), fdi.detect_delays_s(3), ...
        pass_str(fdi_delays_ok));
    fprintf('    TPR / FPR / Isolation    : %.2f%% (>85%%) / %.2f%% (<5%%) / %.2f%%     %s\n', ...
        fdi.tpr_pct, fdi.fpr_pct, fdi.isolation_acc_pct, pass_str(fdi_tpr_ok && fdi_fpr_ok));
    fprintf('    Fault-window RMS (Naive) : %6.3f deg  (max = %.2f deg)\n', ...
        fdi.naive_rms_fault_deg, fdi.naive_max_deg);
    fprintf('    Fault-window RMS (FDI)   : %6.3f deg  (max = %.2f deg) [<0.5x & <2.5] %s\n', ...
        fdi.ft_rms_fault_deg, fdi.ft_max_deg, pass_str(fdi_ratio_ok && fdi_abs_ok));

    fprintf('\n[5] CLOSED-LOOP ACTIVE CONTROL (B-DOT + RW/MTQ NADIR)           [%s]\n', pass_str(ctrl_pass));
    fprintf('    Phase A initial rate     : %6.3f deg/s                 [> 6.0 deg/s] %s\n', ...
        init_rate_deg_s, pass_str(ctrl_init_ok));
    fprintf('    Phase A final rate       : %6.3f deg/s                 [< 0.5 deg/s] %s\n', ...
        ctrl.detumble_final_rate_deg_s, pass_str(ctrl_detumble_ok));
    fprintf('    Phase B nadir SS error   : %6.4f deg (settle=%.1f s)   [< 0.5 deg]   %s\n', ...
        ctrl.nadir_ss_err_deg, ctrl.nadir_settling_time_s, pass_str(ctrl_nadir_ok));
    fprintf('    Peak RW momentum |h_rw|  : %6.3f mN*m*s                [<= %.1f]     %s\n', ...
        report.ctrl.max_h_rw_mNms, cfg.rw_h_max * 1e3, pass_str(ctrl_rw_h_ok));
    fprintf('    Peak MTQ dipole  |m_mtq| : %6.4f A*m^2                 [<= %.2f]     %s\n', ...
        report.ctrl.max_m_mtq_Am2, cfg.mtq_m_max, pass_str(ctrl_mtq_m_ok));
    fprintf('    Peak RW torque   |T_rw|  : %6.4f mN*m                  [<= %.1f]     %s\n', ...
        report.ctrl.max_T_rw_mNm, cfg.rw_T_max * 1e3, pass_str(ctrl_rw_T_ok));

    fprintf('\n--------------------------------------------------------------------------\n');
    if report.all_passed
        fprintf('  OVERALL ADCS SUITE VERIFICATION STATUS: PASS (ALL CRITERIA SATISFIED)\n');
    else
        fprintf('  OVERALL ADCS SUITE VERIFICATION STATUS: FAIL (SEE FAILED CHECKS ABOVE)\n');
    end
    fprintf('==========================================================================\n\n');
end

function s = pass_str(ok)
    if ok
        s = 'PASS';
    else
        s = 'FAIL';
    end
end
