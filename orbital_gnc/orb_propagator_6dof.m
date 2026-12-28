function sim = orb_propagator_6dof(ocfg, mission)
% ORB_PROPAGATOR_6DOF High-fidelity coupled 6-DoF ECI Cowell RK4 orbital &
% attitude propagator with dual propulsion (Chemical / Electric Ion),
% J2/J3/J4 zonal harmonics, co-rotating atmospheric drag, eclipse-gated
% SRP, variable mass/inertia, thruster CG-offset torque, <2 deg ADCS
% burn-alignment gate, and 3-axis RW + MTQ momentum dumping.
%
% Supported mission.mode values:
%   'hohmann'         - 2-burn finite-thrust Hohmann transfer (512 -> 650 km)
%   'deorbit'         - Retrograde burn until Pe < target_pe_km, then coast
%                       into atmospheric re-entry (< 120 km)
%   'plane_change'    - Ascending-node orbit-normal burn for delta-i (+1 deg)
%   'coast_j2'        - Pure perturbed coast (J2/J3/J4 + drag + SRP + ADCS)
%   'electric_spiral' - Continuous tangential low-thrust Ion spiral
%   'station_keeping' - Closed-loop Ion drag-makeup deadband controller
%
% GNC Mode Codes (sim.gnc_mode):
%   0 = COAST / NADIR_HOLD
%   1 = SLEW_TO_BURN  (burn requested, align_err_deg > burn_align_tol_deg -> throttle=0)
%   2 = BURN_ACTIVE   (burn requested, align_err_deg <= burn_align_tol_deg -> throttle=1)
%   3 = COMPLETE / NADIR_RESUME
%   4 = REENTRY       (alt_km < reentry_alt_km)
%   5 = FUEL_EMPTY

    %% 1. Extract Mission & Propulsion Parameters
    dt        = get_opt(mission, 'dt', 0.1);
    t_max     = get_opt(mission, 't_max', 5400.0);
    log_dt    = get_opt(mission, 'log_dt', max(dt, 1.0));
    mode_str  = lower(strtrim(char(get_opt(mission, 'mode', 'coast_j2'))));
    prop_type = lower(strtrim(char(get_opt(mission, 'prop_type', ocfg.prop_type))));

    if strcmp(prop_type, 'electric')
        F_max = ocfg.elec_thrust_N;
        Isp   = ocfg.elec_isp_s;
    else
        F_max = ocfg.chem_thrust_N;
        Isp   = ocfg.chem_isp_s;
        prop_type = 'chemical';
    end

    use_j234     = logical(get_opt(mission, 'j2_j3_j4_enabled', ocfg.j2_j3_j4_enabled));
    use_drag     = logical(get_opt(mission, 'drag_enabled', true));
    use_srp      = logical(get_opt(mission, 'srp_enabled', true));
    use_bbq_roll = logical(get_opt(mission, 'bbq_roll_enabled', F_max >= ocfg.chem_roll_F_thresh));
    stop_on_reentry_min_km = get_opt(mission, 'stop_alt_km', 80.0);

    % Pack physical constants for fast inner RK4 kernel
    phys.mu             = ocfg.mu;
    phys.R_E            = ocfg.R_E;
    phys.g0             = ocfg.g0;
    phys.we             = ocfg.we;
    phys.J2             = ocfg.J2;
    phys.J3             = ocfg.J3;
    phys.J4             = ocfg.J4;
    phys.use_j234       = use_j234;
    phys.use_drag       = use_drag;
    phys.use_srp        = use_srp;
    phys.Me             = ocfg.Me;
    phys.eps_rad        = ocfg.eps_rad;
    phys.gmst0_rad      = ocfg.gmst0_rad;
    phys.sun_eci        = ocfg.sun_eci(:);
    phys.P_sun          = ocfg.P_sun;
    phys.sat_area       = ocfg.sat_area;
    phys.r_cp           = ocfg.r_cp(:);
    phys.C_D            = ocfg.C_D;
    phys.q_refl         = ocfg.q_refl;
    phys.m_residual     = ocfg.m_residual(:);
    phys.m_dry          = ocfg.m_dry_kg;
    phys.m_prop0        = ocfg.m_prop0_kg;
    phys.J_dry_vec      = ocfg.J_dry_vec(:);
    phys.J_prop_vec     = ocfg.J_prop_vec(:);
    phys.u_thr_b        = ocfg.u_thr_b(:);
    phys.r_thr_offset   = ocfg.r_thr_offset_m(:);
    phys.F_max          = F_max;
    phys.Isp            = Isp;
    phys.align_tol_deg  = ocfg.burn_align_tol_deg;
    phys.mtq_m_max      = ocfg.mtq_m_max;
    phys.rw_T_max       = ocfg.rw_T_max;
    phys.rw_h_max       = ocfg.rw_h_max;
    phys.pd_kp          = ocfg.pd_kp;
    phys.pd_kd          = ocfg.pd_kd;
    phys.burn_kp        = ocfg.burn_kp;
    phys.burn_kd        = ocfg.burn_kd;
    phys.dump_gain      = ocfg.dump_gain;
    phys.slew_w_max     = ocfg.slew_w_max_rad_s;
    phys.burn_roll_rate = ocfg.burn_roll_rate_rad;
    phys.chem_F_thresh  = ocfg.chem_roll_F_thresh;
    phys.use_bbq_roll   = use_bbq_roll;
    phys.reentry_alt_km = ocfg.reentry_alt_km;

    %% 2. Initialize 6-DoF State (r, v, m_prop, q, w_bi, h_rw)
    alt0_km  = get_opt(mission, 'alt0_km', ocfg.alt0_km);
    inc0_deg = get_opt(mission, 'inc0_deg', ocfg.inc0_deg);
    raan0_deg = get_opt(mission, 'raan0_deg', ocfg.raan0_deg);
    u0_deg   = get_opt(mission, 'u0_deg', 0.0);
    ecc0     = get_opt(mission, 'ecc0', 0.0);

    [r_k, v_k] = kepler_to_rv(phys.R_E + alt0_km * 1000.0, ecc0, ...
        deg2rad(inc0_deg), deg2rad(raan0_deg), 0.0, deg2rad(u0_deg), phys.mu);

    m_prop_k = ocfg.m_prop0_kg;

    eul0_deg = get_opt(mission, 'init_euler_deg', [0.0; 0.0; 0.0]);
    eul0_rad = deg2rad(eul0_deg(:));
    q_k = euler_zyx_to_quat(eul0_rad(1), eul0_rad(2), eul0_rad(3));
    q_k = q_k / norm(q_k);

    % Initialize inertial angular rate matching orbital pitch rate (or custom)
    A0 = quat_to_dcm(q_k);
    h0_norm = norm(cross3(r_k, v_k));
    w_orb0  = h0_norm / (dot(r_k, r_k));
    w_bo0_deg_s = get_opt(mission, 'init_w_bo_deg_s', [0.0; 0.0; 0.0]);
    w_k = deg2rad(w_bo0_deg_s(:)) - w_orb0 * A0(:, 2);
    h_k = [0.0; 0.0; 0.0];

    dv_used_k   = 0.0;
    roll_phase  = 0.0;

    %% 3. Initialize Autonomous GNC State Machine Parameters
    kep0 = rv_to_kepler(r_k, v_k, phys.mu, phys.R_E, phys.J2, phys.use_j234);

    gnc.mode_str         = mode_str;
    gnc.subphase         = 1;
    gnc.burn_req         = false;
    gnc.u_burn_orb       = [1.0; 0.0; 0.0];
    gnc.state_code       = 0;
    gnc.target_alt_km    = get_opt(mission, 'target_alt_km', alt0_km + 138.0);
    gnc.target_pe_km     = get_opt(mission, 'target_pe_km', 105.0);
    gnc.target_inc_deg   = get_opt(mission, 'target_inc_deg', inc0_deg + 1.0);
    gnc.sk_target_alt_km = get_opt(mission, 'sk_target_alt_km', kep0.h_energy_km);
    gnc.sk_deadband_km   = get_opt(mission, 'sk_deadband_km', 0.02);
    gnc.sk_firing        = false;
    gnc.post_burn_coast  = get_opt(mission, 'post_burn_coast_s', 900.0);
    gnc.t_complete       = Inf;
    gnc.reentry_detected = false;
    gnc.t_reentry        = NaN;
    gnc.burn1_t_start    = NaN;
    gnc.burn1_t_end      = NaN;
    gnc.burn2_t_start    = NaN;
    gnc.burn2_t_end      = NaN;
    gnc.prev_rdotv       = dot(r_k, v_k);
    gnc.burn_started_any = false;
    gnc.t_burn1_cutoff   = NaN;
    gnc.h_apo_target_tol = 0.15;
    gnc.h_peri_target_tol = 0.25;
    gnc.plane_node_half_deg = get_opt(mission, 'plane_node_half_deg', 14.0);
    gnc.burn_total_time_s = 0.0;

    %% 4. Preallocate Telemetry Arrays at Logging Stride
    n_steps    = max(1, round(t_max / dt));
    log_stride = max(1, round(log_dt / dt));
    max_logs   = floor(n_steps / log_stride) + 2;

    t_log          = zeros(1, max_logs);
    r_eci_log      = zeros(3, max_logs);
    v_eci_log      = zeros(3, max_logs);
    alt_km_log     = zeros(1, max_logs);
    h_energy_log   = zeros(1, max_logs);
    sma_km_log     = zeros(1, max_logs);
    ecc_log        = zeros(1, max_logs);
    inc_deg_log    = zeros(1, max_logs);
    raan_deg_log   = zeros(1, max_logs);
    argp_deg_log   = zeros(1, max_logs);
    nu_deg_log     = zeros(1, max_logs);
    u_deg_log      = zeros(1, max_logs);
    h_apo_km_log   = zeros(1, max_logs);
    h_peri_km_log  = zeros(1, max_logs);
    m_total_log    = zeros(1, max_logs);
    m_prop_log     = zeros(1, max_logs);
    dv_used_log    = zeros(1, max_logs);
    throttle_log   = zeros(1, max_logs);
    thrust_N_log   = zeros(1, max_logs);
    gnc_mode_log   = zeros(1, max_logs);
    align_err_log  = zeros(1, max_logs);
    att_err_log    = zeros(1, max_logs);
    q_log          = zeros(4, max_logs);
    w_bi_log       = zeros(3, max_logs);
    h_rw_log       = zeros(3, max_logs);
    T_rw_log       = zeros(3, max_logs);
    T_mtq_log      = zeros(3, max_logs);
    T_thr_log      = zeros(3, max_logs);
    a_drag_log     = zeros(1, max_logs);
    rho_atm_log    = zeros(1, max_logs);
    in_ecl_log     = false(1, max_logs);

    % Track exact step-level maxima (even between logging strides)
    max_h_rw_axis_mNms      = 0.0;
    max_h_rw_burn_axis_mNms = 0.0;
    max_T_rw_axis_mNm       = 0.0;
    max_T_thr_norm_mNm = 0.0;
    max_align_burn_deg = 0.0;
    burn_gate_violations = 0;
    min_alt_km_seen    = alt0_km;
    max_drag_acc_seen  = 0.0;

    log_idx  = 0;
    half_dt  = 0.5 * dt;
    sixth_dt = dt / 6.0;
    rw_h_max = phys.rw_h_max;
    n_done   = 0;

    %% 5. Coupled 6-DoF RK4 Integration Loop
    for k = 0:n_steps
        t_now = k * dt;

        % Evaluate osculating Keplerian elements & update GNC state machine
        kep = rv_to_kepler(r_k, v_k, phys.mu, phys.R_E, phys.J2, phys.use_j234);
        [gnc, cmd] = update_gnc_guidance(gnc, kep, r_k, v_k, m_prop_k, t_now);

        % Stage 1 evaluation (provides exact telemetry at t_now)
        [k1, tel] = eval_6dof_rhs(t_now, r_k, v_k, m_prop_k, q_k, w_k, h_k, ...
            cmd, roll_phase, phys);

        % Track exact peak telemetry at every physics step
        step_h_rw_mNms = max(abs(h_k)) * 1e3;
        if step_h_rw_mNms > max_h_rw_axis_mNms
            max_h_rw_axis_mNms = step_h_rw_mNms;
        end
        step_T_rw_mNm = max(abs(tel.T_rw)) * 1e3;
        if step_T_rw_mNm > max_T_rw_axis_mNm
            max_T_rw_axis_mNm = step_T_rw_mNm;
        end
        step_T_thr_mNm = norm(tel.T_thr_b) * 1e3;
        if step_T_thr_mNm > max_T_thr_norm_mNm
            max_T_thr_norm_mNm = step_T_thr_mNm;
        end
        if kep.alt_km < min_alt_km_seen
            min_alt_km_seen = kep.alt_km;
        end
        if tel.a_drag_norm > max_drag_acc_seen
            max_drag_acc_seen = tel.a_drag_norm;
        end
        if tel.throttle > 0.5
            gnc.burn_total_time_s = gnc.burn_total_time_s + dt;
            if step_h_rw_mNms > max_h_rw_burn_axis_mNms
                max_h_rw_burn_axis_mNms = step_h_rw_mNms;
            end
            if tel.align_err_deg > max_align_burn_deg
                max_align_burn_deg = tel.align_err_deg;
            end
            if tel.align_err_deg > phys.align_tol_deg + 1e-6
                burn_gate_violations = burn_gate_violations + 1;
            end
            % Record burn start/end timestamps
            if gnc.subphase == 1 && isnan(gnc.burn1_t_start)
                gnc.burn1_t_start = t_now;
            elseif gnc.subphase == 3 && isnan(gnc.burn2_t_start)
                gnc.burn2_t_start = t_now;
            end
            gnc.burn_started_any = true;
        end

        % Re-entry interface detection
        if ~gnc.reentry_detected && kep.alt_km < phys.reentry_alt_km
            gnc.reentry_detected = true;
            gnc.t_reentry = t_now;
        end

        % Resolve live GNC mode code for logging
        if gnc.reentry_detected
            live_mode = 4;
        elseif m_prop_k <= 1e-7 && cmd.burn_req
            live_mode = 5;
        elseif cmd.burn_req
            if tel.throttle > 0.5
                live_mode = 2; % BURN_ACTIVE
            else
                live_mode = 1; % SLEW_TO_BURN
            end
        elseif isfinite(gnc.t_complete)
            live_mode = 3; % COMPLETE / NADIR_RESUME
        else
            live_mode = 0; % COAST
        end

        % Log sample at stride, first/last step, or mode transition
        should_log = (mod(k, log_stride) == 0) || (k == n_steps) || ...
                     (kep.alt_km <= stop_on_reentry_min_km) || ...
                     (isfinite(gnc.t_complete) && (t_now >= gnc.t_complete + gnc.post_burn_coast));
        if should_log && log_idx < max_logs
            log_idx = log_idx + 1;
            t_log(log_idx)         = t_now;
            r_eci_log(:, log_idx)  = r_k;
            v_eci_log(:, log_idx)  = v_k;
            alt_km_log(log_idx)    = kep.alt_km;
            h_energy_log(log_idx)  = kep.h_energy_km;
            sma_km_log(log_idx)    = kep.a_km;
            ecc_log(log_idx)       = kep.e;
            inc_deg_log(log_idx)   = kep.inc_deg;
            raan_deg_log(log_idx)  = kep.raan_deg;
            argp_deg_log(log_idx)  = kep.argp_deg;
            nu_deg_log(log_idx)    = kep.nu_deg;
            u_deg_log(log_idx)     = kep.u_deg;
            h_apo_km_log(log_idx)  = kep.h_apo_km;
            h_peri_km_log(log_idx) = kep.h_peri_km;
            m_total_log(log_idx)   = phys.m_dry + m_prop_k;
            m_prop_log(log_idx)    = m_prop_k;
            dv_used_log(log_idx)   = dv_used_k;
            throttle_log(log_idx)  = tel.throttle;
            thrust_N_log(log_idx)  = tel.F_N;
            gnc_mode_log(log_idx)  = live_mode;
            align_err_log(log_idx) = tel.align_err_deg;
            att_err_log(log_idx)   = tel.att_err_deg;
            q_log(:, log_idx)      = q_k;
            w_bi_log(:, log_idx)   = w_k;
            h_rw_log(:, log_idx)   = h_k;
            T_rw_log(:, log_idx)   = tel.T_rw;
            T_mtq_log(:, log_idx)  = tel.T_mtq;
            T_thr_log(:, log_idx)  = tel.T_thr_b;
            a_drag_log(log_idx)    = tel.a_drag_norm;
            rho_atm_log(log_idx)   = tel.rho_atm;
            in_ecl_log(log_idx)    = tel.in_eclipse;
        end

        n_done = k;

        % Early termination on deep atmospheric re-entry or completed post-burn coast
        if k == n_steps || kep.alt_km <= stop_on_reentry_min_km || ...
                (isfinite(gnc.t_complete) && (t_now >= gnc.t_complete + gnc.post_burn_coast))
            break;
        end

        % Determine roll angular rate for thrust-axis BBQ roll stabilization:
        % Engage smoothly once thrust axis is within 5 deg (pre-ignition spin-up)
        % and keep roll_phase continuous throughout the burn without resetting mid-burn!
        if cmd.burn_req && phys.use_bbq_roll && (tel.align_err_deg <= 5.0 || tel.throttle > 0.5)
            w_roll_cmd = phys.burn_roll_rate;
        else
            w_roll_cmd = 0.0;
        end
        cmd.w_roll_cmd = w_roll_cmd;
        % Re-evaluate Stage 1 with locked w_roll_cmd when BBQ roll is active
        if w_roll_cmd > 0.0
            k1 = eval_6dof_rhs(t_now, r_k, v_k, m_prop_k, q_k, w_k, h_k, ...
                cmd, roll_phase, phys);
        end

        % RK4 Stage 2 (midpoint)
        r2  = r_k + half_dt * k1.dr;
        v2  = v_k + half_dt * k1.dv;
        m2  = max(0.0, m_prop_k + half_dt * k1.dm);
        q2  = q_k + half_dt * k1.dq;
        w2  = w_k + half_dt * k1.dw;
        h2  = max(-rw_h_max, min(rw_h_max, h_k + half_dt * k1.dh));
        rp2 = roll_phase + half_dt * w_roll_cmd;
        k2  = eval_6dof_rhs(t_now + half_dt, r2, v2, m2, q2, w2, h2, cmd, rp2, phys);

        % RK4 Stage 3 (midpoint)
        r3  = r_k + half_dt * k2.dr;
        v3  = v_k + half_dt * k2.dv;
        m3  = max(0.0, m_prop_k + half_dt * k2.dm);
        q3  = q_k + half_dt * k2.dq;
        w3  = w_k + half_dt * k2.dw;
        h3  = max(-rw_h_max, min(rw_h_max, h_k + half_dt * k2.dh));
        k3  = eval_6dof_rhs(t_now + half_dt, r3, v3, m3, q3, w3, h3, cmd, rp2, phys);

        % RK4 Stage 4 (endpoint)
        r4  = r_k + dt * k3.dr;
        v4  = v_k + dt * k3.dv;
        m4  = max(0.0, m_prop_k + dt * k3.dm);
        q4  = q_k + dt * k3.dq;
        w4  = w_k + dt * k3.dw;
        h4  = max(-rw_h_max, min(rw_h_max, h_k + dt * k3.dh));
        rp4 = roll_phase + dt * w_roll_cmd;
        k4  = eval_6dof_rhs(t_now + dt, r4, v4, m4, q4, w4, h4, cmd, rp4, phys);

        % RK4 State Update
        r_k      = r_k + sixth_dt * (k1.dr + 2.0*k2.dr + 2.0*k3.dr + k4.dr);
        v_k      = v_k + sixth_dt * (k1.dv + 2.0*k2.dv + 2.0*k3.dv + k4.dv);
        m_prop_k = max(0.0, m_prop_k + sixth_dt * (k1.dm + 2.0*k2.dm + 2.0*k3.dm + k4.dm));
        q_k      = q_k + sixth_dt * (k1.dq + 2.0*k2.dq + 2.0*k3.dq + k4.dq);
        q_k      = q_k / sqrt(q_k(1)^2 + q_k(2)^2 + q_k(3)^2 + q_k(4)^2);
        w_k      = w_k + sixth_dt * (k1.dw + 2.0*k2.dw + 2.0*k3.dw + k4.dw);
        h_k      = max(-rw_h_max, min(rw_h_max, h_k + sixth_dt * (k1.dh + 2.0*k2.dh + 2.0*k3.dh + k4.dh)));
        dv_used_k = dv_used_k + sixth_dt * (k1.ddv + 2.0*k2.ddv + 2.0*k3.ddv + k4.ddv);
        if w_roll_cmd > 0.0
            roll_phase = mod(roll_phase + dt * w_roll_cmd, 2.0 * pi);
        elseif ~cmd.burn_req
            roll_phase = 0.0;
        end
    end

    %% 6. Trim Logged Arrays & Pack Structured Telemetry
    idx = 1:log_idx;
    sim = struct();
    sim.mode          = mode_str;
    sim.prop_type     = prop_type;
    sim.dt            = dt;
    sim.n_steps       = n_done;
    sim.t             = t_log(idx);
    sim.r_eci         = r_eci_log(:, idx);
    sim.v_eci         = v_eci_log(:, idx);
    sim.alt_km        = alt_km_log(idx);
    sim.h_energy_km   = h_energy_log(idx);
    sim.sma_km        = sma_km_log(idx);
    sim.ecc           = ecc_log(idx);
    sim.inc_deg       = inc_deg_log(idx);
    sim.raan_deg      = raan_deg_log(idx);
    sim.argp_deg      = argp_deg_log(idx);
    sim.nu_deg        = nu_deg_log(idx);
    sim.u_deg         = u_deg_log(idx);
    sim.h_apo_km      = h_apo_km_log(idx);
    sim.h_peri_km     = h_peri_km_log(idx);
    sim.m_total_kg    = m_total_log(idx);
    sim.m_prop_kg     = m_prop_log(idx);
    sim.dv_used_m_s   = dv_used_log(idx);
    sim.throttle      = throttle_log(idx);
    sim.thrust_N      = thrust_N_log(idx);
    sim.gnc_mode      = gnc_mode_log(idx);
    sim.align_err_deg = align_err_log(idx);
    sim.att_err_deg   = att_err_log(idx);
    sim.q             = q_log(:, idx);
    sim.w_bi          = w_bi_log(:, idx);
    sim.h_rw          = h_rw_log(:, idx);
    sim.T_rw          = T_rw_log(:, idx);
    sim.T_mtq         = T_mtq_log(:, idx);
    sim.T_thr_b       = T_thr_log(:, idx);
    sim.a_drag_m_s2   = a_drag_log(idx);
    sim.rho_atm       = rho_atm_log(idx);
    sim.in_eclipse    = in_ecl_log(idx);

    % Exact summary metrics
    m0 = phys.m_dry + phys.m_prop0;
    m_prop_used = phys.m_prop0 - m_prop_k;
    sim.m0_kg                 = m0;
    sim.m_prop_used_kg        = m_prop_used;
    sim.dv_total_m_s          = dv_used_k;
    sim.m_prop_tsiolkovsky_kg = m0 * (1.0 - exp(-dv_used_k / (Isp * phys.g0)));
    if sim.m_prop_tsiolkovsky_kg > 1e-12
        sim.tsiolkovsky_err_pct = 100.0 * abs(m_prop_used - sim.m_prop_tsiolkovsky_kg) / ...
            sim.m_prop_tsiolkovsky_kg;
    else
        sim.tsiolkovsky_err_pct = 0.0;
    end
    sim.burn_time_s           = gnc.burn_total_time_s;
    sim.burn1_t_start         = gnc.burn1_t_start;
    sim.burn1_t_end           = gnc.burn1_t_end;
    sim.burn2_t_start         = gnc.burn2_t_start;
    sim.burn2_t_end           = gnc.burn2_t_end;
    sim.reentry_detected      = gnc.reentry_detected;
    sim.t_reentry_s           = gnc.t_reentry;
    sim.min_alt_km            = min_alt_km_seen;
    sim.max_drag_m_s2         = max_drag_acc_seen;
    sim.max_h_rw_mNms         = max_h_rw_axis_mNms;
    sim.max_h_rw_burn_mNms    = max_h_rw_burn_axis_mNms;
    sim.rw_h_limit_mNms       = phys.rw_h_max * 1e3;
    sim.rw_non_saturated      = (max_h_rw_burn_axis_mNms < 0.98 * sim.rw_h_limit_mNms);
    sim.max_T_rw_mNm          = max_T_rw_axis_mNm;
    sim.max_T_thr_mNm         = max_T_thr_norm_mNm;
    sim.max_align_burn_deg    = max_align_burn_deg;
    sim.burn_gate_violations  = burn_gate_violations;
    sim.final_kep             = rv_to_kepler(r_k, v_k, phys.mu, phys.R_E, phys.J2, phys.use_j234);
end

%% ========================================================================
%  AUTONOMOUS ORBITAL GNC STATE MACHINE
%  ========================================================================
function [gnc, cmd] = update_gnc_guidance(gnc, kep, r_k, v_k, m_prop, t_now)
    cmd.burn_req   = false;
    cmd.u_burn_orb = [1.0; 0.0; 0.0];
    cmd.w_roll_cmd = 0.0;

    rdotv = dot(r_k, v_k);

    switch gnc.mode_str
        case 'hohmann'
            % Subphase 1: Prograde Burn 1 until apogee reaches target_alt_km
            % Subphase 2: Coast to Apogee (nu ~ 180 deg, r.v crosses + -> -)
            % Subphase 3: Prograde Burn 2 at Apogee to circularize at target_alt_km
            % Subphase 4: Complete -> Nadir resume & coast
            if gnc.subphase == 1
                h_apo_mean_km = kep.h_energy_km + kep.a_km * kep.e;
                if h_apo_mean_km >= gnc.target_alt_km - 1.4
                    gnc.subphase = 2;
                    gnc.burn1_t_end = t_now;
                    gnc.t_burn1_cutoff = t_now;
                else
                    cmd.burn_req   = (m_prop > 1e-6);
                    cmd.u_burn_orb = [1.0; 0.0; 0.0]; % Prograde
                end
            elseif gnc.subphase == 2
                % Coast to apogee; start Burn 2 ~3.5 deg (~55 s) before apogee
                % so the ~100 s finite burn straddles exact apogee symmetrically
                past_burn1  = (t_now - gnc.t_burn1_cutoff) > 1500.0;
                near_apo_nu = abs(kep.nu_deg - 180.0) <= 3.5;
                apo_cross   = (gnc.prev_rdotv > 0.0 && rdotv <= 0.0);
                if past_burn1 && (near_apo_nu || apo_cross)
                    gnc.subphase = 3;
                end
            elseif gnc.subphase == 3
                if kep.h_energy_km >= gnc.target_alt_km - 1.4
                    gnc.subphase   = 4;
                    gnc.burn2_t_end = t_now;
                    gnc.t_complete = t_now;
                else
                    cmd.burn_req   = (m_prop > 1e-6);
                    cmd.u_burn_orb = [1.0; 0.0; 0.0]; % Prograde at Apogee
                end
            end

        case 'deorbit'
            % Subphase 1: Slew to Retrograde (-X_o) & burn until Pe <= target_pe_km
            % Subphase 2: Return to Nadir & coast through atmospheric re-entry
            if gnc.subphase == 1
                if kep.h_peri_km <= gnc.target_pe_km
                    gnc.subphase    = 2;
                    gnc.burn1_t_end = t_now;
                else
                    cmd.burn_req   = (m_prop > 1e-6);
                    cmd.u_burn_orb = [-1.0; 0.0; 0.0]; % Retrograde
                end
            end

        case 'plane_change'
            % Ascending node burn along +h_hat (= -Y_o in LVLH) to increase i
            % Wrap u_deg to [-180, 180)
            u_wrap = mod(kep.u_deg + 180.0, 360.0) - 180.0;
            if gnc.subphase == 1
                if kep.inc_deg >= gnc.target_inc_deg
                    gnc.subphase    = 2;
                    gnc.burn1_t_end = t_now;
                    gnc.t_complete  = t_now;
                elseif abs(u_wrap) <= gnc.plane_node_half_deg
                    cmd.burn_req   = (m_prop > 1e-6);
                    cmd.u_burn_orb = [0.0; -1.0; 0.0]; % +h_hat (Orbit Normal)
                end
            end

        case 'electric_spiral'
            % Continuous tangential prograde low-thrust Ion spiral
            cmd.burn_req   = (m_prop > 1e-6);
            cmd.u_burn_orb = [1.0; 0.0; 0.0];

        case 'station_keeping'
            % Closed-loop Ion drag-makeup using J2-compensated mean energy altitude
            if ~gnc.sk_firing && (kep.h_energy_km < gnc.sk_target_alt_km - gnc.sk_deadband_km)
                gnc.sk_firing = true;
            elseif gnc.sk_firing && (kep.h_energy_km >= gnc.sk_target_alt_km + gnc.sk_deadband_km)
                gnc.sk_firing = false;
            end
            if gnc.sk_firing && (m_prop > 1e-6)
                cmd.burn_req   = true;
                cmd.u_burn_orb = [1.0; 0.0; 0.0];
            end

        otherwise
            % 'coast_j2': pure perturbed propagation with Nadir ADCS
    end

    gnc.prev_rdotv = rdotv;
end

%% ========================================================================
%  COUPLED 6-DoF EOM EVALUATION KERNEL (ECI Cowell + Attitude + RW/MTQ)
%  ========================================================================
function [deriv, tel] = eval_6dof_rhs(t, r, v, m_prop, q, w_bi, h_rw, cmd, roll_phase, phys)
    % Normalize quaternion for exact DCM orthogonality
    inv_qn = 1.0 / sqrt(q(1)^2 + q(2)^2 + q(3)^2 + q(4)^2);
    q1 = q(1) * inv_qn;
    q2 = q(2) * inv_qn;
    q3 = q(3) * inv_qn;
    q4 = q(4) * inv_qn;

    % Passive Orbit -> Body DCM A(q)
    a11 = q1*q1 + q2*q2 - q3*q3 - q4*q4;
    a12 = 2.0 * (q2*q3 + q1*q4);
    a13 = 2.0 * (q2*q4 - q1*q3);
    a21 = 2.0 * (q2*q3 - q1*q4);
    a22 = q1*q1 - q2*q2 + q3*q3 - q4*q4;
    a23 = 2.0 * (q3*q4 + q1*q2);
    a31 = 2.0 * (q2*q4 + q1*q3);
    a32 = 2.0 * (q3*q4 - q1*q2);
    a33 = q1*q1 - q2*q2 - q3*q3 + q4*q4;
    A   = [a11, a12, a13; a21, a22, a23; a31, a32, a33];

    % Instantaneous LVLH Orbit Frame from (r, v)
    r2     = r(1)^2 + r(2)^2 + r(3)^2;
    r_norm = sqrt(r2);
    o_z    = -r / r_norm;
    h_vec  = cross3(r, v);
    h_norm = sqrt(h_vec(1)^2 + h_vec(2)^2 + h_vec(3)^2);
    o_y    = -h_vec / h_norm;
    o_x    = cross3(o_y, o_z);
    R_o2i  = [o_x, o_y, o_z];

    % Live orbital pitch rate & body-to-orbit angular rate
    w_orb = h_norm / r2;
    w_bo  = [w_bi(1) + w_orb * a12; ...
             w_bi(2) + w_orb * a22; ...
             w_bi(3) + w_orb * a32];

    % Variable mass & variable inertia J(m)
    m_prop_pos = max(0.0, m_prop);
    m_tot      = phys.m_dry + m_prop_pos;
    prop_frac  = m_prop_pos / max(phys.m_prop0, 1e-12);
    J_vec      = phys.J_dry_vec + prop_frac * phys.J_prop_vec;
    invJ_vec   = 1.0 ./ J_vec;

    %% 1. Orbital Accelerations in ECI
    % 1a) Two-body + exact Cartesian J2, J3, J4 zonal harmonics
    a_grav = accel_gravity_eci(r, r_norm, phys);

    % 1b) Co-rotating Atmospheric Drag
    h_km    = (r_norm - phys.R_E) * 1e-3;
    rho_atm = eval_atm_density(h_km);
    v_rel   = [v(1) + phys.we * r(2); ...
               v(2) - phys.we * r(1); ...
               v(3)];
    v_rel_norm = sqrt(v_rel(1)^2 + v_rel(2)^2 + v_rel(3)^2);
    if phys.use_drag
        drag_mag_over_m = 0.5 * rho_atm * (phys.C_D * phys.sat_area / m_tot) * v_rel_norm;
        a_drag = -drag_mag_over_m * v_rel;
    else
        a_drag = [0.0; 0.0; 0.0];
    end
    a_drag_norm = sqrt(a_drag(1)^2 + a_drag(2)^2 + a_drag(3)^2);

    % 1c) Eclipse-gated Solar Radiation Pressure (SRP)
    s_eci      = phys.sun_eci;
    proj_sun   = r(1)*s_eci(1) + r(2)*s_eci(2) + r(3)*s_eci(3);
    perp_vec   = r - proj_sun * s_eci;
    perp_dist  = sqrt(perp_vec(1)^2 + perp_vec(2)^2 + perp_vec(3)^2);
    in_eclipse = (proj_sun < 0.0) && (perp_dist < phys.R_E);
    if phys.use_srp && ~in_eclipse
        srp_acc = phys.P_sun * (1.0 + phys.q_refl) * (phys.sat_area / m_tot);
        a_srp   = -srp_acc * s_eci;
    else
        srp_acc = 0.0;
        a_srp   = [0.0; 0.0; 0.0];
    end

    %% 2. Thruster Direction, Alignment Gate & Thrust Acceleration
    % u_thr_eci = R_orb2eci * A(q)' * u_thr_b
    u_thr_orb = A' * phys.u_thr_b;
    u_thr_eci = R_o2i * u_thr_orb;

    if cmd.burn_req
        u_des_orb = cmd.u_burn_orb;
        u_des_eci = R_o2i * u_des_orb;
        cos_al    = max(-1.0, min(1.0, dot(u_thr_eci, u_des_eci)));
        align_err_deg = rad2deg(acos(cos_al));
    else
        u_des_orb     = [1.0; 0.0; 0.0];
        align_err_deg = 0.0;
    end

    if cmd.burn_req && (align_err_deg <= phys.align_tol_deg) && (m_prop_pos > 1e-7)
        throttle = 1.0;
    else
        throttle = 0.0;
    end

    F_N       = throttle * phys.F_max;
    a_thr_eci = (F_N / m_tot) * u_thr_eci;
    m_dot     = -F_N / (phys.Isp * phys.g0);
    dv_dot    = F_N / m_tot;

    % Thruster CG-offset disturbance torque in Body frame
    F_b     = F_N * phys.u_thr_b;
    T_thr_b = cross3(phys.r_thr_offset, F_b);

    %% 3. Environmental Torques & Magnetic Field (Tilted Dipole in Body Frame)
    gmst    = phys.gmst0_rad + phys.we * t;
    se      = sin(phys.eps_rad);
    ce      = cos(phys.eps_rad);
    m_hat_i = [se * cos(gmst); se * sin(gmst); ce];
    r_hat_i = r / r_norm;
    mdotr   = dot(m_hat_i, r_hat_i);
    B_eci   = (phys.Me / (r2 * r_norm)) * (3.0 * mdotr * r_hat_i - m_hat_i);
    B_orb   = R_o2i' * B_eci;
    B_b     = A * B_orb;
    B2      = max(B_b(1)^2 + B_b(2)^2 + B_b(3)^2, 1e-12);

    % Gravity-gradient, aerodynamic, SRP, and residual dipole torques
    n_b    = [a13; a23; a33];
    T_gg   = (3.0 * phys.mu / (r2 * r_norm)) * cross3(n_b, J_vec .* n_b);

    if phys.use_drag
        F_drag_b = A * (R_o2i' * (m_tot * a_drag));
        T_aero   = cross3(phys.r_cp, F_drag_b);
    else
        T_aero   = [0.0; 0.0; 0.0];
    end

    if phys.use_srp && ~in_eclipse
        s_b   = A * (R_o2i' * s_eci);
        T_srp = cross3(phys.r_cp, -(m_tot * srp_acc) * s_b);
    else
        T_srp = [0.0; 0.0; 0.0];
    end

    T_res  = cross3(phys.m_residual, B_b);
    T_dist = T_gg + T_aero + T_srp + T_res;

    %% 4. Coupled 3-Axis ADCS Controller (Target Alignment + RW + MTQ Dumping)
    if cmd.burn_req
        A_des = build_burn_target_dcm(u_des_orb, roll_phase);
        if phys.F_max >= phys.chem_F_thresh
            kp_eff = phys.burn_kp;
            kd_eff = phys.burn_kd;
        else
            % Low-thrust electric mode (T_thr ~ 9 uN*m): keep smooth nadir gains
            kp_eff = phys.pd_kp;
            kd_eff = phys.pd_kd;
        end
    else
        A_des  = eye(3);
        kp_eff = phys.pd_kp;
        kd_eff = phys.pd_kd;
    end

    A_err       = A * A_des';
    q_err       = dcm_to_quat(A_err);
    if q_err(1) < 0.0
        q_err = -q_err;
    end
    e_q         = q_err(2:4);
    eq_norm     = sqrt(e_q(1)^2 + e_q(2)^2 + e_q(3)^2);
    att_err_deg = rad2deg(2.0 * atan2(eq_norm, abs(q_err(1))));

    % Desired body-to-orbit angular velocity (BBQ roll around +X_B during chem burn)
    w_bo_des_b = A_err * [cmd.w_roll_cmd; 0.0; 0.0];
    w_err      = w_bo - w_bo_des_b;

    % Rate-limited quaternion PD (Wie-Weiss-Arapostathis)
    v_prop      = (kp_eff / kd_eff) * e_q;
    v_prop_norm = sqrt(v_prop(1)^2 + v_prop(2)^2 + v_prop(3)^2);
    if v_prop_norm > phys.slew_w_max
        v_prop = v_prop * (phys.slew_w_max / v_prop_norm);
    end

    % Gyroscopic coupling
    Jw        = J_vec .* w_bi;
    H_tot     = Jw + h_rw;
    gyro_full = cross3(w_bi, H_tot);

    if cmd.w_roll_cmd > 1e-6
        % During thrust-axis BBQ roll, keep w_bi x h_rw active so it naturally
        % balances the body-fixed thruster offset torque with zero secular RW growth
        T_ctrl_des = -kd_eff * (w_err + v_prop) + cross3(w_bi, Jw);
    else
        T_ctrl_des = -kd_eff * (w_err + v_prop) + gyro_full;
    end

    % Bus-on-wheel command T_rw = -T_ctrl_des with torque & momentum saturation
    T_rw = max(-phys.rw_T_max, min(phys.rw_T_max, -T_ctrl_des));
    h_max = phys.rw_h_max;
    for ax = 1:3
        if (h_rw(ax) >= h_max && T_rw(ax) > 0.0) || ...
           (h_rw(ax) <= -h_max && T_rw(ax) < 0.0)
            T_rw(ax) = 0.0;
        end
    end

    % Continuous magnetorquer momentum dumping
    m_cmd = (phys.dump_gain / B2) * cross3(h_rw, B_b);
    m_sat = max(-phys.mtq_m_max, min(phys.mtq_m_max, m_cmd));
    T_mtq = cross3(m_sat, B_b);

    %% 5. Assemble 6-DoF State Derivatives
    deriv.dr  = v;
    deriv.dv  = a_grav + a_drag + a_srp + a_thr_eci;
    deriv.dm  = m_dot;
    deriv.ddv = dv_dot;
    deriv.dq  = 0.5 * [ -(q2*w_bo(1) + q3*w_bo(2) + q4*w_bo(3)); ...
                         q1*w_bo(1) + q3*w_bo(3) - q4*w_bo(2); ...
                         q1*w_bo(2) + q4*w_bo(1) - q2*w_bo(3); ...
                         q1*w_bo(3) + q2*w_bo(2) - q3*w_bo(1) ];
    deriv.dw  = invJ_vec .* (T_mtq + T_dist + T_thr_b - T_rw - gyro_full);
    deriv.dh  = T_rw;

    if nargout > 1
        tel.throttle      = throttle;
        tel.F_N           = F_N;
        tel.align_err_deg = align_err_deg;
        tel.att_err_deg   = att_err_deg;
        tel.T_rw          = T_rw;
        tel.T_mtq         = T_mtq;
        tel.T_thr_b       = T_thr_b;
        tel.a_drag_norm   = a_drag_norm;
        tel.rho_atm       = rho_atm;
        tel.in_eclipse    = in_eclipse;
    end
end

%% ========================================================================
%  EXACT CARTESIAN J2, J3, J4 ZONAL HARMONIC GRAVITY ACCELERATION
%  ========================================================================
function a_grav = accel_gravity_eci(r, r_norm, phys)
    mu   = phys.mu;
    r2   = r_norm * r_norm;
    r3   = r2 * r_norm;
    x    = r(1);
    y    = r(2);
    z    = r(3);

    % Two-body central gravity
    c_2b = -mu / r3;
    ax   = c_2b * x;
    ay   = c_2b * y;
    az   = c_2b * z;

    if phys.use_j234
        R_E  = phys.R_E;
        xi   = z / r_norm;
        xi2  = xi * xi;
        xi4  = xi2 * xi2;
        r5   = r3 * r2;
        r7   = r5 * r2;
        Re2  = R_E * R_E;
        Re3  = Re2 * R_E;
        Re4  = Re2 * Re2;

        % Exact J2 zonal harmonic acceleration
        c_j2  = -1.5 * phys.J2 * mu * Re2 / r5;
        f_j2  = 1.0 - 5.0 * xi2;
        ax    = ax + c_j2 * x * f_j2;
        ay    = ay + c_j2 * y * f_j2;
        az    = az + c_j2 * z * (3.0 - 5.0 * xi2);

        % Exact J3 zonal harmonic acceleration
        c_j3  = 2.5 * phys.J3 * mu * Re3 / r7;
        f_j3  = 7.0 * xi2 - 3.0;
        ax    = ax + c_j3 * x * z * f_j3;
        ay    = ay + c_j3 * y * z * f_j3;
        az    = az + 0.5 * phys.J3 * (mu * Re3 / r5) * (35.0 * xi4 - 30.0 * xi2 + 3.0);

        % Exact J4 zonal harmonic acceleration
        c_j4_xy = (15.0 / 8.0) * phys.J4 * mu * Re4 / r7;
        f_j4_xy = 21.0 * xi4 - 14.0 * xi2 + 1.0;
        ax      = ax + c_j4_xy * x * f_j4_xy;
        ay      = ay + c_j4_xy * y * f_j4_xy;
        az      = az + (5.0 / 8.0) * phys.J4 * (mu * Re4 / r7) * z * ...
                       (63.0 * xi4 - 70.0 * xi2 + 15.0);
    end

    a_grav = [ax; ay; az];
end

%% ========================================================================
%  CONTINUOUS PIECEWISE EXPONENTIAL ATMOSPHERE MODEL (512 km -> 60 km)
%  ========================================================================
function rho = eval_atm_density(h_km)
% Anchored to 5.0e-13 kg/m^3 at 512 km:
%   h >= 300 km : H = 60 km (matches Phase 2/6 default 512 km & ISS 408 km)
%   200..300 km : H = 40 km
%   < 200 km    : H = 25 km (steep re-entry braking down to 120 km and below)
    rho_300 = 5.0e-13 * exp(-(300.0 - 512.0) / 60.0);
    rho_200 = rho_300 * exp(-(200.0 - 300.0) / 40.0);

    if h_km >= 300.0
        rho = 5.0e-13 * exp(-(h_km - 512.0) / 60.0);
    elseif h_km >= 200.0
        rho = rho_300 * exp(-(h_km - 300.0) / 40.0);
    else
        h_clamped = max(h_km, 60.0);
        rho = rho_200 * exp(-(h_clamped - 200.0) / 25.0);
    end
end

%% ========================================================================
%  ORBITAL MECHANICS & ATTITUDE MATH HELPERS
%  ========================================================================
function [r, v] = kepler_to_rv(a, e, inc, raan, argp, nu, mu)
    p    = a * (1.0 - e * e);
    r_pf = (p / (1.0 + e * cos(nu))) * [cos(nu); sin(nu); 0.0];
    v_pf = sqrt(mu / p) * [-sin(nu); e + cos(nu); 0.0];

    cO = cos(raan); sO = sin(raan);
    ci = cos(inc);  si = sin(inc);
    cw = cos(argp); sw = sin(argp);

    R_pf2eci = [ cO*cw - sO*sw*ci, -cO*sw - sO*cw*ci,  sO*si; ...
                 sO*cw + cO*sw*ci, -sO*sw + cO*cw*ci, -cO*si; ...
                 sw*si,             cw*si,             ci ];

    r = R_pf2eci * r_pf;
    v = R_pf2eci * v_pf;
end

function kep = rv_to_kepler(r, v, mu, R_E, J2, use_j2)
    r_norm = sqrt(r(1)^2 + r(2)^2 + r(3)^2);
    v2     = v(1)^2 + v(2)^2 + v(3)^2;
    h      = cross3(r, v);
    h_norm = sqrt(h(1)^2 + h(2)^2 + h(3)^2);

    n_vec  = [-h(2); h(1); 0.0];
    n_norm = sqrt(n_vec(1)^2 + n_vec(2)^2);

    rdotv = dot(r, v);
    e_vec = ((v2 - mu / r_norm) * r - rdotv * v) / mu;
    e     = sqrt(e_vec(1)^2 + e_vec(2)^2 + e_vec(3)^2);

    energy = 0.5 * v2 - mu / r_norm;
    if abs(energy) > 1e-12
        a = -mu / (2.0 * energy);
    else
        a = r_norm;
    end

    % J2-compensated total energy semi-major axis (free of J2 short-period ripples)
    if use_j2
        xi   = r(3) / r_norm;
        U_j2 = (mu / r_norm) * J2 * (R_E / r_norm)^2 * 0.5 * (3.0 * xi * xi - 1.0);
        e_j2 = energy + U_j2;
        a_en = -mu / (2.0 * e_j2);
    else
        a_en = a;
    end

    inc = acos(max(-1.0, min(1.0, h(3) / max(h_norm, 1e-12))));

    if n_norm > 1e-10
        raan = mod(atan2(n_vec(2), n_vec(1)), 2.0 * pi);
        n_hat = n_vec / n_norm;
        h_hat = h / h_norm;
        u_rad = mod(atan2(dot(cross3(n_hat, r), h_hat), dot(n_hat, r)), 2.0 * pi);
    else
        raan  = 0.0;
        u_rad = mod(atan2(r(2), r(1)), 2.0 * pi);
    end

    if e > 1e-7 && n_norm > 1e-10
        h_hat = h / h_norm;
        argp  = mod(atan2(dot(cross3(n_vec, e_vec), h_hat), dot(n_vec, e_vec)), 2.0 * pi);
        nu    = mod(atan2(dot(cross3(e_vec, r), h_hat), dot(e_vec, r)), 2.0 * pi);
    elseif e > 1e-7
        h_hat = h / h_norm;
        argp  = 0.0;
        nu    = mod(atan2(dot(cross3(e_vec, r), h_hat), dot(e_vec, r)), 2.0 * pi);
    else
        argp  = 0.0;
        nu    = u_rad;
    end

    kep.a_km        = a * 1e-3;
    kep.h_energy_km = (a_en - R_E) * 1e-3;
    kep.e           = e;
    kep.inc_deg     = rad2deg(inc);
    kep.raan_deg    = rad2deg(raan);
    kep.argp_deg    = rad2deg(argp);
    kep.nu_deg      = rad2deg(nu);
    kep.u_deg       = rad2deg(u_rad);
    kep.h_apo_km    = (a * (1.0 + e) - R_E) * 1e-3;
    kep.h_peri_km   = (a * (1.0 - e) - R_E) * 1e-3;
    kep.alt_km      = (r_norm - R_E) * 1e-3;
end

function A_des = build_burn_target_dcm(u_burn_orb, roll_phase)
    x_b = u_burn_orb(:) / norm(u_burn_orb);
    z_ref = [0.0; 0.0; 1.0];
    if abs(dot(x_b, z_ref)) > 0.95
        z_ref = [0.0; -1.0; 0.0];
    end
    y_b = cross3(z_ref, x_b);
    y_b = y_b / norm(y_b);
    z_b = cross3(x_b, y_b);
    A_base = [x_b'; y_b'; z_b'];

    if abs(roll_phase) > 1e-12
        cr = cos(roll_phase);
        sr = sin(roll_phase);
        R_roll = [1.0, 0.0, 0.0; 0.0, cr, sr; 0.0, -sr, cr];
        A_des  = R_roll * A_base;
    else
        A_des  = A_base;
    end
end

function A = quat_to_dcm(q)
    q = q / norm(q);
    q1 = q(1); q2 = q(2); q3 = q(3); q4 = q(4);
    A = [q1*q1 + q2*q2 - q3*q3 - q4*q4, 2*(q2*q3 + q1*q4), 2*(q2*q4 - q1*q3); ...
         2*(q2*q3 - q1*q4), q1*q1 - q2*q2 + q3*q3 - q4*q4, 2*(q3*q4 + q1*q2); ...
         2*(q2*q4 + q1*q3), 2*(q3*q4 - q1*q2), q1*q1 - q2*q2 - q3*q3 + q4*q4];
end

function q = dcm_to_quat(A)
% Passive DCM A = (qs^2 - qv'*qv)*I + 2*qv*qv' - 2*qs*skew(qv) -> [qs; qv]
    tr = A(1,1) + A(2,2) + A(3,3);
    if tr > 0.0
        s  = 2.0 * sqrt(tr + 1.0);
        q1 = 0.25 * s;
        q2 = (A(2,3) - A(3,2)) / s;
        q3 = (A(3,1) - A(1,3)) / s;
        q4 = (A(1,2) - A(2,1)) / s;
    elseif (A(1,1) > A(2,2)) && (A(1,1) > A(3,3))
        s  = 2.0 * sqrt(max(1e-16, 1.0 + A(1,1) - A(2,2) - A(3,3)));
        q1 = (A(2,3) - A(3,2)) / s;
        q2 = 0.25 * s;
        q3 = (A(1,2) + A(2,1)) / s;
        q4 = (A(3,1) + A(1,3)) / s;
    elseif A(2,2) > A(3,3)
        s  = 2.0 * sqrt(max(1e-16, 1.0 + A(2,2) - A(1,1) - A(3,3)));
        q1 = (A(3,1) - A(1,3)) / s;
        q2 = (A(1,2) + A(2,1)) / s;
        q3 = 0.25 * s;
        q4 = (A(2,3) + A(3,2)) / s;
    else
        s  = 2.0 * sqrt(max(1e-16, 1.0 + A(3,3) - A(1,1) - A(2,2)));
        q1 = (A(1,2) - A(2,1)) / s;
        q2 = (A(3,1) + A(1,3)) / s;
        q3 = (A(2,3) + A(3,2)) / s;
        q4 = 0.25 * s;
    end
    q = [q1; q2; q3; q4];
    q = q / norm(q);
end

function q = euler_zyx_to_quat(phi, theta, psi)
    c1 = cos(0.5 * phi);   s1 = sin(0.5 * phi);
    c2 = cos(0.5 * theta); s2 = sin(0.5 * theta);
    c3 = cos(0.5 * psi);   s3 = sin(0.5 * psi);
    q = [ c1*c2*c3 + s1*s2*s3; ...
          s1*c2*c3 - c1*s2*s3; ...
          c1*s2*c3 + s1*c2*s3; ...
          c1*c2*s3 - s1*s2*c3 ];
end

function c = cross3(a, b)
    c = [a(2)*b(3) - a(3)*b(2); ...
         a(3)*b(1) - a(1)*b(3); ...
         a(1)*b(2) - a(2)*b(1)];
end

function v = get_opt(s, name, def_val)
    if isstruct(s) && isfield(s, name) && ~isempty(s.(name))
        v = s.(name);
    else
        v = def_val;
    end
end
