function report = verify_simulation(params, p1, p2, p3, p4, p5)
% VERIFY_SIMULATION Runs mathematical and physical invariant checks across
% all five coupled modules (Problem 1-5) and prints a verification summary.

    num_pts = numel(params.t);
    I3 = eye(3);

    %% 1. Problem 1: DCM orthogonality (A'*A = I) and proper rotation (det(A) = +1)
    % Check on a dense subsample (every 50 steps + endpoints) for speed
    idx_check = unique([1:50:num_pts, num_pts]);
    max_orth_err = 0;
    max_det_err  = 0;
    max_Aq_err   = 0;
    max_Amrp_err = 0;

    for idx = idx_check
        Ak = p1.A(:, :, idx);
        max_orth_err = max(max_orth_err, norm(Ak' * Ak - I3, 'fro'));
        max_det_err  = max(max_det_err,  abs(det(Ak) - 1));

        % Reconstruct DCM from Problem 2 scalar-first quaternion (passive ref->body)
        q1 = p2.q1(idx); q2 = p2.q2(idx); q3 = p2.q3(idx); q4 = p2.q4(idx);
        Aq = [q1^2+q2^2-q3^2-q4^2, 2*(q2*q3+q1*q4),     2*(q2*q4-q1*q3); ...
              2*(q2*q3-q1*q4),     q1^2-q2^2+q3^2-q4^2, 2*(q3*q4+q1*q2); ...
              2*(q2*q4+q1*q3),     2*(q3*q4-q1*q2),     q1^2-q2^2-q3^2+q4^2];
        max_Aq_err = max(max_Aq_err, norm(Ak - Aq, 'fro'));

        % Reconstruct DCM from Problem 3 MRP vector p = [p1; p2; p3]
        pk = p3.p(:, idx);
        p2_sq = dot(pk, pk);
        px = [   0,    -pk(3),  pk(2); ...
               pk(3),     0,   -pk(1); ...
              -pk(2),  pk(1),     0 ];
        Amrp = I3 + (8*(px*px) - 4*(1 - p2_sq)*px) / ((1 + p2_sq)^2);
        max_Amrp_err = max(max_Amrp_err, norm(Ak - Amrp, 'fro'));
    end

    %% 2. Problem 2: Unit quaternion norm, orthogonality q . q_dot = 0, finite-diff check
    q_norms          = sqrt(sum(p2.q.^2, 1));
    max_q_norm_err   = max(abs(q_norms - 1));
    max_q_qdot_ortho = max(abs(sum(p2.q .* p2.q_dot, 1)));

    dq_num = diff(p2.q, 1, 2) / params.dt;
    dq_mid = 0.5 * (p2.q_dot(:, 1:end-1) + p2.q_dot(:, 2:end));
    max_qdot_diff = max(sqrt(sum((dq_num - dq_mid).^2, 1)));

    %% 3. Problem 3: MRP bounds & continuity
    max_p_norm = max(sqrt(sum(p3.p.^2, 1)));
    min_1pq1   = min(1 + p2.q1);

    %% 4. Problem 4: Dipole axis invariant & unit direction cosines
    B0 = p4.B0;
    dipole_inv    = (p4.Hx/B0).^2 + (p4.Hy/B0).^2 + (p4.Hz/(2*B0)).^2;
    max_dip_err   = max(abs(dipole_inv - 1));
    max_Ho_err    = max(abs(sqrt(sum(p4.H_o.^2, 1)) - 1));

    %% 5. Problem 5: Body-frame norm preservation & noise/bias statistics
    max_Bmc_norm_err = max(abs(sqrt(sum(p5.Bm_c_star.^2, 1)) - 1));
    max_Bmp_norm_err = max(abs(sqrt(sum(p5.Bm_p_star.^2, 1)) - p4.H_mag * params.T_to_uT));

    res_c = p5.Bm_c - p5.Bm_c_star;
    res_p = p5.Bm_p - p5.Bm_p_star;

    est_bc      = mean(res_c, 2);
    est_sigma_c = std(res_c, 0, 2);
    est_bp      = mean(res_p, 2);
    est_sigma_p = std(res_p, 0, 2);

    max_bc_err      = max(abs(est_bc - params.b_c));
    max_sigmac_err  = max(abs(est_sigma_c - params.sigma_mc));
    max_bp_err      = max(abs(est_bp - params.b));
    max_sigmap_err  = max(abs(est_sigma_p - params.sigma_m));

    %% Assemble report struct
    report.n                  = params.n;
    report.max_theta_deg      = rad2deg(max(abs(p1.theta)));
    report.min_cos_theta      = min(abs(cos(p1.theta)));
    report.singularity_clamps = p1.singularity_clamps;
    report.max_orth_err       = max_orth_err;
    report.max_det_err        = max_det_err;
    report.max_q_norm_err     = max_q_norm_err;
    report.max_q_qdot_ortho   = max_q_qdot_ortho;
    report.max_Aq_err         = max_Aq_err;
    report.max_qdot_diff      = max_qdot_diff;
    report.max_Amrp_err       = max_Amrp_err;
    report.max_p_norm         = max_p_norm;
    report.min_1pq1           = min_1pq1;
    report.shadow_switches    = p3.shadow_switches;
    report.max_dipole_inv_err = max_dip_err;
    report.max_Ho_norm_err    = max_Ho_err;
    report.B_min_uT           = min(p4.H_mag) * params.T_to_uT;
    report.B_max_uT           = max(p4.H_mag) * params.T_to_uT;
    report.max_Bmc_norm_err   = max_Bmc_norm_err;
    report.max_Bmp_norm_err   = max_Bmp_norm_err;
    report.est_bc             = est_bc;
    report.est_sigma_c        = est_sigma_c;
    report.est_bp             = est_bp;
    report.est_sigma_p        = est_sigma_p;

    % Overall pass criteria
    report.all_passed = ...
        (max_orth_err     < 1e-13) && ...
        (max_det_err      < 1e-13) && ...
        (max_q_norm_err   < 1e-13) && ...
        (max_q_qdot_ortho < 1e-13) && ...
        (max_Aq_err       < 1e-13) && ...
        (max_Amrp_err     < 1e-12) && ...
        (max_qdot_diff    < 1e-6)  && ...
        (max_dip_err      < 1e-13) && ...
        (max_Ho_err       < 1e-13) && ...
        (max_Bmc_norm_err < 1e-13) && ...
        (max_Bmp_norm_err < 1e-11) && ...
        (max_bc_err       < 5e-4)  && ...
        (max_sigmac_err   < 5e-4)  && ...
        (max_bp_err       < 0.05)  && ...
        (max_sigmap_err   < 0.05);

    %% Print clean verification table
    fprintf('\n====================================================================\n');
    fprintf('  LEO SATELLITE ATTITUDE & MAGNETOMETER VERIFICATION REPORT (n = %d)\n', params.n);
    fprintf('====================================================================\n');
    fprintf('[P1]  Max |theta|           : %6.2f deg (min|cos(theta)| = %.4f, clamps = %d)\n', ...
        report.max_theta_deg, report.min_cos_theta, report.singularity_clamps);
    fprintf('[P1]  Max ||A''A - I||_F     : %.3e   | Max |det(A) - 1|   : %.3e\n', max_orth_err, max_det_err);
    fprintf('[P2]  Max | ||q|| - 1 |     : %.3e   | Max |q . q_dot|    : %.3e\n', max_q_norm_err, max_q_qdot_ortho);
    fprintf('[P2]  Max ||A_euler-A_q||_F : %.3e   | Max ||dq/dt-qdot|| : %.3e\n', max_Aq_err, max_qdot_diff);
    fprintf('[P3]  Max ||A_euler-A_mrp|| : %.3e   | Min (1+q1) = %.4f (switches = %d)\n', ...
        max_Amrp_err, min_1pq1, p3.shadow_switches);
    fprintf('[P4]  Dipole invariant err  : %.3e   | Max | ||H_o|| - 1| : %.3e\n', max_dip_err, max_Ho_err);
    fprintf('[P4]  Field |H| range       : %.2f .. %.2f uT (alt=%.0f km, inc=%.1f deg)\n', ...
        report.B_min_uT, report.B_max_uT, params.alt_km, params.inc_deg);
    fprintf('[P5]  Ideal norm err (DC)   : %.3e   | Ideal norm err(uT) : %.3e\n', max_Bmc_norm_err, max_Bmp_norm_err);
    fprintf('[P5]  Est bias DC  (b_c)    : [%.4f, %.4f, %.4f] (target: [%.2f, %.2f, %.2f])\n', ...
        est_bc(1), est_bc(2), est_bc(3), params.b_c(1), params.b_c(2), params.b_c(3));
    fprintf('[P5]  Est std  DC  (sig_mc) : [%.5f, %.5f, %.5f] (target: %.3f)\n', ...
        est_sigma_c(1), est_sigma_c(2), est_sigma_c(3), params.sigma_mc);
    fprintf('[P5]  Est bias uT  (b)      : [%.3f, %.3f, %.3f] (target: [%.1f, %.1f, %.1f])\n', ...
        est_bp(1), est_bp(2), est_bp(3), params.b(1), params.b(2), params.b(3));
    fprintf('[P5]  Est std  uT  (sig_m)  : [%.3f, %.3f, %.3f] (target: %.2f)\n', ...
        est_sigma_p(1), est_sigma_p(2), est_sigma_p(3), params.sigma_m);
    fprintf('--------------------------------------------------------------------\n');
    if report.all_passed
        fprintf('  OVERALL VERIFICATION STATUS: PASS (ALL INVARIANTS SATISFIED)\n');
    else
        fprintf('  OVERALL VERIFICATION STATUS: CHECK WARNINGS ABOVE\n');
    end
    fprintf('====================================================================\n\n');
end
