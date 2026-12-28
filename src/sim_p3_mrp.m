function p3 = sim_p3_mrp(params, p2)
% SIM_P3_MRP Computes Modified Rodrigues Parameters (MRP: p1, p2, p3)
% from the unit quaternions computed in Problem 2.
%
% Mathematical consistency note (vs Problem 3 specification):
%   Problem 3 specification writes p_i = q_i / (1 + q_4) assuming scalar-last
%   quaternion indexing (q_vector = [q1; q2; q3], q_scalar = q4).
%   Since Problem 2 defines scalar-first quaternions (q_scalar = q1,
%   q_vector = [q2; q3; q4]), the consistent mapping is:
%       p1 = q2 / (1 + q1)
%       p2 = q3 / (1 + q1)
%       p3 = q4 / (1 + q1)
%   so that A_MRP(p) == A_quat(q) == A_Euler(phi, theta, psi).
%
%   Includes optional shadow-set switching (p_shadow = -p / ||p||^2) if
%   1 + q_scalar approaches singularity (not triggered for default n = 6).

    q_scalar = p2.q1;
    q_vec    = [p2.q2; p2.q3; p2.q4];

    num_pts = size(q_vec, 2);
    p = zeros(3, num_pts);
    shadow_switches = 0;

    for i = 1:num_pts
        qs = q_scalar(i);
        qv = q_vec(:, i);
        denom = 1 + qs;

        if params.mrp_enable_shadow && (denom < params.mrp_denom_tol)
            % Flip quaternion sign (same physical rotation) -> shadow MRP
            qs = -qs;
            qv = -qv;
            denom = 1 + qs;
            shadow_switches = shadow_switches + 1;
        end

        p(:, i) = qv / denom;
    end

    p3.t               = params.t;
    p3.p               = p;
    p3.p1              = p(1, :);
    p3.p2              = p(2, :);
    p3.p3              = p(3, :);
    p3.shadow_switches = shadow_switches;
end
