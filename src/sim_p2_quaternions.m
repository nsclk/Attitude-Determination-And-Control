function p2 = sim_p2_quaternions(params, p1)
% SIM_P2_QUATERNIONS Computes unit quaternions (scalar-first: q = [q1; q2; q3; q4])
% from Problem 1 3-2-1 Euler angles and computes exact quaternion rates q_dot.
%
% Mathematical consistency notes (vs Problem 2 specification):
%   1. In q4 = cos(phi/2)cos(theta/2)sin(psi/2) - sin(phi/2)sin(theta/2)cos(psi/2),
%      the minus sign is required for unit norm ||q|| = 1 and exact equivalence
%      A(q) == A(phi, theta, psi). (The reference sheet contains a '+' print typo.)
%   2. Quaternion rates q_dot are evaluated using the body-to-orbit angular
%      velocity w_bo from Problem 1 so that q_dot analytically matches dq/dt of the
%      Euler-transformed quaternion trajectory.

    c1 = cos(p1.phi   / 2); s1 = sin(p1.phi   / 2);
    c2 = cos(p1.theta / 2); s2 = sin(p1.theta / 2);
    c3 = cos(p1.psi   / 2); s3 = sin(p1.psi   / 2);

    % Scalar-first unit quaternion q = q1 + q2*i + q3*j + q4*k
    q1 = c1.*c2.*c3 + s1.*s2.*s3;
    q2 = s1.*c2.*c3 - c1.*s2.*s3;
    q3 = c1.*s2.*c3 + s1.*c2.*s3;
    q4 = c1.*c2.*s3 - s1.*s2.*c3; % Corrected sign for unit quaternion norm

    q = [q1; q2; q3; q4];

    % Enforce continuous sign hemisphere (avoid any accidental sign flip)
    for i = 2:size(q, 2)
        if dot(q(:, i-1), q(:, i)) < 0
            q(:, i) = -q(:, i);
        end
    end
    q1 = q(1, :); q2 = q(2, :); q3 = q(3, :); q4 = q(4, :);

    % Quaternion kinematics (Problem 2 matrix form):
    %   q_dot = 0.5 * [ q1 -q2 -q3 -q4;
    %                   q2  q1 -q4  q3;
    %                   q3  q4  q1 -q2;
    %                   q4 -q3  q2  q1] * [0; wx_rel; wy_rel; wz_rel]
    wx_r = p1.w_bo(1, :);
    wy_r = p1.w_bo(2, :);
    wz_r = p1.w_bo(3, :);

    q1_dot = -0.5 * (q2.*wx_r + q3.*wy_r + q4.*wz_r);
    q2_dot =  0.5 * (q1.*wx_r - q4.*wy_r + q3.*wz_r);
    q3_dot =  0.5 * (q4.*wx_r + q1.*wy_r - q2.*wz_r);
    q4_dot = -0.5 * (q3.*wx_r - q2.*wy_r - q1.*wz_r);

    p2.t      = params.t;
    p2.q      = q;
    p2.q1     = q1;
    p2.q2     = q2;
    p2.q3     = q3;
    p2.q4     = q4;
    p2.q_dot  = [q1_dot; q2_dot; q3_dot; q4_dot];
    p2.q1_dot = q1_dot;
    p2.q2_dot = q2_dot;
    p2.q3_dot = q3_dot;
    p2.q4_dot = q4_dot;
end
