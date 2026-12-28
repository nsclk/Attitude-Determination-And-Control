function p5 = sim_p5_magnetometer(params, p1, p4)
% SIM_P5_MAGNETOMETER Simulates 3-axis onboard magnetometer measurements in
% the satellite body frame using DCM A(k) from Problem 1 and Earth magnetic
% field vectors H_o(k), H(k) from Problem 4.
%
% Models implemented:
%   1. Direction cosines (dimensionless):
%        Bm_c_star(k) = A(k) * H_o(k)
%        Bm_c(k)      = A(k) * H_o(k) + b_c + v_c(k)
%   2. Projections [uT] (1 T = 1e6 uT):
%        Bm_p_star(k) = A(k) * H(k) * 1e6
%        Bm_p(k)      = A(k) * H(k) * 1e6 + b + v(k)

    rng(params.rng_seed, 'twister');

    num_pts = numel(params.t);
    A   = p1.A;
    H_o = p4.H_o;
    H   = p4.H;

    Bm_c_star = zeros(3, num_pts);
    Bm_p_star = zeros(3, num_pts);

    for k = 1:num_pts
        Ak = A(:, :, k);
        Bm_c_star(:, k) = Ak * H_o(:, k);
        Bm_p_star(:, k) = Ak * H(:, k) * params.T_to_uT;
    end

    % Zero-mean Gaussian white noise vectors
    v_c = params.sigma_mc * randn(3, num_pts);
    v_p = params.sigma_m  * randn(3, num_pts);

    % Corrupted magnetometer measurements (with bias + white noise)
    Bm_c = Bm_c_star + params.b_c + v_c;
    Bm_p = Bm_p_star + params.b   + v_p;

    p5.t         = params.t;
    p5.Bm_c_star = Bm_c_star; % Ideal direction cosines in body frame [-]
    p5.Bm_c      = Bm_c;      % Measured direction cosines in body frame [-]
    p5.v_c       = v_c;
    p5.Bm_p_star = Bm_p_star; % Ideal field projections in body frame [uT]
    p5.Bm_p      = Bm_p;      % Measured field projections in body frame [uT]
    p5.v_p       = v_p;
end
