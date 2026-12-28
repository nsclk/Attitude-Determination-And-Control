function p1 = sim_p1_attitude_dynamics(params)
% SIM_P1_ATTITUDE_DYNAMICS Simulates LEO satellite rotational dynamics and
% 3-2-1 (ZYX) Euler angle kinematics with reference-to-body DCM A(k).
%
% Output struct p1 fields:
%   t          - 1 x (N+1) time vector [s]
%   phi        - 1 x (N+1) roll angle [rad]
%   theta      - 1 x (N+1) pitch angle [rad]
%   psi        - 1 x (N+1) yaw angle [rad]
%   wx, wy, wz - 1 x (N+1) inertial body angular velocities [rad/s]
%   w_bo       - 3 x (N+1) body-to-orbit angular velocity consistent with Euler rates [rad/s]
%   A          - 3 x 3 x (N+1) reference-to-body transformation matrices (DCM)
%   singularity_clamps - count of steps where |cos(theta)| hit guard threshold

    N  = params.N;
    dt = params.dt;
    Jx = params.Jx;
    Jy = params.Jy;
    Jz = params.Jz;
    wo = params.w_orbit;
    NT = params.NT;
    cth_min = params.cos_theta_min;

    num_pts = N + 1;
    phi   = zeros(1, num_pts);
    theta = zeros(1, num_pts);
    psi   = zeros(1, num_pts);
    wx    = zeros(1, num_pts);
    wy    = zeros(1, num_pts);
    wz    = zeros(1, num_pts);
    w_bo  = zeros(3, num_pts);
    A     = zeros(3, 3, num_pts);

    % Initial conditions
    phi(1)   = params.phi0;
    theta(1) = params.theta0;
    psi(1)   = params.psi0;
    wx(1)    = params.wx0;
    wy(1)    = params.wy0;
    wz(1)    = params.wz0;

    singularity_clamps = 0;

    % Precompute inverse inertias
    invJx = 1 / Jx;
    invJy = 1 / Jy;
    invJz = 1 / Jz;

    for i = 1:N
        ph = phi(i);
        th = theta(i);
        ps = psi(i);
        wxi = wx(i);
        wyi = wy(i);
        wzi = wz(i);

        s_ph = sin(ph); c_ph = cos(ph);
        s_th = sin(th); c_th = cos(th);
        s_ps = sin(ps); c_ps = cos(ps);

        % Reference-to-body transformation matrix A = Rx(phi)*Ry(theta)*Rz(psi)
        A(:,:,i) = [ ...
             c_th*c_ps,                          c_th*s_ps,                         -s_th; ...
            -c_ph*s_ps + s_ph*s_th*c_ps,         c_ph*c_ps + s_ph*s_th*s_ps,         s_ph*c_th; ...
             s_ph*s_ps + c_ph*s_th*c_ps,        -s_ph*c_ps + c_ph*s_th*s_ps,         c_ph*c_th];

        % Body-relative angular velocity corresponding directly to Problem 1 Euler kinematics:
        % [phidot; thetadot; psidot] = K(phi, theta) * w_bo
        w_bo(:, i) = [wxi; wyi + wo*c_ph; wzi - wo*s_ph];

        % Singularity guard near pitch = +/- pi/2
        if abs(c_th) < cth_min
            c_th_safe = sign(c_th) * cth_min;
            if c_th_safe == 0
                c_th_safe = cth_min;
            end
            singularity_clamps = singularity_clamps + 1;
        else
            c_th_safe = c_th;
        end
        tan_th_safe = s_th / c_th_safe;
        sec_th_safe = 1 / c_th_safe;

        % Forward Euler propagation of Euler angles (Problem 1 equations)
        s_term     = wyi*s_ph + wzi*c_ph;
        phi(i+1)   = ph + dt * (s_term * tan_th_safe + wxi);
        theta(i+1) = th + dt * (wyi*c_ph - wzi*s_ph + wo);
        psi(i+1)   = ps + dt * (s_term * sec_th_safe);

        % Forward Euler propagation of angular velocities (Euler's rigid body eqs)
        wx(i+1) = wxi + dt * invJx * ((Jy - Jz)*wzi*wyi + NT);
        wy(i+1) = wyi + dt * invJy * ((Jz - Jx)*wxi*wzi + NT);
        wz(i+1) = wzi + dt * invJz * ((Jx - Jy)*wxi*wyi + NT);
    end

    % Final step transformation matrix and body-relative angular velocity
    ph = phi(num_pts); th = theta(num_pts); ps = psi(num_pts);
    s_ph = sin(ph); c_ph = cos(ph);
    s_th = sin(th); c_th = cos(th);
    s_ps = sin(ps); c_ps = cos(ps);

    A(:,:,num_pts) = [ ...
         c_th*c_ps,                          c_th*s_ps,                         -s_th; ...
        -c_ph*s_ps + s_ph*s_th*c_ps,         c_ph*c_ps + s_ph*s_th*s_ps,         s_ph*c_th; ...
         s_ph*s_ps + c_ph*s_th*c_ps,        -s_ph*c_ps + c_ph*s_th*s_ps,         c_ph*c_th];
    w_bo(:, num_pts) = [wx(num_pts); wy(num_pts) + wo*c_ph; wz(num_pts) - wo*s_ph];

    p1.t                  = params.t;
    p1.phi                = phi;
    p1.theta              = theta;
    p1.psi                = psi;
    p1.wx                 = wx;
    p1.wy                 = wy;
    p1.wz                 = wz;
    p1.w_bo               = w_bo;
    p1.A                  = A;
    p1.singularity_clamps = singularity_clamps;
end
