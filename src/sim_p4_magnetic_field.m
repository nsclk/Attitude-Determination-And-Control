function p4 = sim_p4_magnetic_field(params)
% SIM_P4_MAGNETIC_FIELD Computes Earth's magnetic field vector H(t) in the
% orbit reference frame using the tilted dipole model and its unit direction
% cosines H_o(t) over N = 54000 steps (dt = 0.1 s).
%
% Mathematical consistency note (vs Problem 4 specification):
%   For an exact tilted dipole field in the orbit reference frame, the radial
%   component is:
%     H3(t) = (2*Me/r0^3) * ( sin(w0*t)*[cos(eps)*sin(i) - sin(eps)*cos(i)*cos(we*t)]
%                             + cos(w0*t)*sin(eps)*sin(we*t) )
%   which preserves the exact unit dipole axis invariant:
%     (H1/B0)^2 + (H2/B0)^2 + (H3/(2*B0))^2 == 1  (to machine precision ~1e-15).
%   (The reference sheet contains a print typo '- 2*sin(w0*t)*sin(eps)*sin(we*t)' in H3.)

    t   = params.t;
    Me  = params.Me;
    r0  = params.r0;
    w0  = params.w0;
    we  = params.we;
    inc = params.inc_rad;
    ep  = params.eps_rad;

    B0 = Me / (r0^3); % Characteristic dipole field strength [T = Wb/m^2]

    c_ep  = cos(ep);  s_ep  = sin(ep);
    c_inc = cos(inc); s_inc = sin(inc);

    c_w0t = cos(w0 * t); s_w0t = sin(w0 * t);
    c_wet = cos(we * t); s_wet = sin(we * t);

    common_term = c_ep * s_inc - s_ep * c_inc * c_wet;

    % Magnetic field components in orbit reference frame [T = Wb/m^2]
    H1 =  B0     * ( c_w0t .* common_term - s_w0t .* (s_ep * s_wet) );
    H2 = -B0     * ( c_ep * c_inc + s_ep * s_inc * c_wet );
    H3 = (2*B0)  * ( s_w0t .* common_term + c_w0t .* (s_ep * s_wet) );

    H     = [H1; H2; H3];
    H_mag = sqrt(H1.^2 + H2.^2 + H3.^2);

    % Unit direction cosines of Earth's magnetic field vector in orbit frame
    H_o = H ./ H_mag;

    p4.t     = t;
    p4.B0    = B0;
    p4.H     = H;
    p4.Hx    = H1;
    p4.Hy    = H2;
    p4.Hz    = H3;
    p4.H_mag = H_mag;
    p4.H_o   = H_o;
    p4.Hx0   = H_o(1, :);
    p4.Hy0   = H_o(2, :);
    p4.Hz0   = H_o(3, :);
end
