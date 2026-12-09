function [u, raw] = course_actuation(meas, x, w, ref, P)
%COURSE_ACTUATION Convert the four integrated LQR commands to thrust and body torque.
%   raw is the requested [T; nx; ny; nz]. The plant receives the clipped vector u.
if P.use_kf
    eta = meas(1:3); omega = meas(4:6);
else
    eta = x(7:9); omega = x(10:12);
end

Q = euler_kin(eta);
[Q, Qdot] = euler_kin(eta, Q*omega);
if P.use_Qapprox
    Q = eye(3);
    Qdot = zeros(3);
end

% Project thrust onto the NED vertical. The floor avoids division near 90 degrees.
vertical = max(cos(eta(1))*cos(eta(2)), 0.05);
T = (P.m*P.g + w(1))/vertical;
eta_dd = P.J\w(2:4);
% The base controller builds trim through w. The bonus run adds disturbance compensation.
if P.ff_wind
    T = T - P.m*ref(9)/vertical;
    eta_dd(1:2) = eta_dd(1:2) + ref(17:18);
end
n = P.J*(Q\(eta_dd - Qdot*omega)) + cross(omega, P.J*omega);

raw = [T; n];
u = [min(max(T, 0), P.Tmax); min(max(n, -P.nmax), P.nmax)];
end
