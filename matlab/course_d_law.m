function [wd, zd] = course_d_law(meas, x, feedback, ref, z, P)
%COURSE_D_LAW Rates for the four actuator integrators and six derivative filters.
%   feedback carries the Kalman state [position; velocity; disturbance].
%   Attitude and body rates come from the AHRS and gyros in estimated mode.
if P.use_kf
    p = feedback(1:3);
    v = feedback(4:6);
    eta = meas(1:3);
    omega = meas(4:6);
else
    p = x(1:3);
    v = x(4:6);
    eta = x(7:9);
    omega = x(10:12);
end

c = cos(eta(3)); s = sin(eta(3));
Rt = [c, s, 0; -s, c, 0; 0, 0, 1];
rate = euler_kin(eta)*omega;
e = Rt*(p - ref(1:3));
% The heading frame rotates with the vehicle, so its derivative includes yaw rate.
rotation = rate(3)*[-e(2); e(1); 0];
de = Rt*(v - ref(4:6)) - rotation;
e = min(max(e,-1),1);
de = min(max(de,-2),2);

etaerr = eta - [0;0;ref(10)];
etaerr = atan2(sin(etaerr), cos(etaerr));
attitudeRateError = rate - [0;0;ref(11)];
% Only the wind feed-forward experiment supplies roll and pitch references.
if P.ff_wind
    etaerr(1:2) = etaerr(1:2) - ref(13:14);
    attitudeRateError(1:2) = attitudeRateError(1:2) - ref(15:16);
end

% Filtering the measured rates gives acceleration feedback without differentiating raw samples.
zd = ([de; attitudeRateError] - z)/P.eps_d;

% Gain columns follow the state order in lin_hover: integral, position,
% velocity, attitude, and Euler rate. Only yaw has an attitude integral.
wd = -P.K(:,1:4)*[e; etaerr(3)] - P.K(:,5:7)*de ...
     -P.K(:,8:10)*zd(1:3) - P.K(:,11:13)*attitudeRateError - P.K(:,14:16)*zd(4:6);
end
