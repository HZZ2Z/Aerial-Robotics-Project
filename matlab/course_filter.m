function xd = course_filter(x, T, meas, y, fix, P)
%COURSE_FILTER Continuous observer for position, velocity and acceleration disturbance.
%   Receiver status is 1 for RTK, 0 for degraded GNSS and -1 for a total outage.
if fix > 0.5
    L = P.L_rtk;
elseif fix >= 0
    L = P.L_deg;
else
    L = zeros(9,3);  % No measurement update during a total outage.
end

% The observer knows the commanded thrust and measured attitude; mass is nominal.
R = euler_R(meas(1:3));
ua = -(T/P.m)*R(:,3) + [0; 0; P.g];
xd = P.A_kf*x + P.B_kf*ua + L*(y - P.C_kf*x);
end
