function sweep = tune_course_filter(P,K,core)
%TUNE_COURSE_FILTER Compare nearby process scales on paired development trials.
% R, the controller gain, solver, and each noise realization stay fixed.
qa = P.kf.qa;
qd = P.kf.qd;
scales = [qa qd; qa/2 qd; qa*2 qd; qa qd/2; qa qd*2];
wind = core(strcmp({core.case_id},'est_wind'));
outage = core(strcmp({core.case_id},'est_rtk_lost'));
flags = struct('use_est',true,'use_Qapprox',false,'ff_wind',false);
options = struct('wind_mode','mean_gust','seed',outage.seed);
fprintf('\nKalman sweep |   qa   qd | wind RMS  wind d RMS  degrade RMS  degrade peak  tilt deg\n');
for k = 1:size(scales,1)
    if k == 1
        W = wind.M;
        R = outage.M;
    else
        candidate = P;
        candidate.kf.qa = scales(k,1);
        candidate.kf.qd = scales(k,2);
        [~,~,~,~,~,~,~,filter] = kf_design(candidate);
        options.fix_loss = [inf inf];
        W = metrics(run_closed(candidate,K,flags,filter,options),candidate,filter);
        options.fix_loss = P.mis.fix_loss;
        R = metrics(run_closed(candidate,K,flags,filter,options),candidate,filter);
    end
    sweep(k) = struct('qa',scales(k,1),'qd',scales(k,2), ...
        'wind_tracking_rms',W.pos_rms,'wind_disturbance_rms',W.est_rms(3), ...
        'degraded_tracking_rms',R.pos_rms,'degraded_tracking_peak',R.pos_max, ...
        'degraded_max_tilt_deg',R.tilt_max*180/pi);
    fprintf('             | %4.2f %4.2f | %8.3f %11.3f %12.3f %13.3f %9.2f\n', ...
        scales(k,:),W.pos_rms,W.est_rms(3),R.pos_rms,R.pos_max,R.tilt_max*180/pi);
end
end
