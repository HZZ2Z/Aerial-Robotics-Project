function compare_rtk_altitude(batch)
%COMPARE_RTK_ALTITUDE Tune and validate against the revised course baseline.
%   compare_rtk_altitude(batch) regenerates plots from an existing comparison.
root = fileparts(fileparts(fileparts(mfilename('fullpath'))));
addpath(fullfile(root,'matlab'),fullfile(root,'simulink','student_kit'));
P = params();
if nargin > 0
    folder = fullfile(root,'results',batch);
    summary = jsondecode(fileread(fullfile(folder,'summary.json')));
    before = load(fullfile(folder,'scenarios.mat'),'T');
    [~,baseTraces] = paired(P,[],[],P.noise.seed_base,before.T);
    candidateTraces = [];
    if strcmp(summary.decision,'candidate_accepted')
        after = load(fullfile(root,'results',[char(batch) '_candidate'],'scenarios.mat'),'T');
        [~,candidateTraces] = paired(P,[],[],P.noise.seed_base,after.T);
    end
    write_charts(folder,baseTraces,candidateTraces,P.mis.fix_loss,"Optimized");
    return
end
reference = [P.kf.qa P.kf.qd P.lqr.flight_rho P.lqr.emax(3)];
dev = [P.noise.seed_base 1733];
holdout = [1009 2027 4093 8191 16381];
batch = ['rtk_altitude_' char(datetime('now','Format','yyyyMMdd_HHmmss'))];
folder = fullfile(root,'results',batch);
mkdir(folder);
[K,M] = design(P);
course_hover_stability(P,K,M);
build_course_model(P);
baselineCore = run_scenarios(P,K,M,struct('execution_id',batch,'seed',dev(1)));
baseCore = core_summary(baselineCore,P,"baseline");
writetable(baseCore,fullfile(folder,'core.csv'));
[baseTrial,baseTraces] = paired(P,K,M,dev(1:1),baselineCore);
baseDev = [baseTrial; paired(P,K,M,dev(2),[])];
baseHold = paired(P,K,M,holdout,[]);
writetable([add_metadata(baseDev,0,"baseline","development",reference); ...
    add_metadata(baseHold,0,"baseline","holdout",reference)],fullfile(folder,'seed_comparison.csv'));
fprintf('BASELINE DONE %s: height RMS %.4f peak %.4f, wind RMS %.4f peak %.4f\n', ...
    batch,baseDev.altitude_rms_m(1),baseDev.altitude_peak_m(1), ...
    baseDev.wind_rms_m(1),baseDev.wind_peak_m(1));

trials = table();
development = table();
tunings = reference;
for qa = [0.05 0.10 0.20]
    for qd = [0.05 0.10 0.20 0.40 0.80]
        evaluate([qa qd reference(3:4)],"filter");
    end
end

shortlist = sortrows(trials(trials.stable & trials.within_limits,:), ...
    {'worst_altitude_peak_m','mean_altitude_rms_m','candidate'});
shortlist = shortlist.candidate(1:min(3,height(shortlist)));
for id = unique([0;shortlist],'stable').'
    anchor = tunings(id+1,:);
    for rho = [0.1 10]
        evaluate([anchor(1:2) rho anchor(4)],"rho");
    end
    for ez = [0.10 0.20 0.30]
        evaluate([anchor(1:3) ez],"altitude_weight");
    end
end

ranked = sortrows(trials(trials.development_pass,:), ...
    {'worst_altitude_peak_m','mean_altitude_rms_m','mean_wind_rms_m','candidate'});
decision = "no_candidate_passed_development";
selected = reference;
proposed = nan(1,4);
comparison = [add_metadata(baseDev,0,"baseline","development",reference); ...
    add_metadata(baseHold,0,"baseline","holdout",reference)];
if ~isempty(ranked)
    id = ranked.candidate(1);
    proposed = tunings(id+1,:);
    candidate = params(proposed);
    [K,M] = design(candidate);
    hold = paired(candidate,K,M,holdout,[]);
    devRows = development(development.candidate==id,:);
    comparison = [comparison; add_metadata(devRows(:,1:7),id,"candidate","development",proposed); ...
        add_metadata(hold,id,"candidate","holdout",proposed)];
    writetable(comparison,fullfile(folder,'seed_comparison.csv'));
    decision = "candidate_failed_holdout";
    if all(hold.within_limits) && wind_pass(hold,baseHold) ...
            && mean(hold.altitude_rms_m) < mean(baseHold.altitude_rms_m)-1e-6 ...
            && max(hold.altitude_peak_m) < max(baseHold.altitude_peak_m)-1e-6
        decision = "candidate_failed_core";
        candidateBatch = [batch '_candidate'];
        candidateCore = run_scenarios(candidate,K,M,struct('execution_id',candidateBatch,'seed',dev(1)));
        finalCore = core_summary(candidateCore,candidate,"candidate");
        writetable([baseCore;finalCore],fullfile(folder,'core.csv'));
        assert_paired_noise(baselineCore,candidateCore);
        if all(finalCore.within_limits)
            decision = "candidate_accepted";
            selected = proposed;
            [~,candidateTraces] = paired(candidate,K,M,dev(1),candidateCore);
            write_charts(folder,baseTraces,candidateTraces,P.mis.fix_loss,"Optimized");
        end
    end
end

if decision ~= "candidate_accepted"
    write_charts(folder,baseTraces,[],P.mis.fix_loss,"");
end
summary = struct('batch',batch,'baseline',reference,'proposed',proposed,'selected',selected, ...
    'decision',decision,'baseline_core_pass',all(baseCore.within_limits), ...
    'dt_s',P.sim.dt,'altitude_window_s',P.mis.fix_loss, ...
    'development_seeds',dev,'holdout_seeds',holdout);
fid = fopen(fullfile(folder,'summary.json'),'w');
assert(fid>=0,'Cannot save the tuning decision.');
closeSummary = onCleanup(@() fclose(fid)); %#ok<NASGU>
fprintf(fid,'%s\n',jsonencode(summary,'PrettyPrint',true));
fprintf('RTK COMPARISON DONE %s: %s, selected [%g %g %g %g]\n',batch,decision,selected);

    function evaluate(tuning,phase)
        if ismember(tuning,tunings,'rows'), return; end
        id = size(tunings,1);
        tunings(end+1,:) = tuning;
        C = params(tuning);
        [gain,filter] = design(C);
        stable = true;
        try
            course_hover_stability(C,gain,filter);
        catch exception
            if ~startsWith(exception.message,'The full output-feedback hover loop is not Hurwitz')
                rethrow(exception);
            end
            stable = false;
        end
        limits = false;
        accepted = false;
        scores = [inf inf inf];
        if stable
            rows = paired(C,gain,filter,dev,[]);
            tagged = add_metadata(rows,id,"candidate","development",tuning);
            development = [development;tagged];
            writetable(development,fullfile(folder,'development.csv'));
            scores = [max(rows.altitude_peak_m),mean(rows.altitude_rms_m),mean(rows.wind_rms_m)];
            limits = all(rows.within_limits);
            accepted = limits && wind_pass(rows,baseDev) ...
                && rows.altitude_rms_m(1) < baseDev.altitude_rms_m(1)-1e-6 ...
                && rows.altitude_peak_m(1) < baseDev.altitude_peak_m(1)-1e-6;
        end
        trial = table(id,phase,tuning(1),tuning(2),tuning(3),tuning(4),stable,limits, ...
            accepted,scores(1),scores(2),scores(3),'VariableNames', ...
            {'candidate','stage','qa','qd','rho','altitude_weight_scale_m','stable', ...
             'within_limits','development_pass','worst_altitude_peak_m','mean_altitude_rms_m','mean_wind_rms_m'});
        trials = [trials;trial];
        writetable(trials,fullfile(folder,'candidates.csv'));
        fprintf('CANDIDATE %d [%g %g %g %g] height peak %.3f RMS %.3f wind RMS %.3f pass %d\n', ...
            id,tuning,scores,accepted);
    end
end

function [K,M] = design(P)
[~,~,gains] = lqr_design(P);
K = gains{P.lqr.rhos == P.lqr.flight_rho};
[~,~,~,~,~,~,~,M] = kf_design(P);
end

function [rows,traces] = paired(P,K,M,seeds,core)
flags = struct('use_est',true,'use_Qapprox',false,'ff_wind',false);
rows = table();
for seed = seeds
    if isempty(core)
        options = struct('wind_mode','mean_gust','seed',seed);
        W = run_closed(P,K,flags,M,options);
        options.fix_loss = P.mis.fix_loss;
        R = run_closed(P,K,flags,M,options);
    else
        W = core(strcmp({core.case_id},'est_wind')).o;
        R = core(strcmp({core.case_id},'est_rtk_lost')).o;
    end
    dz = R.ref(:,3)-R.p(:,3);                     % height, NED z has the opposite sign
    window = R.t>=P.mis.fix_loss(1) & R.t<P.mis.fix_loss(2);
    assert(nnz(window)==round(diff(P.mis.fix_loss)/P.sim.dt) && all(R.fix(window)==0));
    e = vecnorm(W.p-W.ref(:,1:3),2,2);
    tilt = max([acos(min(1,max(-1,W.R(:,9)))); acos(min(1,max(-1,R.R(:,9))))]);
    rows = [rows;table(seed,sqrt(mean(dz(window).^2)),max(abs(dz(window))), ...
        sqrt(mean(e.^2)),max(e),tilt,tilt<=P.tiltmax,'VariableNames', ...
        {'seed','altitude_rms_m','altitude_peak_m','wind_rms_m','wind_peak_m','tilt_rad','within_limits'})];
    if nargout>1
        traces = struct('altitude_t',R.t,'altitude_error',dz,'wind_t',W.t,'wind_error',e);
    end
end
end

function rows = add_metadata(rows,id,label,split,tuning)
rows.candidate = repmat(id,height(rows),1);
rows.configuration = repmat(label,height(rows),1);
rows.split = repmat(split,height(rows),1);
rows.qa = repmat(tuning(1),height(rows),1);
rows.qd = repmat(tuning(2),height(rows),1);
rows.rho = repmat(tuning(3),height(rows),1);
rows.altitude_weight_scale_m = repmat(tuning(4),height(rows),1);
end

function pass = wind_pass(rows,base)
assert(isequal(rows.seed,base.seed),'Compare the same paired seeds in the same order.');
pass = all(rows.wind_rms_m <= base.wind_rms_m+1e-6 & rows.wind_peak_m <= base.wind_peak_m+1e-6);
end

function T = core_summary(cases,P,label)
T = table();
for c = cases
    m = c.M;
    limits = m.tilt_max<=P.tiltmax && m.T_min>=-1e-9 && m.T_max<=P.Tmax+1e-9 ...
        && all(m.n_peak<=P.lqr.nmax'+1e-9);
    T = [T;table(label,string(c.case_id),m.pos_rms,m.pos_max,m.hov_off_norm, ...
        m.est_rms(1),m.est_rms(2),m.est_rms(3),m.effort_rms,m.tilt_max,m.T_min,m.T_max, ...
        m.n_peak(1),m.n_peak(2),m.n_peak(3),limits,'VariableNames', ...
        {'configuration','case_id','rms_m','peak_m','hover_offset_m','position_est_rms_m', ...
         'velocity_est_rms_mps','disturbance_est_rms_mps2','effort_rms','tilt_rad', ...
         'min_thrust_N','max_thrust_N','roll_peak_Nm','pitch_peak_Nm','yaw_peak_Nm','within_limits'})];
end
end

function assert_paired_noise(before,after)
assert(isequal({before.case_id},{after.case_id}));
for k = 1:numel(before)
    A = before(k).o;
    B = after(k).o;
    assert(isequal(A.t,B.t) && isequal(A.ref,B.ref),'The paired time or reference differs.');
    assert(isequal(A.fix,B.fix) && isequal(A.vw,B.vw),'The paired wind or GNSS modes differ.');
    assert(max(abs((A.p_meas-A.p)-(B.p_meas-B.p)),[],'all')<1e-10,'The paired GNSS noise differs.');
    assert(max(abs((A.eta_meas-A.eta)-(B.eta_meas-B.eta)),[],'all')<1e-10,'The paired AHRS noise differs.');
end
end

function write_charts(folder,base,opt,window,label)
f = figure('Visible','off','Color','w','Position',[100 100 920 380]);
ax = axes(f);
plot(ax,base.altitude_t,base.altitude_error,'LineWidth',1.15,'DisplayName','Aligned baseline');
hold(ax,'on');
if ~isempty(opt)
    plot(ax,opt.altitude_t,opt.altitude_error,'LineWidth',1.15,'DisplayName',label);
end
xline(ax,window,':','HandleVisibility','off');
xlim(ax,[window(1)-2 window(2)+2]);
grid(ax,'on'); legend(ax,'Location','best');
xlabel(ax,'Time (s)'); ylabel(ax,'Height error (m)');
title(ax,'RTK degradation · height error');
exportgraphics(f,fullfile(folder,'rtk_altitude.png'),'Resolution',150);
cla(ax,'reset');
plot(ax,base.wind_t,base.wind_error,'LineWidth',1.15,'DisplayName','Aligned baseline');
hold(ax,'on');
if ~isempty(opt)
    plot(ax,opt.wind_t,opt.wind_error,'LineWidth',1.15,'DisplayName',label);
end
xlim(ax,[base.wind_t(1) base.wind_t(end)]);
grid(ax,'on'); legend(ax,'Location','best');
xlabel(ax,'Time (s)'); ylabel(ax,'3D tracking error (m)');
title(ax,'Normal RTK with wind · 3D tracking error');
exportgraphics(f,fullfile(folder,'wind_tracking.png'),'Resolution',150);
close(f);
end
