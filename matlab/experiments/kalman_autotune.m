function result = kalman_autotune(projectRoot, refine)
%KALMAN_AUTOTUNE Tune the course rw9 filter with paired Simulink trials.
%   kalman_autotune(pwd) runs the grid and checks for a useful local descent.
%   kalman_autotune(pwd,false) runs only the grid and holdout validation.
arguments
    projectRoot (1,1) string = string(pwd)
    refine (1,1) logical = true
end

source = fullfile(projectRoot,'matlab');
kit = fullfile(projectRoot,'simulink','student_kit');
required = fullfile(kit, ["quad_arch.slx","mission_reference.m","euler_R.m"]);
assert(all(isfile(required)), 'Put the three course template files in %s.', kit);
assert(isfile(fullfile(source,'run_closed.m')), 'Pass the Aerial Robotics project root.');
addpath(source, fullfile(source,'experiments'), kit);

P = params();
assert(strcmp(P.kf.mode,'rw9'), 'This search requires the course rw9 filter.');
[~,~,gains] = lqr_design(P);
K = gains{P.lqr.rhos == P.lqr.flight_rho};
base = [P.kf.qa, P.kf.qd];
assert(all(isfinite(base) & base > 0), 'The two reference process scales must be positive.');
scales = [base/2; base; base*2];
logBounds = log(scales([1 3],:));
trainSeeds = unique([P.noise.seed_base, 1733], 'stable');
holdoutSeeds = setdiff([1009 2027 4093 8191], trainSeeds, 'stable');
holdoutSeeds = holdoutSeeds(1:3);
phaseWeights = [0.5 0.5];
flags = struct('use_est',true,'use_Qapprox',false,'ff_wind',false);

resultRoot = fullfile(projectRoot,'results');
if ~isfolder(resultRoot)
    mkdir(resultRoot);
end
[~,token] = fileparts(tempname(resultRoot));
outDir = fullfile(resultRoot, "kf_autotune_" + token);
mkdir(outDir);
fprintf('Kalman search outputs: %s\n', outDir);
if bdIsLoaded('quad_arch')
    assert(strcmp(get_param('quad_arch','Dirty'),'off'), ...
        'Save edits to the open quad_arch model before starting a search.');
end
build_course_model(P);

trials = table();
trainRuns = table();
holdoutRuns = table();
referenceRms = [];
baseIndex = evaluate(base, "baseline");
for a = 1:3
    for d = 1:3
        evaluate([scales(a,1) scales(d,2)], "grid");
    end
end
[bestScore, bestIndex] = min(trials.score);
assert(isfinite(bestScore), 'No grid candidate passed stability and development tilt checks. See %s.', outDir);

refinement = "disabled";
if refine
    [bestIndex, refinement] = refine_candidate(bestIndex);
end
devBest = [trials.qa(bestIndex), trials.qd(bestIndex)];
decision = "baseline_selected_by_search";
baseHoldout = validate(base, "baseline");
chosen = base;
holdoutScore = NaN;
if bestIndex ~= baseIndex
    candidateHoldout = validate(devBest, "candidate");
    before = mean([baseHoldout.wind_rms, baseHoldout.degraded_rms], 1);
    after = mean([candidateHoldout.wind_rms, candidateHoldout.degraded_rms], 1);
    holdoutScore = sum(phaseWeights.*(after ./ max(before, eps)));
    if ~candidateHoldout.feasible
        decision = "candidate_exceeded_holdout_tilt_limit";
    elseif candidateHoldout.worst_peak > baseHoldout.worst_peak
        decision = "candidate_increased_worst_holdout_degraded_peak";
    elseif baseHoldout.feasible && holdoutScore >= 1
        decision = "candidate_did_not_improve_holdout_score";
    else
        chosen = devBest;
        decision = "candidate_validated";
    end
end
if isequal(chosen, base) && ~baseHoldout.feasible
    chosen = [NaN NaN];
    decision = "no_validated_candidate";
end

result = struct('directory',outDir,'baseline',base,'development_best',devBest, ...
    'recommended',chosen,'decision',decision,'refinement',refinement, ...
    'development_best_score',trials.score(bestIndex), ...
    'candidate_holdout_score',holdoutScore,'baseline_passed_holdout_tilt',baseHoldout.feasible, ...
    'development_seeds',trainSeeds,'holdout_seeds',holdoutSeeds, ...
    'tilt_limit_rad',P.tiltmax,'outage_interval_s',P.mis.fix_loss, ...
    'score_weights',phaseWeights,'matlab_release',version('-release'));
save(fullfile(outDir,'summary.mat'),'result','trials','trainRuns','holdoutRuns','P');
fid = fopen(fullfile(outDir,'summary.json'),'w');
assert(fid >= 0, 'Cannot write the summary in %s.', outDir);
closeFile = onCleanup(@() fclose(fid)); %#ok<NASGU>
fprintf(fid,'%s\n',jsonencode(result,'PrettyPrint',true));
fprintf('Decision: %s. Recommended qa=%.6g, qd=%.6g.\n',decision,chosen);

    function index = evaluate(candidate, stage)
        % Cache repeated points and record every completed evaluation.
        if height(trials) > 0
            index = find(abs(log(trials.qa/candidate(1))) < 1e-10 & ...
                         abs(log(trials.qd/candidate(2))) < 1e-10, 1);
            if ~isempty(index), return; end
        end
        [config, filter] = design(candidate);
        hoverPole = NaN;
        try
            poles = course_hover_stability(config,K,filter);
            hoverPole = max(real(poles),[],'all');
        catch exception
            if ~startsWith(exception.message,'The full output-feedback hover loop is not Hurwitz')
                rethrow(exception);
            end
        end

        row = table(candidate(1),candidate(2),stage,hoverPole,NaN,NaN,NaN,NaN,Inf,false, ...
            'VariableNames',{'qa','qd','stage','hover_max_real_per_s','wind_rms_m', ...
            'degraded_rms_m','degraded_peak_m','worst_tilt_rad','score','feasible'});
        if isfinite(hoverPole) && hoverPole < 0
            rows = fly(config, filter, trainSeeds, stage, false);
            trainRuns = [trainRuns; rows];
            writetable(trainRuns, fullfile(outDir,'development_runs.csv'));
            summary = summarize(rows);
            rmsValues = [mean(summary.wind_rms), mean(summary.degraded_rms)];
            if isempty(referenceRms), referenceRms = max(rmsValues, eps); end
            row.wind_rms_m = rmsValues(1);
            row.degraded_rms_m = rmsValues(2);
            row.degraded_peak_m = summary.worst_peak;
            row.worst_tilt_rad = max(rows.peak_tilt_rad);
            row.feasible = summary.feasible;
            if row.feasible
                row.score = sum(phaseWeights.*(rmsValues ./ referenceRms));
            end
        elseif stage == "baseline"
            error('Baseline hover check failed. Restore the verified reference configuration.');
        end
        trials = [trials; row];
        index = height(trials);
        writetable(trials, fullfile(outDir,'candidates.csv'));
        fprintf('%s qa=%.6g qd=%.6g score=%.6g\n',stage,candidate,row.score);
    end

    function [index, status] = refine_candidate(index)
        % Accept a direction only when the two one-sided slopes agree.
        h = log(1.15);
        status = "no_accepted_refinement_step";
        for iteration = 1:2
            point = log([trials.qa(index), trials.qd(index)]);
            if any(point-h < logBounds(1,:) | point+h > logBounds(2,:))
                status = "stopped_at_grid_boundary";
                return
            end
            f0 = trials.score(index);
            slope = zeros(2,2);
            for axisIndex = 1:2
                offset = zeros(1,2);
                offset(axisIndex) = h;
                left = evaluate(exp(point-offset), "difference");
                right = evaluate(exp(point+offset), "difference");
                slope(:,axisIndex) = [(f0-trials.score(left))/h; ...
                    (trials.score(right)-f0)/h];
            end
            sameDirection = prod(slope,1) > 0;
            smooth = all(isfinite(slope),1) & sameDirection & ...
                abs(diff(slope,1,1)) <= 0.75*max(abs(slope),[],1);
            gradient = mean(slope,1);
            gradient(~smooth) = 0;
            if norm(gradient,inf) < 1e-6
                status = "no_consistent_local_descent";
                return
            end
            step = -h*gradient/norm(gradient,inf);
            for fraction = [1 0.5]
                proposal = min(max(point+fraction*step,logBounds(1,:)),logBounds(2,:));
                next = evaluate(exp(proposal), "descent");
                if trials.score(next) < f0
                    index = next;
                    break
                end
            end
            if trials.score(index) >= f0, return; end
            status = "accepted_descent_step";
        end
    end

    function [config, filter] = design(candidate)
        config = P;
        config.kf.qa = candidate(1);
        config.kf.qd = candidate(2);
        [~,~,~,~,~,~,~,filter] = kf_design(config);
    end

    function summary = validate(candidate, label)
        [config, filter] = design(candidate);
        rows = fly(config, filter, holdoutSeeds, label, true);
        holdoutRuns = [holdoutRuns; rows];
        writetable(holdoutRuns,fullfile(outDir,'holdout_runs.csv'));
        summary = summarize(rows);
    end

    function summary = summarize(rows)
        summary = struct('wind_rms',rows.track_rms_m(rows.scenario=="wind"), ...
            'degraded_rms',rows.degraded_rms_m(rows.scenario=="rtk_lost"), ...
            'worst_peak',max(rows.degraded_peak_m(rows.scenario=="rtk_lost")), ...
            'feasible',all(rows.peak_tilt_rad <= P.tiltmax));
    end

    function rows = fly(config, filter, seeds, label, allScenarios)
        % Match the course's five estimated-feedback cases on held-out seeds.
        cases = {
            "wind",        'mean_gust', [Inf Inf],         1,   1,   0;
            "rtk_lost",    'mean_gust', P.mis.fix_loss,    1,   1,   0;
            "nominal",     'none',      [Inf Inf],         1,   1,   0;
            "uncert_Jplus",'mean_gust', [Inf Inf],         1.2, 1.2, 0.02;
            "uncert_Jminus",'mean_gust',[Inf Inf],         1.2, 0.8, 0.02;
        };
        if ~allScenarios, cases = cases(1:2,:); end
        rows = table();
        for seed = seeds
            for c = 1:size(cases,1)
                fprintf('  %s seed=%d %s\n',label,seed,cases{c,1});
                options = struct('seed',seed,'wind_mode',cases{c,2}, ...
                    'fix_loss',cases{c,3},'m_scale',cases{c,4}, ...
                    'J_scale',cases{c,5},'in_delay',cases{c,6});
                o = run_closed(config,K,flags,filter,options);
                stats = metrics(o,config,filter);
                windowRms = NaN; windowPeak = NaN; degradedCoverage = NaN;
                if cases{c,1} == "rtk_lost"
                    mask = o.t >= P.mis.fix_loss(1) & o.t < P.mis.fix_loss(2);
                    assert(any(mask) && all(o.fix(mask) >= 0 & o.fix(mask) <= 0.5), ...
                        'The requested outage window was not logged in degraded mode.');
                    errorNorm = vecnorm(o.p(mask,:) - o.ref(mask,1:3),2,2);
                    windowRms = sqrt(mean(errorNorm.^2));
                    windowPeak = max(errorNorm);
                    degradedCoverage = stats.cov3.degraded.frac;
                end
                row = table(config.kf.qa,config.kf.qd,label,seed,cases{c,1},stats.pos_rms, ...
                    windowRms,windowPeak,stats.tilt_max,stats.est_rms(1),stats.est_rms(3), ...
                    stats.cov3.good.frac,degradedCoverage, ...
                    'VariableNames',{'qa','qd','stage','seed','scenario','track_rms_m', ...
                    'degraded_rms_m','degraded_peak_m','peak_tilt_rad','position_est_rmse_m', ...
                    'disturbance_est_rmse_mps2','rtk_3sigma_fraction','degraded_3sigma_fraction'});
                rows = [rows; row];
            end
        end
    end
end
