function mdl = build_course_model(P)
%BUILD_COURSE_MODEL Complete the supplied model from its original block layout.
root = fileparts(fileparts(mfilename('fullpath')));
kit = fullfile(root, 'simulink', 'student_kit');
addpath(kit);
mdl = 'quad_arch';
if bdIsLoaded(mdl), close_system(mdl, 0); end
load_system(fullfile(kit, [mdl '.slx']));
set_param(mdl, 'InitFcn', '');
gnss = [mdl '/RTK GNSS'];
assert(getSimulinkBlockHandle([gnss '/Standard GNSS noise']) ~= -1, ...
    'Install the 27 November 2026 student kit, which has separate GNSS noise blocks.');

% Keep the course block interfaces; implement their equations in the MATLAB files below.
chart(mdl, 'Controller/D law', [
    "function [w_dot,z_dot] = d_law(meas,x,xhat,ref,z,P)"
    "[w_dot,z_dot] = course_d_law(meas,x,xhat,ref,z,P);"
    "end"]);
chart(mdl, 'Controller/Thrust and torque laws', [
    "function [u,T,raw] = act_law(meas,x,ulin,ref,P)"
    "[u,raw] = course_actuation(meas,x,ulin,ref,P);"
    "T = u(1);"
    "end"]);
chart(mdl, 'Kalman filter/Filter equation', [
    "function xh_dot = filter_eq(xh,T,meas,y,fix,P)"
    "xh_dot = course_filter(xh,T,meas,y,fix,P);"
    "end"]);
chart(mdl, 'RTK GNSS/Receiver', [
    "function [y,fix] = receiver(x,t,n,n_deg,P)"
    "if t < P.deg_t0 || t >= P.deg_t1"
    "    fix = 1; y = x(1:3) + n(:);"
    "elseif P.no_fix"
    "    fix = -1; y = zeros(3,1);"
    "else"
    "    fix = 0; y = x(1:3) + n_deg(:);"
    "end"
    "end"]);
chart(mdl, 'Quadrotor/Rigid-body model', [
    "function xdot = dynamics(x,u,vw,P)"
    "xdot = course_plant_rate(x,u,vw,P);"
    "end"]);

set_param([mdl '/AHRS + gyros/AHRS noise'], 'seed', 'P.seed_ahrs');
set_param([mdl '/AHRS + gyros/Gyro noise'], 'seed', 'P.seed_gyro');
set_param([gnss '/RTK noise'], 'seed', 'P.seed_gnss');
set_param([gnss '/Standard GNSS noise'], 'seed', 'P.seed_gnss_deg');
set_param([mdl '/Wind/White noise'], 'seed', 'P.seed_wind', ...
    'Cov', 'P.gust_on*2*P.gust_sd^2/P.gust_tau*[1 1 1]');

% Only the plant sees the actuator delay. The observer uses commanded thrust.
add_block('simulink/Continuous/Transport Delay', [mdl '/Actuator delay'], ...
    'DelayTime', 'P.delay', 'InitialOutput', '[P.m*P.g;0;0;0]', ...
    'Position', [555 105 610 135]);
delete_line(mdl, 'Controller/1', 'Quadrotor/1');
add_line(mdl, 'Controller/1', 'Actuator delay/1', 'autorouting', 'on');
add_line(mdl, 'Actuator delay/1', 'Quadrotor/1', 'autorouting', 'on');

% The bonus branch uses the last three Kalman states (estimated disturbance).
% Position and velocity still reach the controller on the original feedback line.
add_block('simulink/Signal Routing/Demux', [mdl '/Split estimate'], ...
    'Outputs', '[6 3]', 'Position', [740 520 755 560]);
add_block('simulink/Sinks/Terminator', [mdl '/Discard position and velocity'], ...
    'Position', [780 515 805 535]);
add_line(mdl, 'Kalman filter/1', 'Split estimate/1', 'autorouting', 'on');
add_line(mdl, 'Split estimate/1', 'Discard position and velocity/1', 'autorouting', 'on');

add_block('simulink/Continuous/State-Space', [mdl '/Smooth disturbance'], ...
    'A', 'kron([-1 0 0;1 -1 0;0 1 -1],eye(3))', ...
    'B', '[eye(3);zeros(6,3)]', ...
    'C', 'kron([0 0 1;0 1 -1;1 -2 1],eye(3))', ...
    'D', 'zeros(9,3)', 'X0', 'zeros(9,1)', 'Position', [810 550 880 585]);
add_block('simulink/User-Defined Functions/MATLAB Function', [mdl '/Reference feedforward'], ...
    'Position', [200 210 305 258]);
refChart = chart(mdl, 'Reference feedforward', [
    "function out = reference_ff(ref,d,P)"
    "out = course_feedforward(ref,d,P);"
    "end"]);
parameter = refChart.find('-isa', 'Stateflow.Data', 'Name', 'P');
parameter.Scope = 'Parameter';
delete_line(mdl, 'Reference/1', 'Controller/3');
add_line(mdl, 'Reference/1', 'Reference feedforward/1', 'autorouting', 'on');
add_line(mdl, 'Split estimate/2', 'Smooth disturbance/1', 'autorouting', 'on');
add_line(mdl, 'Smooth disturbance/1', 'Reference feedforward/2', 'autorouting', 'on');
add_line(mdl, 'Reference feedforward/1', 'Controller/3', 'autorouting', 'on');

% Log command and applied input separately for the 20 ms delay experiments.
src = {'Reference/1', 'Quadrotor/1', 'Wind/1', 'RTK GNSS/1', 'RTK GNSS/2', ...
       'AHRS + gyros/1', 'Kalman filter/1', 'Controller/1', 'Actuator delay/1'};
names = {'ref','state','wind','p_meas','fix','meas','kf','command','applied'};
for k = 1:numel(names)
    log_signal(mdl, src{k}, names{k}, 1000, 40+38*k);
end
log_signal([mdl '/Controller'], 'Input integrators/1', 'w', 690, 125);
log_signal([mdl '/Controller'], 'Thrust and torque laws/3', 'raw_command', 690, 160);
set_param(mdl, 'Solver', 'ode4', 'FixedStep', 'P.h', 'StopTime', 'P.t_end', ...
    'SignalLogging', 'off', 'SaveOutput', 'off', 'SaveTime', 'off', ...
    'AlgebraicLoopMsg', 'error', 'ReturnWorkspaceOutputs', 'on');
% Lay out the completed diagram after adding the bonus path and logging taps.
Simulink.BlockDiagram.arrangeSystem([mdl '/Controller'],'FullLayout','true');
Simulink.BlockDiagram.arrangeSystem(mdl,'FullLayout','true');
dest = fullfile(root, 'simulink', [mdl '.slx']);
save_system(mdl, dest);
% The course template has the same filename. Resolve future opens to this copy.
addpath(fileparts(dest),'-begin');
fprintf('Built course model: %s (ode4, default %.3g s)\n', dest, P.sim.dt);
end

function c = chart(mdl, name, code)
r = sfroot;
c = r.find('-isa', 'Stateflow.EMChart', 'Path', [mdl '/' name]);
assert(isscalar(c), 'Expected one MATLAB Function block: %s', name);
c.Script = char(join(code, newline));
end

function log_signal(system, source, name, x, y)
block = ['log_' name];
add_block('simulink/Sinks/To Workspace', [system '/' block], ...
    'VariableName', block, 'SaveFormat', 'Timeseries', 'ShowName', 'off', ...
    'Position', [x y x+110 y+25]);
add_line(system, source, [block '/1'], 'autorouting', 'on');
end
