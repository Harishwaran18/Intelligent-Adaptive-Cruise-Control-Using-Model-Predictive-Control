function mdl = build_acc_model(scn_name, opts)
%BUILD_ACC_MODEL  Generate the ACC-MPC Simulink model programmatically.
%
%   MDL = BUILD_ACC_MODEL() builds the model for the follow_constant
%   scenario and saves it to build/acc_mpc_model.slx.
%
%   MDL = BUILD_ACC_MODEL(SCN_NAME) uses another scenario from
%   ACC_SCENARIOS to populate the lead-vehicle From Workspace blocks.
%
%   The model is generated from code rather than shipped as a binary .slx
%   so that the architecture is reviewable in a diff and reproducible on
%   any machine. The block diagram is:
%
%       Lead scenario (From Workspace)
%                |
%       +--------+---------+
%       |                  |
%     gap, vrel          lead speed/accel
%       |                  |
%    [Sensor model]        |
%    noise, quantise,      |
%    transport delay       |
%       |                  |
%    [ACC controller]  <---+  (estimator -> supervisor -> MPC -> safety)
%       |
%    a_cmd
%       |
%    [Ego vehicle]  ->  v, a, s
%       |
%    [Logging / scopes]
%
%   Requires MATLAB + Simulink. The numerical core of the controller and
%   the plant is the same code that the Octave/MATLAB validation suite
%   exercises, so the two backends cannot drift apart.

if nargin < 1 || isempty(scn_name), scn_name = 'follow_constant'; end
if nargin < 2, opts = struct(); end
if ~isfield(opts, 'save_dir'), opts.save_dir = fullfile(fileparts(fileparts(mfilename('fullpath'))), 'build'); end
if ~isfield(opts, 'visible'),  opts.visible = 'off'; end

root = fileparts(fileparts(mfilename('fullpath')));
addpath(fullfile(root, 'src'));
addpath(fullfile(root, 'sim'));

% ---------------------------------------------------------------- data
p   = acc_params();
scn = acc_scenarios(scn_name);
tr  = acc_scenario_trajectory(scn, p);

present = zeros(size(tr.t));
if scn.lead_exists
    present(tr.t >= scn.appear_time) = 1;
end

lead_sig    = [tr.t(:), tr.s(:), tr.v(:), tr.a(:)];
present_sig = [tr.t(:), present(:)];

assignin('base', 'acc_p', p);
assignin('base', 'acc_ego_v0', scn.ego_v0);
assignin('base', 'lead_sig', lead_sig);
assignin('base', 'present_sig', present_sig);

mdl = 'acc_mpc_model';
if bdIsLoaded(mdl), close_system(mdl, 0); end
new_system(mdl);
open_system(mdl);

% ---------------------------------------------------------------- blocks
add_block('simulink/Sources/From Workspace', [mdl '/LeadScenario'], ...
          'VariableName', 'lead_sig', 'SampleTime', num2str(p.Ts), ...
          'Position', [30 100 120 140]);

add_block('simulink/Sources/From Workspace', [mdl '/TargetPresent'], ...
          'VariableName', 'present_sig', 'SampleTime', num2str(p.Ts), ...
          'Position', [30 180 120 220]);

add_block('simulink/Signal Routing/Demux', [mdl '/LeadDemux'], ...
          'Outputs', '3', 'Position', [160 100 165 140]);

add_block('simulink/Math Operations/Sum', [mdl '/GapSum'], ...
          'Inputs', '+-', 'Position', [220 90 240 130]);
add_block('simulink/Sources/Constant', [mdl '/LeadLength'], ...
          'Value', num2str(p.vehicle.length), 'Position', [220 150 260 180]);
add_block('simulink/Math Operations/Sum', [mdl '/GapLen'], ...
          'Inputs', '+-', 'Position', [290 90 310 130]);

add_block('simulink/Math Operations/Sum', [mdl '/VrelSum'], ...
          'Inputs', '+-', 'Position', [220 210 240 250]);

% ---- sensor model
add_block('simulink/Sources/Random Number', [mdl '/GapNoise'], ...
          'Mean', '0', 'Variance', num2str(p.sensor.noise_gap^2), ...
          'Seed', num2str(p.sensor.seed), 'SampleTime', num2str(p.Ts), ...
          'Position', [350 30 390 60]);
add_block('simulink/Math Operations/Sum', [mdl '/GapNoisy'], ...
          'Inputs', '++', 'Position', [350 90 370 130]);
add_block('simulink/Discontinuities/Quantizer', [mdl '/GapQuant'], ...
          'QuantizationInterval', num2str(p.sensor.quant_gap), ...
          'Position', [400 90 440 130]);
add_block('simulink/Discrete/Unit Delay', [mdl '/GapDelay'], ...
          'SampleTime', num2str(p.Ts), 'InitialCondition', '0', ...
          'Position', [460 90 500 130]);

add_block('simulink/Sources/Random Number', [mdl '/VrelNoise'], ...
          'Mean', '0', 'Variance', num2str(p.sensor.noise_vrel^2), ...
          'Seed', num2str(p.sensor.seed + 1), 'SampleTime', num2str(p.Ts), ...
          'Position', [350 160 390 190]);
add_block('simulink/Math Operations/Sum', [mdl '/VrelNoisy'], ...
          'Inputs', '++', 'Position', [350 210 370 250]);
add_block('simulink/Discrete/Unit Delay', [mdl '/VrelDelay'], ...
          'SampleTime', num2str(p.Ts), 'InitialCondition', '0', ...
          'Position', [460 210 500 250]);

add_block('simulink/Sources/Random Number', [mdl '/SpeedNoise'], ...
          'Mean', '0', 'Variance', num2str(p.sensor.noise_speed^2), ...
          'Seed', num2str(p.sensor.seed + 2), 'SampleTime', num2str(p.Ts), ...
          'Position', [350 280 390 310]);
add_block('simulink/Math Operations/Sum', [mdl '/SpeedNoisy'], ...
          'Inputs', '++', 'Position', [350 330 370 370]);

add_block('simulink/Logic and Bit Operations/Compare To Constant', [mdl '/InRange'], ...
          'relop', '<=', 'const', num2str(p.acc.detect_range), ...
          'Position', [350 400 400 430]);
add_block('simulink/Logic and Bit Operations/Logical Operator', [mdl '/Visible'], ...
          'Operator', 'AND', 'Inputs', '2', 'Position', [450 390 480 440]);

add_block('simulink/Signal Routing/Mux', [mdl '/MeasMux'], ...
          'Inputs', '5', 'Position', [540 80 545 430]);

% ---- controller
add_block('simulink/User-Defined Functions/Level-2 MATLAB S-Function', ...
          [mdl '/ACCController'], 'FunctionName', 'acc_controller_sfun', ...
          'Parameters', '', 'Position', [580 180 680 300]);

add_block('simulink/Signal Routing/Demux', [mdl '/CtrlDemux'], ...
          'Outputs', '6', 'Position', [720 180 725 300]);

% ---- plant
add_block('simulink/User-Defined Functions/Level-2 MATLAB S-Function', ...
          [mdl '/EgoVehicle'], 'FunctionName', 'acc_plant_sfun', ...
          'Parameters', '', 'Position', [760 60 860 140]);
add_block('simulink/Signal Routing/Demux', [mdl '/EgoDemux'], ...
          'Outputs', '4', 'Position', [900 60 905 140]);

% ---- logging
add_block('simulink/Signal Routing/Mux', [mdl '/LogMux'], ...
          'Inputs', '7', 'Position', [960 60 965 340]);
add_block('simulink/Sinks/To Workspace', [mdl '/Log'], ...
          'VariableName', 'acc_log', 'SaveFormat', 'Structure With Time', ...
          'SampleTime', num2str(p.Ts), 'Position', [1000 150 1060 200]);

% Ports that exist but have no consumer. Simulink refuses to compile a model
% with a dangling output, so every unused port is terminated explicitly:
% the true lead acceleration (the estimator derives its own), the estimated
% lead acceleration, and the noisy ego acceleration (the controller uses the
% plant acceleration).
add_block('simulink/Sinks/Terminator', [mdl '/LeadAccelTerm'], ...
          'Position', [220 300 240 320]);
add_block('simulink/Sinks/Terminator', [mdl '/EgoAMeasTerm'], ...
          'Position', [940 170 960 190]);
add_block('simulink/Sinks/Terminator', [mdl '/LeadAccelEstTerm'], ...
          'Position', [740 320 760 340]);

% ---------------------------------------------------------------- wiring
add_line(mdl, 'LeadScenario/1', 'LeadDemux/1');
add_line(mdl, 'TargetPresent/1', 'Visible/1');

add_line(mdl, 'LeadDemux/1', 'GapSum/1');
add_line(mdl, 'LeadDemux/3', 'LeadAccelTerm/1');
add_line(mdl, 'EgoDemux/3',   'GapSum/2');
add_line(mdl, 'GapSum/1',     'GapLen/1');
add_line(mdl, 'LeadLength/1', 'GapLen/2');

add_line(mdl, 'LeadDemux/2', 'VrelSum/1');
add_line(mdl, 'EgoDemux/1',  'VrelSum/2');

add_line(mdl, 'GapLen/1',   'GapNoisy/1');
add_line(mdl, 'GapNoise/1', 'GapNoisy/2');
add_line(mdl, 'GapNoisy/1', 'GapQuant/1');
add_line(mdl, 'GapQuant/1', 'GapDelay/1');

add_line(mdl, 'VrelSum/1',   'VrelNoisy/1');
add_line(mdl, 'VrelNoise/1', 'VrelNoisy/2');
add_line(mdl, 'VrelNoisy/1', 'VrelDelay/1');

add_line(mdl, 'EgoDemux/1',  'SpeedNoisy/1');
add_line(mdl, 'SpeedNoise/1','SpeedNoisy/2');

add_line(mdl, 'GapLen/1', 'InRange/1');
add_line(mdl, 'InRange/1', 'Visible/2');

add_line(mdl, 'GapDelay/1',   'MeasMux/1');
add_line(mdl, 'VrelDelay/1',  'MeasMux/2');
add_line(mdl, 'SpeedNoisy/1', 'MeasMux/3');
add_line(mdl, 'EgoDemux/2',   'MeasMux/4');
add_line(mdl, 'Visible/1',    'MeasMux/5');

add_line(mdl, 'MeasMux/1',      'ACCController/1');
add_line(mdl, 'ACCController/1','CtrlDemux/1');

add_line(mdl, 'CtrlDemux/1', 'EgoVehicle/1');
add_line(mdl, 'EgoVehicle/1','EgoDemux/1');
add_line(mdl, 'EgoDemux/4',  'EgoAMeasTerm/1');

add_line(mdl, 'EgoDemux/1', 'LogMux/1');
add_line(mdl, 'GapLen/1',   'LogMux/2');
add_line(mdl, 'CtrlDemux/1','LogMux/3');
add_line(mdl, 'CtrlDemux/2','LogMux/4');
add_line(mdl, 'CtrlDemux/3','LogMux/5');
add_line(mdl, 'CtrlDemux/4','LogMux/6');    % gap estimate
add_line(mdl, 'CtrlDemux/5','LogMux/7');    % relative-speed estimate
add_line(mdl, 'CtrlDemux/6','LeadAccelEstTerm/1');
add_line(mdl, 'LogMux/1',   'Log/1');

% ---------------------------------------------------------------- config
set_param(mdl, 'Solver', 'FixedStepDiscrete');
set_param(mdl, 'FixedStep', num2str(p.Ts));
set_param(mdl, 'StopTime', num2str(scn.duration));
set_param(mdl, 'SolverName', 'FixedStepDiscrete');
set_param(mdl, 'StartTime', '0');

try
    set_param(mdl, 'ZoomFactor', 'FitSystem');
    set_param(mdl, 'SimulationCommand', 'update');
catch
    % cosmetic only
end

% ---------------------------------------------------------------- save
if ~exist(opts.save_dir, 'dir'), mkdir(opts.save_dir); end
outfile = fullfile(opts.save_dir, [mdl '.slx']);
save_system(mdl, outfile);

fprintf('Built %s for scenario "%s" (%d blocks)\n', outfile, scn_name, ...
        numel(find_system(mdl, 'SearchDepth', 1, 'Type', 'Block')));
end
