function acc_controller_sfun(block)
%ACC_CONTROLLER_SFUN  Level-2 MATLAB S-Function wrapper for the ACC stack.
%
%   Wraps the same sensor-model -> estimator -> supervisor -> MPC -> safety
%   chain that ACC_SIMULATE runs, so the Simulink model and the MATLAB
%   reference share one implementation.
%
%   Input  (5x1): [gap_meas, vrel_meas, v_ego, a_ego, visible]
%   Output (6x1): [a_cmd, mode, ttc, gap_est, vrel_est, a_lead_est]
%
%   The controller state lives in the global ACC_SF_STATE because MATLAB
%   persistent variables are per-function and cannot be shared across the
%   S-Function callbacks. Initialisation reads ACC_SF_P from the base
%   workspace.

setup(block);
end

% ------------------------------------------------------------------------
function setup(block)
block.NumInputPorts  = 1;
block.NumOutputPorts = 1;

block.SetPreCompInpPortInfoToDynamic;
block.SetPreCompOutPortInfoToDynamic;

block.InputPort(1).Dimensions        = 5;
block.InputPort(1).DatatypeID        = 0;      % double
block.InputPort(1).Complexity        = 'Real';
block.InputPort(1).DirectFeedthrough = true;
block.InputPort(1).SamplingMode      = 'Sample';

block.OutputPort(1).Dimensions   = 6;
block.OutputPort(1).DatatypeID   = 0;
block.OutputPort(1).Complexity   = 'Real';
block.OutputPort(1).SamplingMode = 'Sample';

block.SampleTimes = [0.1 0];                   % discrete, Ts = 0.1 s

block.RegBlockMethod('Start',     @Start);
block.RegBlockMethod('Outputs',   @Outputs);
block.RegBlockMethod('Terminate', @Terminate);
end

% ------------------------------------------------------------------------
function Start(~)
global ACC_SF_STATE ACC_SF_P
ACC_SF_P = evalin('base', 'acc_p');
ACC_SF_STATE = acc_controller_init(ACC_SF_P);
end

% ------------------------------------------------------------------------
function Outputs(block)
global ACC_SF_STATE ACC_SF_P
c = ACC_SF_STATE;
p = ACC_SF_P;

u = block.InputPort(1).Data;
meas.gap     = u(1);
meas.vrel    = u(2);
meas.v_ego   = u(3);
meas.a_ego   = u(4);
meas.a_ego_true = u(4);
meas.visible = u(5) > 0.5;

[c, out] = acc_controller_step(c, meas, p);
ACC_SF_STATE = c;

y = [out.a_cmd; out.mode; out.ttc; out.gap_est; out.vrel_est; out.a_lead_est];
y(~isfinite(y)) = 0;                  % Simulink cannot propagate Inf
block.OutputPort(1).Data = y;
end

% ------------------------------------------------------------------------
function Terminate(~)
global ACC_SF_STATE
ACC_SF_STATE = [];
end
