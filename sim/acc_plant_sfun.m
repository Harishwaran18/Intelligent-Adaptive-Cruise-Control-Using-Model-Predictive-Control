function acc_plant_sfun(block)
%ACC_PLANT_SFUN  Level-2 MATLAB S-Function wrapper for the ego-vehicle plant.
%
%   Calls the same ACC_PLANT_STEP integrator used by the MATLAB reference,
%   so the Simulink model reproduces the nonlinear vehicle behaviour
%   (aerodynamic drag, rolling resistance, rate-limited drive and brake
%   paths) without re-implementing it in blocks.
%
%   Input  (1x1): acceleration command [m/s^2]
%   Output (4x1): [v, a, s, a_meas]

setup(block);
end

% ------------------------------------------------------------------------
function setup(block)
block.NumInputPorts  = 1;
block.NumOutputPorts = 1;

block.SetPreCompInpPortInfoToDynamic;
block.SetPreCompOutPortInfoToDynamic;

block.InputPort(1).Dimensions        = 1;
block.InputPort(1).DatatypeID        = 0;
block.InputPort(1).Complexity        = 'Real';
block.InputPort(1).DirectFeedthrough = true;
block.InputPort(1).SamplingMode      = 'Sample';

block.OutputPort(1).Dimensions   = 4;
block.OutputPort(1).DatatypeID   = 0;
block.OutputPort(1).Complexity   = 'Real';
block.OutputPort(1).SamplingMode = 'Sample';

block.SampleTimes = [0.1 0];

block.RegBlockMethod('Start',     @Start);
block.RegBlockMethod('Outputs',   @Outputs);
block.RegBlockMethod('Terminate', @Terminate);
end

% ------------------------------------------------------------------------
function Start(~)
global ACC_SF_PLANT ACC_SF_P
ACC_SF_P = evalin('base', 'acc_p');
ACC_SF_PLANT = struct('s', 0, 'v', evalin('base', 'acc_ego_v0'), ...
                      'a', 0, 'a_meas', 0);
end

% ------------------------------------------------------------------------
function Outputs(block)
global ACC_SF_PLANT ACC_SF_P
veh = acc_plant_step(ACC_SF_PLANT, block.InputPort(1).Data(1), ACC_SF_P);
ACC_SF_PLANT = veh;
block.OutputPort(1).Data = [veh.v; veh.a; veh.s; veh.a_meas];
end

% ------------------------------------------------------------------------
function Terminate(~)
global ACC_SF_PLANT
ACC_SF_PLANT = [];
end
