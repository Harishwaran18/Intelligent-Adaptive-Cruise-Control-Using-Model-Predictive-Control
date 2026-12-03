function scn = acc_scenarios(name)
%ACC_SCENARIOS  Library of reproducible ACC traffic scenarios.
%
%   SCN = ACC_SCENARIOS()        returns the full cell array of scenarios
%   SCN = ACC_SCENARIOS(NAME)    returns a single scenario struct
%
%   Each scenario carries its own acceptance criteria so the validation
%   suite can decide pass/fail without a human in the loop.
%
%   Lead acceleration is defined as a function of time and integrated
%   offline, which makes every run bit-for-bit reproducible and lets the
%   same trajectory feed the Simulink model through From Workspace blocks.

all = { steady_cruise(), follow_constant(), lead_slowdown(), ...
        lead_emergency_brake(), emergency_stop(), cut_in(), stop_and_go(), ...
        noise_stress() };

if nargin == 0 || isempty(name)
    scn = all;
    return;
end

scn = [];
for i = 1:numel(all)
    if strcmp(all{i}.name, name)
        scn = all{i};
        return;
    end
end
error('acc_scenarios:unknown', 'Unknown scenario "%s".', name);
end

% ------------------------------------------------------------------------
function s = steady_cruise()
s.name        = 'steady_cruise';
s.title       = 'Clear road: 22 -> 30 m/s speed step';
s.duration    = 60;
s.v_set       = 30;
s.ego_v0      = 22;
s.lead_exists = false;
s.lead_v0     = 0;
s.lead_gap0   = 0;
s.appear_time = 0;
s.lead_accel  = @(t) 0;
s.criteria    = struct('max_speed_rmse', 0.5, ...
                       'max_speed_overshoot', 1.5, ...
                       'min_gap', -Inf, ...
                       'max_v_std', 0.2, ...
                       'max_jerk', 5.0);
end

function s = follow_constant()
s.name        = 'follow_constant';
s.title       = 'Constant-speed lead at 25 m/s, 60 m initial gap';
s.duration    = 70;
s.v_set       = 30;
s.ego_v0      = 25;
s.lead_exists = true;
s.lead_v0     = 25;
s.lead_gap0   = 60;
s.appear_time = 0;
s.lead_accel  = @(t) 0;
s.criteria    = struct('min_gap', 4.0, ...
                       'max_gap_error', 3.0, ...
                       'max_v_std', 0.2, ...
                       'max_jerk', 5.0);
end

function s = lead_slowdown()
s.name        = 'lead_slowdown';
s.title       = 'Lead decelerates 28 -> 16 m/s between 15 s and 23 s';
s.duration    = 70;
s.v_set       = 30;
s.ego_v0      = 28;
s.lead_exists = true;
s.lead_v0     = 28;
s.lead_gap0   = 70;
s.appear_time = 0;
s.lead_accel  = @(t) -1.5 * (t >= 15 && t < 23);
s.criteria    = struct('min_gap', 4.0, ...
                       'max_gap_error', 4.0, ...
                       'max_v_std', 0.2, ...
                       'max_jerk', 5.0);
end

function s = lead_emergency_brake()
s.name        = 'lead_emergency_brake';
s.title       = 'Lead emergency braking -6 m/s^2 from 25 m/s at 12 s';
s.duration    = 50;
s.v_set       = 28;
s.ego_v0      = 25;
s.lead_exists = true;
s.lead_v0     = 25;
s.lead_gap0   = 45;          % at the 1.4 s reference, so t = 0 is in steady state
s.appear_time = 0;
s.lead_accel  = @(t) -6.0 * (t >= 12 && t < 14.5);
s.criteria    = struct('min_gap', 5.0, ...
                       'min_decel', -5.0, ...
                       'max_gap_error', 6.0, ...
                       'max_v_std', 0.3, ...
                       'max_jerk', 22.0);
end

function s = cut_in()
s.name        = 'cut_in';
s.title       = 'Slower vehicle cuts in at 20 m gap, 20 m/s, at 12 s';
s.duration    = 60;
s.v_set       = 30;
s.ego_v0      = 30;
s.lead_exists = true;
s.lead_v0     = 20;
s.lead_gap0   = 140;          % gives exactly 20 m at t = 12 s
s.appear_time = 12;
s.lead_accel  = @(t) 1.0 * (t >= 12 && t < 17);
s.criteria    = struct('min_gap', 4.0, ...
                       'max_gap_error', 4.0, ...
                       'max_v_std', 0.3, ...
                       'max_jerk', 20.5);  % a cut-in at 10 m/s closing is an
                                           %   intervention: the envelope drives
                                           %   at the 20 m/s^3 emergency slew
end

function s = stop_and_go()
s.name        = 'stop_and_go';
s.title       = 'Stop-and-go: lead stops at 17 s and restarts at 40 s';
s.duration    = 80;
s.v_set       = 25;
s.ego_v0      = 18;
s.lead_exists = true;
s.lead_v0     = 18;
s.lead_gap0   = 45;
s.appear_time = 0;
s.lead_accel  = @(t) -3.6 * (t >= 12 && t < 17) + 2.14 * (t >= 40 && t < 47);
s.criteria    = struct('min_gap', 3.0, ...
                       'max_gap_error', 4.0, ...
                       'max_v_std', 0.2, ...
                       'max_jerk', 8.2);   % = the 8 m/s^3 brake-release limit
                                           %   plus margin; the pull-away leg
                                           %   releases a -6.5 m/s^2 command
end

function s = emergency_stop()
% Euro-NCAP-style CCRs: a stationary lead while the ego is at 30 m/s. Stopping
% from 30 m/s at -8 m/s^2 takes 56 m, plus the jerk ramp-in and the actuator
% lag. At 75 m the approach is tight enough that the TTC does drop through the
% 2 s threshold -- the scenario exercises the AEB, not just the envelope. This is the case that exercises the AEB envelope
% end to end: EMERGENCY from the first sample, then STANDSTILL hold.
%
% The start has to be feasible. An earlier version put the lead 30 m ahead at
% the same speed, which is below the 47 m time-headway reference: the ego
% braked at -8 m/s^2 from t = 0 to restore the gap, so the "emergency" was
% mostly an artefact of the initial condition.
s.name        = 'emergency_stop';
s.title       = 'Stationary lead 75 m ahead, ego at 30 m/s: AEB to rest';
s.duration    = 30;
s.v_set       = 30;
s.ego_v0      = 30;
s.lead_exists = true;
s.lead_v0     = 0;
s.lead_gap0   = 75;
s.appear_time = 0;
s.lead_accel  = @(t) 0.0;
s.criteria    = struct('min_gap', 2.0, ...
                       'min_decel', -7.5, ...
                       'max_gap_error', 12.0, ...
                       'max_v_std', 1.0, ...
                       'max_jerk', 25.0);
end

function s = noise_stress()
s.name        = 'noise_stress';
s.title       = 'Follow with 3x sensor noise and 2-frame radar delay';
s.duration    = 70;
s.v_set       = 30;
s.ego_v0      = 25;
s.lead_exists = true;
s.lead_v0     = 25;
s.lead_gap0   = 55;
s.appear_time = 0;
s.lead_accel  = @(t) -2.0 * (t >= 20 && t < 28);
s.overrides   = struct('sensor', struct('noise_gap', 0.75, ...
                                        'noise_vrel', 0.45, ...
                                        'noise_speed', 0.30, ...
                                        'delay', 2));
s.criteria    = struct('min_gap', 3.0, ...
                       'max_gap_error', 8.0, ...
                       'max_v_std', 0.4, ...
                       'max_jerk', 6.0);
end
