function [mode, sup] = acc_supervisor(mode, dwell, p, lead_valid, d, vrel, v_ego, ttc)
%ACC_SUPERVISOR  Mode supervisor with dwell-time hysteresis.
%
%   Modes
%     0  CRUISE      no target in range, track the set speed
%     1  FOLLOW      target present, maintain the time headway
%     2  EMERGENCY   TTC below the emergency threshold, AEB authority
%     3  STANDSTILL  ego stopped behind a stopped target
%
%   Entering EMERGENCY is immediate; leaving it requires both a recovered
%   TTC and the dwell time. Everything else is dwell-filtered so the mode
%   signal does not chatter at the threshold.

d_ref = p.acc.standstill_gap + p.acc.headway * v_ego;

% CRUISE <-> FOLLOW is a Schmitt trigger. Acquiring a target uses the narrow
% band, releasing it the wide one. With a single threshold a vehicle that has
% opened a gap while accelerating back to the set speed drops out of FOLLOW,
% accelerates further, re-acquires, and repeats -- a slow 0.5 Hz oscillation
% that no MPC gain can remove because it is the mode signal, not the control,
% that is switching.
if mode == 1
    follow_band = p.safety.follow_leave_margin;
else
    follow_band = p.safety.follow_enter_margin;
end

if ~lead_valid
    target = 0;
elseif ttc < p.safety.ttc_emergency
    target = 2;
elseif v_ego < p.safety.standstill_speed && d < d_ref + 5 && ...
       vrel < p.safety.resume_vrel
    target = 3;
elseif d < d_ref + follow_band || vrel < 0
    target = 1;
else
    target = 0;
end

if target == 2
    mode = 2;                       % never delay a safety intervention
    dwell = 0;
elseif target == 3 && (mode == 2 || mode == 3)
    mode = 3;
elseif target == mode
    dwell = dwell + p.Ts;
else
    dwell = dwell + p.Ts;
    leave_emergency = (mode == 2) && (ttc > 1.5 * p.safety.ttc_emergency);
    if dwell >= p.safety.mode_dwell || mode ~= 2 || leave_emergency
        mode = target;
        dwell = 0;
    end
end

sup.mode  = mode;
sup.dwell = dwell;
sup.d_ref = d_ref;
end
