function [c, out] = acc_controller_step(c, meas, p)
%ACC_CONTROLLER_STEP  One sample of the complete ACC signal chain.
%
%   sensor estimate -> risk assessment -> mode supervisor -> MPC -> safety
%   filter -> actuator command.
%
%   MEAS fields: gap, vrel, v_ego, a_ego, visible
%   OUT fields : a_cmd, mode, ttc, d_ref, estimates, solver diagnostics

% ---------------- 1. state estimation
[c.kf, est] = acc_kf_step(c.kf, meas, meas.a_ego_true, p);

gap_est = est.gap;
if ~isfinite(gap_est), gap_est = p.acc.detect_range; end
if gap_est < 0, gap_est = 0; end
if gap_est > 1e4, gap_est = 1e4; end

% ---------------- 2. collision-risk assessment (only with a valid target)
if est.valid
    sf = acc_safety(gap_est, est.vrel, meas.v_ego, c.a_lead_f, p);
else
    sf = struct('ttc', Inf, 'closing', 0, 'a_req', 0, ...
                'warn', false, 'critical', false);
end

% ---------------- 3. mode supervisor
[c.mode, sup] = acc_supervisor(c.mode, c.dwell, p, est.valid, ...
                               gap_est, est.vrel, meas.v_ego, sf.ttc);
c.dwell = sup.dwell;

% ---------------- 4. speed reference for the MPC
% EMERGENCY keeps the normal reference: the braking authority comes from the
% safety envelope and the gap constraint, not from asking the MPC to stop.
% Targeting zero in EMERGENCY made the ego brake to a standstill while the
% lead was still rolling, which then required a long, oscillatory recovery.
% Only STANDSTILL asks for zero.
v_ref = p.acc.v_set;
if est.valid
    % Speed-offset reference: ask for the lead's speed plus a term that is
    % proportional to the headway error. This is the classic ACC law and it is
    % what damps the loop; with the gap error handled only by the MPC's
    % penalty, the controller brakes hard, overshoots the gap, accelerates
    % hard and repeats.
    v_ref = min(v_ref, est.v_lead + p.acc.k_gap * (est.gap - sup.d_ref));
end
if c.mode == 3
    v_ref = 0;
end
v_ref = max(0, v_ref);

% Rate-limit the reference. The lead's speed can step by several m/s within a
% few samples, and an MPC that is asked to reach the new reference as fast as
% its constraints allow will saturate the brake. Ramping the reference makes
% the controller decelerate *with* the lead instead of over-braking and then
% paying for the recovery.
if ~isnan(c.v_ref_prev)
    dv = p.acc.v_ref_rate * p.Ts;
    v_ref = min(max(v_ref, c.v_ref_prev - dv), c.v_ref_prev + dv);
end
c.v_ref_prev = v_ref;

% ---------------- 5. lead-acceleration preview
% The preview is low-pass filtered. Without the filter the estimator and the
% MPC form a fast loop: the ego's own acceleration perturbs the estimate,
% which the MPC then acts on, and the pair oscillates. The filter keeps the
% preview of a genuine lead manoeuvre while removing that path.
alpha_f = p.Ts / (p.mpc.lead_accel_tau + p.Ts);
c.a_lead_f = c.a_lead_f + alpha_f * (est.a_lead - c.a_lead_f);

% ---------------- 6. MPC
% While parked the MPC has nothing useful to say: it would ask for a positive
% acceleration to close the remaining gap to d_ref and then be clamped to
% <= 0, which leaves it pinned on the iteration cap every sample without
% changing the output. Standstill hold is a brake function, so hold the brake
% directly and leave the solver idle until the lead departs.
if c.mode == 3
    u_mpc = 0;
    info  = struct('iters', 0, 'converged', true);
else
    % Nominal following is limited to comfort braking. The full -8 m/s^2 is
    % only offered once the TTC is inside the warning band, so a routine
    % deceleration does not saturate the solver and overshoot the lead's
    % speed. Without the split, arriving 7 m/s faster than the lead drove the
    % command to -8 for 1.2 s and the ego undershot to 5 m/s.
    a_lo = p.mpc.a_comfort_min;
    if sf.warn || sf.critical
        a_lo = p.vehicle.a_min;
    end
    x0 = [gap_est; est.vrel; meas.v_ego; meas.a_ego];
    [u_mpc, info, c.mpc] = acc_mpc_solve(c.mpc, x0, c.a_lead_f, v_ref, ...
                                         c.a_prev, est.valid, a_lo);
end

% ---------------- 7. safety envelope + mode overrides
a_cmd = u_mpc;
envelope_active = false;
if sf.warn && sf.a_req < -p.safety.a_req_engage
    % The safety envelope is an arbiter, not a follower: it only takes over
    % once it demands more than the engagement threshold of braking. It is
    % also armed only below the warning TTC. Without that gate the envelope is
    % active from 300 m out at motorway closing speeds, because a_req scales
    % with closing^2 / room -- the ego would brake for every distant object.
    envelope_active = sf.a_req < u_mpc;
    a_cmd = min(a_cmd, sf.a_req);
end
if c.mode == 2
    a_cmd = min(a_cmd, p.safety.a_emergency);
elseif c.mode == 3
    a_cmd = p.safety.standstill_hold;
end
a_cmd = min(max(a_cmd, p.vehicle.a_min), p.vehicle.a_max);

% ---------------- 8. output jerk limiter
% A production ACC sends its request through a jerk limiter before the
% actuator. Comfort is protected in normal operation; an emergency stop is
% allowed to use the full brake slew rate.
% Applying the brake and releasing it are not symmetric: a hydraulic system
% dumps pressure far faster than it builds it. Limiting both directions at the
% comfort value means a brake that was applied at the maximum rate takes
% seconds to unwind, and the vehicle keeps slowing after the hazard has gone.
j_app = p.mpc.jerk_max;
j_rel = p.mpc.jerk_release;
if c.mode == 2 || envelope_active
    j_app = p.safety.jerk_emergency;
    j_rel = p.safety.jerk_emergency;
end
% The fast release belongs to the brake path only. Once the command is on the
% drive side there is no stored hydraulic pressure to dump, and letting the
% drive command ramp at 8 m/s^3 makes pull-away from standstill the harshest
% event in the whole suite.
if c.a_prev >= 0 && c.mode ~= 2 && ~envelope_active
    j_rel = p.mpc.jerk_max;
end
da = a_cmd - c.a_prev;
da = min(max(da, -j_app * p.Ts), j_rel * p.Ts);
a_cmd = c.a_prev + da;

c.a_prev = a_cmd;
c.time   = c.time + p.Ts;

out.a_cmd      = a_cmd;
out.u_mpc      = u_mpc;
out.mode       = c.mode;
out.ttc        = sf.ttc;
out.a_req      = sf.a_req;
out.d_ref      = sup.d_ref;
out.gap_est    = gap_est;
out.vrel_est   = est.vrel;
out.v_lead_est = est.v_lead;
out.a_lead_est = est.a_lead;
out.lead_valid = est.valid;
out.iters      = info.iters;
out.converged  = info.converged;
end
