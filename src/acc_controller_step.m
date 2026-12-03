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
v_ref = p.acc.v_set;
if c.mode >= 2
    v_ref = 0;          % emergency / standstill: stop tracking the set speed
end

% ---------------- 5. lead-acceleration preview
% The preview is low-pass filtered. Without the filter the estimator and the
% MPC form a fast loop: the ego's own acceleration perturbs the estimate,
% which the MPC then acts on, and the pair oscillates. The filter keeps the
% preview of a genuine lead manoeuvre while removing that path.
alpha_f = p.Ts / (p.mpc.lead_accel_tau + p.Ts);
c.a_lead_f = c.a_lead_f + alpha_f * (est.a_lead - c.a_lead_f);

% ---------------- 6. MPC
x0 = [gap_est; est.vrel; meas.v_ego; meas.a_ego];
[u_mpc, info, mpc_new] = acc_mpc_solve(c.mpc, x0, c.a_lead_f, v_ref, ...
                                     c.a_prev, est.valid);
c.mpc = mpc_new;

% ---------------- 7. safety envelope + mode overrides
a_cmd = u_mpc;
if sf.a_req < -p.safety.a_req_engage
    % the safety envelope is an arbiter, not a follower: it only takes over
    % once it demands more than the engagement threshold of braking
    a_cmd = min(a_cmd, sf.a_req);
end
if c.mode == 2
    a_cmd = min(a_cmd, p.safety.a_emergency);
elseif c.mode == 3
    a_cmd = min(a_cmd, 0);
end
a_cmd = min(max(a_cmd, p.vehicle.a_min), p.vehicle.a_max);

% ---------------- 8. output jerk limiter
% A production ACC sends its request through a jerk limiter before the
% actuator. Comfort is protected in normal operation; an emergency stop is
% allowed to use the full brake slew rate.
j_lim = p.mpc.jerk_max;
if c.mode == 2
    j_lim = p.safety.jerk_emergency;
end
da = a_cmd - c.a_prev;
da = min(max(da, -j_lim * p.Ts), j_lim * p.Ts);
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
