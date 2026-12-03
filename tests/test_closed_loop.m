function test_closed_loop()
%TEST_CLOSED_LOOP  End-to-end behavioural checks on the closed loop.

p = acc_params();
p.sensor.enable_noise = false;

% ---- 1. clear road: converges to the set speed
res = acc_simulate(acc_scenarios('steady_cruise'), p);
acc_close(res.v_ego(end), p.acc.v_set, 0.6, 'cruise speed convergence');
acc_check(max(res.v_ego) < p.acc.v_set + 0.6, 'no significant speed overshoot');

% ---- 2. following: settles at the time-headway gap
res = acc_simulate(acc_scenarios('follow_constant'), p);
d_ref = p.acc.standstill_gap + p.acc.headway * res.v_ego(end);
acc_close(res.gap(end), d_ref, 2.5, 'headway gap convergence');
acc_check(abs(res.v_ego(end) - res.v_lead(end)) < 0.6, 'speed matched to the lead');

% ---- 3. emergency braking: no collision, hard deceleration used
res = acc_simulate(acc_scenarios('lead_emergency_brake'), p);
acc_check(min(res.gap) > 1.0, 'no collision in the emergency scenario (%.2f m)', min(res.gap));
acc_check(min(res.a_cmd) < -5.0, 'emergency deceleration applied (%.2f)', min(res.a_cmd));

% ---- 4. cut-in: the new target is acquired and the gap is restored
res = acc_simulate(acc_scenarios('cut_in'), p);
acc_check(min(res.gap) > 1.0, 'no collision after the cut-in (%.2f m)', min(res.gap));
sel = res.t > 40;
acc_check(mean(res.lead_valid(sel)) > 0.95, 'cut-in target tracked');

% ---- 5. mode supervision: a must-stop event enters EMERGENCY mode
res = acc_simulate(acc_scenarios('emergency_stop'), p);
acc_check(any(res.mode == 2), 'EMERGENCY mode entered');
acc_check(min(res.gap) > 0, 'stopped short of a stationary lead (%.2f m)', ...
          min(res.gap));

% ---- 6. standstill hold: the solver is idle and the command is a steady
%         brake hold. The MPC used to be asked for a positive acceleration
%         and then clamped, which pinned it on the iteration cap for every
%         sample of the stop.
res = acc_simulate(acc_scenarios('emergency_stop'), p);
parked = res.mode == 3;
acc_check(any(parked), 'STANDSTILL mode reached');
acc_check(max(res.iters(parked)) == 0, 'MPC idle while parked (max %d iters)', ...
          max(res.iters(parked)));
% skip the 1 s it takes the jerk limiter to unwind into the hold
settled = false(size(parked));
first = find(parked, 1);
settled(first + 10:end) = parked(first + 10:end);
acc_check(max(abs(res.a_cmd(settled))) < 1e-9, 'brake hold is steady while parked');
acc_check(all(isinf(res.ttc(settled))), 'no TTC reported once parked');

% ---- 7. the CRUISE <-> FOLLOW boundary is a Schmitt trigger. Once following,
%         opening the gap past the acquisition band must not release the
%         target until the wider band is exceeded.
% the dwell argument is pre-charged so the switch is allowed on this sample
[~, s1] = acc_supervisor(1, p.safety.mode_dwell, p, true, ...
                         p.acc.standstill_gap + p.acc.headway*25 + 25, 0, 25, Inf);
acc_check(s1.mode == 1, 'still FOLLOW inside the release band (mode %d)', s1.mode);
[~, s2] = acc_supervisor(1, p.safety.mode_dwell, p, true, ...
                         p.acc.standstill_gap + p.acc.headway*25 + 45, 0, 25, Inf);
acc_check(s2.mode == 0, 'CRUISE beyond the release band (mode %d)', s2.mode);
[~, s3] = acc_supervisor(0, p.safety.mode_dwell, p, true, ...
                         p.acc.standstill_gap + p.acc.headway*25 + 25, 0, 25, Inf);
acc_check(s3.mode == 0, 'acquisition still uses the narrow band (mode %d)', s3.mode);

% ---- 8. every scenario starts in a feasible state: the ego may not begin
%         inside its time-headway reference, or the first seconds of the run
%         are a gap-restoration transient rather than the manoeuvre under test.
all = acc_scenarios();
for i = 1:numel(all)
    scn = all{i};
    if ~scn.lead_exists, continue; end
    d_ref0 = p.acc.standstill_gap + p.acc.headway * scn.ego_v0;
    acc_check(scn.lead_gap0 >= d_ref0 - 1e-9, ...
              '%s starts at or above the reference gap (%.1f >= %.1f)', ...
              scn.name, scn.lead_gap0, d_ref0);
end

% ---- 9. nominal following uses comfort braking, not the emergency
%         authority. The full -8 m/s^2 is reserved for a TTC inside the
%         warning band; using it for a routine deceleration saturated the
%         solver and overshot the lead's speed by 4.8 m/s.
res = acc_simulate(acc_scenarios('follow_constant'), p);
acc_check(min(res.a_cmd) >= p.mpc.a_comfort_min - 1e-9, ...
          'comfort limit respected while following (%.2f >= %.2f)', ...
          min(res.a_cmd), p.mpc.a_comfort_min);

% ---- 10. a departing lead releases STANDSTILL
[~, s4] = acc_supervisor(3, p.safety.mode_dwell, p, true, 5.0, 2.0, 0.0, Inf);
acc_check(s4.mode == 1, 'lead departure resumes FOLLOW (mode %d)', s4.mode);
end
