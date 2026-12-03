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
acc_check(min(res.gap) > 0, 'stopped short of a full-braking lead (%.2f m)', ...
          min(res.gap));
end
