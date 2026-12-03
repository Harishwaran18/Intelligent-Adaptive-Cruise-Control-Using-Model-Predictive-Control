function test_kf()
%TEST_KF  Verify the lead-vehicle estimator.

p = acc_params();
p.sensor.enable_noise = false;

% ---- 1. constant relative motion is tracked with no bias
kf = acc_kf_init(p);
gap = 50; vrel = -2; a_lead = 0; a_ego = 0;
for k = 1:200
    meas.gap = gap; meas.vrel = vrel; meas.v_ego = 25; meas.visible = true;
    [kf, est] = acc_kf_step(kf, meas, a_ego, p);
    gap  = gap + vrel * p.Ts;
    vrel = vrel + (a_lead - a_ego) * p.Ts;
end
acc_close(est.gap, gap, 0.05, 'gap tracking');
acc_close(est.vrel, vrel, 0.05, 'relative-speed tracking');

% ---- 2. a lead deceleration is identified
kf = acc_kf_init(p);
gap = 40; vrel = 0; a_lead = 0; a_ego = 0;
for k = 1:400
    if k == 100, a_lead = -6; end
    meas.gap = gap; meas.vrel = vrel; meas.v_ego = 25; meas.visible = true;
    [kf, est] = acc_kf_step(kf, meas, a_ego, p);
    gap  = gap + vrel * p.Ts;
    vrel = vrel + (a_lead - a_ego) * p.Ts;
end
acc_check(est.a_lead < -3.0, 'lead braking identified (a_lead=%.2f)', est.a_lead);
acc_check(est.valid, 'estimate flagged valid');

% ---- 3. the lead is declared lost when the target disappears
kf = acc_kf_init(p);
meas.gap = 40; meas.vrel = 0; meas.v_ego = 25; meas.visible = true;
[kf, est] = acc_kf_step(kf, meas, 0, p);
acc_check(est.valid, 'valid after first detection');
for k = 1:20
    meas.gap = Inf; meas.vrel = 0; meas.visible = false;
    [kf, est] = acc_kf_step(kf, meas, 0, p);
end
acc_check(~est.valid, 'lead declared lost after timeout');

% ---- 4. a range jump re-acquires the track instead of stalling
kf = acc_kf_init(p);
meas.gap = 60; meas.vrel = 0; meas.v_ego = 25; meas.visible = true;
[kf, est] = acc_kf_step(kf, meas, 0, p);
for k = 1:10
    meas.gap = 60; [kf, est] = acc_kf_step(kf, meas, 0, p);
end
meas.gap = 20; meas.vrel = -5;
[kf, est] = acc_kf_step(kf, meas, 0, p);
acc_close(est.gap, 20, 1.0, 'track re-acquired after cut-in');
end
