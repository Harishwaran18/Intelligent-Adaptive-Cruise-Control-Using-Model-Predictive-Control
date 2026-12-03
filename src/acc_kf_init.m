function kf = acc_kf_init(p)
%ACC_KF_INIT  Constant-acceleration Kalman filter for the lead vehicle.
%
%   State  x = [gap; vrel; a_lead]
%   Input  u = a_ego   (available on CAN at 100 Hz on a real vehicle)
%
%   The filter fuses the noisy range and range-rate measurements and
%   estimates the lead acceleration, which the MPC needs as a measurable
%   disturbance. Innovation gating keeps the estimate from being dragged
%   away by a cut-in or a spurious detection.

Ts = p.Ts;
kf.F = [1 Ts 0.5*Ts*Ts;
        0 1  Ts;
        0 0  1];
kf.B = [-0.5*Ts*Ts; -Ts; 0];
kf.H = [1 0 0; 0 1 0];

% The radar frame is delayed by kf.delay samples. Because gap_dot = vrel,
% a delayed range sample is  z_gap = gap - vrel * delay * Ts  to first
% order. Folding that into the measurement model keeps the estimator from
% reading the transport delay as lead-vehicle acceleration, which is what
% otherwise closes a destabilising loop through the MPC.
kf.delay = max(0, round(p.sensor.delay));
kf.Hd = [1, -kf.delay * p.Ts, 0;
         0,  1,                0];
kf.Q = diag([p.kf.q_gap, p.kf.q_vrel, p.kf.q_lead_accel]);
kf.R = diag([p.sensor.noise_gap^2, p.sensor.noise_vrel^2]);
kf.gate = p.kf.gate;
kf.gate_reacquire = p.kf.gate_reacquire;

kf.x = zeros(3, 1);
kf.P = diag([1, 1, 1]);
kf.initialised = false;
kf.lost_timer = 0;
kf.lost_timeout = p.kf.lost_timeout;
kf.gated = 0;
end
