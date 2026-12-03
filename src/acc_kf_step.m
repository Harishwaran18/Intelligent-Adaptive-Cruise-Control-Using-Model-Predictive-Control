function [kf, est] = acc_kf_step(kf, meas, a_ego, p)
%ACC_KF_STEP  Predict/update cycle of the lead-vehicle Kalman filter.
%
%   Returns the posterior estimate and a validity flag. When the radar
%   reports no target the update is skipped and the covariance grows until
%   the lead is declared lost.

% ---------------- predict
kf.x = kf.F * kf.x + kf.B * a_ego;
kf.P = kf.F * kf.P * kf.F' + kf.Q;
kf.P = 0.5 * (kf.P + kf.P');

% ---------------- update (only when the radar sees a target)
if meas.visible && isfinite(meas.gap)
    z = [meas.gap; meas.vrel];

    if ~kf.initialised
        % bootstrap from the first detection so the filter locks on fast
        kf.x(1) = meas.gap;
        kf.x(2) = meas.vrel;
        kf.x(3) = 0;
        kf.P = diag([kf.R(1,1), kf.R(2,2), 1.0]);
        kf.initialised = true;
    end

    S = kf.Hd * kf.P * kf.Hd' + kf.R;
    innov = z - kf.Hd * kf.x;

    d2 = innov' * (S \ innov);
    if d2 > kf.gate_reacquire
        % The innovation is far outside the expected noise: the old track is
        % no longer valid (a cut-in or a re-detected target). Re-acquire the
        % range and range-rate instead of rejecting the measurement, which
        % would leave the filter blind for the rest of the manoeuvre.
        kf.x(1) = z(1);
        kf.x(2) = z(2);
        kf.x(3) = 0;
        kf.P = diag([kf.R(1,1), kf.R(2,2), 1.0]);
        kf.gated = kf.gated + 1;
    else
        K = (kf.P * kf.Hd') / S;
        kf.x = kf.x + K * innov;

        IKH = eye(3) - K * kf.Hd;
        kf.P = IKH * kf.P * IKH' + K * kf.R * K';
        kf.P = 0.5 * (kf.P + kf.P');
    end

    kf.lost_timer = 0;
else
    kf.lost_timer = kf.lost_timer + p.Ts;
end

est.gap        = kf.x(1);
est.vrel       = kf.x(2);
est.a_lead     = kf.x(3);
est.v_lead     = meas.v_ego + kf.x(2);
est.valid      = kf.initialised && (kf.lost_timer < kf.lost_timeout);
est.lost_timer = kf.lost_timer;
end
