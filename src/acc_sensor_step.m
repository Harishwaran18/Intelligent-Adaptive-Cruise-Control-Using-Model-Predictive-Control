function [sen, meas] = acc_sensor_step(sen, gap_true, vrel_true, v_true, lead_visible)
%ACC_SENSOR_STEP  One sample of the noisy, delayed radar + wheel-speed chain.
%
%   GAP_TRUE / VREL_TRUE / V_TRUE are the ground-truth values. LEAD_VISIBLE
%   is false when no target is inside the radar field of view, in which case
%   the range channel reports no detection (Inf).
%
%   The radar range and range-rate channels carry the configured transport
%   delay, because that is where the latency lives in a real ACC. The ego
%   speed is taken from the wheel-speed bus, which has no such delay.

if sen.enable
    gap_m  = gap_true  + sen.noise_gap  * randn();
    vrel_m = vrel_true + sen.noise_vrel * randn();
    v_m    = v_true    + sen.noise_speed * randn();
else
    gap_m  = gap_true;
    vrel_m = vrel_true;
    v_m    = v_true;
end

if isfinite(gap_m) && sen.quant_gap > 0
    gap_m = sen.quant_gap * round(gap_m / sen.quant_gap);
end
if ~lead_visible
    gap_m  = Inf;
    vrel_m = 0;
end

if ~sen.primed
    % no history yet: the delay line is filled with the first detection so
    % the estimator does not start from a zero range
    sen.buf_gap(:)  = gap_m;
    sen.buf_vrel(:) = vrel_m;
    sen.buf_v(:)    = v_m;
    sen.primed      = true;
else
    sen.buf_gap(sen.idx)  = gap_m;
    sen.buf_vrel(sen.idx) = vrel_m;
    sen.buf_v(sen.idx)    = v_m;
end

read = sen.idx - sen.delay;
if read < 1
    read = read + sen.nbuf;
end

meas.gap     = sen.buf_gap(read);
meas.vrel    = sen.buf_vrel(read);
meas.v_ego   = v_m;                 % wheel speed: no radar latency
meas.visible = lead_visible;

sen.idx = sen.idx + 1;
if sen.idx > sen.nbuf
    sen.idx = 1;
end
end
