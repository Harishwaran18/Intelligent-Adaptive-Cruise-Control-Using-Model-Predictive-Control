function sen = acc_sensor_init(p)
%ACC_SENSOR_INIT  Radar + wheel-speed sensor model state.
%
%   A production ACC front radar reports range, range rate and azimuth with
%   a delay of one or more frames. The model here reproduces that chain:
%   Gaussian noise, range quantisation and a configurable transport delay.

sen.noise_gap   = p.sensor.noise_gap;
sen.noise_vrel  = p.sensor.noise_vrel;
sen.noise_speed = p.sensor.noise_speed;
sen.quant_gap   = p.sensor.quant_gap;
sen.delay       = max(0, round(p.sensor.delay));
sen.enable      = p.sensor.enable_noise;

sen.buf_gap  = zeros(1, max(1, sen.delay + 1));
sen.buf_vrel = zeros(1, max(1, sen.delay + 1));
sen.buf_v    = zeros(1, max(1, sen.delay + 1));
sen.idx      = 1;
sen.nbuf     = max(1, sen.delay + 1);
sen.primed   = false;

if sen.enable
    % rng is a builtin in MATLAB and an m-file in Octave, so test for both.
    if exist('rng') >= 2
        rng(p.sensor.seed, 'twister');
    else
        randn('seed', p.sensor.seed);
    end
end
end
