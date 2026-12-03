function met = acc_metrics(res)
%ACC_METRICS  Quantitative performance evaluation of one simulation run.
%
%   Returns the metrics used by the validation suite and by the generated
%   report: safety (minimum gap, minimum TTC), tracking (speed RMSE,
%   overshoot, gap error), comfort (peak deceleration, peak jerk) and
%   real-time behaviour (solver iterations, convergence rate).

t     = res.t;
gap   = res.gap;
ttc   = res.ttc;
v     = res.v_ego;
vset  = res.p.acc.v_set;
Ts    = res.p.Ts;

met = struct();
met.name = res.name;
met.title = res.title;

% ---------------- safety
g_fin = gap(isfinite(gap));
if isempty(g_fin), met.min_gap = Inf; else, met.min_gap = min(g_fin); end
met.collision    = met.min_gap <= 0;
finite_ttc       = ttc(isfinite(ttc));
if isempty(finite_ttc), met.min_ttc = Inf; else, met.min_ttc = min(finite_ttc); end

% ---------------- tracking
% The speed reference changes with the mode: the driver's set speed is only
% the target in CRUISE, while in FOLLOW the ego is asked to match the lead.
% Measuring against v_set in FOLLOW would report the lead's speed as an
% error, so the target is mode dependent.
settle = t >= 0.75 * t(end);
v_target = vset * ones(size(v));
follow = res.mode >= 1 & isfinite(res.v_lead);
v_target(follow) = res.v_lead(follow);

if ~isempty(v(settle))
    met.speed_rmse = sqrt(mean((v(settle) - v_target(settle)).^2));
else
    met.speed_rmse = NaN;
end
cruise = res.mode == 0;
if any(cruise), met.speed_overshoot = max(v(cruise)) - vset;
else,           met.speed_overshoot = 0; end

% Settling: an aggregate RMSE over the tail hides a closed loop that is still
% hunting, so record how much the speed and the request actually move once the
% scenario has had time to settle.
if sum(settle) > 5
    met.v_std_tail = std(v(settle));
    met.a_std_tail = std(res.a_cmd(settle));
else
    met.v_std_tail = 0;
    met.a_std_tail = 0;
end

sel = settle & res.lead_valid;
if any(sel)
    met.max_gap_error = max(abs(gap(sel) - res.d_ref(sel)));
    met.mean_gap_error = mean(abs(gap(sel) - res.d_ref(sel)));
else
    met.max_gap_error = 0;
    met.mean_gap_error = 0;
end

% ---------------- comfort
met.max_decel   = min(res.a_cmd);
met.max_accel   = max(res.a_cmd);
% jerk is only meaningful while the vehicle is moving; at standstill the
% brake hold produces a modelled acceleration discontinuity
moving = res.v_ego > 0.5;
if sum(moving) > 2
    da = diff(res.a_ego);
    mv = moving(2:end) & moving(1:end-1);
    if any(mv), met.max_jerk = max(abs(da(mv))) / Ts; else, met.max_jerk = 0; end
else
    met.max_jerk = 0;
end
met.rms_accel   = sqrt(mean(res.a_ego.^2));
met.control_rms = sqrt(mean(res.a_cmd.^2));

% ---------------- real-time behaviour
met.mean_iters    = mean(res.iters);
met.max_iters     = max(res.iters);
met.converged_pct = 100 * mean(res.converged);

% ---------------- mode occupancy
names = {'CRUISE', 'FOLLOW', 'EMERGENCY', 'STANDSTILL'};
met.mode_fraction = zeros(1, 4);
for m = 0:3
    met.mode_fraction(m+1) = mean(res.mode == m);
end
met.mode_names = names;

% ---------------- acceptance
c = res.criteria;
fail = {};
if isfield(c, 'min_gap') && met.min_gap < c.min_gap
    fail{end+1} = sprintf('min gap %.2f < %.2f m', met.min_gap, c.min_gap);
end
if isfield(c, 'max_jerk') && met.max_jerk > c.max_jerk
    fail{end+1} = sprintf('jerk %.2f > %.2f m/s^3', met.max_jerk, c.max_jerk);
end
if isfield(c, 'max_speed_rmse') && ~(met.speed_rmse <= c.max_speed_rmse)
    fail{end+1} = sprintf('speed RMSE %.2f > %.2f m/s', met.speed_rmse, c.max_speed_rmse);
end
if isfield(c, 'max_speed_overshoot') && met.speed_overshoot > c.max_speed_overshoot
    fail{end+1} = sprintf('overshoot %.2f > %.2f m/s', met.speed_overshoot, c.max_speed_overshoot);
end
if isfield(c, 'max_v_std') && met.v_std_tail > c.max_v_std
    fail{end+1} = sprintf('tail speed std %.2f > %.2f m/s', met.v_std_tail, c.max_v_std);
end
if isfield(c, 'max_a_std') && met.a_std_tail > c.max_a_std
    fail{end+1} = sprintf('tail accel std %.2f > %.2f m/s^2', met.a_std_tail, c.max_a_std);
end
if isfield(c, 'min_decel') && met.max_decel > c.min_decel
    fail{end+1} = sprintf('peak decel %.2f > %.2f m/s^2', met.max_decel, c.min_decel);
end
if isfield(c, 'max_gap_error') && met.max_gap_error > c.max_gap_error
    fail{end+1} = sprintf('gap error %.2f > %.2f m', met.max_gap_error, c.max_gap_error);
end
if met.collision
    fail{end+1} = 'collision';
end

met.failures = fail;
met.pass = isempty(fail);
end
