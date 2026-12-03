function fig = acc_plot_results(res, outfile)
%ACC_PLOT_RESULTS  Five-panel performance summary for one simulation run.
%
%   The figure shows speed tracking, the safety gap against the time-headway
%   reference, the acceleration command versus the realised acceleration,
%   the collision-risk indicators and the active mode.

if nargin < 2, outfile = ''; end

t = res.t;
gap = res.gap;
gap_plot = gap;
gap_plot(~isfinite(gap_plot)) = NaN;

fig = figure('visible', 'off', 'position', [100 100 1000 900]);

% ---------------- speed
subplot(5,1,1);
plot(t, res.v_ego, 'b-', 'linewidth', 1.4); hold on;
if any(isfinite(res.v_lead))
    plot(t, res.v_lead, 'g--', 'linewidth', 1.2);
end
plot(t, res.p.acc.v_set * ones(size(t)), 'k:', 'linewidth', 1.0);
grid on; ylabel('v [m/s]');
legend('ego', 'lead', 'v_{set}', 'location', 'southeast');
title(sprintf('%s - %s', res.name, res.title), 'interpreter', 'none');

% ---------------- gap
subplot(5,1,2);
plot(t, gap_plot, 'b-', 'linewidth', 1.4); hold on;
plot(t, res.d_ref, 'r--', 'linewidth', 1.0);
plot(t, res.gap_est, 'c:', 'linewidth', 1.0);
grid on; ylabel('gap [m]');
legend('true gap', 'd_{ref} = d_0 + t_h v', 'estimate', 'location', 'northeast');

% ---------------- acceleration
subplot(5,1,3);
plot(t, res.a_cmd, 'b-', 'linewidth', 1.2); hold on;
plot(t, res.a_ego, 'r-', 'linewidth', 1.0);
grid on; ylabel('a [m/s^2]');
legend('command', 'realised', 'location', 'northeast');

% ---------------- risk
subplot(5,1,4);
ttc = res.ttc;
ttc(~isfinite(ttc)) = NaN;
plot(t, min(ttc, 20), 'm-', 'linewidth', 1.2); hold on;
plot(t, res.p.safety.ttc_warn * ones(size(t)), 'k:', 'linewidth', 1.0);
plot(t, res.p.safety.ttc_emergency * ones(size(t)), 'r:', 'linewidth', 1.0);
grid on; ylabel('TTC [s]'); ylim([0 21]);
legend('TTC', 'warn', 'emergency', 'location', 'northeast');

% ---------------- mode
subplot(5,1,5);
stairs(t, res.mode, 'b-', 'linewidth', 1.2);
grid on; ylabel('mode'); xlabel('time [s]');
ylim([-0.2 3.2]);
set(gca, 'ytick', 0:3, 'yticklabel', {'CRUISE', 'FOLLOW', 'EMERG', 'STOP'});

if ~isempty(outfile)
    print(fig, '-dpng', '-r110', outfile);
    close(fig);
end
end
