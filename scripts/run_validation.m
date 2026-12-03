%RUN_VALIDATION  Entry point: run every ACC-MPC scenario and write the report.
%
%   octave --no-gui scripts/run_validation.m
%   matlab -batch "run('scripts/run_validation.m')"

here = fileparts(mfilename('fullpath'));
addpath(fullfile(here, '..', 'src'));
addpath(fullfile(here, '..'));

p = acc_params();
% CI runs headless and the figures are already in the repository.
if ~isempty(getenv('ACC_NO_PLOTS'))
    p.report.make_plots = false;
end
summary = acc_validate(p);

% Commit a machine-readable summary. The per-sample traces are large and stay
% out of version control; this table is what the README quotes and what a
% reviewer can diff between commits.
outdir = fullfile(here, '..', 'results');
if ~exist(outdir, 'dir'), mkdir(outdir); end
fid = fopen(fullfile(outdir, 'validation_summary.csv'), 'w');
fprintf(fid, 'scenario,min_gap_m,min_ttc_s,speed_rmse_mps,max_gap_error_m,');
fprintf(fid, 'tail_speed_std_mps,max_jerk_mps3,mean_qp_iters,result\n');
for i = 1:numel(summary)
    m = summary(i).metrics;
    if summary(i).pass, verdict = 'PASS'; else, verdict = 'FAIL'; end
    fprintf(fid, '%s,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.0f,%s\n', ...
            m.name, m.min_gap, m.min_ttc, m.speed_rmse, m.max_gap_error, ...
            m.v_std_tail, m.max_jerk, m.mean_iters, verdict);
end
fclose(fid);

npass = sum([summary.pass]);
if npass < numel(summary)
    error('ACC validation failed: %d/%d scenarios passed', npass, numel(summary));
end
fprintf('All %d scenarios passed.\n', numel(summary));
