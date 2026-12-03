function summary = acc_validate(p, names, opts)
%ACC_VALIDATE  Run the full scenario suite and produce the acceptance report.
%
%   SUMMARY = ACC_VALIDATE()                runs every scenario
%   SUMMARY = ACC_VALIDATE(P)               runs every scenario with params P
%   SUMMARY = ACC_VALIDATE(P, NAMES)        runs the named scenarios
%   SUMMARY = ACC_VALIDATE(P, NAMES, OPTS)  OPTS.quiet / OPTS.plots
%
%   For each scenario the function simulates the closed loop, computes the
%   metrics, writes the time series to results/<name>.csv and (optionally)
%   the performance figure to results/figures/<name>.png.
%
%   The returned summary has one entry per scenario with the metrics and a
%   pass/fail flag derived from the scenario's own acceptance criteria.

if nargin < 1 || isempty(p), p = acc_params(); end
if nargin < 2 || isempty(names)
    allscn = acc_scenarios();
    names = cell(1, numel(allscn));
    for i = 1:numel(allscn), names{i} = allscn{i}.name; end
end
if nargin < 3, opts = struct(); end
if ~isfield(opts, 'quiet'), opts.quiet = false; end
if ~isfield(opts, 'plots'), opts.plots = p.report.make_plots; end
if ~isfield(opts, 'save'),  opts.save = true; end

if opts.save
    if ~exist(p.report.data_dir, 'dir'), mkdir(p.report.data_dir); end
    if ~exist(p.report.figure_dir, 'dir'), mkdir(p.report.figure_dir); end
end

summary = struct('name', {}, 'title', {}, 'metrics', {}, 'pass', {});
results = cell(1, numel(names));

for i = 1:numel(names)
    scn = acc_scenarios(names{i});
    t0 = tic;
    res = acc_simulate(scn, p);
    elapsed = toc(t0);
    met = acc_metrics(res);
    met.wall_time = elapsed;

    results{i} = res;
    summary(i).name = met.name;
    summary(i).title = met.title;
    summary(i).metrics = met;
    summary(i).pass = met.pass;

    if opts.save
        acc_write_csv(res, fullfile(p.report.data_dir, [met.name '.csv']));
    end
    if opts.plots
        % Headless machines without a usable font stack cannot render text;
        % that must not take the numerical validation down with it.
        try
            acc_plot_results(res, fullfile(p.report.figure_dir, [met.name '.png']));
        catch err
            warning('acc_validate:plot', 'figure for %s skipped: %s', ...
                    met.name, err.message);
        end
    end
end

if ~opts.quiet
    acc_print_report(summary);
end

if nargout == 0
    clear summary;
end
end

% ------------------------------------------------------------------------
function acc_write_csv(res, fname)
fid = fopen(fname, 'w');
if fid < 0
    warning('acc_validate:io', 'Cannot write %s', fname);
    return;
end
fprintf(fid, ['t,v_ego,a_ego,s_ego,v_lead,a_lead,gap,vrel,a_cmd,u_mpc,' ...
              'mode,ttc,d_ref,gap_est,vrel_est,alead_est,lead_valid,iters,converged\n']);
M = [res.t; res.v_ego; res.a_ego; res.s_ego; res.v_lead; res.a_lead; ...
     res.gap; res.vrel; res.a_cmd; res.u_mpc; res.mode; res.ttc; res.d_ref; ...
     res.gap_est; res.vrel_est; res.alead_est; res.lead_valid; ...
     res.iters; res.converged];
fmt = [repmat('%.6g,', 1, size(M,1)-1) '%.6g\n'];
fprintf(fid, fmt, M);
fclose(fid);
end

% ------------------------------------------------------------------------
function acc_print_report(summary)
fprintf('\n');
fprintf('==============================================================================\n');
fprintf(' ACC-MPC validation report\n');
fprintf('==============================================================================\n');
fprintf('%-22s %8s %8s %8s %8s %7s %7s %6s %6s\n', ...
        'scenario', 'minGap', 'minTTC', 'vRMSE', 'gapErr', 'vStd', 'jerk', 'iters', 'result');
fprintf('%-22s %8s %8s %8s %8s %7s %7s %6s %6s\n', ...
        '', '[m]', '[s]', '[m/s]', '[m]', '[m/s]', '[m/s3]', '', '');
fprintf('------------------------------------------------------------------------------------\n');
for i = 1:numel(summary)
    m = summary(i).metrics;
    if summary(i).pass, verdict = 'PASS'; else, verdict = 'FAIL'; end
    fprintf('%-22s %8.2f %8.2f %8.2f %8.2f %7.2f %7.2f %6.0f %6s\n', ...
            m.name, m.min_gap, m.min_ttc, m.speed_rmse, m.max_gap_error, ...
            m.v_std_tail, m.max_jerk, m.mean_iters, verdict);
end
fprintf('------------------------------------------------------------------------------\n');

npass = sum([summary.pass]);
fprintf('%d / %d scenarios passed\n', npass, numel(summary));

fails = {};
for i = 1:numel(summary)
    if ~summary(i).pass
        for j = 1:numel(summary(i).metrics.failures)
            fails{end+1} = sprintf('  %-22s %s', summary(i).name, ...
                                   summary(i).metrics.failures{j});
        end
    end
end
if ~isempty(fails)
    fprintf('\nFailed criteria:\n');
    for i = 1:numel(fails), fprintf('%s\n', fails{i}); end
end
fprintf('\n');
end
