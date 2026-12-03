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

npass = sum([summary.pass]);
if npass < numel(summary)
    error('ACC validation failed: %d/%d scenarios passed', npass, numel(summary));
end
fprintf('All %d scenarios passed.\n', numel(summary));
