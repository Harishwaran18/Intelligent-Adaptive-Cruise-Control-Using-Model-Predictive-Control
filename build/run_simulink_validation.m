%RUN_SIMULINK_VALIDATION  Build and run the Simulink model for every scenario.
%
%   Requires MATLAB + Simulink. The Octave CI job cannot run Simulink; it
%   validates the same numerical core through tests/run_all_tests.m and
%   scripts/run_validation.m instead.
%
%   matlab -batch "run('build/run_simulink_validation.m')"

root = fileparts(fileparts(mfilename('fullpath')));
addpath(fullfile(root, 'src'));
addpath(fullfile(root, 'build'));
addpath(fullfile(root, 'sim'));

names = {'steady_cruise', 'follow_constant', 'lead_slowdown', ...
         'lead_emergency_brake', 'emergency_stop', 'cut_in', 'stop_and_go'};

fprintf('\n=== Simulink ACC-MPC validation ===\n');
for i = 1:numel(names)
    name = names{i};
    mdl = build_acc_model(name);
    assignin('base', 'acc_p', acc_params());
    simOut = sim(mdl, 'StopTime', num2str(acc_scenarios(name).duration));

    log = simOut.get('acc_log');
    v   = log.signals.values(:, 1);
    gap = log.signals.values(:, 2);
    a   = log.signals.values(:, 3);

    fprintf('  %-22s v_end=%5.2f  gap_min=%7.2f  a_min=%6.2f  steps=%d\n', ...
            name, v(end), min(gap), min(a), numel(v));
end
fprintf('=== Simulink runs complete ===\n\n');
