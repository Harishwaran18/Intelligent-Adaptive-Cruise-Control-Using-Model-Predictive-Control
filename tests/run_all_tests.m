%RUN_ALL_TESTS  Execute the complete unit and integration test suite.
%
%   octave --no-gui tests/run_all_tests.m
%   matlab -batch "run('tests/run_all_tests.m')"
%
%   The script exits with an error when any test fails, which is what the
%   CI workflow relies on.

here = fileparts(mfilename('fullpath'));
if isempty(here), here = pwd; end
addpath(fullfile(here, '..', 'src'));
addpath(here);

tests = { 'test_qp', 'test_mpc', 'test_kf', 'test_safety', ...
          'test_plant', 'test_closed_loop' };

fprintf('\n=== ACC-MPC test suite ===\n');
nfail = 0;
for i = 1:numel(tests)
    name = tests{i};
    t0 = tic;
    try
        feval(name);
        fprintf('  [PASS] %-18s (%.2f s)\n', name, toc(t0));
    catch err
        nfail = nfail + 1;
        fprintf('  [FAIL] %-18s %s\n', name, err.message);
    end
end

fprintf('=== %d/%d test groups passed ===\n\n', numel(tests) - nfail, numel(tests));
if nfail > 0
    error('acc_tests:failed', '%d test group(s) failed', nfail);
end
