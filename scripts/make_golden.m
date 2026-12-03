%MAKE_GOLDEN  Write the deterministic reference trajectory used by the C++ test.
%
%   octave --no-gui scripts/make_golden.m
%
%   Produces cpp/tests/golden/follow_constant.csv from the MATLAB
%   implementation with sensor noise disabled, so the C++ port can be
%   compared against it sample by sample.

here = fileparts(mfilename('fullpath'));
if isempty(here), here = pwd; end
root = fullfile(here, '..');
addpath(fullfile(root, 'src'));

p = acc_params();
p.sensor.enable_noise = false;
p.qp.fixed_iters = 2000;   % deterministic iteration count for parity

scn = acc_scenarios('follow_constant');
res = acc_simulate(scn, p);

outdir = fullfile(root, 'cpp', 'tests', 'golden');
if ~exist(outdir, 'dir'), mkdir(outdir); end
fname = fullfile(outdir, 'follow_constant.csv');

fid = fopen(fname, 'w');
fprintf(fid, ['t,v_ego,a_ego,s_ego,v_lead,a_lead,gap,vrel,a_cmd,u_mpc,' ...
              'mode,ttc,d_ref,gap_est,vrel_est,alead_est,lead_valid,iters,converged\n']);
M = [res.t; res.v_ego; res.a_ego; res.s_ego; res.v_lead; res.a_lead; ...
     res.gap; res.vrel; res.a_cmd; res.u_mpc; res.mode; res.ttc; res.d_ref; ...
     res.gap_est; res.vrel_est; res.alead_est; res.lead_valid; ...
     res.iters; res.converged];
fmt = [repmat('%.17g,', 1, size(M,1)-1) '%.17g\n'];
fprintf(fid, fmt, M);
fclose(fid);

fprintf('wrote %s (%d samples)\n', fname, numel(res.t));
