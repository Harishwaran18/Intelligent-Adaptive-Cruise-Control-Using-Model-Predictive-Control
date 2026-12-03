function qp = acc_qp_setup(P, A, opts)
%ACC_QP_SETUP  Pre-factorise the ADMM operator-splitting QP solver.
%
%   Solves     min  0.5 z'Pz + q'z
%              s.t. l <= A z <= u
%
%   with the OSQP-style alternating direction method of multipliers.
%
%   Two things make this usable in a hard real-time loop:
%
%   1. The operator  K = P_s + sigma*I + rho*A_s'*A_s  does not depend on
%      q, l or u, so its Cholesky factorisation is computed once here and
%      reused for every subsequent solve. This is the single most important
%      property for real-time operation: the per-sample cost is a back
%      substitution, not a factorisation.
%
%   2. Optional diagonal equilibration (Ruiz) is provided for problems with
%      badly scaled constraint rows. It is disabled by default because the
%      ACC constraint set is already well balanced once rho is chosen for
%      the acceleration bounds; see docs/MPC_DESIGN.md.
%
%   The iteration count is bounded (opts.max_iter), which gives a
%   deterministic worst-case execution time suitable for an ECU.
%
%   See also ACC_QP_SOLVE.

if nargin < 3, opts = struct(); end
if ~isfield(opts, 'rho'),      opts.rho = 10.0;     end
if ~isfield(opts, 'sigma'),    opts.sigma = 1e-6;   end
if ~isfield(opts, 'alpha'),    opts.alpha = 1.6;    end
if ~isfield(opts, 'max_iter'), opts.max_iter = 2000; end
if ~isfield(opts, 'eps_abs'),  opts.eps_abs = 1e-4; end
if ~isfield(opts, 'eps_rel'),  opts.eps_rel = 1e-4; end
if ~isfield(opts, 'scale_iters'), opts.scale_iters = 0; end
if ~isfield(opts, 'fixed_iters'), opts.fixed_iters = 0; end

n = size(P, 1);
m = size(A, 1);

% ---------------------------------------------------------- equilibration
D = ones(n, 1);
E = ones(m, 1);
Ps = P;
As = A;
for it = 1:opts.scale_iters
    cn = sqrt(max(sum(abs(Ps), 1)', sum(abs(As), 1)'));
    cn = max(cn, 1e-8);
    d  = 1 ./ cn;
    Ps = Ps .* (d * d');
    As = As .* (d');
    D  = D .* d;

    rn = sqrt(sum(abs(As), 2));
    rn = max(rn, 1e-8);
    e  = 1 ./ rn;
    As = As .* e;
    E  = E .* e;
end
Ps = 0.5 * (Ps + Ps');

qp = struct();
qp.n = n;
qp.m = m;
qp.D = D;
qp.E = E;
qp.P = Ps;
qp.A = As;
qp.At = As';
qp.rho = opts.rho;
qp.sigma = opts.sigma;
qp.alpha = opts.alpha;
qp.max_iter = opts.max_iter;
qp.early_exit = (opts.fixed_iters <= 0);
if opts.fixed_iters > 0
    qp.max_iter = opts.fixed_iters;
end
qp.eps_abs = opts.eps_abs;
qp.eps_rel = opts.eps_rel;

K = Ps + opts.sigma * eye(n) + opts.rho * (As' * As);
K = 0.5 * (K + K');

% Cholesky with a small jitter fallback keeps start-up robust to
% ill-conditioned user weights.
[R, flag] = chol(K);
jitter = 1e-8;
while flag ~= 0 && jitter < 1e-1
    [R, flag] = chol(K + jitter * eye(n));
    jitter = jitter * 10;
end
if flag ~= 0
    error('acc_qp_setup:notPositiveDefinite', ...
          'Hessian is not positive definite; check the MPC weights.');
end
qp.R = R;
qp.Rt = R';

qp.info = struct('iters', 0, 'res_pri', 0, 'res_dual', 0, 'converged', false);
end
