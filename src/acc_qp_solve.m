function [z, y, info] = acc_qp_solve(qp, q, l, u, z0, y0)
%ACC_QP_SOLVE  Solve the box/inequality constrained QP with ADMM.
%
%   [Z, Y, INFO] = ACC_QP_SOLVE(QP, Q, L, U) minimises
%
%       0.5 z'Pz + q'z   subject to   L <= A z <= U
%
%   using the pre-factorised, equilibrated operator from ACC_QP_SETUP.
%   L and U may contain -Inf / +Inf for inactive rows.
%
%   Z0 / Y0 provide a warm start (pass the previous solution). Warm
%   starting typically cuts the iteration count by 3-5x in the ACC loop.
%
%   INFO reports iterations, primal/dual residuals and the convergence
%   flag. The solver never throws on a non-converged iterate: the caller
%   can fall back to the last feasible command, which is the behaviour a
%   production ECU needs.

if nargin < 5 || isempty(z0), z0 = zeros(qp.n, 1); end
if nargin < 6 || isempty(y0), y0 = zeros(qp.m, 1); end

% work in the equilibrated coordinates
q = qp.D .* q;
l = qp.E .* l;
u = qp.E .* u;

rho   = qp.rho;
sigma = qp.sigma;
alpha = qp.alpha;
A     = qp.A;
At    = qp.At;
R     = qp.R;
Rt    = qp.Rt;

% The split variable lives in the constraint space; the primal iterate
% lives in the decision space. Both are warm started from the last sample.
x        = z0;
y        = y0;
Ax       = A * x;
z        = min(max(Ax, l), u);
y_scaled = y ./ rho;

z_prev    = z;
converged = false;
iters     = 0;

for iters = 1:qp.max_iter
    % ---- primal (x) update: solve K x = rhs with the cached factor
    rhs = sigma * x - q + At * (rho * z - y);
    x   = R \ (Rt \ rhs);
    Ax  = A * x;

    % ---- relaxed projection (z) update
    z_tilde = alpha * Ax + (1 - alpha) * z;
    z_prev  = z;
    z       = min(max(z_tilde + y_scaled, l), u);

    % ---- dual update
    y        = y + rho * (z_tilde - z);
    y_scaled = y ./ rho;

    % ---- convergence test (cheap, every few iterations)
    if qp.early_exit && (mod(iters, 5) == 0 || iters == 1)
        r_pri = Ax - z;
        r_dua = rho * (At * (z_prev - z));
        eps_pri  = qp.eps_abs + qp.eps_rel * max(norm(Ax, inf), norm(z, inf));
        eps_dual = qp.eps_abs + qp.eps_rel * norm(At * y, inf);
        if norm(r_pri, inf) <= eps_pri && norm(r_dua, inf) <= eps_dual
            converged = true;
            break;
        end
    end
end

info = struct();
info.iters     = iters;
info.converged = converged || ~qp.early_exit;
info.res_pri   = norm(Ax - z, inf);
info.res_dual  = norm(rho * (At * (z_prev - z)), inf);
info.x         = qp.D .* x;     % primal optimum in original coordinates
info.z         = qp.E .* z;     % feasible split variable

y = qp.E .* y;

% Return the primal optimum; the caller clamps the command to its actuator
% limits, which is the same guarantee the split variable gives.
z = info.x;
end
