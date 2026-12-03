function test_qp()
%TEST_QP  Verify the ADMM QP solver against analytic and KKT references.

% ---- 1. box-constrained projection problem
P = eye(2); A = eye(2);
qp = acc_qp_setup(P, A, struct('rho', 1.0, 'max_iter', 20000, ...
                               'eps_abs', 1e-9, 'eps_rel', 1e-9));
z = acc_qp_solve(qp, -[2; 0.3], [0; 0], [1; 1]);
acc_close(z, [1; 0.3], 1e-7, 'box projection');

% ---- 2. general inequality: unconstrained optimum is feasible
P = [4 1; 1 3]; q = [-1; -2];
A = [1 1; -1 0];
qp = acc_qp_setup(P, A, struct('rho', 1.0, 'max_iter', 20000, ...
                               'eps_abs', 1e-9, 'eps_rel', 1e-9));
z = acc_qp_solve(qp, q, [-inf; -inf], [1; 0]);
acc_close(z, P \ (-q), 1e-6, 'unconstrained optimum');

% ---- 3. active constraint: min ||z||^2 s.t. sum(z) >= 1
P = 2 * eye(2); q = zeros(2, 1);
A = [-1 -1];
qp = acc_qp_setup(P, A, struct('rho', 1.0, 'max_iter', 20000, ...
                               'eps_abs', 1e-9, 'eps_rel', 1e-9));
z = acc_qp_solve(qp, q, [-inf], [-1]);
acc_close(z, [0.5; 0.5], 1e-6, 'active inequality');

% ---- 4. KKT stationarity on a random strictly convex problem
rand('seed', 7);
n = 8;
M = rand(n, n);
P = M' * M + 0.5 * eye(n);
q = rand(n, 1);
A = [eye(n); rand(4, n)];
m = size(A, 1);
l = [-0.3 * ones(n, 1); -2 * ones(4, 1)];
u = [ 0.3 * ones(n, 1);  2 * ones(4, 1)];
qp = acc_qp_setup(P, A, struct('rho', 3.0, 'max_iter', 50000, ...
                               'eps_abs', 1e-10, 'eps_rel', 1e-10));
[z, y] = acc_qp_solve(qp, q, l, u);
acc_check(norm(P * z + q + A' * y, inf) < 1e-5, 'KKT stationarity');
Az = A * z;
acc_check(max(l - Az) < 1e-5 && max(Az - u) < 1e-5, 'primal feasibility');

% ---- 5. deterministic iteration budget
qp2 = acc_qp_setup(P, A, struct('max_iter', 3));
[~, ~, info] = acc_qp_solve(qp2, q, l, u);
acc_check(info.iters <= 3, 'iteration budget honoured');
end
