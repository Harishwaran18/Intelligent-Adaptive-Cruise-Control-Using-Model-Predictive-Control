function test_mpc()
%TEST_MPC  Verify the prediction model, the cost and the constraint handling.

p  = acc_params();
d  = acc_discretize(p);
mpc = acc_mpc_setup(p);
N  = mpc.N;

% ---- 1. discretisation matches a fine-grained simulation
Ts = p.Ts;
Ad = d.Ad; Bd = d.Bd;
x = [10; 2; 20; 1];
x1 = Ad * x + Bd * 0.5;
% Euler with 1000 sub-steps of the continuous model
h = Ts / 1000;
xc = x;
for k = 1:1000
    xc = xc + h * ([0 1 0 0; 0 0 0 -1; 0 0 0 1; 0 0 0 -1/p.vehicle.actuator_tau] * xc + ...
                   [0; 0; 0; 1/p.vehicle.actuator_tau] * 0.5);
end
acc_close(x1, xc, 1e-3, 'ZOH discretisation');

% ---- 2. clear road: accelerate, then settle at the set speed
x0 = [200; 0; 20; 0];
u0 = acc_mpc_solve(mpc, x0, 0, 30, 0, false);
acc_check(u0 > 0.05, 'clear road below set speed must accelerate (u0=%.3f)', u0);

% ---- 3. at the set speed with a clear road the command is ~zero
x0 = [200; 0; 30; 0];
u0 = acc_mpc_solve(mpc, x0, 0, 30, 0, false);
acc_check(abs(u0) < 0.15, 'clear road at set speed must coast (u0=%.3f)', u0);

% ---- 4. hard constraint: gap far below the reference must brake
x0 = [15; 0; 30; 0];
u0 = acc_mpc_solve(mpc, x0, 0, 30, 0, true);
acc_check(u0 < -0.3, 'gap violation must brake (u0=%.3f)', u0);

% ---- 5. actuator bounds and jerk continuity
mpc = acc_mpc_setup(p);
a_prev = 2.5;
x0 = [200; 0; 10; 2];
[u0, ~, mpc] = acc_mpc_solve(mpc, x0, 0, 40, a_prev, false);
acc_check(u0 <= p.vehicle.a_max + 1e-9 && u0 >= p.vehicle.a_min - 1e-9, 'u0 within bounds');
du = u0 - a_prev;
j_hi = p.mpc.jerk_release * p.Ts;
j_lo = p.mpc.jerk_max     * p.Ts;
acc_check(du <= j_hi + 1e-6 && du >= -j_lo - 1e-6, ...
          'jerk constraint respected (du=%.3f)', du);

% ---- 6. the condensed QP reproduces the stored prediction matrices
Sd = zeros(N, 4*N);
for k = 1:N, Sd(k, (k-1)*4 + 1) = 1; end
Phi = zeros(4*N, 4);
for k = 1:N, Phi((k-1)*4 + (1:4), :) = d.Ad^k; end
acc_close(Sd * Phi - repmat([0 0 p.acc.headway 0], N, 1), mpc.GapX, 1e-12, ...
          'gap prediction map');
end
