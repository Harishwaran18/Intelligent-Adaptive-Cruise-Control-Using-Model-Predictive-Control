function mpc = acc_mpc_setup(p)
%ACC_MPC_SETUP  Pre-compute every state-independent MPC matrix.
%
%   The ACC MPC solves, at every sample,
%
%       min   sum_{k=1..N}  q_v (v_k - v_ref)^2 + q_a a_k^2
%           + sum_{k=0..N-1} r_u u_k^2 + r_j u_k - u_{k-1}^2
%           + (x_N - x_ref)' Pt (x_N - x_ref)
%           + sum_k  rho_g s_k + rho_gq s_k^2
%
%       s.t.  a_min <= u_k <= a_max
%             |u_k - u_{k-1}| <= j_max Ts
%             gap_k + s_k >= d0 + t_h v_ego        (soft)
%             v_k >= 0                              (hard)
%             s_k >= 0
%
%   with x = [gap, vrel, v_ego, a_ego] and the prediction
%   X = Phi x0 + Gamma U + Psi a_lead.
%
%   Because the prediction model, the weights and the constraint matrix are
%   all time invariant, the condensed QP is built once here:
%
%       H  constant  -> Cholesky factor cached for the whole drive cycle
%       q  = Fx x0 + Fa a_lead + Fv v_ref + Fp a_prev + Fc
%       l/u          -> two affine updates per sample
%
%   That is what makes the controller real-time viable: a fixed amount of
%   work per sample and a deterministic iteration budget in the solver.
%
%   See also ACC_MPC_SOLVE, ACC_QP_SETUP.

d  = acc_discretize(p);
N  = p.mpc.horizon;
nx = d.n;

Ad = d.Ad; Bd = d.Bd; Ed = d.Ed;

% ---------------------------------------------------------- prediction map
Phi = zeros(nx*N, nx);
for k = 1:N
    Phi((k-1)*nx + (1:nx), :) = Ad^k;
end

Gam = zeros(nx*N, N);
Psi = zeros(nx*N, N);
for i = 1:N
    for j = 1:i
        Ak = Ad^(i-j);
        Gam((i-1)*nx + (1:nx), j) = Ak * Bd;
        Psi((i-1)*nx + (1:nx), j) = Ak * Ed;
    end
end

% ---------------------------------------------------------- selectors
Sd = zeros(N, nx*N);
Sv = zeros(N, nx*N);
Sa = zeros(N, nx*N);
for k = 1:N
    base = (k-1)*nx;
    Sd(k, base + 1) = 1;
    Sv(k, base + 3) = 1;
    Sa(k, base + 4) = 1;
end

Gd = Sd * Gam;   Pdv = Sd * Phi;   Qdv = Sd * Psi;
Gv = Sv * Gam;   Pvv = Sv * Phi;   Qvv = Sv * Psi;
Ga = Sa * Gam;   Pav = Sa * Phi;   Qav = Sa * Psi;

last = (N-1)*nx + (1:nx);
St   = [0 0 1 0; 0 0 0 1];
Gt   = St * Gam(last, :);
Ptv  = St * Phi(last, :);
Qtv  = St * Psi(last, :);

% ---------------------------------------------------------- terminal weight
Ad2 = Ad([3 4], [3 4]);
Bd2 = Bd([3 4]);
Q2  = diag([p.mpc.q_speed, p.mpc.q_accel]);
R2  = p.mpc.r_accel;
Pt  = acc_dare(Ad2, Bd2, Q2, R2);

% ---------------------------------------------------------- Hessian (const)
D  = eye(N) - diag(ones(N-1, 1), -1);   % first difference operator
e1 = zeros(N, 1); e1(1) = 1;

Hu = 2 * ( p.mpc.q_speed * (Gv' * Gv) ...
         + p.mpc.q_accel * (Ga' * Ga) ...
         + p.mpc.r_accel * eye(N) ...
         + p.mpc.r_jerk  * (D' * D) ...
         + Gt' * Pt * Gt );

Hs = 2 * diag([ (p.mpc.gap_penalty_q + p.mpc.slack_reg) * ones(N, 1);
                (p.mpc.gap_far_q + p.mpc.slack_reg) * ones(N, 1) ]);

H = blkdiag(Hu, Hs);
H = 0.5 * (H + H');

% ---------------------------------------------------------- linear terms
Fx = 2 * ( p.mpc.q_speed * (Gv' * Pvv) ...
         + p.mpc.q_accel * (Ga' * Pav) ...
         + Gt' * Pt * Ptv );
Fa = 2 * ( p.mpc.q_speed * (Gv' * (Qvv * ones(N, 1))) ...
         + p.mpc.q_accel * (Ga' * (Qav * ones(N, 1))) ...
         + Gt' * Pt * (Qtv * ones(N, 1)) );
Fv = 2 * ( -p.mpc.q_speed * (Gv' * ones(N, 1)) + Gt' * Pt * [-1; 0] );
Fp = 2 * ( -p.mpc.r_jerk * (D' * e1) );

qs = [p.mpc.gap_penalty * ones(N, 1); zeros(N, 1)];

% ---------------------------------------------------------- constraint rows
Z = zeros(N, N);
I = eye(N);

A = [ I,   Z,   Z;   % 1:  u bounds
      D,   Z,   Z;   % 2:  jerk
     -Gd, -I,   I;   % 3:  gap + s_lo - s_hi >= d_ref   (two-sided)
     -Gv,  Z,   Z;   % 4:  speed >= 0
      Z,   I,   Z;   % 5:  s_lo >= 0
      Z,   Z,   I ]; % 6:  s_hi >= 0

% gap row: -Gd U - s <= (Pdv x0 + Qdv*1*al) - d_ref, with d_ref = d0 + th*v
GapX = Pdv;
GapX(:, 3) = GapX(:, 3) - p.acc.headway;   % fold -t_h*v_ego into x0 term
GapC = -p.acc.standstill_gap * ones(N, 1);
GapA = Qdv * ones(N, 1);

SpeedX = Pvv;
SpeedA = Qvv * ones(N, 1);

% ---------------------------------------------------------- bound buffers
% Asymmetric jerk: applying the brake and releasing it have different limits.
jTa = p.mpc.jerk_max     * p.Ts;
jTr = p.mpc.jerk_release * p.Ts;
l = zeros(6*N, 1);
u = zeros(6*N, 1);
l(1:N)             = p.vehicle.a_min;
u(1:N)             = p.vehicle.a_max;
l(N+1:2*N)         = -jTa;
u(N+1:2*N)         =  jTr;
l(2*N+1:3*N)       = -inf;
u(2*N+1:3*N)       =  inf;
l(3*N+1:4*N)       = -inf;
u(3*N+1:4*N)       =  inf;
l(4*N+1:5*N)       =  0;
u(4*N+1:5*N)       =  inf;
l(5*N+1:6*N)       =  0;
u(5*N+1:6*N)       =  inf;

% ---------------------------------------------------------- solver
opts = p.qp;
qp = acc_qp_setup(H, A, opts);

% ---------------------------------------------------------- package
mpc = struct();
mpc.N       = N;
mpc.nx      = nx;
mpc.H       = H;
mpc.qp      = qp;
mpc.A       = A;
mpc.Fx      = Fx;
mpc.Fa      = Fa;
mpc.Fv      = Fv;
mpc.Fp      = Fp;
mpc.qs      = qs;
mpc.GapX    = GapX;
mpc.GapC    = GapC;
mpc.GapA    = GapA;
mpc.SpeedX  = SpeedX;
mpc.SpeedA  = SpeedA;
mpc.Gd      = Gd;
mpc.Gv      = Gv;
mpc.Pt      = Pt;
mpc.a_min   = p.vehicle.a_min;
mpc.a_max   = p.vehicle.a_max;
mpc.jerk_max     = p.mpc.jerk_max;
mpc.jerk_release = p.mpc.jerk_release;
mpc.Ts      = p.Ts;
mpc.GapRowMask = ones(N, 1);   % multiplied by 0 when no lead is present
mpc.l       = l;
mpc.u       = u;
mpc.z       = zeros(3*N, 1);   % warm-start primal
mpc.y       = zeros(qp.m, 1);  % warm-start dual
mpc.lead_valid = true;
end
