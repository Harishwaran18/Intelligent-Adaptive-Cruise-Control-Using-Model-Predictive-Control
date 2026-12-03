function [u0, info, mpc] = acc_mpc_solve(mpc, x0, a_lead, v_ref, a_prev, lead_valid, a_lo)
%ACC_MPC_SOLVE  Solve one MPC step from the measured/estimated state.
%
%   [U0, INFO, MPC] = ACC_MPC_SOLVE(MPC, X0, A_LEAD, V_REF, A_PREV, LEAD_VALID)
%
%   X0        4x1 prediction state [gap; vrel; v_ego; a_ego]
%   A_LEAD    estimated lead acceleration, held over the horizon [m/s^2]
%   V_REF     speed reference [m/s]
%   A_PREV    previously applied acceleration (jerk continuity) [m/s^2]
%   LEAD_VALID  false disables the gap constraint (no vehicle in range)
%   A_LO       lower acceleration bound for this step [m/s^2]; defaults to
%              MPC.a_min. The comfort/emergency split is a per-step decision,
%              so the bound is a solve-time argument rather than a constant.
%
%   Only the state-dependent part of the QP is rebuilt here. The Hessian
%   and its factorisation come from ACC_MPC_SETUP and never change.
%
%   See also ACC_MPC_SETUP, ACC_QP_SOLVE.

N  = mpc.N;
nx = mpc.nx;

if nargin < 7 || isempty(a_lo)
    a_lo = mpc.a_min;
end

% ---- linear cost term (affine in the state)
q = [mpc.Fx * x0 + mpc.Fa * a_lead + mpc.Fv * v_ref + mpc.Fp * a_prev;
     mpc.qs];

% ---- constraint bounds (in-place update of the cached buffers)
jTa = mpc.jerk_max     * mpc.Ts;
jTr = mpc.jerk_release * mpc.Ts;
l  = mpc.l;  u = mpc.u;

l(1:N) = a_lo;

l(N + 1) = a_prev - jTa;
u(N + 1) = a_prev + jTr;

ug = mpc.GapX * x0 + mpc.GapA * a_lead + mpc.GapC;
if ~lead_valid
    ug(:) = 1e6;             % row stays in A so the factorisation is valid
end
u(2*N + 1 : 3*N) = ug;

us = mpc.SpeedX * x0 + mpc.SpeedA * a_lead;
u(3*N + 1 : 4*N) = us;

[z, y, info] = acc_qp_solve(mpc.qp, q, l, u, mpc.z, mpc.y);

mpc.z = z;
mpc.y = y;
mpc.l = l;
mpc.u = u;

u0 = z(1);
if ~isfinite(u0)
    u0 = 0;
end
u0 = min(max(u0, a_lo), mpc.a_max);
end
