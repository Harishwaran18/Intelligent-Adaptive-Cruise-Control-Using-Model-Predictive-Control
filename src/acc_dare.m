function [P, K, iters] = acc_dare(A, B, Q, R, tol, max_iter)
%ACC_DARE  Solve the discrete algebraic Riccati equation by iteration.
%
%   [P, K] = ACC_DARE(A, B, Q, R) returns the stabilising solution of
%
%       P = A'PA - A'PB (R + B'PB)^-1 B'PA + Q
%
%   and the associated optimal gain K = (R + B'PB)^-1 B'PA.
%
%   A pure-MATLAB implementation is used so the stack has no dependency on
%   the Control System Toolbox and stays portable to the C++ reference.

if nargin < 5 || isempty(tol),      tol = 1e-10; end
if nargin < 6 || isempty(max_iter), max_iter = 5000; end

n = size(A, 1);
P = Q;
K = zeros(size(B, 2), n);

for iters = 1:max_iter
    S   = R + B' * P * B;
    K   = S \ (B' * P * A);
    Pn  = A' * P * A - A' * P * B * K + Q;
    Pn  = 0.5 * (Pn + Pn');          % enforce symmetry
    delta = norm(Pn - P, inf);
    P   = Pn;
    if delta < tol * max(1, norm(P, inf))
        break;
    end
end

S = R + B' * P * B;
K = S \ (B' * P * A);
end
