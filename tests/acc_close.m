function acc_close(a, b, tol, msg)
%ACC_CLOSE  Assert that two scalars or arrays agree within a tolerance.

if nargin < 4, msg = 'values differ'; end
err = max(abs(a(:) - b(:)));
if ~(err <= tol)
    error('acc_test:failed', '%s (max error %.3e > %.3e)', msg, err, tol);
end
end
