function acc_check(cond, msg, varargin)
%ACC_CHECK  Minimal assertion helper shared by the test suite.
%
%   ACC_CHECK(COND, MSG, ...) throws when COND is false. MSG may contain
%   printf placeholders filled from the optional arguments.

if ~cond
    if nargin > 2
        msg = sprintf(msg, varargin{:});
    end
    error('acc_test:failed', '%s', msg);
end
end
