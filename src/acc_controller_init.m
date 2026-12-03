function c = acc_controller_init(p)
%ACC_CONTROLLER_INIT  Build the full ACC controller state.
%
%   The controller is a struct of pre-computed data (no persistent state),
%   which makes it trivially testable and directly translatable to C++:
%
%       c.mpc   pre-computed QP matrices + cached factorisation
%       c.kf    lead-vehicle Kalman filter
%       c.mode  supervisor mode
%       c.a_prev previous acceleration command (jerk continuity)
%       c.v_ref_prev previous (ramped) speed reference

c.mpc    = acc_mpc_setup(p);
c.kf     = acc_kf_init(p);
c.mode   = 0;
c.dwell  = 0;
c.a_prev = 0;
c.time   = 0;
c.a_lead_f = 0;
c.v_ref_prev = NaN;   % NaN disables the reference ramp on the first sample
end
