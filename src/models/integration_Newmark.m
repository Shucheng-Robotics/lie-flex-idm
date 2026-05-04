function [a,b,q_dot_np1,q_dot_dot_np1] = integration_Newmark(q_np1,q_n,q_dot_n,q_dot_dot_n,h,Beta,Gamma)
%INTEGRATION_NEWMARK Newmark kinematic update and TIDM tangent coefficients.
%
%   [a,b,q_dot_np1,q_dot_dot_np1] = integration_Newmark(...)
%   returns the coefficients used by TIDM_spectral:
%       a = Gamma/(Beta*h)
%       b = 1/(Beta*h^2)
%   and updates q_dot/q_dot_dot from q_np1 using the standard Newmark formulas.

a = Gamma/(h*Beta);
b = 1/(h^2*Beta);

q_dot_np1 = Gamma/(h*Beta)*q_np1 - Gamma/(h*Beta)*q_n + ...
    (1 - Gamma/Beta)*q_dot_n + h*(1 - Gamma/(2*Beta))*q_dot_dot_n;

q_dot_dot_np1 = 1/(h^2*Beta)*(q_np1 - q_n - h*q_dot_n) - ...
    (1/(2*Beta) - 1)*q_dot_dot_n;
end
