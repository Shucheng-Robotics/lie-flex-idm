function result = validate_tidm_jacobian_fd(qn_0,rn_0,q_0,r_0,eta_0,eta_dot_0,a,b,time,Const,Config,varargin)
%VALIDATE_TIDM_JACOBIAN_FD Compare TIDM_spectral Jacobian against finite differences.
%
%   result = validate_tidm_jacobian_fd(..., Const, Config) returns a struct with
%   the analytical Jacobian, finite-difference Jacobian and error metrics.
%
%   The validation is useful after editing load models, basis functions, spatial
%   integration settings or Newmark coefficients. It does not mutate Const or Config.
%
%   Name-value options:
%       'epsilon'       finite-difference step, default 1e-6
%       'tolerance'     relative Frobenius tolerance, default 5e-3
%       'verbose'       print summary, default true
%       'perturbation'  'central' or 'forward', default 'central'

p = inputParser;
p.addParameter('epsilon', 1e-6, @(x) isnumeric(x) && isscalar(x) && x > 0);
p.addParameter('tolerance', 5e-3, @(x) isnumeric(x) && isscalar(x) && x > 0);
p.addParameter('verbose', true, @(x) islogical(x) || isnumeric(x));
p.addParameter('perturbation', 'central', @(s) ischar(s) || isstring(s));
p.parse(varargin{:});

[F0, Q_a, J_tidm] = TIDM_spectral(qn_0,rn_0,q_0,r_0,eta_0,eta_dot_0,a,b,time,Const,Config);
[J_fd, fd_details] = finite_difference_tidm_jacobian(qn_0,rn_0,q_0,r_0,eta_0,eta_dot_0,a,b,time,Const,Config, ...
    'epsilon', p.Results.epsilon, ...
    'perturbation', p.Results.perturbation, ...
    'verbose', false);

abs_error = norm(J_tidm - J_fd, 'fro');
rel_error = abs_error / max(1.0, norm(J_fd, 'fro'));
max_abs_error = max(abs(J_tidm(:) - J_fd(:)));

result = struct();
result.passed = rel_error <= p.Results.tolerance;
result.tolerance = p.Results.tolerance;
result.abs_error_fro = abs_error;
result.rel_error_fro = rel_error;
result.max_abs_error = max_abs_error;
result.J_tidm = J_tidm;
result.J_fd = J_fd;
result.F0 = F0;
result.Q_a = Q_a;
result.fd_details = fd_details;

if logical(p.Results.verbose)
    fprintf('\nTIDM Jacobian finite-difference validation\n');
    fprintf('  size(J)          : %d x %d\n', size(J_tidm,1), size(J_tidm,2));
    fprintf('  epsilon          : %.3e\n', p.Results.epsilon);
    fprintf('  ||J-Jfd||_F      : %.6e\n', abs_error);
    fprintf('  relative error   : %.6e\n', rel_error);
    fprintf('  max abs error    : %.6e\n', max_abs_error);
    fprintf('  tolerance        : %.6e\n', p.Results.tolerance);
    fprintf('  passed           : %d\n\n', result.passed);
end
end
