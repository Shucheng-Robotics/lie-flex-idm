function [J_fd, details] = finite_difference_tidm_jacobian(qn_0,rn_0,q_0,r_0,eta_0,eta_dot_0,a,b,time,Const,Config,varargin)
%FINITE_DIFFERENCE_TIDM_JACOBIAN Central-difference Jacobian matching TIDM's Newmark tangent.
%
%   [J_fd, details] = finite_difference_tidm_jacobian(..., a, b, time, Const, Config)
%   computes dQ_a/dq by perturbing the current generalized coordinate vector
%   and updating q_dot/q_dot_dot with the same Newmark tangent coefficients used
%   inside TIDM_spectral:
%
%       delta(q_dot)     = a * delta(q)
%       delta(q_dot_dot) = b * delta(q)
%
%   This is the finite-difference reference for the analytical Jacobian returned
%   by TIDM_spectral. The base pose/twist arguments are kept in the signature for
%   consistency with TIDM_spectral; the finite-difference map is evaluated through
%   IDM_ORIN_spectral.
%
%   Name-value options:
%       'epsilon'        central difference perturbation, default 1e-6
%       'verbose'        print per-column progress, default false
%       'perturbation'   'central' or 'forward', default 'central'
%
%   Output:
%       J_fd             finite-difference approximation of partial Q_a/partial q
%       details          struct containing baseline force, epsilon and metadata

% Keep qn_0/rn_0/eta_dot_0 in the signature for symmetry with TIDM_spectral.
% They are intentionally unused by IDM_ORIN_spectral finite differencing.
%#ok<*INUSD>

p = inputParser;
p.addParameter('epsilon', 1e-6, @(x) isnumeric(x) && isscalar(x) && x > 0);
p.addParameter('verbose', false, @(x) islogical(x) || isnumeric(x));
p.addParameter('perturbation', 'central', @(s) ischar(s) || isstring(s));
p.parse(varargin{:});

eps_fd = p.Results.epsilon;
verbose = logical(p.Results.verbose);
mode = lower(string(p.Results.perturbation));

[F0_base, Q_base] = IDM_ORIN_spectral(q_0,r_0,eta_0,time,Const,Config);

nq = numel(Const.q);
J_fd = zeros(numel(Q_base), nq);

for i = 1:nq
    e = zeros(nq,1);
    e(i) = 1;

    Const_plus = Const;
    Const_plus.q = Const.q + eps_fd*e;
    Const_plus.q_dot = Const.q_dot + a*eps_fd*e;
    Const_plus.q_dot_dot = Const.q_dot_dot + b*eps_fd*e;
    [~, Q_plus] = IDM_ORIN_spectral(q_0,r_0,eta_0,time,Const_plus,Config);

    if mode == "central"
        Const_minus = Const;
        Const_minus.q = Const.q - eps_fd*e;
        Const_minus.q_dot = Const.q_dot - a*eps_fd*e;
        Const_minus.q_dot_dot = Const.q_dot_dot - b*eps_fd*e;
        [~, Q_minus] = IDM_ORIN_spectral(q_0,r_0,eta_0,time,Const_minus,Config);
        J_fd(:,i) = (Q_plus - Q_minus)/(2*eps_fd);
    elseif mode == "forward"
        J_fd(:,i) = (Q_plus - Q_base)/eps_fd;
    else
        error('finite_difference_tidm_jacobian:InvalidMode', ...
            'perturbation must be either central or forward.');
    end

    if verbose
        fprintf('finite-difference column %d/%d complete\n', i, nq);
    end
end

details = struct();
details.epsilon = eps_fd;
details.perturbation = char(mode);
details.F0_base = F0_base;
details.Q_base = Q_base;
details.a = a;
details.b = b;
details.time = time;
details.note = ['The perturbation rule matches the TIDM/Newmark tangent: ', ...
    'dq_dot=a*dq and dq_dot_dot=b*dq.'];
end
