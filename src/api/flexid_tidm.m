function [F0, Q_a, J] = flexid_tidm(model, a, b, varargin)
%FLEXID_TIDM User-facing tangent inverse dynamics wrapper.
%
%   [F0,Qa,J] = flexid_tidm(rod, a, b, 'time', 0.1)
%   [F0,Qa,J] = flexid_tidm(Const, Config, a, b, 'time', 0.1)

if isa(model, 'FlexibleCosseratRod')
    p = inputParser;
    p.addParameter('time', 0, @(x) isnumeric(x) && isscalar(x));
    p.parse(varargin{:});
    [F0, Q_a, J] = model.tangentInverseDynamics(a, b, p.Results.time);
else
    Const = model;
    Config = a;
    a_coeff = b;
    b_coeff = varargin{1};
    rest = varargin(2:end);
    p = inputParser;
    p.addParameter('time', 0, @(x) isnumeric(x) && isscalar(x));
    p.parse(rest{:});
    [F0, Q_a, J] = TIDM_spectral(Const.q_0, Const.r_0, Const.q_0, Const.r_0, ...
        Const.eta_0, Const.eta_dot_0, a_coeff, b_coeff, p.Results.time, Const, Config);
end
end
