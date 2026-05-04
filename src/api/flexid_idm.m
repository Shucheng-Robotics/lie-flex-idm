function [F0, Q_a] = flexid_idm(model, varargin)
%FLEXID_IDM User-facing inverse dynamics wrapper.
%
%   [F0,Q_a] = flexid_idm(rod, 'time', 0.1)
%   [F0,Q_a] = flexid_idm(Const, Config, 'time', 0.1)

if isa(model, 'FlexibleCosseratRod')
    p = inputParser;
    p.addParameter('time', 0, @(x) isnumeric(x) && isscalar(x));
    p.parse(varargin{:});
    [F0, Q_a] = model.inverseDynamics(p.Results.time);
else
    Const = model;
    Config = varargin{1};
    rest = varargin(2:end);
    p = inputParser;
    p.addParameter('time', 0, @(x) isnumeric(x) && isscalar(x));
    p.parse(rest{:});
    [F0, Q_a] = IDM_ORIN_spectral(Const.q_0, Const.r_0, Const.eta_0, p.Results.time, Const, Config);
end
end
