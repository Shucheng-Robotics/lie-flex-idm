function result = flexid_validate_tidm(model, varargin)
%FLEXID_VALIDATE_TIDM Convenience wrapper for TIDM finite-difference validation.
%
%   result = flexid_validate_tidm(rod, 'epsilon',1e-6)
%   result = flexid_validate_tidm(Const, Config, 'epsilon',1e-6)

if isa(model, 'FlexibleCosseratRod')
    rod = model;
    Config = rod.Config;
    Beta = 1/4;
    Gamma = 1/2;
    if isfield(Config, 'Beta'); Beta = Config.Beta; end
    if isfield(Config, 'Gamma'); Gamma = Config.Gamma; end
    a = Gamma/(Beta*Config.dt);
    b = 1/(Beta*Config.dt^2);
    result = rod.validateTangentJacobian(a, b, Config.dt, varargin{:});
else
    Const = model;
    Config = varargin{1};
    rest = varargin(2:end);
    Beta = 1/4;
    Gamma = 1/2;
    if isfield(Config, 'Beta'); Beta = Config.Beta; end
    if isfield(Config, 'Gamma'); Gamma = Config.Gamma; end
    a = Gamma/(Beta*Config.dt);
    b = 1/(Beta*Config.dt^2);
    result = validate_tidm_jacobian_fd(Const.q_0, Const.r_0, Const.q_0, Const.r_0, ...
        Const.eta_0, Const.eta_dot_0, a, b, Config.dt, Const, Config, rest{:});
end
end
