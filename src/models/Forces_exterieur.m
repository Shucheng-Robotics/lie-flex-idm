function [F_0,F_1,F_bar,F_bar_prime] = Forces_exterieur(X,q,r,eta,Const,Config,eta_dot,Xi,Xi_dot,time)
%FORCES_EXTERIEUR Compatibility wrapper for configurable external loads.
%
%   [F_0,F_1,F_bar,F_bar_prime] = Forces_exterieur(...)
%   preserves the original project interface while delegating all load evaluation
%   to src/loads/evaluate_external_loads.m. Configure load families through
%   Config.LoadModels, for example:
%
%       Config.LoadModels = load_model_presets('continuum_arm');
%
%   Wrench convention: [torque; force] in the material/body frame.

[F_bar, F_1, F_bar_prime] = evaluate_external_loads(X,q,r,eta,Const,Config,eta_dot,Xi,Xi_dot,time);
F_0 = zeros(6,1);
end
