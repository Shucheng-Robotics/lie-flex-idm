function result = simulate_beam_release(varargin)
%SIMULATE_BEAM_RELEASE Run the released flexible pipe demo.
%   result = simulate_beam_release('tFinal',1.0,'dt',0.01) returns a struct
%   with fields T, q, q_dot, q_dot_dot, Const and Config.

[Const, Config] = beam_release_parameters(varargin{:});
[Const, Kee, Dee] = compute_elastic_gains(Const, Config, 0); %#ok<ASGLU>
[T, q, q_dot, q_dot_dot] = Time_integration_Newton_beam_released_spectral(Config.time, Const, Config);
result = struct();
result.T = T;
result.q = q;
result.q_dot = q_dot;
result.q_dot_dot = q_dot_dot;
result.Const = Const;
result.Config = Config;
result.Kee = Kee;
result.Dee = Dee;
end
