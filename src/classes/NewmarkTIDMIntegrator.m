classdef NewmarkTIDMIntegrator
    %NEWMARKTIDMINTEGRATOR Wrapper for implicit Newmark-Newton integration with TIDM.
    %
    %   integrator = NewmarkTIDMIntegrator(rod) creates an integrator for a
    %   FlexibleCosseratRod instance. The numerical kernel remains
    %   Time_integration_Newton_beam_released_spectral; this class provides a
    %   robotics-friendly object interface and exposes the Newmark tangent
    %   coefficients used by TIDM_spectral.

    properties
        Rod
        Beta = 1/4
        Gamma = 1/2
        Tolerance = 1e-6
        MaxNewtonIterations = 50
    end

    methods
        function obj = NewmarkTIDMIntegrator(rod, varargin)
            if nargin == 0 || isempty(rod)
                rod = FlexibleCosseratRod.fromBeamRelease();
            end
            obj.Rod = rod;

            p = inputParser;
            p.addParameter('Beta', obj.Beta, @(x) isnumeric(x) && isscalar(x) && x > 0);
            p.addParameter('Gamma', obj.Gamma, @(x) isnumeric(x) && isscalar(x) && x > 0);
            p.addParameter('Tolerance', obj.Tolerance, @(x) isnumeric(x) && isscalar(x) && x > 0);
            p.addParameter('MaxNewtonIterations', obj.MaxNewtonIterations, @(x) isnumeric(x) && isscalar(x) && x >= 1);
            p.parse(varargin{:});

            obj.Beta = p.Results.Beta;
            obj.Gamma = p.Results.Gamma;
            obj.Tolerance = p.Results.Tolerance;
            obj.MaxNewtonIterations = p.Results.MaxNewtonIterations;
        end

        function [a,b] = tangentCoefficients(obj, dt)
            if nargin < 2 || isempty(dt)
                dt = obj.Rod.Config.dt;
            end
            a = obj.Gamma/(obj.Beta*dt);
            b = 1/(obj.Beta*dt^2);
        end

        function [q_dot_np1, q_dot_dot_np1] = updateKinematics(obj, q_np1, q_n, q_dot_n, q_dot_dot_n, dt)
            if nargin < 6 || isempty(dt)
                dt = obj.Rod.Config.dt;
            end
            q_dot_np1 = obj.Gamma/(dt*obj.Beta)*q_np1 - obj.Gamma/(dt*obj.Beta)*q_n + ...
                (1 - obj.Gamma/obj.Beta)*q_dot_n + (1 - obj.Gamma/(2*obj.Beta))*dt*q_dot_dot_n;
            q_dot_dot_np1 = 1/(obj.Beta*dt^2)*(q_np1 - q_n - dt*q_dot_n) - ...
                (1/(2*obj.Beta) - 1)*q_dot_dot_n;
        end

        function result = simulate(obj, varargin)
            rod = obj.Rod;
            rod.Config.NewtonTol = obj.Tolerance;
            rod.Config.MaxNewtonIterations = obj.MaxNewtonIterations;
            if ~isfield(rod.Config, 'time') || isempty(rod.Config.time)
                rod.Config.time = 0:rod.Config.dt:rod.Config.t_fin;
            end
            [T,q,q_dot,q_dot_dot] = Time_integration_Newton_beam_released_spectral(rod.Config.time, rod.Const, rod.Config);
            result = struct('T', T, 'q', q, 'q_dot', q_dot, 'q_dot_dot', q_dot_dot);
        end

        function result = validateTangentJacobian(obj, varargin)
            [a,b] = obj.tangentCoefficients(obj.Rod.Config.dt);
            result = obj.Rod.validateTangentJacobian(a, b, obj.Rod.Config.dt, varargin{:});
        end
    end
end
