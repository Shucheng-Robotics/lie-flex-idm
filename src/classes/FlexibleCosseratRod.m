classdef FlexibleCosseratRod
    %FLEXIBLECOSSERATROD Object-oriented facade for Cosserat-rod IDM/TIDM models.
    %
    %   rod = FlexibleCosseratRod(Const, Config) stores the physical parameters
    %   and numerical configuration used by the function-level API.
    %
    %   rod = FlexibleCosseratRod.fromBeamRelease('dt',0.005,'tFinal',1.0)
    %   creates the default released flexible pipe benchmark.
    %
    %   The class intentionally wraps the existing MATLAB functions rather than
    %   rewriting the numerical kernels. This makes the library easier to use in
    %   robotics projects while preserving traceability to the research code.

    properties
        Const
        Config
    end

    methods(Static)
        function obj = fromBeamRelease(varargin)
            [Const, Config] = beam_release_parameters(varargin{:});
            if ~isfield(Const, 'Kee') || ~isfield(Const, 'Dee')
                [Const, Kee, Dee] = compute_elastic_gains(Const, Config, 0);
                Const.Kee = Kee;
                Const.Dee = Dee;
            end
            obj = FlexibleCosseratRod(Const, Config);
        end

        function obj = continuumArm(varargin)
            [Const, Config] = continuum_arm_parameters(varargin{:});
            obj = FlexibleCosseratRod(Const, Config);
        end
    end

    methods
        function obj = FlexibleCosseratRod(Const, Config)
            if nargin == 0
                [Const, Config] = beam_release_parameters();
            end
            obj.Const = Const;
            obj.Config = Config;
        end

        function obj = setState(obj, q, q_dot, q_dot_dot)
            validateattributes(q, {'numeric'}, {'column'});
            obj.Const.q = q;
            if nargin >= 3 && ~isempty(q_dot)
                obj.Const.q_dot = q_dot;
            end
            if nargin >= 4 && ~isempty(q_dot_dot)
                obj.Const.q_dot_dot = q_dot_dot;
            end
        end

        function obj = setBaseState(obj, q_0, r_0, eta_0, eta_dot_0)
            obj.Const.q_0 = q_0;
            obj.Const.r_0 = r_0;
            obj.Const.eta_0 = eta_0;
            if nargin >= 5 && ~isempty(eta_dot_0)
                obj.Const.eta_dot_0 = eta_dot_0;
            end
        end

        function obj = setLoadModels(obj, loadModels)
            obj.Config.LoadModels = loadModels;
        end

        function obj = withLoadPreset(obj, presetName)
            obj.Config.LoadModels = load_model_presets(presetName);
        end

        function [F0, Q_a] = inverseDynamics(obj, time)
            if nargin < 2
                time = 0;
            end
            [F0, Q_a] = IDM_ORIN_spectral(obj.Const.q_0, obj.Const.r_0, obj.Const.eta_0, time, obj.Const, obj.Config);
        end

        function [F0, Q_a, J] = tangentInverseDynamics(obj, a, b, time, varargin)
            if nargin < 4
                time = 0;
            end
            qn_0 = obj.Const.q_0;
            rn_0 = obj.Const.r_0;
            if ~isempty(varargin)
                qn_0 = varargin{1};
            end
            if numel(varargin) >= 2
                rn_0 = varargin{2};
            end
            [F0, Q_a, J] = TIDM_spectral(qn_0, rn_0, obj.Const.q_0, obj.Const.r_0, ...
                obj.Const.eta_0, obj.Const.eta_dot_0, a, b, time, obj.Const, obj.Config);
        end

        function result = validateTangentJacobian(obj, a, b, time, varargin)
            if nargin < 4
                time = 0;
            end
            result = validate_tidm_jacobian_fd(obj.Const.q_0, obj.Const.r_0, obj.Const.q_0, obj.Const.r_0, ...
                obj.Const.eta_0, obj.Const.eta_dot_0, a, b, time, obj.Const, obj.Config, varargin{:});
        end

        function [X, state] = reconstructShape(obj, time)
            if nargin < 2
                time = 0;
            end
            CI = [obj.Const.q_0; obj.Const.r_0; obj.Const.eta_0];
            [X, state] = ode45(@(x,y) Forward_eta(x,y,time,obj.Const,obj.Config), obj.Config.X, CI, obj.Config.option);
        end

        function result = simulate(obj, varargin)
            p = inputParser;
            p.addParameter('time', obj.Config.time, @(x) isnumeric(x) && isvector(x));
            p.parse(varargin{:});
            [T,q,q_dot,q_dot_dot] = Time_integration_Newton_beam_released_spectral(p.Results.time, obj.Const, obj.Config);
            result = struct('T', T, 'q', q, 'q_dot', q_dot, 'q_dot_dot', q_dot_dot);
        end
    end
end
