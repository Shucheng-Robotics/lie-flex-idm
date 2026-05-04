function [F_bar, F_1, F_bar_prime, components] = evaluate_external_loads(X,q,r,eta,Const,Config,eta_dot,Xi,Xi_dot,time)
%EVALUATE_EXTERNAL_LOADS Evaluate configurable distributed/boundary wrenches.
%
%   [F_bar,F_1,F_bar_prime,components] = evaluate_external_loads(...)
%   returns a material-frame distributed wrench F_bar = [tau; f], the terminal
%   boundary wrench F_1, and a components struct useful for debugging. This
%   function centralizes the load-model switches used by Forces_exterieur.

loads = default_load_model_config();
if isfield(Config, 'LoadModels')
    loads = merge_load_model_config(loads, Config.LoadModels);
end

R = quaternion_to_matrice(q);
Aire = Const.A;
Gamma_g = Const.Gamma_g;

F_bar = zeros(6,1);
F_bar_prime = zeros(6,1);
components = struct();
components.gravity = zeros(6,1);
components.internalFluid = zeros(6,1);
components.endpointForce = zeros(6,1);
components.linearDrag = zeros(6,1);
components.quadraticDrag = zeros(6,1);
components.custom = zeros(6,1);

if isfield(loads, 'enabled') && ~loads.enabled
    F_1 = zeros(6,1);
    return;
end

if loads.endpointForce.enabled
    F_1 = [R', zeros(3,3); zeros(3,3), R'] * Const.F1;
else
    F_1 = zeros(6,1);
end
components.endpointForce = F_1;

if loads.gravity.enabled
    f_g_world = [0; 0; -Const.rho*Aire*Gamma_g];
    components.gravity = [zeros(3,1); R' * f_g_world];
    F_bar = F_bar + components.gravity;
end

if loads.internalFluid.enabled
    k = Xi(1:3);
    k_dot = Xi_dot(1:3);
    e1 = [1;0;0];
    omega_b = eta(1:3);
    v_b = eta(4:6);
    v_b_dot = eta_dot(4:6);

    U_fluid = Const.U_fluid;
    if isfield(Const, 'U_fluid_dot')
        U_fluid_dot = Const.U_fluid_dot;
    else
        U_fluid_dot = 0;
    end

    f_fluid = zeros(3,1);
    tau_fluid = zeros(3,1);

    if isfield(loads.internalFluid, 'transportForce') && loads.internalFluid.transportForce
        f_fluid = f_fluid - Const.rho_fluid_L * ( ...
            U_fluid_dot*e1 + 2*hat_(omega_b)*(U_fluid*e1) + hat_(k)*(U_fluid*U_fluid*e1));
    end

    if isfield(loads.internalFluid, 'fullBodyAddedMass') && loads.internalFluid.fullBodyAddedMass
        f_fluid = f_fluid - Const.rho_fluid_L * (v_b_dot + hat_(omega_b)*v_b);
    end

    if isfield(loads.internalFluid, 'pressureGradient') && loads.internalFluid.pressureGradient
        p0 = Const.p_air + Config.L*Const.f_darcy*Const.rho_fluid*U_fluid^2*0.5/Const.pipe.d + ...
            Const.Gamma_b*Const.rho_fluid*U_fluid^2*0.5/Const.pipe.d;
        P_partial_s = Const.pipe.A*Const.f_darcy*Const.rho_fluid*U_fluid^2*0.5/Const.pipe.d;
        P = p0*Const.pipe.A - X*P_partial_s;
        f_fluid = f_fluid - (P_partial_s + Const.rho_fluid_L*Const.Gamma_b*U_fluid^2*0.5/Const.pipe.d)*e1 - P*hat_(k)*e1;
    end

    if isfield(loads.internalFluid, 'angularTransportTorque') && loads.internalFluid.angularTransportTorque
        J_f = Const.J_fluid;
        tau_fluid = tau_fluid - U_fluid * ( ...
            2*J_f*k_dot + J_f*(hat_(omega_b)*k) + hat_(omega_b)*(J_f*k) + hat_(k)*(J_f*omega_b));
    end

    components.internalFluid = [tau_fluid; f_fluid];
    F_bar = F_bar + components.internalFluid;
end

if isfield(loads, 'linearDrag') && loads.linearDrag.enabled
    c = loads.linearDrag.coefficient(:);
    if numel(c) == 1
        c = c*ones(6,1);
    end
    components.linearDrag = -diag(c(1:6))*eta;
    F_bar = F_bar + components.linearDrag;
end

if isfield(loads, 'quadraticDrag') && loads.quadraticDrag.enabled
    c = loads.quadraticDrag.coefficient(:);
    if numel(c) == 1
        c = c*ones(6,1);
    end
    components.quadraticDrag = -diag(c(1:6))*(abs(eta).*eta);
    F_bar = F_bar + components.quadraticDrag;
end

if loads.custom.enabled
    if isempty(loads.custom.functionHandle)
        error('evaluate_external_loads:MissingCustomFunction', ...
            'Config.LoadModels.custom.enabled is true, but no functionHandle was provided.');
    end
    [custom_wrench, custom_prime] = loads.custom.functionHandle( ...
        X,q,r,eta,Const,Config,eta_dot,Xi,Xi_dot,time);
    components.custom = custom_wrench;
    F_bar = F_bar + custom_wrench;
    if exist('custom_prime', 'var') && ~isempty(custom_prime)
        F_bar_prime = F_bar_prime + custom_prime;
    end
end

if loads.boundary.suppressDistributedLoadsAtEnds
    tol = loads.boundary.tolerance;
    if X <= tol || X >= Config.L - tol
        F_bar = zeros(6,1);
        F_bar_prime = zeros(6,1);
    end
end
end
