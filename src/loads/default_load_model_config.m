function loads = default_load_model_config(varargin)
%DEFAULT_LOAD_MODEL_CONFIG Build a configurable external-load model struct.
%
%   loads = default_load_model_config('gravity',true,'internalFluid',true)
%   returns a nested struct consumed by Forces_exterieur/evaluate_external_loads.
%
%   Load families:
%       gravity          distributed body weight in the material frame
%       internalFluid    transport, added-mass and pressure-gradient pipe terms
%       endpointForce    terminal wrench Const.F1
%       linearDrag       optional body-frame distributed viscous drag
%       quadraticDrag    optional body-frame distributed quadratic drag
%       custom           user-supplied wrench callback
%
%   For named presets, use load_model_presets.m.

p = inputParser;
p.addParameter('gravity', true, @(x) islogical(x) || isnumeric(x));
p.addParameter('internalFluid', true, @(x) islogical(x) || isnumeric(x));
p.addParameter('endpointForce', true, @(x) islogical(x) || isnumeric(x));
p.addParameter('boundarySuppression', true, @(x) islogical(x) || isnumeric(x));
p.addParameter('fullBodyAddedMass', false, @(x) islogical(x) || isnumeric(x));
p.addParameter('pressureGradient', false, @(x) islogical(x) || isnumeric(x));
p.parse(varargin{:});

loads = struct();
loads.enabled = true;

loads.gravity = struct();
loads.gravity.enabled = logical(p.Results.gravity);
loads.gravity.description = 'Distributed body weight transformed into the material frame.';

loads.internalFluid = struct();
loads.internalFluid.enabled = logical(p.Results.internalFluid);
loads.internalFluid.transportForce = true;
loads.internalFluid.angularTransportTorque = true;
loads.internalFluid.fullBodyAddedMass = logical(p.Results.fullBodyAddedMass);
loads.internalFluid.pressureGradient = logical(p.Results.pressureGradient);
loads.internalFluid.description = ['Internal flow terms for a fluid-conveying rod. ', ...
    'The default transport-force/torque terms match the original spectral IDM scripts.'];

loads.endpointForce = struct();
loads.endpointForce.enabled = logical(p.Results.endpointForce);
loads.endpointForce.description = 'Terminal wrench Const.F1 mapped into the local material frame.';

loads.linearDrag = struct();
loads.linearDrag.enabled = false;
loads.linearDrag.coefficient = zeros(6,1);
loads.linearDrag.description = 'Optional body-frame distributed wrench -diag(c)*eta.';

loads.quadraticDrag = struct();
loads.quadraticDrag.enabled = false;
loads.quadraticDrag.coefficient = zeros(6,1);
loads.quadraticDrag.description = 'Optional body-frame distributed wrench -diag(c)*abs(eta).*eta.';

loads.boundary = struct();
loads.boundary.suppressDistributedLoadsAtEnds = logical(p.Results.boundarySuppression);
loads.boundary.tolerance = 1e-12;
loads.boundary.description = 'Suppress distributed load exactly at X=0 and X=L for spectral boundary consistency.';

loads.custom = struct();
loads.custom.enabled = false;
loads.custom.functionHandle = [];
loads.custom.description = ['Optional user hook. Signature: ', ...
    '[wrench, wrenchPrime] = f(X,q,r,eta,Const,Config,eta_dot,Xi,Xi_dot,time).'];
end
