# FlexIDM: Lie-Group Inverse Dynamics for Flexible Multibody Systems

[![MATLAB](https://img.shields.io/badge/MATLAB-R2021b%2B-blue.svg)](https://www.mathworks.com/products/matlab.html)
[![License: MIT](https://img.shields.io/badge/License-MIT-yellow.svg)](LICENSE)
[![Domain](https://img.shields.io/badge/domain-robotics%20dynamics-informational.svg)](#technical-highlights)

FlexIDM is a MATLAB research codebase for **flexible multibody kinematics and dynamics** using **Lie group / Lie algebra representations**.  The project implements:

- **IDM** - recursive inverse dynamics for Cosserat-style flexible bodies.
- **TIDM** - tangent inverse dynamics for the analytical Jacobian used in Newton iterations.
- **SE(3)/SO(3) tools** - exponential/logarithm maps, adjoint operators and quaternion utilities.
- **Spectral spatial integration** - Chebyshev/Legendre collocation for reconstructing orientation, position, twist and internal wrench fields.
- **Implicit Newmark-Newton integration** - stable time marching for reduced flexible coordinates.
- **Fluid-conveying pipe load model** - distributed inertial/fluid terms coupled to the flexible body dynamics.

The repository has been reorganized from exploratory scripts into a GitHub-ready library layout with reusable `src/` functions, reproducible examples, smoke tests and documentation.

<p align="center">
  <img src="assets/beam_vibration.gif" alt="Flexible beam vibration demo" width="520"/>
</p>

## Why this project is relevant for robotics roles

This code demonstrates practical experience with the components that appear in robot dynamics, manipulation and simulation roles:

| Robotics capability | Evidence in this repository |
| --- | --- |
| Lie-group rigid-body kinematics | `src/liegroups`: `Exp_SE3_`, `Log_SE3_`, `Ad_g_`, `ad_`, quaternion conversion |
| Multibody dynamics | Recursive forward/backward sweeps in `src/idm` and `src/models/IDM_ORIN_spectral.m` |
| Flexible-body modeling | Reduced Cosserat strain basis in `Base_Phi.m`, distributed inertia/stiffness in `compute_elastic_gains.m` |
| Numerical optimization/linearization | Tangent inverse dynamics Jacobian in `TIDM_spectral.m` for Newton correction |
| Simulation engineering | Newmark time integration, spectral collocation, smoke tests, examples and CI workflow |
| Physical modeling | Gravity, elastic, damping and internal fluid-conveying loads in `Forces_exterieur.m` |

## Repository structure

```text
lie-flex-idm/
├── src/
│   ├── liegroups/        # SO(3), SE(3), adjoint, hat/vee, quaternion utilities
│   ├── robotics/         # User-facing transform/twist/wrench helper wrappers
│   ├── api/              # flexid_idm, flexid_tidm and validation wrappers
│   ├── classes/          # FlexibleCosseratRod and NewmarkTIDMIntegrator
│   ├── idm/              # Original recursive IDM building blocks
│   ├── models/           # Cosserat beam/pipe model, IDM, TIDM, Newmark integration
│   ├── spectral/         # Chebyshev/Legendre collocation grids
│   ├── integration/      # Fixed-step ODE methods
│   ├── rigid/            # Rigid-body dynamics helper demo
│   ├── loads/            # Configurable gravity/fluid/drag/custom load models
│   ├── validation/       # TIDM-vs-finite-difference Jacobian checks
│   ├── utils/            # Linear algebra and hydraulic helper utilities
│   └── visualization/    # Plotting and centerline reconstruction utilities
├── config/               # Reusable parameter constructors
├── examples/             # End-to-end scripts for demonstrations
├── tests/                # Lightweight MATLAB smoke tests
├── docs/                 # Technical documentation and API reference
├── assets/               # GIFs and rendered figures for README/demo use
├── data/reference/       # Small reference data files
└── legacy/               # Original scripts preserved for traceability
```

## Quick start

Clone the repository and run from the MATLAB command window:

```matlab
startup_flexid
addpath('tests')
run_all_tests
```

Run the shortest flexible-system demo:

```matlab
startup_flexid
run examples/run_beam_release_demo.m
```

Run the continuum-robot / flexible-arm demo:

```matlab
startup_flexid
run examples/run_continuum_arm_demo.m
```

Validate the analytical TIDM Jacobian against a finite-difference Jacobian:

```matlab
startup_flexid
run examples/validate_tidm_jacobian_demo.m
```

Programmatic use:

```matlab
startup_flexid
result = simulate_beam_release('dt', 0.01, 'tFinal', 0.1, 'trace', false);
plot(result.T, result.q(1,:)); grid on;
```

Object-oriented robotics use:

```matlab
startup_flexid
rod = FlexibleCosseratRod.continuumArm('length',0.6,'tipForce',[0;0;0;0;0;-0.5]);
[F0, Q_a] = rod.inverseDynamics(0.0);

integrator = NewmarkTIDMIntegrator(rod);
[a,b] = integrator.tangentCoefficients();
[~,~,J] = rod.tangentInverseDynamics(a,b,rod.Config.dt);
```

Configurable load models:

```matlab
[Const, Config] = beam_release_parameters();
Config.LoadModels = load_model_presets('continuum_arm');  % gravity + endpoint, no internal fluid
Config.LoadModels.linearDrag.enabled = true;
Config.LoadModels.linearDrag.coefficient = 0.01*ones(6,1);
```

## Main APIs

| Function | Purpose |
| --- | --- |
| `beam_release_parameters` | Builds `Const` and `Config` structures for the released flexible pipe example. |
| `compute_elastic_gains` | Integrates reduced stiffness and damping matrices along the body. |
| `IDM_ORIN_spectral` | Computes base wrench `F0` and generalized modal force `Q_a` by inverse dynamics. |
| `TIDM_spectral` | Computes the tangent inverse dynamics Jacobian used by Newton iterations. |
| `Time_integration_Newton_beam_released_spectral` | Runs implicit Newmark time integration for reduced flexible coordinates. |
| `Forward_eta` | Reconstructs quaternion, position and twist fields along the body. |
| `Forces_exterieur` | Compatibility wrapper that evaluates configurable distributed and boundary external loads. |
| `load_model_presets` | Named presets for vacuum, gravity-only, fluid pipe and continuum-arm loads. |
| `validate_tidm_jacobian_fd` | Compares the analytical TIDM Jacobian against finite differences. |
| `FlexibleCosseratRod` | MATLAB class wrapper for IDM/TIDM, shape reconstruction and load configuration. |
| `NewmarkTIDMIntegrator` | MATLAB class wrapper exposing Newmark tangent coefficients and simulation. |
| `flexid_expSE3`, `flexid_logSE3`, `flexid_adjointSE3` | User-facing SE(3)/se(3) robotics helper functions. |

See `docs/API_REFERENCE.md` for a more detailed interface table.

## Mathematical core

The body state along arc length `X` is represented by a pose `g(X) in SE(3)` and a body strain/twist variable `Xi(X) in se(3)`.  Reduced modal coordinates `q` parameterize the actuated strain components through a polynomial/spectral basis:

```math
\Xi(X,t) = B \Phi(X,t)^T q(t) + B_{\perp}\Xi_c + B\Xi_0.
```

The IDM algorithm performs a forward pass to reconstruct `g`, `eta`, `eta_dot`, then a backward pass to integrate internal wrench `Lambda`, and finally projects distributed wrench into generalized coordinates:

```math
Q_a = -\int_0^L \Phi(X,t) B^T \Lambda(X,t)\,dX.
```

The TIDM algorithm repeats the same pipeline for first-order variations, producing the Jacobian `J = partial Q_a / partial q`, which is used in the Newton correction of the implicit Newmark step.

## Important cleanup from the original research scripts

The original project was exploratory and contained absolute Windows logging paths and script-level side effects.  This GitHub version keeps the algorithmic implementation but removes those side effects from the core integration path:

- no hard-coded `D:/...` output writes in the cleaned `src/models/Time_integration_Newton_beam_released_spectral.m`;
- reusable parameter constructor instead of script-only parameters;
- `startup_flexid.m` for deterministic path setup;
- smoke tests for Lie-group utilities and default model dimensions;
- docs and examples separated from core algorithms.

## Portfolio extensions included

This version includes several additions designed to make the repository read as a reusable robotics dynamics library rather than a one-off research script:

- automatic TIDM analytical-Jacobian vs finite-difference validation;
- configurable external-load models for vacuum, gravity, endpoint wrench, pipe-flow, pressure, linear drag, quadratic drag and custom hooks;
- a continuum-robot / flexible-arm example built on the same IDM/TIDM kernels;
- MATLAB class wrappers: `FlexibleCosseratRod` and `NewmarkTIDMIntegrator`;
- user-facing SE(3)/se(3) coordinate-transform helpers in `src/robotics`;
- API wrappers `flexid_idm`, `flexid_tidm` and `flexid_validate_tidm` for cleaner integration into other robot projects.

## Roadmap

- Add benchmark scripts comparing spectral and ODE spatial integration.
- Add Python/MATLAB Engine wrapper for batch simulation experiments.
- Package examples as MATLAB Live Scripts for portfolio presentation.
- Add contact/environment wrench examples for manipulation and legged-robot links.

## License

MIT License.  See `LICENSE`.
