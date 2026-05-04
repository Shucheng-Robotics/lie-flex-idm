# API Reference

This document summarizes the primary public functions in the cleaned FlexIDM repository.  The original algorithms are MATLAB functions that pass model parameters through two structures:

- `Const`: physical constants, matrices and current generalized state.
- `Config`: numerical settings, spatial grid, time step and selected options.

## Configuration

### `beam_release_parameters`

```matlab
[Const, Config] = beam_release_parameters('dt',0.005,'tFinal',10.0,'UFluid',5.24)
```

Builds the default released flexible pipe configuration.

**Outputs**

| Field | Description |
| --- | --- |
| `Config.time` | Time vector. |
| `Config.X` | Spatial grid for ODE-based routines. |
| `Config.V_a` | Active strain coordinate selector. |
| `Const.dim_base` | Number of reduced coordinates. Default: `15`. |
| `Const.B`, `Const.B_bar` | Actuated and constrained strain selection matrices. |
| `Const.M_cal` | Distributed 6x6 inertia matrix. |
| `Const.q`, `Const.q_dot`, `Const.q_dot_dot` | Current reduced generalized state. |

### `compute_elastic_gains`

```matlab
[Const, Kee, Dee] = compute_elastic_gains(Const, Config, dampingScale)
```

Integrates distributed elastic/damping terms using `elastic_gain`.  It also writes `Const.Kee` and `Const.Dee`.

## Dynamics and kinematics

### `Base_Phi`

```matlab
Phi = Base_Phi(X, t, Const, Config)
```

Returns the reduced strain basis matrix at spatial coordinate `X`.  The current implementation uses a polynomial/Chebyshev-like basis matrix and the active strain selector `Config.V_a`.

### `Forward_eta`

```matlab
dy = Forward_eta(X, y, t, Const, Config)
```

Spatial forward kinematics/twist ODE.  Given the base quaternion, position and twist, integrates the body field along the rod.

State convention:

```text
y = [q_quat(4); r(3); eta(6)]
```

### `Forces_exterieur`

```matlab
[F_0, F_1, F_bar, F_bar_prime] = Forces_exterieur(X,q,r,eta,Const,Config,eta_dot,Xi,Xi_dot,time)
```

Evaluates boundary and distributed external load terms.  The cleaned model keeps the internal-flow load contributions and gravity term.

## Inverse dynamics

### `IDM_ORIN_spectral`

```matlab
[F0, Q_a] = IDM_ORIN_spectral(q_0, r_0, eta_0, time, Const, Config)
```

Spectral inverse dynamics implementation.  Returns:

- `F0`: base wrench required at the root section.
- `Q_a`: generalized reduced-coordinate wrench.

Main internal stages:

1. Construct Chebyshev nodes and differentiation matrix.
2. Evaluate reduced strain `Xi`, `Xi_dot`, `Xi_dot_dot` at collocation nodes.
3. Integrate quaternion, position, twist and twist acceleration along the rod.
4. Backward integrate internal wrench `Lambda`.
5. Project `Lambda` onto modal coordinates to produce `Q_a`.

### `TIDM_spectral`

```matlab
[F0, Q_a, J] = TIDM_spectral(qn_0,rn_0,q_0,r_0,eta_0,eta_dot_0,a,b,time,Const,Config)
```

Tangent inverse dynamics.  Returns the same wrench outputs as IDM plus `J`, the tangent map used for Newton iteration in implicit time stepping.

`a` and `b` are Newmark coefficients:

```matlab
a = Gamma/(Beta*h);
b = 1/(Beta*h^2);
```

## Time integration

### `Time_integration_Newton_beam_released_spectral`

```matlab
[T,q,q_dot,q_dot_dot] = Time_integration_Newton_beam_released_spectral(t,Const,Config)
```

Performs implicit Newmark integration.  At each step:

1. Predict `q_{n+1}`, `q_dot_{n+1}`, `q_ddot_{n+1}`.
2. Evaluate `IDM_ORIN_spectral` for reference generalized forces.
3. Evaluate `TIDM_spectral` for residual and Jacobian.
4. Solve the Newton correction.
5. Store converged state.

Important options:

| Option | Default | Meaning |
| --- | --- | --- |
| `Config.NewtonTol` | `1e-6` | Residual tolerance. |
| `Config.MaxNewtonIterations` | `50` | Maximum Newton iterations. |
| `Config.Trace_transitoire` | `0` | Enables online shape plotting. |
| `Config.Verbose` | `false` | Enables simple progress printing. |

## Lie-group utilities

| Function | Purpose |
| --- | --- |
| `hat_`, `anti_hat_` | SO(3) hat/vee maps. |
| `hat_SE3_` | se(3) matrix representation. |
| `Exp_SO3_`, `Log_SO3_` | SO(3) exponential/logarithm maps. |
| `Exp_SE3_`, `Log_SE3_` | SE(3) exponential/logarithm maps. |
| `Ad_g_`, `Ad_g_m1_` | SE(3) adjoint and inverse adjoint maps. |
| `ad_` | Lie algebra adjoint for twists/wrenches. |
| `T_SO3_`, `T_SE3_` | Tangent operators and inverses. |
| `quaternion_to_matrice`, `matrice_to_quaternion` | Quaternion/rotation conversions. |

## Robotics-friendly wrappers

### `FlexibleCosseratRod`

```matlab
rod = FlexibleCosseratRod.fromBeamRelease('dt',0.01,'tFinal',0.2)
rod = FlexibleCosseratRod.continuumArm('length',0.6,'tipForce',[0;0;0;0;0;-0.5])
```

Object-oriented facade over the existing `Const`/`Config` functions. Important methods:

| Method | Purpose |
| --- | --- |
| `setState(q,q_dot,q_dot_dot)` | Update reduced generalized coordinates. |
| `setBaseState(q_0,r_0,eta_0,eta_dot_0)` | Update root pose/twist data. |
| `withLoadPreset(name)` | Apply a named external-load preset. |
| `inverseDynamics(time)` | Calls `IDM_ORIN_spectral`. |
| `tangentInverseDynamics(a,b,time)` | Calls `TIDM_spectral`. |
| `validateTangentJacobian(a,b,time)` | Compares TIDM Jacobian with finite differences. |
| `reconstructShape(time)` | Reconstructs the centerline with `Forward_eta`. |
| `simulate()` | Calls the Newmark-Newton integration kernel. |

### `NewmarkTIDMIntegrator`

```matlab
integrator = NewmarkTIDMIntegrator(rod,'Tolerance',1e-6,'MaxNewtonIterations',30)
[a,b] = integrator.tangentCoefficients()
result = integrator.simulate()
```

Provides a class interface for Newmark/TIDM integration and exposes the tangent coefficients
`a = Gamma/(Beta*dt)` and `b = 1/(Beta*dt^2)` used by `TIDM_spectral`.

### Function-level API wrappers

| Function | Purpose |
| --- | --- |
| `flexid_idm` | User-facing wrapper around `IDM_ORIN_spectral`. |
| `flexid_tidm` | User-facing wrapper around `TIDM_spectral`. |
| `flexid_validate_tidm` | Convenience wrapper for TIDM finite-difference validation. |

## TIDM finite-difference validation

### `validate_tidm_jacobian_fd`

```matlab
result = validate_tidm_jacobian_fd(qn_0,rn_0,q_0,r_0,eta_0,eta_dot_0,a,b,time,Const,Config, ...
    'epsilon',1e-6,'tolerance',1e-2,'verbose',true)
```

Compares the analytical Jacobian returned by `TIDM_spectral` with a finite-difference Jacobian built by repeated calls to `IDM_ORIN_spectral`.

The finite-difference perturbation respects the Newmark tangent relation:

```matlab
Const_plus.q         = Const.q         + eps*e_i;
Const_plus.q_dot     = Const.q_dot     + a*eps*e_i;
Const_plus.q_dot_dot = Const.q_dot_dot + b*eps*e_i;
```

Output fields include `passed`, `J_tidm`, `J_fd`, `abs_error_fro`, `rel_error_fro` and `max_abs_error`.

### `finite_difference_tidm_jacobian`

```matlab
[J_fd, details] = finite_difference_tidm_jacobian(...)
```

Lower-level finite-difference constructor used by `validate_tidm_jacobian_fd`.

## Configurable load models

### `load_model_presets`

```matlab
Config.LoadModels = load_model_presets('continuum_arm');
```

Supported presets:

| Preset | Description |
| --- | --- |
| `vacuum` / `none` | Disables distributed and endpoint loads. |
| `gravity_only` | Enables only distributed gravity. |
| `endpoint` / `tip_force` | Enables only terminal wrench `Const.F1`. |
| `fluid_transport` / `pipe` | Original pipe transport force/torque terms. |
| `fluid_pressure` | Fluid transport plus pressure-gradient terms. |
| `fluid_full` / `added_mass` | Fluid transport, pressure-gradient and full-body added mass. |
| `continuum_arm` / `flexible_arm` | Gravity + endpoint wrench, internal fluid disabled. |

### `evaluate_external_loads`

```matlab
[F_bar,F_1,F_bar_prime,components] = evaluate_external_loads(X,q,r,eta,Const,Config,eta_dot,Xi,Xi_dot,time)
```

Centralized load evaluator used by `Forces_exterieur`. Wrench ordering is `[moment; force]` in the material/body frame.

## Continuum robot / flexible manipulator configuration

### `continuum_arm_parameters`

```matlab
[Const, Config] = continuum_arm_parameters('length',0.6,'gravity',9.81, ...
    'tipForce',[0;0;0;0;0;-0.5],'initialBendAmplitude',0.06)
```

Starts from the beam-release Cosserat-rod parameterization, disables internal fluid and enables gravity/endpoint-load terms. This is the recommended entry point for robotics portfolio examples.

## Robotics Lie-group helper functions

The `src/robotics` wrappers provide clearer names for common rigid-body and continuum-robot operations while preserving the project's internal conventions.

| Function | Purpose |
| --- | --- |
| `flexid_hat3`, `flexid_vee3` | SO(3) hat/vee maps. |
| `flexid_hat6`, `flexid_vee6` | se(3) hat/vee maps for `[omega; v]`. |
| `flexid_expSE3`, `flexid_logSE3` | SE(3) exponential/logarithm maps. |
| `flexid_adjointSE3` | SE(3) adjoint matrix. |
| `flexid_ad` | se(3) small-adjoint matrix. |
| `flexid_quat_to_rot`, `flexid_rot_to_quat` | Scalar-first quaternion/rotation conversions. |
| `flexid_make_transform`, `flexid_split_transform` | Create/split homogeneous transforms. |
