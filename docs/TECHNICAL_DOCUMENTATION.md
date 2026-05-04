# Technical Documentation: Lie-Group IDM/TIDM for Flexible Multibody Systems

## 1. Purpose and scope

This project implements a reduced-order flexible multibody dynamics solver based on Lie group and Lie algebra operations.  The target system is a slender flexible body, represented as a Cosserat rod or fluid-conveying pipe, whose distributed pose belongs to `SE(3)` and whose strain/twist variables belong to `se(3)`.

The project contains two closely related algorithms:

1. **IDM - Inverse Dynamics Model**: computes the base wrench and generalized modal forces required to realize a given flexible-body state, velocity and acceleration.
2. **TIDM - Tangent Inverse Dynamics Model**: computes the first-order variation/Jacobian of the inverse dynamics residual with respect to reduced flexible coordinates.  This tangent model is used inside the Newton iteration of the implicit Newmark time integrator.

The code is written in MATLAB and organized for portfolio/GitHub presentation.  The cleaned library layout keeps the original mathematical implementation but removes local-path file writes and packages the code into `src`, `examples`, `tests` and `docs` folders.

## 2. Modeling assumptions

The current beam/pipe example uses the following conventions:

- The body centerline is parameterized by arc length `X in [0,L]`.
- The pose of each cross section is represented by `g(X,t) = (R(X,t), r(X,t)) in SE(3)`.
- The strain variable is `Xi(X,t) = [kappa; gamma]`, where the first three components are angular strain and the last three are translational strain.
- The body velocity is the material twist `eta(X,t) = [omega; v]`.
- Reduced flexible coordinates `q(t)` define the active strain components through a basis matrix `Phi(X,t)`.
- Wrenches follow the ordering `[moment; force]`.

## 3. Reduced strain representation

The full six-dimensional strain is split into active and constrained parts.  The active part is selected by `Const.B`, while `Const.B_bar` spans the remaining constrained components.  In code, the active selector is defined from:

```matlab
Config.V_a = [1,1,1,0,0,0];
Const.dim_base_k = 5*[1,1,1,0,0,0];
```

For the default example this produces `Const.dim_base = 15`, i.e. five basis coefficients for each of the three angular strain components.

The strain field is reconstructed as:

```math
\Xi(X,t) = B\Phi(X,t)^Tq(t) + B_{\perp}\Xi_c + B\Xi_0.
```

The same basis gives:

```math
\dot{\Xi}(X,t) = B\Phi(X,t)^T\dot{q}(t), \qquad
\ddot{\Xi}(X,t) = B\Phi(X,t)^T\ddot{q}(t).
```

The MATLAB implementation is in `src/models/Base_Phi.m`.  It evaluates a polynomial basis on the normalized coordinate `X/L` and expands it only for the active strain components.

## 4. Lie-group kinematics

The spatial reconstruction uses first-order ODEs along `X`.

### 4.1 Quaternion orientation integration

Orientation is integrated with quaternion kinematics:

```math
\frac{dQ}{dX} = \frac{1}{2}\Omega(\Xi)Q,
```

implemented by `quaternion_dot2`.  The project uses scalar-first quaternions.

### 4.2 Position integration

Given body-frame translational strain `gamma = Xi(4:6)`, the centerline derivative is:

```math
\frac{dr}{dX} = R(Q)\gamma.
```

This is implemented in `r_dot`.

### 4.3 Twist propagation

The material twist satisfies:

```math
\eta' = -\operatorname{ad}_{\Xi}\eta + \dot{\Xi}.
```

The twist acceleration satisfies:

```math
\dot{\eta}' = -\operatorname{ad}_{\Xi}\dot{\eta}
              + \ddot{\Xi} - \operatorname{ad}_{\dot{\Xi}}\eta.
```

These two equations are integrated by spectral collocation in `IDM_ORIN_spectral.m` and `TIDM_spectral.m`.

## 5. Spectral spatial integration

The solver uses collocation nodes along the body and solves the discretized spatial ODEs as linear systems.  The current spectral routines use Chebyshev nodes from `src/spectral/cheb.m`:

```matlab
[DX, X_grille] = cheb(N_noeuds-1, Config.L);
```

For a linear ODE of the form:

```math
Y'(X) = A(X)Y(X)+b(X),
```

`integral_spectral` assembles a block differentiation matrix and imposes the boundary/initial condition through a permutation of collocation unknowns.  This allows quaternion, position, twist, twist acceleration, internal wrench and generalized-force integrals to share the same numerical mechanism.

## 6. IDM algorithm

`IDM_ORIN_spectral` computes inverse dynamics with the following pipeline.

### Step 1 - evaluate strain fields

At each collocation node, the code evaluates:

```math
\Xi_i, \dot{\Xi}_i, \ddot{\Xi}_i.
```

### Step 2 - forward reconstruction

The code integrates:

- quaternion field `QX`,
- position field `rX`,
- twist field `eta_X`,
- twist acceleration field `eta_dot_X`.

### Step 3 - distributed external force

For each node, `Forces_exterieur` returns the external wrench density `F_bar`.  The current pipe model includes internal-flow inertial terms and optional gravity.  The most important terms are functions of:

- local curvature `k`,
- curvature rate `k_dot`,
- angular velocity `omega_b`,
- internal flow speed `U_fluid`,
- fluid line density `rho_fluid_L`,
- fluid rotary inertia `J_fluid`.

### Step 4 - backward internal wrench integration

The internal wrench `Lambda` is integrated backward from the tip boundary load:

```math
\Lambda' = \operatorname{ad}_{\Xi}^T\Lambda
           + M\dot{\eta} - \operatorname{ad}_{\eta}^TM\eta - \bar{F}.
```

The root base wrench is:

```math
F_0 = -\Lambda(0).
```

### Step 5 - generalized modal force projection

The generalized modal force is computed by projecting internal wrench onto the basis:

```math
Q_a = -\int_0^L \Phi(X,t)B^T\Lambda(X,t)dX.
```

In code this is done by another call to `integral_spectral`.

## 7. TIDM algorithm

`TIDM_spectral` computes the tangent map associated with the IDM residual.  It first executes the nominal IDM pass, then loops over each reduced coordinate direction `delta q_i`.

For each basis perturbation:

```math
\delta q = e_i,
```

the code constructs:

```math
\delta\Xi, \delta\dot{\Xi}, \delta\ddot{\Xi}.
```

It then integrates the variational equations for:

- `Delta_psi_X`, the pose variation field;
- `Delta_eta_X`, the twist variation field;
- `Delta_eta_dot_X`, the twist-acceleration variation field;
- `Delta_Lambda_X`, the internal-wrench variation field;
- `Delta_Qa`, the generalized-force variation.

The final tangent matrix is assembled column by column:

```matlab
Jee = [Jee, Delta_Qa];
J = Jee;
```

This gives the Jacobian used in the flexible-coordinate Newton correction.

## 8. Implicit Newmark-Newton time integration

`Time_integration_Newton_beam_released_spectral` advances the reduced state.  For each time step `h`, the code uses Newmark parameters:

```math
\beta = \frac{1}{4}, \qquad \gamma = \frac{1}{2}.
```

The predictor is:

```math
q_{n+1}^{(0)} = q_n + h\dot{q}_n + \left(\frac{1}{2}-\beta\right)h^2\ddot{q}_n,
```

```math
\dot{q}_{n+1}^{(0)} = \dot{q}_n + (1-\gamma)h\ddot{q}_n.
```

The acceleration predictor is initialized to zero in the current implementation.  The Newmark coefficients used by TIDM are:

```math
a = \frac{\gamma}{\beta h}, \qquad b = \frac{1}{\beta h^2}.
```

The residual is:

```math
r = \begin{bmatrix} F_0 \\ Q_a \end{bmatrix}
    - \begin{bmatrix} F_{ad} \\ Q_{ad} \end{bmatrix}.
```

For the reduced flexible coordinates, the Newton correction solves:

```math
\Delta q = \left(-J - aD - K\right)^{-1}r_q.
```

Then:

```math
q_{n+1}^{(k+1)} = q_{n+1}^{(k)} + \Delta q,
```

```math
\dot{q}_{n+1}^{(k+1)} = \dot{q}_{n+1}^{(k)} + \frac{\gamma}{\beta h}\Delta q,
```

```math
\ddot{q}_{n+1}^{(k+1)} = \ddot{q}_{n+1}^{(k)} + \frac{1}{\beta h^2}\Delta q.
```

The cleaned code adds configurable Newton tolerance and iteration cap through:

```matlab
Config.NewtonTol = 1e-6;
Config.MaxNewtonIterations = 50;
```

## 9. External load model

The current load model is implemented in `src/models/Forces_exterieur.m`.

The distributed fluid force currently uses the simplified internal-flow added-mass form:

```math
f_{fluid} = -\rho_{fluid,L}\left(\dot{U}e_1
+2\hat{\omega}_b Ue_1
+\hat{k}U^2e_1\right).
```

The distributed torque currently uses:

```math
\tau_{fluid} = -U\left(2J_f\dot{k}
+ J_f(\hat{\omega}_b k)
+ \hat{\omega}_bJ_fk
+ \hat{k}J_f\omega_b\right).
```

The final distributed wrench is:

```math
\bar{F} = \begin{bmatrix}\tau_{fluid} \\ f_{fluid} + R^Tf_g\end{bmatrix}.
```

Gravity is disabled by default with `Const.Gamma_g = 0`, matching the uploaded example.

## 10. Code interfaces and parameter flow

### Main user path

```matlab
startup_flexid
[Const, Config] = beam_release_parameters('dt',0.005,'tFinal',10.0);
[Const, Kee, Dee] = compute_elastic_gains(Const, Config, 0);
[T,q,q_dot,q_dot_dot] = Time_integration_Newton_beam_released_spectral(Config.time, Const, Config);
```

### Data flow

1. `beam_release_parameters` creates physical constants, discretization settings and initial conditions.
2. `compute_elastic_gains` computes `Const.Kee` and `Const.Dee`.
3. `Time_integration_Newton_beam_released_spectral` manages time stepping.
4. Each time step calls `IDM_ORIN_spectral` and `TIDM_spectral`.
5. Those functions call `Base_Phi`, `integral_spectral`, `Forces_exterieur`, and Lie-group utilities.

## 11. Engineering cleanup and GitHub packaging

The original project was a research script collection.  For GitHub presentation, the project has been reorganized as follows:

- Core reusable functions live under `src/`.
- Parameter scripts were converted into `config/beam_release_parameters.m`.
- Demo scripts live under `examples/`.
- Smoke tests live under `tests/`.
- The main integration function no longer writes to absolute Windows paths.
- The original scripts are preserved under `legacy/` for traceability.
- README, API reference, architecture documentation, license, citation metadata and GitHub Actions workflow were added.

## 12. Known limitations and future work

1. The code uses MATLAB function-based modules rather than class-based model objects.
2. Some legacy routines in `src/idm` remain from the ODE-based formulation and should be regression-tested against the spectral routines before use in production.
3. Quaternion normalization is not explicitly enforced at every collocation solve; future code should add normalization diagnostics.
4. TIDM should be validated against finite-difference Jacobians for selected benchmark states.
5. Fluid force variants are partly commented in the source.  A future release should expose them as named model options.
6. Performance can be improved by caching basis evaluations and collocation matrices across Newton iterations.

## 13. Portfolio summary

This project demonstrates the following engineering workload:

- Implemented Lie-group kinematics on `SE(3)` for flexible multibody reconstruction.
- Implemented recursive inverse dynamics with spatial forward/backward sweeps.
- Implemented tangent inverse dynamics to obtain analytical Jacobians for Newton integration.
- Built a spectral collocation integration backend for spatial ODEs.
- Coupled the flexible-body model with a fluid-conveying pipe external load model.
- Built a reproducible MATLAB project layout with examples, documentation and smoke tests.

For robotics applications, the same algorithmic structure is directly relevant to continuum robots, soft manipulators, flexible-link arms, cable/rod systems, underwater vehicles with flexible appendages and high-fidelity model-based control.
