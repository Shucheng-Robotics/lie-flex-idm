# Architecture

FlexIDM uses a path-based MATLAB library layout.  The original research functions are preserved as ordinary MATLAB functions, but the repository now separates algorithm code, configuration, examples, tests and documentation.

## Data-flow overview

```mermaid
flowchart TD
    A[beam_release_parameters] --> B[Const, Config]
    B --> C[compute_elastic_gains]
    C --> D[Time_integration_Newton_beam_released_spectral]
    D --> E[IDM_ORIN_spectral]
    D --> F[TIDM_spectral]
    E --> G[Base_Phi + spectral grid]
    F --> G
    G --> H[Forward eta / eta_dot fields]
    H --> I[Forces_exterieur]
    I --> J[Backward Lambda integration]
    J --> K[Generalized force Q_a]
    F --> L[Jacobian J]
    K --> M[Newmark-Newton correction]
    L --> M
```

## Conventions

### State ordering

- Quaternion: `[q0 q1 q2 q3]^T`, scalar-first convention.
- Pose section state: `[quaternion(4); position(3)]`.
- Body twist: `eta = [omega; v]`.
- Reduced flexible coordinates: `q`, `q_dot`, `q_dot_dot` with dimension `Const.dim_base`.
- Wrench: `[moment; force]`.

### Main structures

`Const` contains physical parameters and mutable state for legacy compatibility.  `Config` contains grids and solver options.  New code should prefer treating both as immutable inputs and returning modified copies when necessary.

## Modules

### `src/liegroups`

Reusable SE(3)/SO(3) primitives.  These are the lowest-level utilities and should not depend on model-specific files.

### `src/spectral`

Chebyshev and Legendre differentiation matrices.  The spectral IDM/TIDM routines currently use Chebyshev collocation.

### `src/models`

Flexible beam/pipe model implementation.  This layer contains the main algorithms and model-specific loads.

### `src/idm`

Original spatial ODE recursive IDM building blocks.  Kept for comparison and future ODE-vs-spectral benchmarks.

### `examples`

Short scripts that demonstrate how to run the algorithms without editing core source files.

### `tests`

Smoke tests for path setup, Lie-group identities and model dimensions.  These are intentionally lightweight so they can run in GitHub Actions with MATLAB.

## Cleanup decisions

The original code included exploratory plotting, hard-coded local file writes and duplicated folders.  The library version keeps the algorithmic content but moves side effects out of the core code path.  The `legacy/` folder preserves original scripts for traceability.

## Extended robotics-library layer

The repository now has three layers:

1. **Core numerical kernels**: original Lie-group, spectral integration, IDM and TIDM functions.
2. **Reusable robotics API**: wrappers in `src/robotics`, `src/api`, `src/loads` and `src/validation`.
3. **Object-oriented facade**: `FlexibleCosseratRod` and `NewmarkTIDMIntegrator` in `src/classes`.

```mermaid
flowchart TD
    A[User robot model] --> B[FlexibleCosseratRod / flexid_idm]
    B --> C[Config.LoadModels]
    B --> D[IDM_ORIN_spectral]
    B --> E[TIDM_spectral]
    E --> F[validate_tidm_jacobian_fd]
    D --> G[Forces_exterieur]
    G --> H[evaluate_external_loads]
    H --> I[gravity / endpoint / fluid / drag / custom loads]
    B --> J[src/robotics SE3 helpers]
```

### Why this helps reuse

- Other Cosserat rods can keep the `Const`/`Config` convention and swap only `Base_Phi`, inertial constants and load presets.
- Other multibody robots can reuse `src/robotics` for SE(3), adjoints, twists and wrenches even if they do not use the spectral Cosserat model.
- Control and optimization code can use `TIDM_spectral` or `flexid_tidm` as an analytical linearization block, then validate it with the finite-difference script.
- Portfolio demos can present the same codebase as a robotics dynamics library rather than a single flexible-pipe script.
