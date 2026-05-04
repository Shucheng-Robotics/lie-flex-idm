# Refactor Report

This report summarizes the repository changes made to turn the original exploratory MATLAB project into a GitHub-ready library.

## Preserved algorithmic content

The following core algorithms were preserved and reorganized:

- `IDM_ORIN_spectral.m` - spectral inverse dynamics.
- `TIDM_spectral.m` - tangent inverse dynamics/Jacobian assembly.
- `Time_integration_Newton_beam_released_spectral.m` - implicit Newmark-Newton time integration.
- `Base_Phi.m`, `Forces_exterieur.m`, `elastic_gain.m` - reduced strain basis, distributed load model and elastic gains.
- `outils/*.m` - Lie group, Lie algebra and quaternion utilities.

## Structural changes

| Original state | GitHub-ready state |
| --- | --- |
| Flat scripts and duplicate folders | Modular `src/`, `config/`, `examples/`, `tests/`, `docs/` layout |
| Parameters as workspace scripts | `config/beam_release_parameters.m` returns `Const` and `Config` |
| Manual path management | `startup_flexid.m` adds project paths deterministically |
| Hard-coded local output paths | Cleaned core source and configurable visualization output folders |
| No tests | Added smoke tests for Lie-group utilities and default model dimensions |
| No project metadata | Added README, LICENSE, CITATION, CI workflow and portfolio notes |

## Source edits beyond file movement

1. `src/models/Time_integration_Newton_beam_released_spectral.m`
   - Removed absolute Windows file-output block from the main integration loop.
   - Added `Config.NewtonTol` and `Config.MaxNewtonIterations` support.
   - Kept optional online shape plotting behind `Config.Trace_transitoire`.

2. `src/idm/f_lambda_IDM.m`
   - Renamed the function declaration from `ORIN` to `f_lambda_IDM` to match MATLAB file naming rules.

3. `src/idm/Forward_eta_dot_IDM_ORIN_pendulum.m`
   - Renamed the function declaration to match the file name.

4. `src/visualization/Picture_shape_initial.m` and `Picture_shape_all_dofs.m`
   - Converted hard-coded path scripts into parameterized functions.

5. Added wrappers:
   - `beam_release_parameters.m`
   - `compute_elastic_gains.m`
   - `simulate_beam_release.m`

## Validation performed in this packaging pass

- Checked source tree for hard-coded Windows paths under `src/`.
- Checked for MATLAB file/function name mismatches under `src/`.
- Rendered and visually checked the Chinese technical PDF.

MATLAB itself was not available in the execution environment, so numerical smoke tests were created but not executed here.
