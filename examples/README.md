# Examples

Run all examples from the repository root after calling:

```matlab
startup_flexid
```

## `run_beam_release_demo.m`

Runs a short flexible pipe/beam simulation with the implicit Newmark-TIDM integrator and plots the first reduced coordinate.

## `reconstruct_shape_demo.m`

Reconstructs and plots the Cosserat-rod centerline from the reduced strain coordinates using Lie-group forward kinematics.

## `run_rigid_body_demo.m`

Demonstrates the auxiliary rigid-body dynamics function with an externally prescribed joint-like excitation.

## `validate_tidm_jacobian_demo.m`

Runs an automatic comparison between the analytical TIDM Jacobian and a central finite-difference Jacobian. This is the main regression check after editing TIDM, load models, basis functions or Newmark parameters.

## `run_continuum_arm_demo.m`

Builds a continuum-robot / flexible-manipulator model with gravity and terminal load, evaluates IDM/TIDM and reconstructs the centerline. This is the recommended robotics portfolio demo because it shows the codebase can be reused outside the original fluid-conveying-pipe benchmark.
