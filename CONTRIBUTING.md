# Contributing

Thank you for considering contributions to FlexIDM.

## Development workflow

1. Create a feature branch.
2. Run `startup_flexid` from the repository root.
3. Run `addpath('tests'); run_all_tests` before opening a pull request.
4. Keep algorithmic changes documented in `docs/TECHNICAL_DOCUMENTATION.md`.

## Code style

- Prefer small functions with explicit `Const` and `Config` inputs.
- Avoid absolute local paths in source files.
- Keep plotting, file I/O and benchmarking outside core algorithms.
- Add dimensional checks for new dynamics terms when possible.
