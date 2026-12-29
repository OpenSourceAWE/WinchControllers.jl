### Unreleased
#### Added
- support for Julia 1.14, also for the optimized build, the juliaup channel `1.14+opt`: `bin/install` offers both,
  `Manifest-v1.14.toml.default` is the default manifest, and CI tests it on Ubuntu, with its release candidate until 1.14.0 is out.

#### Changed
- `bin/update_default_manifests` also updates the manifest for Julia 1.14; it uses the channel `<version>+opt` if only
  that one is installed

### WinchControllers v0.6.7 2026-12-28
#### Changed
- `[compat]` of the main and docs projects accepts KiteUtils 0.15

### WinchControllers v0.6.6 2026-11-14
#### Changed
- `[compat]` of the main and docs projects accepts KiteUtils 0.14

### WinchControllers v0.6.5 2026-10-17
#### Added
- `bin/update_default_manifests` updates `Manifest-v<version>.toml.default` for Julia 1.12
  and 1.13 one after the other; it stops at the first version whose installation or tests
  fail, so a new default manifest is only written if all tests pass
- `bin/install` has the new options `--update` (update all packages instead of using the
  default manifest), `-y`/`--yes` (no questions, use the default Julia version),
  `--version X.Y` or `+X.Y` (use Julia X.Y for this run without changing the juliaup
  default), and `-h`/`--help`

#### Changed
- BREAKING: Julia 1.10 and 1.11 are no longer supported (`[compat]` of the main, test and
  docs projects); `Manifest-v1.11.toml.default` is removed, and `bin/install` offers only
  Julia 1.12 and 1.13
- `[compat]` accepts NLsolve 5 as well as 4.5.1, so WinchControllers can be used together
  with KiteModels 0.13 on the SciMLBase 3 stack
- the `docs` project accepts KiteUtils 0.13; it allowed only 0.11 and 0.12, which held the
  whole workspace on KiteUtils 0.12
- README and documentation: the `git checkout` tag is now `v0.6.5`, the links to KiteModels,
  KiteUtils, AtmosphericModels, KiteViewers, KitePodModels and KiteControllers point to
  OpenSourceAWE, and the usage section of the README explains the modes `"piecewise"` and
  `"reelout"` of `WCSettings.mode`. The home page of the documentation got the same usage
  section and a link to KiteModels.

#### Fixed
- `install_examples()` did not add ControlSystemsBase, RobustAndOptimalControl and
  FiniteDiff, which `stability_lfc.jl` and `stability_ufc.jl` need, but LaTeXStrings and
  StatsBase, which no example uses. It now adds the packages the examples need in one
  `Pkg.add` call.
- `copy_examples()` and `install_examples()` copied the `Project.toml` (and any manifest) of
  the `examples` folder into the project of the user. It loads WinchControllers from the
  parent folder (`[sources]`), which is only valid inside this repository, and the examples
  activated it. Now these files are not copied, and the examples activate their own folder
  only if it contains a `Project.toml`.
- new tests `test/test_install_examples.jl` run `copy_examples()` and `install_examples()` in
  a temporary folder and environment (without precompilation) and check that all packages of
  `examples/Project.toml` are added
- `bin/install` (and therefore `bin/update_default_manifests`) failed at its last step in a
  fresh Julia environment, because it loaded LiveServer in the docs project, which does not
  declare it. It now loads only Documenter; `scripts/build_docu.jl` installs LiveServer when
  it is needed.
- `WinchPosController` sets the anti-windup tracking time of its speed PI to
  `Tt = winch_speed_ti`. It was unset, so `DiscretePIDs` used its 10 s fallback, and after
  a long torque saturation the integrator unwound five times slower than it wound up.
  Changes the output only during and after a saturation at `winch_torque_limit`.

### WinchControllers v0.6.4 2026-09-28
#### Added
- an Acknowledgements section in the README, crediting the MERIDIONAL project (EU Horizon
  Europe grant agreement no. 101084216)

#### Changed
- `Manifest-v1.13.toml.default` re-resolved with Julia 1.13.1; its Pkg also hashes
  `[sources]`, so a manifest from 1.13.0 warned that the project had changed

### WinchControllers v0.6.3 2026-09-26
#### Changed
- `[compat]` accepts KiteUtils 0.13 as well as 0.11.1 and 0.12

#### Removed
- `WCSettings.force_limit_tau_rise`; the force low-pass of the soft limiter is now
  always symmetric (`force_limit_tau`). `LowPass` still supports `tau_rise`.

### WinchControllers v0.6.2 2026-09-24
#### Added
- acceleration feed-forward in `winch_position_torque!`: new keyword `inertia` (drum
  inertia seen from the motor) and `WinchPosController.acc_ff`, set from the new
  `WCSettings.winch_acc_ff`, add `acc_ff·inertia·a_ref·gear_ratio/drum_radius`,
  where `a_ref` is the slope of the rate-limited speed setpoint; the default `0.0`
  keeps the old behaviour
- `WCSettings.v_sat_beta`: optional soft `v_sat` clamp in `calc_vro_soft` via
  `soft_min`; the default `Inf` keeps the hard `min(v, v_sat)`
- constants `AWE_TRIM_KV`, `AWE_TRIM_F_MIN`, `AWE_TRIM_F_MAX` and `AWE_TRIM_BETA`,
  the AWETrim winch curve that `use_awe_trim` blends towards
- `examples/plot_winch_curve.jl`: `SOFT_LFC_ONLY` mode, plotting force and winch power
  over reel-out speed with aligned axis zeros in the paper's font and saving it as
  `winch_curve.pdf`
- support for Julia 1.13 in `bin/install`, with the default manifest
  `Manifest-v1.13.toml.default`
- a testset for the acceleration feed-forward in `test/test_torque_controllers.jl`
#### Changed
- `AWE_TRIM_F_MAX` (the AWETrim `f_max`) lowered from 8000 N to 7200 N
- `data/wc_settings_soft_lfc.yaml`: `f_low` 350 → 700 N, `f_high` 8000 → 7200 N,
  `reel_in_beta` 11 → 20, and `v_sat_beta: 10.0`
- `examples/plot_winch_curve.jl`: the AWETrim curve now undoes the soft `v_sat`
  clamp; force swept up to 8400 N, the V3 winch's rated force
- compat for `MakieControlPlots` in the examples and test projects raised to 0.1.18
- compat for `julia`, `LinearAlgebra`, `Pkg` and `Test` extended to 1.13
- `scripts/build_docu.jl` installs `LiveServer` in the global environment if it is missing

### WinchControllers v0.6.1 2026-09-03
#### Added
- soft force limiting for REEL_OUT mode: `WCSettings.force_limit` (`"hard"`/`"soft"`)
  replaces the `UpperForceController` with `calc_vro_soft`, a continuous law with no
  threshold or hand-over
- `calc_vro_soft`, the exact inverse of the `kv*sqrt(force)` tension curve, smoothly
  saturated at `f_low` and `f_high` via `softminus_beta`/`softplus_beta` (helpers
  `sp_inv`, `soft_min`)
- `WCSettings.soft_lfc`: also replaces the `LowerForceController` with a straight
  reel-in line through `(0, v_reel_in)`/`(f_low, 0)`, handed over to the tension curve
  via `soft_min` (sharpness `reel_in_beta`); `WinchController` validates
  `reel_in_beta * kv * sqrt(f_low) >= 8` and the other `soft_lfc` invariants at
  construction time
- `WCSettings.force_limit_tau`: low-pass filtering of the measured force before
  `calc_vro_soft` inverts it
- `LowPass` component in `src/components.jl`, a first-order low-pass filter with
  independent rise/fall time constants
- `WCSettings.use_awe_trim`/`f_high_awe_trim`: blend `calc_vro_soft` towards AWETrim's
  own tension-curve constants
- `data/wc_settings_soft_lfc.yaml`/`data/system_soft_lfc.yaml` and
  `examples/plot_winch_curve.jl`, plotting the soft-limited winch curve with and
  without `soft_lfc`
- `test/test_soft_limit.jl`, covering `calc_vro_soft`, `soft_min`, the `LowPass`
  filter and the `WinchController` validation errors
- documentation of soft force limiting in `docs/src/settings.md`
#### Changed
- `f_err(logger)` returns `0.0` instead of erroring when every logged force error is
  `NaN` (e.g. under `soft_lfc`, where neither force controller ever activates)

### WinchControllers v0.6.0 2026-08-16
#### Added
- torque controllers, moved here from V3Kite.jl: `WinchPosController` (cascaded
  length/speed control) and `WinchForceController` (compliant force mode), with
  `winch_position_torque!`, `winch_force_torque!`, `force_to_torque` and
  `winch_acc_limit`
- the `winch_pos_*`/`winch_speed_*`/`winch_ff_scale`/`winch_force_*`/`winch_len_kp`/
  `winch_damp` fields on `WCSettings`, tuning the torque controllers from the same
  `wc_settings.yaml`
- `DiscretePIDs` dependency, used by the torque controllers' inner speed loop
- documentation of the torque controllers in `docs/src/winchcontroller.md`
- `test/test_torque_controllers.jl`, covering `force_to_torque`, `winch_acc_limit`,
  the saturation/rate-limiting of `winch_position_torque!` and the `f_lpf`
  initialization/force floor of `winch_force_torque!`
- `build/` to `.gitignore`
#### Changed
- `WCSettings.dt` defaults to `NaN` instead of `0.02`, so a caller that forgets
  to set it fails loudly instead of silently running at the wrong timestep

### WinchControllers v0.5.6 2026-08-14
#### Added
- REEL_OUT winch-controller mode: `WCSettings.mode` (`"piecewise"`/`"reelout"`), dispatched in
  `calc_vro`; `test = true` still selects `"reelout"` for backwards compatibility
- the examples `test_reelout.jl` (bench-test plot of the REEL_OUT law) and `test/test_reelout.jl`
  (headless tracking test), both added to `menu.jl`/`menu2.jl`
- `menu()` and `menu2()` functions defined by `bin/run_julia`, bringing up `examples/menu.jl` /
  `examples/menu2.jl` in an interactive session
- `bin/install` script
- default manifests `Manifest-v1.11.toml.default` and `Manifest-v1.12.toml.default`
- CI badge in `README.md`
#### Changed
- switched from `ControlPlots` to `MakieControlPlots` throughout `examples/`, `test/`, `mwes/` and
  the `src/` docstrings
- `bin/run_julia`: forwards arguments to `julia` and `cd`s to the repo root when invoked from `bin/`
- improved `bin/install`
- CI workflow fixes

### WinchControllers v0.5.5 2026-03-23
#### Added
- `CITATION.cff` file
- `.markdownlint` configuration file

### WinchControllers v0.5.4 2026-03-03
#### Added
- the package `RobustAndOptimalControl`
- the example `stability_ufc.jl` which tests the stability of the upper force controller
#### Changed
- bump KiteUtils to 0.11.1
- use subprojects instead of TestEnv
- fix warnings

### WinchControllers v0.5.3 2025-05-31
#### Added
- the functions `get_v_set()`, `get_f_err()`
- the script `autotune.jl`, using the **NOMAD** optimizer
- added a documentation page for the autotuning feature
- added the function `install_examples()` and updated the docu accordingly

### WinchControllers v0.5.2
#### Added
- the script `test_components.jl`
#### Changed
- export `saturate()`

### WinchControllers v0.5.1 2025-05-28
#### Added
- all public functions document
- add page `Performance Indicators` to documentation
- add page `Tests` to documentation
- add `WCLogger` for logging
- add `menu.jl` to the folder examples
- the functions `f_err()`, `v_err()` and `gamma()` to calculate the performance indicators of the winch controller based on the log file of a test case 

#### Changed
- reduced `df_high` in `wc_settings.yaml` to reduce oscillations
- all examples are making use of `wc_settings.yaml` now
- the function `get_v_err` returns now `NaN` instead of zero when the speed controller is inactive
- improved the plots of the examples
