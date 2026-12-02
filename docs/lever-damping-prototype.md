# Lever damping prototype

The pure helpers calculate a task-plane force from a calibrated centre and a ready planar velocity estimate. A separate off-tick helper fits the centre from a caller-owned sample buffer. These helpers are candidates for driver integration.

## Planar force

With position `p` and centre `c` in metres, set `r = p - c`, `R = |r|`, and `t = (-r.y, r.x) / R`. For velocity `v` in metres per second and damping `b` in N·m·s/rad, the unconstrained force is `-(b / R²) * dot(v, t) * t`. Its centre moment is `-b * dot(v, t) / R`, so reversing tangential velocity reverses the moment. The ideal force is tangential and dissipative.

The force magnitude is bounded by `min(moment_cap, 1.2 N·m) / R`. Inputs must be finite, `b` must be positive, and the minimum radius and configured cap must be nonnegative. A zero cap, zero radius or radius below the configured minimum returns exact zero. The minimum radius comparison uses the squared components of the computed displacement and accepts equality. The projection retains both scaled products before subtraction and returns exact zero for radial velocity. Conservative arithmetic bounds the centre moment of the returned components even after rounding. If an extreme component rounds away, the helper checks passive work and preserves a representable command where the cap and tangency permit it.

`EvaluateLeverDamping` returns exact zero when hardware is disabled, lever mode is off, the calibration is invalid, or the estimator is warming up or invalid. It also applies the force function's finite-input checks to the ready estimate. The caller must supply a coherent calibration snapshot and a synchronized estimator-ready flag. The force calculation and this seam allocate no memory and call no hardware APIs.

## Off-tick calibration

`FitLeverCircle` uses centred and scaled algebraic least squares. It sorts the inputs so traversing the same arc in reverse produces the same fit, then evaluates the radial residuals about the returned centre and radius. The fit establishes acceptance off-tick. The result exposes its status, geometry and quality through read-only accessors. The tick seam checks `accepted()`. Failed fits can retain diagnostic values.

| Quality check | Prototype threshold |
| --- | --- |
| Input | At least 8 samples, all finite and distinct |
| Scatter conditioning | Determinant divided by trace squared of the centred planar scatter is at least 0.01 |
| Arc coverage | At least 90°, measured as one turn minus the largest gap between sorted sample angles |
| Fit residual | RMS radial error at most 1% of fitted radius and every sample's radial error at most 2% |

These thresholds qualify synthetic geometry. Session sampling, calibration freshness and generation, radius limits for the apparatus, and clinical tolerances require separate decisions. The fit allocates and sorts offline and evaluates every sample. Any future outlier-tolerant fit needs its own acceptance criteria.

## Validation and integration

With the driver dependencies installed in a ROS workspace and testing enabled, build and run the two gtest targets:

```sh
colcon build --packages-select force_dimension --cmake-args -DBUILD_TESTING=ON
colcon test --packages-select force_dimension --ctest-args -R 'test_lever_(damping|circle_fit)'
colcon test-result --verbose
```

This slice used standalone C++14 assertions on the case bodies with the local compiler. The correction evidence records the frozen candidate's failed reproductions and the corrected runs, including exact rational checks of the returned moment and a 36,000-angle saturation sweep that requires a nonzero response. ROS, the ament/GoogleTest targets and the SDK path require validation in a provisioned workspace.

The candidate parent commit introduces active and shadow trailing yaw fits and haptic timing traces. Integration review must cover the estimator's timestamps, bin gaps, state reset and warm-up, the held-yaw and idle-write paths, the wrist torque caps, the producer/consumer handoff, and the timing trace lifecycle. In lever mode, add the lever term to `cf[]` in `ApplyHapticForce`, reuse `b_free` and explicitly zero free-axis yaw damping while preserving the locked wrist axes and their caps. Use two synchronized, preallocated planar estimators and disarm on invalid data, mode transitions or calibration changes. Route neutral updates through the real output path, including from idle. Record the calibration, lever command, estimator and budget clipping in the existing timing data.

The 1.2 N·m ceiling governs the lever term's centre moment. Plane lock caps a normal-axis contribution, and sphere boundary caps its radial force magnitude. Their contributions, external force, and other enabled terms are part of the final command. A reviewed final Cartesian software bound and separate clipping evidence are required before writing to the SDK. Verify `dhdSetMaxForce` coverage for the actual mixed Cartesian/wrist-joint and DRD calls before treating it as a second bound. Local synthetic checks establish helper behavior. Control timing, SDK delivery, applied force and physical stability remain open.
