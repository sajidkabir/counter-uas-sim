# Changelog

All notable changes to this project are documented here. The format follows
[Keep a Changelog](https://keepachangelog.com/), and versions follow
[Semantic Versioning](https://semver.org/).

## [1.2.0] - 2026-11-30

Augmented and predictive guidance for maneuvering targets, the
package's top roadmap item.

### Added

- Augmented proportional navigation (APN): PN plus a feed-forward of
  the target's lateral acceleration, a = N * Vc * LOS_rate +
  (N / 2) * a_target_perp, after Zarchan. Target acceleration comes
  from the ground-truth model, the same documented simplification as
  PN's use of ground-truth velocity.
- Predictive intercept guidance: estimates the time to go from the
  closing speed, extrapolates the target to that intercept point
  (including its acceleration), and steers the velocity vector at the
  predicted point instead of at the target's current position.
- `acceleration_at(t)` on all three target models: zero for
  constant-velocity, centripetal (speed * turn rate, normal to the
  velocity) for maneuvering, constant for diving. Targets without the
  method still work; the new laws treat their acceleration as zero.
- Monte Carlo results now report intercepts split by target type
  (straight-line vs maneuvering), so a guidance comparison can say
  where a law wins. The CLI prints the split.
- `--guidance` on `run` and `montecarlo` now accepts `apn` and
  `predictive` alongside `pn` and `pure_pursuit`.
- 16 new tests (42 total): APN/PN equivalence on non-accelerating
  targets, the turning-target cases below, speed-limit compliance
  under all four laws, unknown-law rejection, backward compatibility
  for targets without acceleration, the closing-speed fallback, and
  the Monte Carlo split arithmetic and reproducibility.
- New example `examples/guidance_comparison.py`: all four laws
  against one 0.07 rad/s turning intruder, budgeted and unbudgeted.

### Changed

- Seed-42 Monte Carlo reference numbers (200 runs, 60 s budget):
  predictive 139 intercepts (maneuvering 5 of 41 launched) against
  PN 136 (maneuvering 2 of 41), APN 136 (maneuvering 2 of 41), pure
  pursuit 132 (maneuvering 0 of 41). Mean miss distance: PN 244.6 m,
  APN 271.7 m, predictive 288.0 m, pursuit 230.3 m. The honest
  reading is in the README: predictive wins intercepts because it
  closes maneuvering targets inside the budget, but its failures on
  hard turns overshoot further, so its mean miss is the worst of the
  four. APN fixes PN's failure mode only given more time (it
  intercepts the reference turning target in 78 s where PN never
  does, even unbudgeted), which is why it gains nothing at the 60 s
  budget.

## [1.1.0] - 2026-10-04

Guidance comparisons now price flight time honestly.

### Added

- Interceptor energy budget (`InterceptorSpec.endurance_s`, default
  60 s): when the budget is spent the attempt ends with outcome
  `energy_exhausted`. The default is a placeholder parameter; set it
  per platform from motor or battery data. Use `float("inf")` for the
  old unlimited-endurance behavior.
- `ENERGY EXHAUSTED` event-log entry and `intercept_failed` mapping in
  the engagement runner.
- `--endurance` option on the `run` and `montecarlo` CLI subcommands,
  and an `endurance_s` parameter on `run_monte_carlo`.
- 7 new tests (26 total): budget exhaustion, unlimited-endurance
  recovery, monotonic intercepts under shorter budgets, the pursuit
  chase effect, the budgeted guidance comparison, log surfacing, and
  reproducibility.

### Changed

- With the default 60 s budget, the seed-42 Monte Carlo reference
  numbers move: PN 136 of 200 intercepts (was 159), pure pursuit 132
  of 200 (was 175); mean miss distance 244.6 m (was 104.1 m). The
  budgeted comparison favors PN's fast collision courses over
  pursuit's long chases, and the README documents both the budgeted
  and the unlimited-budget numbers.

## [1.0.0] - 2026-10-01

First stable release.

### Added

- Synthetic intruder target models (`targets`): constant-velocity,
  constant-turn maneuvering, and constant-acceleration diving profiles
  as ground-truth functions of time.
- Sensor model (`sensors`): maximum range, range-dependent detection
  probability, Gaussian measurement noise, fixed update rate, all driven
  by a seeded random generator.
- Kalman tracker (`tracking`): constant-velocity state model producing
  track estimates with covariance, converging well below raw sensor
  noise.
- Threat assessment (`assessment`): 0 to 1 score combining
  time-to-perimeter, speed, and trajectory directness with documented
  weights, plus an engagement recommendation gated on track quality.
- Guidance (`guidance`): proportional navigation and a pure-pursuit
  baseline for a speed-limited, acceleration-limited kinematic
  interceptor, with a capture-radius intercept criterion.
- End-to-end engagement runner (`engagement`): detect, track, assess,
  launch, guide, outcome, with a timestamped event log.
- Seeded Monte Carlo runner (`montecarlo`) with a cost-effectiveness
  summary comparing a USD 500 low-cost interceptor concept against a
  publicly reported estimate of about USD 50,000 per missile-defence
  interceptor.
- Command-line interface with `run` and `montecarlo` subcommands.
- Test suite of 19 tests covering the kinematics, the tracker accuracy,
  the scoring order, the guidance comparison, and Monte Carlo
  reproducibility, plus GitHub Actions CI on Python 3.12.
