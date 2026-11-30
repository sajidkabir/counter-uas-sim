"""Example: the four guidance laws against one turning intruder.

A 38 m/s intruder turning at 0.07 rad/s, launched on from 3,060 m
out under the default 60 s energy budget. PN runs out of energy
654 m away; APN needs 78 s, so it needs the budget lifted; the
predictive law intercepts inside the budget. Run it with
``python examples/guidance_comparison.py`` from the repo root.
"""

from counter_uas_sim import InterceptorSpec, ManeuveringTarget, run_intercept

target = ManeuveringTarget((-3000.0, 600.0), (38.0, -6.0), 0.07)

print(f"{'law':12s} {'outcome':18s} {'miss':>8s} {'flight':>7s}")
for law in ("pn", "apn", "predictive", "pure_pursuit"):
    result = run_intercept(target, (0.0, 0.0), 0.0, InterceptorSpec(),
                           guidance=law)
    print(f"{law:12s} {result.outcome:18s} "
          f"{result.miss_distance_m:8.1f} {result.flight_time_s:7.1f}")

print()
print("Same target, budget lifted (endurance unlimited):")
for law in ("pn", "apn", "predictive"):
    result = run_intercept(target, (0.0, 0.0), 0.0,
                           InterceptorSpec(endurance_s=float("inf")),
                           guidance=law)
    print(f"{law:12s} {result.outcome:18s} "
          f"{result.miss_distance_m:8.1f} {result.flight_time_s:7.1f}")
