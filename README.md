# FlightEnv Reentry Operators

This local repository contains reentry-vehicle-specific AtomicOperator adapter
implementations. It is intentionally separate from `flightenv-platform-pdk`
and from the object declaration package:

- `flightenv-platform-pdk` defines platform contracts, schemas, compiler, and
  Runtime Host behavior.
- `flightenv-object-reentry-vehicle` declares object resources, operator specs,
  workflows, and object-owned fixtures.
- `flightenv-reentry-operators` implements concrete object-specific adapters.

Current build products:

| Project | Output | Purpose |
| --- | --- | --- |
| `ReentryBallisticAdapters` | `_deps/workspace/<Platform>/<Configuration>/ReentryBallisticAdapters.exe` | C++ JSON-file adapter for real trajectory transition and database trajectory replay transition. |
| `ReentryFieldOperators` | `_deps/workspace/<Platform>/<Configuration>/ReentryFieldOperators.dll` | C++ DLL ABI bundle for reentry field coefficient transition and POD field reconstruction AtomicOperators. |

`ReentryFieldOperators.dll` is one physical DLL that exposes multiple logical
AtomicOperators through the platform adapter ABI. Workflow composition still uses
separate `operator_id` values, while heavy resources are initialized once in the
DLL-level field bundle context. It owns the field-coefficient, POD
reconstruction, and sensor-projection operators that are trained from the same
field/sensor assets:

- `reentry.aero_pressure_coef_transition.atomic.v1`
- `reentry.aero_heatflux_coef_transition.atomic.v1`
- `reentry.structure_coef_transition.atomic.v1`
- `reentry.pod_reconstruct_pressure_field.atomic.v1`
- `reentry.pod_reconstruct_heatflux_field.atomic.v1`
- `reentry.pod_reconstruct_strain_field.atomic.v1`
- `reentry.pod_reconstruct_temperature_field.atomic.v1`
- `reentry.pressure_sensor_projection.atomic.v1`
- `reentry.heatflux_sensor_projection.atomic.v1`
- `reentry.strain_sensor_projection.atomic.v1`
- `reentry.temperature_sensor_projection.atomic.v1`

The Runtime Host serializes calls across the same DLL boundary for the current
MVP. This keeps shared initialization deterministic and avoids requiring every
legacy model loader to be reentrant before the real BPNN/POD internals are moved
behind the AtomicOperator interface.

Build:

```powershell
powershell -NoProfile -ExecutionPolicy Bypass -File .\tools\build_reentry_operators.ps1 -Configuration Release -Platform x64
```
