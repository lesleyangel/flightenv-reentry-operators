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
- `reentry.ballistic_observation.atomic.v1`
- `reentry.online_measurement_source.atomic.v1`
- `reentry.particle_filter.atomic.v1`
- `reentry.structure_damage_accumulation.atomic.v1`
- `reentry.tps_ablation_accumulation.atomic.v1`
- `reentry.shell_failure_decision.atomic.v1`
- `reentry.structure_failure_decision.atomic.v1`
- `reentry.vehicle_remaining_life_estimator.atomic.v1`

The Runtime Host serializes calls across the same DLL boundary for the current
MVP. This keeps shared initialization deterministic and avoids requiring every
legacy model loader to be reentrant before the real BPNN/POD internals are moved
behind the AtomicOperator interface.

## ReentryFieldOperators 源码拆分约定

`ReentryFieldOperators.cpp` 只保留 DLL ABI、生命周期、模型加载、共享资源上下文和底层 kernel
函数，不再直接堆放每个逻辑算子的执行分支。

新增或调整 field 算子时按下面的边界放置：

- 每个逻辑算子必须有一个独立接口头文件，放在 `src/operators/reentry_field/*.hpp`。
- 算子实现按职责分组放在 `src/operators/*Operators.cpp`，当前分为状态转移、POD 重构、观测、滤波、健康/QoI。
- `src/operators/ReentryFieldOperatorRuntime.hpp` 定义共享执行上下文和 kernel 函数表，算子实现只通过这个上下文调用旧模型能力。
- `tools/reentry_field_dispatch_manifest.json` 维护 DLL 实现清单，声明每个 operator id 对应的头文件、id 常量和执行函数。
- `tools/generate_field_operator_dispatch.ps1` 调用 PDK 生成 `src/operators/generated/*`，并审计对象包 spec 与 DLL 实现清单是否一致。
- `tools/sync_operator_vs_project.ps1` 根据源码树自动同步 `ReentryFieldOperators.vcxproj/.filters`，保持 VS 项目文件稳定排序、去重和分类。
- `src/operators/ReentryFieldOperatorCatalog.*` 只包装 generated catalog，对外提供 operator id 列表。
- `src/operators/generated/ReentryFieldOperatorDispatch.generated.cpp` 负责 `operator_id` 到执行函数的注册表式分发，不承载算法逻辑。
- 新逻辑算子必须加入 manifest；新增/删除 `.cpp/.hpp` 由 VS 同步脚本发现，构建脚本会自动生成 dispatch/catalog 并更新 VS 工程与筛选器。

Build:

```powershell
powershell -NoProfile -ExecutionPolicy Bypass -File .\tools\build_reentry_operators.ps1 -Configuration Release -Platform x64
```

The build script runs PDK TypedDTO codegen before MSBuild and passes
`FlightEnvTypedDtoRoot` to the Visual Studio projects. By default generated DTO files
are written under:

```text
..\_local_artifacts\platform-pdk\codegen\reentry_vehicle\dev
```

VS project sync:

```powershell
powershell -NoProfile -ExecutionPolicy Bypass -File .\tools\sync_operator_vs_project.ps1
powershell -NoProfile -ExecutionPolicy Bypass -File .\tools\sync_operator_vs_project.ps1 -Check
```

The sync script is idempotent. It owns the `ReentryFieldOperators` C++ source/header
item groups and filters only; build settings, include directories, output paths, and
MSBuild imports remain in the hand-maintained project body.

Typed algorithm cores live under `src/algorithms`. Those files consume generated C ABI
DTO headers and must not include JSON libraries. Adapter wrappers may still parse JSON
for lifecycle envelopes, initialization, resource bindings, and evidence.

Typed adapter boundary audit:

```powershell
powershell -NoProfile -ExecutionPolicy Bypass -File .\tools\audit_typed_adapter_boundary.ps1
```

This audit enforces that typed algorithm cores and typed bridge helpers do not
depend on JSON/wrapper payloads, and that the concrete adapters expose
`flightenv_adapter_execute_typed_v2`.  The current release path still allows the
typed ABI wrapper to read `typed_request->request_json` for initialization,
resource binding, and evidence context.  To test the future stricter ABI target,
run:

```powershell
powershell -NoProfile -ExecutionPolicy Bypass -File .\tools\audit_typed_adapter_boundary.ps1 -RequireNoTypedRequestJson
```

## Ballistic Time Semantics

Ballistic adapters consume public runtime cadence and internal integration cadence
separately:

- Public dispatch uses `node.runtime_time.effective_delta_t_s`.
- Internal numerical integration uses `node.integration_policy.internal_dt_s`.
- Adapter evidence records `requested_delta_t_s`, `internal_dt_s`,
  `actual_internal_dt_s`, `substep_count`, and `final_time_s`.
- Internal substeps are not exported through `trajectory.samples`; the adapter output
  carries public target-time states only.

Current Phase 2 TypedDTO trial:

- `reentry.ballistic_transition.atomic.v1`
  - adapter wrapper: `ReentryBallisticAdapters/ReentryBallisticAdapters.cpp`
  - typed core: `src/algorithms/ReentryBallisticTransitionAlgorithm.*`
  - typed DTO: `FeFrameReentryBallisticStateV1`

## Production Operator Development

New operator development should follow the PDK guide and the reentry-specific
worked example:

```text
..\flightenv-platform-pdk\docs\operator_developer_guide.md
docs\reentry_new_operator_example.md
```

For this package, the shortest production release gate is:

```powershell
powershell -NoProfile -ExecutionPolicy Bypass `
  -File .\tools\run_reentry_operator_release_gate.ps1 `
  -RuntimeAcceptanceFutureMaxIterations 30
```

The gate validates the PDK, validates the object package, audits production
operator maturity, audits the validation pack, builds this operator package,
checks the typed adapter boundary, and runs the real-object online-to-RUL smoke
unless `-SkipRuntimeAcceptance` is supplied.
