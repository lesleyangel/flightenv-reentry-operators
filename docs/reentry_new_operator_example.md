# Reentry 新算子示例：从对象声明到 DLL 实现

本文用 reentry object package 和 `flightenv-reentry-operators` 的现有结构说明：如果要给真实再入对象增加一个新 AtomicOperator，应该改哪些文件、跑哪些脚本、验收什么。

## 1. 示例目标

假设新增一个结构健康指标算子：

```text
operator_id: reentry.structure_health_index.atomic.v1
输入: 结构损伤场、结构温度场、结构应变场
输出: 当前健康指标 QoI
执行后端: ReentryFieldOperators.dll
```

这只是开发流程示例。真实上线前，算法负责人需要确认输入输出 schema、资源依赖、物理公式和测试 fixture。

## 2. 对象包需要新增或修改

| 文件 | 需要做什么 |
| --- | --- |
| `flightenv-object-reentry-vehicle/domain_schemas/*.schema.json` | 如果没有合适的输入/输出结构，先新增 domain schema。 |
| `flightenv-object-reentry-vehicle/operators/reentry.structure_health_index.atomic.json` | 新增 operator spec，声明端口、资源、执行后端、失败策略、checkpoint 责任。 |
| `flightenv-object-reentry-vehicle/test_vectors/operators/reentry.structure_health_index.atomic.v1/` | 新增 normal、boundary、failure 三类 fixture。 |
| `flightenv-object-reentry-vehicle/test_vectors/operator_validation_pack_manifest.json` | 把新算子加入 validation pack。 |
| `flightenv-object-reentry-vehicle/test_vectors/operator_family_migration_plan.json` | 把新算子放入对象包自己的算子族计划。 |
| `flightenv-object-reentry-vehicle/tools/adapter_registries/ballistic_adapters.local.json` | 如果新算子使用新 adapter_id，需要登记后端。 |

对象包负责“声明这个算子是什么”，但不写 DLL 导出函数。

## 3. 算子包需要新增或修改

| 文件 | 需要做什么 |
| --- | --- |
| `flightenv-reentry-operators/tools/reentry_field_dispatch_manifest.json` | 登记 `operator_id` 到 C++ header、id symbol、execute function 的映射。 |
| `flightenv-reentry-operators/src/operators/reentry_field/StructureHealthIndexOperator.hpp` | 声明该算子的 id 和 execute 函数。 |
| `flightenv-reentry-operators/src/operators/HealthQoiOperators.cpp` | 实现算法执行逻辑；也可以按职责新建 `.cpp`。 |
| `flightenv-reentry-operators/src/algorithms/**` | 如果算法较复杂，把纯计算 core 放到算法层，adapter 只负责 DTO/资源转接。 |

算子包负责“这个算子怎么算”，但不手写 generated dispatch/catalog。

## 4. 算子代码最小形态

头文件只暴露平台生成路由需要的 id 和 execute 函数：

```cpp
#pragma once

#include "ReentryFieldOperatorRuntime.hpp"

namespace flightenv::reentry_operators {

extern const char kStructureHealthIndexOperatorId[];

FeStatus ExecuteStructureHealthIndex(
    ReentryFieldOperatorExecutionContext& ctx,
    const ReentryFieldOperatorRequestView& request,
    ReentryFieldOperatorResultBuilder& result);

} // namespace flightenv::reentry_operators
```

实现文件只做三件事：

```cpp
FeStatus ExecuteStructureHealthIndex(
    ReentryFieldOperatorExecutionContext& ctx,
    const ReentryFieldOperatorRequestView& request,
    ReentryFieldOperatorResultBuilder& result)
{
    // 1. 从 typed input / tensor ref 中读取平台整理好的输入。
    // 2. 调用本算子的算法 core。
    // 3. 把输出写回 result / typed output buffer。
}
```

资源加载、模型句柄和公共上下文放在 bundle context 或算法 core 的初始化里，不要在每次 execute 中临时满目录搜索文件。

## 5. 生成和构建

从工作区根目录运行：

```powershell
powershell -NoProfile -ExecutionPolicy Bypass `
  -File .\flightenv-reentry-operators\tools\build_reentry_operators.ps1 `
  -Configuration Release `
  -Platform x64
```

该脚本会自动执行：

1. PDK typed DTO codegen
2. field operator dispatch/catalog codegen
3. VS project/filter 同步
4. MSBuild 构建 `ReentryFieldOperators.dll`

如果只想检查 VS 项目清单是否漂移：

```powershell
powershell -NoProfile -ExecutionPolicy Bypass `
  -File .\flightenv-reentry-operators\tools\sync_operator_vs_project.ps1 `
  -Check
```

## 6. 发布门禁

从工作区根目录运行 reentry 包装脚本：

```powershell
powershell -NoProfile -ExecutionPolicy Bypass `
  -File .\flightenv-reentry-operators\tools\run_reentry_operator_release_gate.ps1 `
  -RuntimeAcceptanceFutureMaxIterations 30
```

这个脚本会调用 PDK Gate 9，并检查：

- PDK schema/tooling 可用。
- 对象包 release gate 通过。
- 21 个当前算子加新增算子都具备 production-ready 字段。
- validation pack 覆盖每个算子。
- reentry operator package 构建通过。
- typed adapter boundary 通过。
- 真实对象 runtime smoke 可跑出在线帧、PF 帧、未来分支和多场 artifact。

## 7. 开发时常见错误

| 问题 | 修正方式 |
| --- | --- |
| generated dispatch 找不到 operator_id | 检查 operator spec 和 dispatch manifest 是否同时登记。 |
| port typed schema 与 contract 不一致 | 让端口 `typed_io_contract.schema_id` 与 `contract_id` 保持一致。 |
| audit 提示 adapter_id 未解析 | 检查对象包 adapter registry。 |
| VS 中看不到新增 `.cpp/.hpp` | 运行 `sync_operator_vs_project.ps1`，不要手工改 generated 清单。 |
| 算法层出现 JSON include | 把 JSON 解析留在 adapter/lifecycle 层，算法 core 只吃 DTO 或 tensor view。 |

## 8. 最终提交清单

新增真实算子时，通常提交：

- 对象包 schema/spec/test vector/adapter registry 变更。
- 算子包 dispatch manifest、`.hpp/.cpp`、必要算法 core 变更。
- 若新增 build/source 文件，提交同步后的 `.vcxproj/.filters`。
- 文档或测试说明。

不要提交：

- `_local_artifacts/**`
- `_deps/**`
- 本地运行 evidence、临时 run package、个人机器路径。
