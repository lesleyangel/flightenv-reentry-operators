# DLL 算子开发模板

> 当前模板已进入 Gate 3 形态：`generated/` 下的 binding、dispatch、exports 和 test skeleton
> 由 PDK 生成器产生；typed buffer / DTO bridge / operator route helper 已上收到
> `flightenv-platform-pdk/include/FlightEnvPlatform/Adapter/`。手写代码主要保留在
> adapter 生命周期和 `src/Operators/*Operator.cpp` 的算法/DTO binding 区域。
> 重新生成请运行 `tools/generate_demo_operator_codegen.ps1`。

这个目录是给“单独写一个平台 DLL 算子包”用的复制模板。它不自动参与当前
`flightenv-reentry-operators` 主工程构建，也不影响现有 `ReentryFieldOperators.dll`。

当前模板故意放了两个最小算子，用来展示“一个 DLL 里放多个算子”时应该怎么分类：

| 算子 | operator_id | 输入 | 输出 | 最小算法 | 你主要改哪里 |
| --- | --- | --- | --- | --- | --- |
| 标量乘二 | `demo.scalar_double.atomic.v1` | `x` | `y` | `y = 2 * x` | `DemoScalarDoubleOperator.cpp` 里的 DTO binding 和 `RunScalarDoubleAlgorithm` |
| 标量平方 | `demo.scalar_square.atomic.v1` | `x` | `z` | `z = x * x` | `DemoScalarSquareOperator.cpp` 里的 DTO binding 和 `RunScalarSquareAlgorithm` |

## 先看三层边界

| 层次 | 文件 | 该写什么 | 不该写什么 |
| --- | --- | --- | --- |
| DLL 导出层 | `src/DllExports/DemoOperatorDllExports.cpp` | 固定 `flightenv_adapter_*` 导出函数，把调用转给 Adapter 层 | 不写算法、不解析资源、不改函数名 |
| Adapter 层 | `include/DemoAdapter.hpp`、`src/Adapter/DemoAdapter.cpp` | DLL 生命周期、资源初始化、typed execute 路由、共享状态 | 不堆每个算子的核心算法 |
| PDK typed buffer helper | `FlightEnvPlatform/Adapter/TypedBufferUtils.hpp` | 端口查找、Runtime allocator 调用、结果描述符创建和释放 | 不抽象某一类算子、不写物理算法 |
| PDK DTO bridge | `FlightEnvPlatform/Adapter/TypedDtoBridge.hpp` | 把 typed buffer 映射成 PDK 生成 DTO；为输出 DTO 申请 buffer | 不写具体算法、不关心 DTO 字段含义 |
| PDK route helper | `FlightEnvPlatform/Adapter/OperatorLifecycle.hpp` | 生成 dispatch 的 operator_id 路由和 result release 路由 | 不写对象语义、不解析高频端口数据 |
| 具体算子层 | `include/DemoScalar*Operator.hpp`、`src/Operators/DemoScalar*Operator.cpp` | 本算子的 DTO 绑定、执行脉络、算法核心 | 不导出 DLL ABI、不直接处理 raw data 指针 |

最重要的一点：**每个新算子至少一个独立 `.hpp/.cpp`**。只把端口查找、buffer 申请、DTO 映射、结果释放这类更抽象的桥接工具提取出去；不要针对 demo 的“一元标量算子”再做一层抽象。不要把多个算子的算法都塞进
`DemoAdapter.cpp`，也不要把 DLL 导出函数改成算子函数名。

## 一个 DLL 管多个算子的调用链

```text
workflow node.operator_id
  -> operators/*.atomic.json 找到 execution.adapter_id
  -> adapter_registries/*.json 找到 DemoOperatorDll.dll
  -> Runtime LoadLibrary(DLL)
  -> GetProcAddress("flightenv_adapter_execute_typed_v2")
  -> generated dispatch route table 根据 operator_id 路由
  -> src/Operators/DemoScalarDoubleOperator.cpp 或 DemoScalarSquareOperator.cpp
```

## 先用一句话理解每个部分

```text
对象包 JSON：告诉平台“有哪些算子、端口、数据结构、DLL 在哪”
DllExports：平台真正能找到的 C 函数入口，名字固定，不写算法
Adapter：DLL 内部总调度，负责初始化、状态、按 operator_id 分发到具体算子
PDK TypedBufferUtils：平台 typed buffer 小工具，负责查输入、申请输出、设置结果
PDK TypedDtoBridge：把 typed buffer 安全映射成结构体 DTO
PDK OperatorLifecycle：生成 route table 用它做精确 operator_id 匹配和释放路由
具体 Operator：每个算子自己的 DTO 绑定、执行流程和算法核心
```

也就是说，平台不是直接调用 `RunScalarSquareAlgorithm`。平台只会找到固定导出函数
`flightenv_adapter_execute_typed_v2`，然后代码一路转发到具体算法：

```text
flightenv_adapter_execute_typed_v2
  -> ExecuteTyped
  -> ExecuteDemoScalarSquareOperator
  -> MapInputDto / AllocateOutputDto
  -> RunScalarSquareAlgorithm
```

## 每个文件到底负责什么

| 文件 | 角色 | 开发新算子时通常怎么动 |
| --- | --- | --- |
| `object_package_fragments/domain_schemas/*.schema.json` | 数据结构声明。PDK 根据它生成 DTO。 | 新输入/输出类型要新增或修改。 |
| `object_package_fragments/operators/*.atomic.json` | 算子声明。写 operator_id、端口、contract、adapter_id、失败策略、测试向量。 | 每个新算子必须新增一份。 |
| `object_package_fragments/adapter_registries/*.json` | DLL 注册表。告诉 Runtime 某个 adapter_id 对应哪个 DLL。 | 新 DLL 要改；同 DLL 加算子通常不用新增。 |
| `src/DllExports/DemoOperatorDllExports.cpp` | DLL 对外 C ABI。Runtime 只认识这里的 `flightenv_adapter_*`。 | 基本不动，除非平台 ABI 升级。 |
| `include/DemoAdapter.hpp` | DLL 共享状态和 Adapter 内部函数声明。 | 改 `kAdapterId`，按需给 `DemoAdapterHandle` 加模型句柄、资源缓存。 |
| `src/Adapter/DemoAdapter.cpp` | DLL 内部总调度。生命周期处理、JSON fallback、typed execute 转发。 | 通常不再手写算子分发表，生成 dispatch 负责路由。 |
| `FlightEnvPlatform/Adapter/TypedBufferUtils.hpp` | PDK 公共 typed buffer 工具。查输入、申请输出、设置 result、释放描述符。 | 通常不动；除非平台 typed buffer ABI 或通用内存策略变化。 |
| `FlightEnvPlatform/Adapter/TypedDtoBridge.hpp` | PDK 公共 DTO bridge。把 typed buffer 映射成 `T`，并为输出 `T` 申请 buffer。 | 通常不动；不同结构体类型靠模板参数 `T`。 |
| `FlightEnvPlatform/Adapter/OperatorLifecycle.hpp` | PDK 公共 route helper。生成 dispatch 用它按 operator_id 精确匹配。 | 通常不动。 |
| `include/DemoGeneratedDtos.hpp` | 模拟 PDK 生成 DTO。真实项目用 PDK 生成头替代。 | 模板演示用，真实算子不手写。 |
| `include/DemoScalarDoubleOperator.hpp` | 乘二算子的端口、schema、DTO、函数声明。 | 复制成你的算子头文件，然后改常量。 |
| `src/Operators/DemoScalarDoubleOperator.cpp` | 乘二算子的 DTO 绑定、执行流程和算法核心。 | 复制成你的算子实现，然后改 DTO 绑定和 `RunXXXAlgorithm`。 |
| `include/DemoScalarSquareOperator.hpp` | 平方算子的端口、schema、DTO、函数声明。 | 第二个算子的参考写法。 |
| `src/Operators/DemoScalarSquareOperator.cpp` | 平方算子的 DTO 绑定、执行流程和算法核心。 | 第二个算子的参考写法。 |

## 每个函数到底是干嘛的

### 1. `src/DllExports/DemoOperatorDllExports.cpp`

这些函数是 **平台直接调用的函数**，名字固定。你写算子时不要改名。

| 函数 | 谁调用 | 作用 | 是否写算法 |
| --- | --- | --- | --- |
| `flightenv_adapter_create_v1` | Runtime | 创建一个 DLL adapter handle。 | 否 |
| `flightenv_adapter_destroy_v1` | Runtime | 销毁 handle，释放 DLL 级状态。 | 否 |
| `flightenv_adapter_describe_v1` | Runtime | 查询 DLL/adapter 能力。 | 否 |
| `flightenv_adapter_resolve_v1` | Runtime | 解析资源绑定、模型路径等。 | 否 |
| `flightenv_adapter_initialize_v1` | Runtime | 初始化 adapter，例如加载模型。 | 否 |
| `flightenv_adapter_warmup_v1` | Runtime | 预热。 | 否 |
| `flightenv_adapter_execute_v1` | Runtime | JSON 兼容执行入口。高频 IO 不走它。 | 否 |
| `flightenv_adapter_execute_typed_v2` | Runtime | typed buffer 主执行入口。 | 否，只转发 |
| `flightenv_adapter_release_typed_result_v2` | Runtime | 释放 typed 执行返回的临时描述符。 | 否 |
| `flightenv_adapter_snapshot_v1` | Runtime | 取 checkpoint/evidence 快照。 | 否 |
| `flightenv_adapter_flush_v1` | Runtime | 刷新异步输出或日志。 | 否 |
| `flightenv_adapter_shutdown_v1` | Runtime | 关闭 adapter 会话。 | 否 |

### 2. `src/Adapter/DemoAdapter.cpp`

这些函数是 **DLL 内部的总调度函数**。平台不会直接按这些名字找函数，DllExports 会转发到这里。

| 函数 | 作用 | 开发者通常改不改 |
| --- | --- | --- |
| `CreateAdapterHandle` | `new DemoAdapterHandle`，创建 DLL 内部状态。 | 少量改，比如初始化成员默认值。 |
| `DestroyAdapterHandle` | `delete DemoAdapterHandle`，释放 DLL 内部状态。 | 如果 handle 里有模型/文件句柄，要补释放。 |
| `HandleLifecycleCall` | 统一处理 describe/resolve/initialize/warmup/snapshot/flush/shutdown。 | 真接模型时会改，加载资源和模型放这里。 |
| `ExecuteJsonFallback` | JSON 执行兼容入口，目前只返回提示。 | 通常不承载高频算法。 |
| `ExecuteTyped` | typed 执行入口，转给 PDK 生成的 route table。 | 加新算子时重新运行 codegen，不手改路由。 |
| `ReleaseTypedResult` | 转给 PDK 生成的 release route table。 | 加新算子时重新运行 codegen，不手改路由。 |
| `WriteJsonResponse` | 把 JSON 写进 Runtime 提供的 buffer。 | helper，通常不动。 |
| `LifecycleJson` | 生成生命周期返回 JSON。 | 能力描述变多时可改。 |
| `OperatorLifecycle` route helper | 对低频 envelope 里的 `operator_id` 做精确字段匹配。 | 平台 ABI 升级时优先在 PDK helper 中替换。 |

### 3. `FlightEnvPlatform/Adapter/TypedBufferUtils.hpp`

这是 **更底层的 typed buffer 工具层**。它不抽象“一元标量算子”，也不规定算子族。
它只处理平台 typed buffer 层面稳定的共同动作。

| 名字 | 作用 | 开发者通常改不改 |
| --- | --- | --- |
| `TypedBufferQuery` | 描述要查找的输入端口、schema、dtype 和最小字节数。 | 具体算子会创建自己的 query。 |
| `FindInputBuffer` | 从 `request.inputs` 中找到匹配的输入 buffer。 | 通常不动。 |
| `AllocateOutputBuffer` | 调 Runtime allocator 申请输出 buffer。 | 通常不动。 |
| `SetSingleOutputResult` | 填写一个输出描述符和最小 response_json。 | 通常不动。 |
| `ReleaseResultDescriptors` | 释放 response_json 和 outputs 描述符数组。 | 通常不动。 |

如果以后是多输出、张量引用、场 artifact，可以继续补更抽象的 buffer 工具；
但不要把某一种 demo 算子形态过早抽成公共执行器。

### 4. `FlightEnvPlatform/Adapter/TypedDtoBridge.hpp`

这是 **泛型 DTO 桥接层**。它的任务是让具体算子不直接碰 `input->data`、`static_cast` 和 allocator。

| 名字 | 作用 | 开发者通常改不改 |
| --- | --- | --- |
| `DtoPortBinding` | 描述端口、schema、DTO 名字和二进制格式。 | 具体算子会创建自己的 binding。 |
| `MapInputDto<T>` | 把输入 buffer 映射成 `const T*`，并校验大小和对齐。 | 通常不动。 |
| `AllocateOutputDto<T>` | 为输出 DTO 类型 `T` 申请 Runtime 托管 buffer。 | 通常不动。 |
| `MappedInputDto<T>` | 输入 DTO 映射结果，包含原始 buffer 描述和 `const T*`。 | 通常不动。 |
| `AllocatedOutputDto<T>` | 输出 DTO 分配结果，包含输出 buffer 描述和 `T*`。 | 通常不动。 |

### 5. 具体算子文件

这些才是 **每个算子自己的代码**。

| 函数/变量 | 作用 | 你主要改什么 |
| --- | --- | --- |
| `kScalarDoubleInputBinding` | 乘二算子输入端口/schema/DTO 绑定。 | 改成你的输入 DTO 绑定。 |
| `kScalarDoubleOutputBinding` | 乘二算子输出端口/schema/DTO 绑定。 | 改成你的输出 DTO 绑定。 |
| `RunScalarDoubleAlgorithm` | 乘二算子的算法核心，签名是 `const InputDto& -> OutputDto&`。 | 换成你的算法核心。 |
| `ExecuteDemoScalarDoubleOperator` | 乘二算子的 DTO 映射、输出申请、算法调用、结果返回。 | 按你的输入输出和算法改。 |
| `ReleaseDemoScalarDoubleResult` | 本算子的释放包装。 | 有额外临时对象时再补。 |
| `kScalarSquareInputBinding` | 平方算子输入 DTO 绑定。 | 第二个算子的参考。 |
| `kScalarSquareOutputBinding` | 平方算子输出 DTO 绑定。 | 第二个算子的参考。 |
| `RunScalarSquareAlgorithm` | 平方算子的算法核心，签名是 `const InputDto& -> OutputDto&`。 | 第二个算子的参考。 |
| `ExecuteDemoScalarSquareOperator` | 平方算子的 DTO 映射、输出申请、算法调用、结果返回。 | 第二个算子的参考。 |
| `ReleaseDemoScalarSquareResult` | 平方算子的释放包装。 | 第二个算子的参考。 |

最短记法：

```text
DllExports 负责“平台能叫到我”
Generated dispatch 负责“这个请求该给哪个算子”
PDK TypedBufferUtils 负责“平台 buffer 的通用搬运活”
PDK TypedDtoBridge 负责“把 buffer 安全映射成结构体 DTO”
具体 Operator 负责“绑定哪些 DTO、怎么初始化、怎么算、怎么释放”
对象包 JSON 负责“平台怎么知道这个算子存在”
```

当前模板中两个算子共用：

```text
adapter_id = adapter.demo.scalar_bundle
DLL        = DemoOperatorDll.dll
```

但它们有各自的：

```text
operator_id
input/output port
schema_id / contract_id
typed_io_contract
test_vectors
failure_policy
checkpoint_responsibility
```

## 不要改的平台 ABI 导出名

Runtime 用 `GetProcAddress` 查找下面这些名字。改名后平台就找不到 DLL 接口。

```text
flightenv_adapter_create_v1
flightenv_adapter_destroy_v1
flightenv_adapter_describe_v1
flightenv_adapter_resolve_v1
flightenv_adapter_initialize_v1
flightenv_adapter_warmup_v1
flightenv_adapter_execute_v1
flightenv_adapter_execute_typed_v2
flightenv_adapter_release_typed_result_v2
flightenv_adapter_snapshot_v1
flightenv_adapter_flush_v1
flightenv_adapter_shutdown_v1
```

## 目录内容

```text
dll_operator_template/
  DemoOperatorDll.vcxproj
  DemoOperatorDll.vcxproj.filters
  include/
    DemoAdapter.hpp
    DemoGeneratedDtos.hpp
    DemoScalarDoubleOperator.hpp
    DemoScalarSquareOperator.hpp
  src/
    Adapter/
      DemoAdapter.cpp
    DllExports/
      DemoOperatorDllExports.cpp
    Operators/
      DemoScalarDoubleOperator.cpp
      DemoScalarSquareOperator.cpp
  object_package_fragments/
    domain_schemas/
      demo_scalar_input.schema.json
      demo_scalar_output.schema.json
      demo_scalar_square_output.schema.json
    operators/
      demo_scalar_double.atomic.json
      demo_scalar_square.atomic.json
    adapter_registries/
      demo_scalar_bundle.local.json
    test_vectors/
      operators/
        demo_scalar_double/
          normal.input.json
          normal.expected.json
        demo_scalar_square/
          normal.input.json
          normal.expected.json
      tolerances/
        default_numeric_tolerance.json
```

## 你开发新 DLL 算子的最小步骤

| 顺序 | 必须做吗 | 改哪里 | 改什么 |
| --- | --- | --- | --- |
| 1 | 必须 | `object_package_fragments/domain_schemas/*.schema.json` | 定义输入、输出数据结构。结构体来源在这里，不在 C++ 里手写。 |
| 2 | 必须 | `object_package_fragments/operators/*.atomic.json` | 改 `operator_id`、端口、输入输出 contract、`execution.adapter_id`。 |
| 3 | 必须 | `object_package_fragments/adapter_registries/*.json` | 改 `adapter_id` 和 DLL 路径，Runtime 靠它找到你的 DLL。 |
| 4 | 必须 | `include/DemoAdapter.hpp` | 改 DLL 级 `adapter_id`，以及 DLL 共享状态 `DemoAdapterHandle`。 |
| 5 | 必须 | `include/<YourOperator>.hpp` | 写本算子的 `operator_id`、端口、schema、DTO 名字。 |
| 6 | 必须 | `src/Operators/<YourOperator>.cpp` | 把示例算法换成真实算法调用。 |
| 7 | 必须 | `tools/generate_demo_operator_codegen.ps1` | 重新生成 binding、dispatch、exports 和 test skeleton；不要手改路由表。 |
| 8 | 通常要 | `.vcxproj` 和 `.filters` | 把新增 `.hpp/.cpp` 加进 VS 项目和筛选器。 |

## 结构体声明去哪弄

不要先手写 C++ struct。先在对象包里定义 schema：

```text
flightenv-object-xxx/domain_schemas/*.schema.json
```

然后运行 PDK codegen。生成物会出现在类似位置：

```text
_local_artifacts/platform-pdk/codegen/<object_id>/<profile>/include/flightenv_typed_dto/
```

算子 DLL 里包含生成头：

```cpp
#include "fe_typed_dto_c.h"
```

当前模板为了保持可复制，用 `DemoGeneratedDtos.hpp` 模拟 PDK 生成 DTO。真实落地时删除这份模拟头，
改为包含 PDK 生成头，例如 `fe_typed_dto_c.h`。

## 每个算子文件里哪些地方必须改

以 `DemoScalarSquareOperator.cpp` 为例：

```cpp
AdapterAbiStatus RunScalarSquareAlgorithm(
    const FeFrameDemoScalarInputV1& input,
    FeFrameDemoScalarSquareOutputV1& output) {
  output.value = input.value * input.value;
  return AdapterAbiStatus::Ok;
}

const auto input =
    MapInputDto<FeFrameDemoScalarInputV1>(request, kScalarSquareInputBinding);

AllocatedOutputDto<FeFrameDemoScalarSquareOutputV1> output{};
AllocateOutputDto(request, kScalarSquareOutputBinding, input.buffer->node_id, output);

RunScalarSquareAlgorithm(*input.dto, *output.dto);
```

所以现在的回答是：**每个算子文件要保留完整执行脉络，但普通算子开发者不直接管内存地址**。
不同结构体类型通过 `MapInputDto<T>` / `AllocateOutputDto<T>` 的模板参数接入。具体算子文件写：

```text
1. 本算子的输入 DTO 绑定
2. 本算子的输出 DTO 绑定
3. 初始化/执行/关闭中真正需要的逻辑
4. 算法核心：const InputDto& -> OutputDto&
5. Release 包装
```

真实复杂算子建议继续拆成：

```text
具体算子 .cpp -> PDK TypedDtoBridge -> PDK TypedBufferUtils -> algorithms/<YourAlgorithm>.cpp
```

JSON 只保留给 workflow、初始化参数、资源绑定、evidence 和运行配置。高频输入输出端口不要走 JSON。

## 两个容易混淆的函数

`ExecuteDemoScalarDoubleOperator` / `ExecuteDemoScalarSquareOperator` 是 **Adapter 内部调用的算子执行函数**。
它们不是平台直接 `GetProcAddress` 的导出函数。平台只认识 `flightenv_adapter_execute_typed_v2`。

`ReleaseDemoScalarDoubleResult` / `ReleaseDemoScalarSquareResult` 是 **释放对应算子临时结果描述符的函数**。
当前两个算子最后都转给通用 `ReleaseResultDescriptors`。如果某个算子有额外临时对象，再在自己的 release 包装里补。

## 推荐边界

建议每个真实算子保持三段：

```text
Generated DTO / typed buffer bridge  // 只做数据搬运和 contract 检查
Algorithm core                       // 纯计算，不读 JSON，不碰平台 Runtime
Adapter ABI wrapper                  // create/initialize/execute/snapshot 等生命周期
```

初始化参数、资源路径、模型绑定可以通过 JSON 生命周期接口传入；高频输入输出端口走 typed buffer / DTO。
