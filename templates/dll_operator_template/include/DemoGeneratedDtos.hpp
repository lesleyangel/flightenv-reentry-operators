#pragma once

// DemoGeneratedDtos.hpp
//
// 这个文件模拟 PDK codegen 生成的 DTO 头文件。
// 真实算子包里不要手写这些结构体，而是包含 PDK 生成物，例如：
//
//   #include "fe_typed_dto_c.h"
//
// 模板为了能独立编译，放三个最小 DTO：
// - FeFrameDemoScalarInputV1：输入 x
// - FeFrameDemoScalarOutputV1：乘二输出 y
// - FeFrameDemoScalarSquareOutputV1：平方输出 z

#include <type_traits>

namespace flightenv::demo_operator_template {

struct FeFrameDemoScalarInputV1 {
  double value;
};

struct FeFrameDemoScalarOutputV1 {
  double value;
};

struct FeFrameDemoScalarSquareOutputV1 {
  double value;
};

static_assert(std::is_standard_layout<FeFrameDemoScalarInputV1>::value,
              "Generated DTO must be standard-layout.");
static_assert(std::is_trivially_copyable<FeFrameDemoScalarInputV1>::value,
              "Generated DTO must be trivially copyable for direct typed buffer mapping.");
static_assert(std::is_standard_layout<FeFrameDemoScalarOutputV1>::value,
              "Generated DTO must be standard-layout.");
static_assert(std::is_trivially_copyable<FeFrameDemoScalarOutputV1>::value,
              "Generated DTO must be trivially copyable for direct typed buffer mapping.");
static_assert(std::is_standard_layout<FeFrameDemoScalarSquareOutputV1>::value,
              "Generated DTO must be standard-layout.");
static_assert(std::is_trivially_copyable<FeFrameDemoScalarSquareOutputV1>::value,
              "Generated DTO must be trivially copyable for direct typed buffer mapping.");

}  // namespace flightenv::demo_operator_template
