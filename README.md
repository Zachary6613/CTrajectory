# CTrajectory

CTrajectory 是一个面向机器人、电机控制和单片机的纯 C99 多轴轨迹规划库。它在速度、加速度和 jerk 限制下生成平滑轨迹，提供位置控制、速度控制、在线重新规划和固定周期采样接口。轨迹数值可以在编译时选择 `float` 或 `double`。

当前版本：`0.6.0`。

## 主要能力

- 1～16 轴，修改 `CTRAJ_MAX_DOF` 可调整上限
- 每轴独立的速度、加速度和 jerk 限制
- 位置控制和速度控制
- 静止到静止的解析七段 S 曲线
- 任意初始/目标速度和加速度
- 多轴时间同步
- 运行中修改目标或限制后自动重新规划
- 单段位置轨迹失败时自动平滑停车，再运动到最终目标
- 任意时刻采样和固定控制周期更新
- 最短持续时间 `minimum_duration`
- `enabled[]` 按轴启用或禁用；禁用轴保持恒加速度运动
- 桌面和单片机两种计算模式
- 编译期选择单精度 `float` 或双精度 `double`
- 不使用动态内存，不依赖操作系统
- CMake 安装及 `find_package()` 支持

CTrajectory 的接口设计参考了 Ruckig，但它是独立实现，不包含 Ruckig 源码。当前还不支持非对称正负限制、位置上下限、路径点、相位同步和任意状态下的解析时间最优求解。

## 编译与测试

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build
ctest --test-dir build --output-on-failure
```

## 选择 float 或 double

默认使用 `float`，适合没有硬件双精度浮点单元的单片机：

```bash
cmake -S . -B build -DCTRAJECTORY_REAL_TYPE=FLOAT
```

需要更高数值精度时使用 `double`：

```bash
cmake -S . -B build-double -DCTRAJECTORY_REAL_TYPE=DOUBLE
```

公共 API 和结构体字段统一使用 `ctraj_real_t`。应用程序中的轨迹变量建议也使用该类型；需要明确转换数值常量时可以使用 `CTRAJ_REAL()`：

```c
ctraj_real_t cycle_time = CTRAJ_REAL(0.001);
input.target_position[0] = CTRAJ_REAL(327670.0);
```

精度是编译期 ABI 配置，不能通过运行时的 `ctraj_config_t` 切换。库和应用程序必须使用相同的 `CTRAJ_REAL_IS_FLOAT` 定义，否则结构体布局不一致。通过 CMake 的 `CTrajectory::ctrajectory` 目标链接时，该定义会自动传递给应用；不使用 CMake 时，float 模式使用 `-DCTRAJ_REAL_IS_FLOAT=1`，double 模式使用 `-DCTRAJ_REAL_IS_FLOAT=0`。

`float` 通常约有 7 位有效数字，速度更快且占用更少内存；`double` 通常约有 15～16 位有效数字，但在部分 MCU 上会使用软件运算，重新规划时间可能明显增加。切换精度后必须重新编译库和应用程序。

项目包含三个示例：

```bash
./build/ctrajectory_demo           # 多轴位置轨迹
./build/ctrajectory_online_demo    # 在线修改位置目标
./build/ctrajectory_velocity_demo  # 在线修改速度目标
```

## 快速开始：位置控制

`ctraj_input_init()` 默认选择位置控制。下面生成两轴静止到静止轨迹：

```c
#include <stddef.h>
#include <ctrajectory/ctrajectory.h>

ctraj_generator_t generator;
ctraj_input_t input;
ctraj_output_t output;
ctraj_result_t result;
size_t axis;

ctraj_init(&generator, 2, 0.001); /* 两轴，1 ms 控制周期 */
ctraj_input_init(&input, 2);

input.target_position[0] = 1.0;
input.target_position[1] = -0.5;

for (axis = 0; axis < 2; ++axis) {
    input.max_velocity[axis] = 0.8;
    input.max_acceleration[axis] = 1.5;
    input.max_jerk[axis] = 5.0;
}

result = ctraj_plan(&generator, &input);
if (result < 0) {
    /* 规划失败，不能使用 output。 */
    return;
}

while (result == CTRAJ_WORKING) {
    result = ctraj_update(&generator, &output);
    motor_set_position(output.new_position);
}
```

位置模式使用以下输入：

- 当前状态：`current_position/velocity/acceleration`
- 目标状态：`target_position/velocity/acceleration`
- 运动限制：`max_velocity/acceleration/jerk`

静止到静止使用解析七段 S 曲线；存在非零初末速度或加速度时优先使用五次多项式，并自动增加轨迹时间直至满足限制。如果单段五次轨迹无法满足限制，并且目标速度和目标加速度均为零，规划器会自动回退为两阶段轨迹：先限 jerk 平滑停车，再使用七段 S 曲线运动到最终位置。

## 速度控制

将 `control_interface` 设置为 `CTRAJ_CONTROL_VELOCITY`：

```c
ctraj_input_init(&input, 1);
input.control_interface = CTRAJ_CONTROL_VELOCITY;

input.current_velocity[0] = 0.0;
input.current_acceleration[0] = 0.0;
input.target_velocity[0] = 0.6;
input.target_acceleration[0] = 0.0;
input.max_acceleration[0] = 1.2;
input.max_jerk[0] = 4.0;

result = ctraj_plan(&generator, &input);
while (result == CTRAJ_WORKING) {
    result = ctraj_update(&generator, &output);
    motor_set_velocity(output.new_velocity);
}
```

速度模式的规则：

- 忽略 `target_position[]`
- 忽略 `max_velocity[]`，调用方直接给出目标速度
- 使用 `max_acceleration[]` 和 `max_jerk[]` 限制速度过渡
- `new_position[]` 是速度积分结果
- `new_velocity[]` 可发送给电机速度环
- `new_acceleration[]` 是当前规划加速度

速度模式使用三次速度多项式，并解析计算加速度和 jerk 极值，不依赖离散约束采样。完整示例见 `demo/velocity.c`。

## 在线重新规划

`ctraj_update_online()` 会在首次调用以及以下输入变化时重新规划：

- 目标状态变化
- 运动限制变化
- 控制接口变化
- 实际当前状态偏离上一周期预期状态；位置模式比较 `p/v/a`，速度模式比较 `v/a`

每个成功周期都要调用 `ctraj_pass_output_to_input()`，将输出回填成下一周期的当前状态：

```c
for (;;) {
    /* 可在这里修改目标位置、目标速度或运动限制。 */
    result = ctraj_update_online(&generator, &input, &output);

    if (result < 0) {
        /* 本次 output 不可用，进入安全保持或停车逻辑。 */
        break;
    }

    motor_set_command(&output);
    ctraj_pass_output_to_input(&output, &input);

    if (result == CTRAJ_FINISHED) {
        break;
    }
}
```

`output.new_calculation == 1` 表示当前周期重新计算了轨迹。重新规划时位置、速度和加速度连续，但 jerk 允许改变。

## 单片机模式

使用配置结构启用单片机模式：

```c
static ctraj_generator_t generator;
static ctraj_input_t input;
static ctraj_output_t output;

ctraj_config_t config;
ctraj_config_init(&config);
config.mode = CTRAJ_MODE_EMBEDDED;

ctraj_init_with_config(&generator, 7, 0.001, &config);
```

| 模式 | 位置多项式约束采样 | 时长二分次数 | 适用场景 |
|---|---:|---:|---|
| `CTRAJ_MODE_DESKTOP` | 1024 | 60 | PC、工控机、离线规划 |
| `CTRAJ_MODE_EMBEDDED` | 128 | 24 | STM32、GD32、ESP32 |

可以覆盖模式默认值：

```c
config.constraint_samples = 64;          /* 0：使用模式默认值 */
config.duration_search_iterations = 20;  /* 0：使用模式默认值 */
config.maximum_duration = 60.0;
```

`constraint_samples` 和 `duration_search_iterations` 不能低于 8。减少它们会加快非零边界位置轨迹的规划，但也会降低约束峰值和最短时间的搜索精度。解析七段 S 曲线和速度控制的解析极值检查不受采样数影响。

在单片机上建议：

- 将规划器、输入和输出对象声明为全局或 `static`
- 将 `CTRAJ_MAX_DOF` 设置为设备实际最大轴数，避免为不用的轴保留轨迹内存
- 在普通任务中调用规划函数
- 在定时控制周期中调用 `ctraj_update()`
- 不要在电机定时器中断内执行复杂在线重新规划

例如单轴固件可以在配置 CMake 时只保留一轴内存：

```bash
cmake -S . -B build-mcu \
    -DCTRAJECTORY_MAX_DOF=1 \
    -DCTRAJECTORY_REAL_TYPE=FLOAT \
    -DCTRAJECTORY_BUILD_DEMO=OFF \
    -DBUILD_TESTING=OFF \
    -DCMAKE_BUILD_TYPE=Release
```

`CTRAJECTORY_MAX_DOF` 会作为库的公开编译定义传递给引用项目，确保库和应用使用相同的结构体大小。

## 错误与安全处理

所有规划和更新函数都必须检查返回值：

| 返回值 | 含义 |
|---:|---|
| `CTRAJ_WORKING (0)` | 轨迹仍在运行 |
| `CTRAJ_FINISHED (1)` | 已到达目标状态 |
| `CTRAJ_ERROR_INVALID_INPUT (-100)` | 输入或配置无效 |
| `CTRAJ_ERROR_TRAJECTORY_DURATION (-101)` | 在最大时长内未找到可行轨迹 |
| `CTRAJ_ERROR_NOT_PLANNED (-2)` | 尚未成功规划轨迹 |

输入错误的常见原因：

- 所需的最大速度、最大加速度或最大 jerk 小于等于零
- 位置模式的当前/目标速度超过速度限制
- 当前/目标加速度超过加速度限制
- 输入包含 `NaN` 或无穷大
- `minimum_duration > maximum_duration`

使用 `ctraj_validate_input()` 获取详细信息：

```c
char message[128];
ctraj_validate_input(&generator, &input, message, sizeof(message));
```

返回 `-101` 的常见原因：

- `maximum_duration` 太小
- 当前状态在物理上不可行
- 单段多项式和停车后运动回退都无法满足限制
- 目标速度或目标加速度非零，此时停车后七段 S 曲线回退不适用

例如在位置模式中，速度已经达到上限而加速度仍指向速度增大的方向时，受 jerk 限制后速度会先越限，可能无法规划。

### 安全要求

`ctraj_update_online()` 返回错误时，本次 `output` 不保证有效，禁止继续发送给电机。真实设备必须保存上一条成功指令，并切换到以下一种安全策略：

- 保持上一条安全指令
- 使用独立的限 jerk 减速停车轨迹
- 触发上层故障状态或硬件急停

库会在部分单段位置轨迹失败时自动尝试停车后运动，但这不是急停功能，也不能保证每种状态都能生成回退轨迹。位置模式的任意边界多项式采用离散约束检查，单片机模式理论上可能遗漏采样点之间的短时峰值；高安全等级应用应增加采样数，并保留独立的软件限位和硬件保护。

## 安装到其他项目

```bash
cmake --install build --prefix "$PWD/install"
```

其他 CMake 项目：

```cmake
find_package(CTrajectory CONFIG REQUIRED)
target_link_libraries(your_target PRIVATE CTrajectory::ctrajectory)
```

配置时指定安装目录：

```bash
cmake -S . -B build -DCMAKE_PREFIX_PATH=/path/to/CTrajectory/install
```

## 主要 API

| API | 用途 |
|---|---|
| `ctraj_config_init()` | 初始化桌面/单片机配置 |
| `ctraj_init()` | 使用默认配置初始化规划器 |
| `ctraj_init_with_config()` | 使用指定配置初始化规划器 |
| `ctraj_input_init()` | 初始化输入参数，默认位置控制 |
| `ctraj_validate_input()` | 检查输入并返回错误原因 |
| `ctraj_plan()` | 生成一条新轨迹 |
| `ctraj_update()` | 按固定控制周期前进一步 |
| `ctraj_update_online()` | 检测输入变化并自动重新规划 |
| `ctraj_sample()` | 获取任意时刻的轨迹状态 |
| `ctraj_pass_output_to_input()` | 将输出回填为下一周期当前状态 |
| `ctraj_get_duration()` | 获取当前轨迹总时长 |

公共接口见 `include/ctrajectory/ctrajectory.h`。

## 算法概览

- 静止到静止位置轨迹：解析七段 jerk 限制 S 曲线
- 任意边界位置轨迹：满足起终点 `p/v/a` 的五次多项式
- 位置回退轨迹：三次速度多项式平滑停车，再执行七段 S 曲线
- 速度轨迹：满足起终点 `v/a` 的三次速度多项式
- 多轴同步：统一持续时间，较快轴进行时间缩放
- 任意位置边界约束：时间扩张、离散检查和二分搜索
- 速度约束：解析计算加速度和 jerk 极值

## 目录结构

```text
include/ctrajectory/ctrajectory.h  公共 C API
src/ctrajectory.c                  轨迹规划实现
demo/main.c                        多轴位置示例
demo/online.c                      在线位置目标示例
demo/velocity.c                    在线速度目标示例
tests/test_ctrajectory.c           自动测试
cmake/                             CMake 安装包配置
```

## 许可证

本项目采用 [MIT License](LICENSE)。
