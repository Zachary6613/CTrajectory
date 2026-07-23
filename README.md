# CTrajectory

CTrajectory 是一个面向机器人、电机控制和单片机的纯 C99 多轴轨迹规划库。
它支持位置控制、速度控制、多轴时间同步和运行中重新规划，不使用动态内存，
也不依赖操作系统。

当前版本：`0.7.0`

## 功能概览

- 1～16 轴，最大轴数可在编译期调整
- 每轴独立设置速度、加速度和 jerk 限制
- 静止到静止的位置轨迹可选择七段 S 曲线或梯形速度曲线
- 支持任意初始/目标位置、速度和加速度
- 速度控制可选择三次多项式或恒加速度线性斜坡
- 多轴轨迹自动同步到相同持续时间
- 目标、限制或实际状态变化时自动重新规划
- 支持任意时刻采样和固定控制周期更新
- 支持 `minimum_duration` 和按轴启用/禁用
- Desktop 和 Embedded 两种计算模式
- 编译期选择 `float` 或 `double`
- CMake 安装和 `find_package()` 支持

CTrajectory 的接口设计参考了 Ruckig，但它是独立实现，不包含 Ruckig 源码。

## 快速开始

### 构建与测试

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build
ctest --test-dir build --output-on-failure
```

默认同时构建以下示例：

```bash
./build/ctrajectory_demo              # 多轴七段 S 曲线位置轨迹
./build/ctrajectory_trapezoidal_demo  # 多轴梯形速度位置轨迹
./build/ctrajectory_online_demo       # 在线修改位置目标
./build/ctrajectory_velocity_demo     # 三次多项式速度轨迹
./build/ctrajectory_velocity_linear_demo # 恒加速度速度斜坡
```

### 最小位置控制示例

`ctraj_input_init()` 默认使用位置控制和七段 S 曲线。下面生成一条双轴、
1 ms 控制周期的同步轨迹：

```c
#include <ctrajectory/ctrajectory.h>

ctraj_generator_t generator;
ctraj_input_t input;
ctraj_output_t output;
ctraj_result_t result;
size_t axis;

ctraj_init(&generator, 2, CTRAJ_REAL(0.001));
ctraj_input_init(&input, 2);

input.target_position[0] = CTRAJ_REAL(1.0);
input.target_position[1] = -CTRAJ_REAL(0.5);
for (axis = 0; axis < 2; ++axis) {
    input.max_velocity[axis] = CTRAJ_REAL(0.8);
    input.max_acceleration[axis] = CTRAJ_REAL(1.5);
    input.max_jerk[axis] = CTRAJ_REAL(5.0);
}

result = ctraj_plan(&generator, &input);
if (result < 0) {
    /* 规划失败，不能使用 output。 */
    return;
}

while (result == CTRAJ_WORKING) {
    result = ctraj_update(&generator, &output);
    if (result < 0) {
        break;
    }
    motor_set_position(output.new_position);
}
```

## 位置曲线类型

使用 `input.position_profile` 选择静止到静止的位置轨迹：

| 取值 | 速度曲线 | 加速度 | jerk | 适用场景 |
|---|---|---|---|---|
| `CTRAJ_POSITION_PROFILE_S_CURVE` | S 形 | 连续、梯形或三角形 | 有限并受约束 | 默认；要求运动平滑 |
| `CTRAJ_POSITION_PROFILE_TRAPEZOIDAL` | 梯形或三角形 | 分段常数 | 切换点不连续 | 低算力 MCU、允许加速度跳变 |

### 七段 S 曲线

默认配置：

```c
input.position_profile = CTRAJ_POSITION_PROFILE_S_CURVE;
```

规划器使用分段恒 jerk 的七段轨迹。距离不足时，恒加速度段或匀速段会自动
缩短为零。多轴同步时，较快轴通过时间缩放降低 jerk、加速度和峰值速度。

### 梯形速度曲线

```c
ctraj_input_init(&input, 1);
input.position_profile = CTRAJ_POSITION_PROFILE_TRAPEZOIDAL;
input.target_position[0] = CTRAJ_REAL(1.0);
input.max_velocity[0] = CTRAJ_REAL(0.8);
input.max_acceleration[0] = CTRAJ_REAL(1.5);
input.max_jerk[0] = CTRAJ_REAL(5.0);
```

梯形模式使用解析的匀加速、匀速、匀减速三段轨迹。距离不足以达到最大速度
时会自动退化为三角形速度曲线。多轴仍会同步到相同持续时间，同步后的速度
和加速度不会超过各轴限制。

需要注意：

- “梯形”指速度曲线，位置是速度积分得到的分段二次曲线。
- 加速度在分段边界瞬时变化，因此这些位置不存在有限 jerk。
- 梯形段不使用 `max_jerk[]`，但统一输入校验目前仍要求它为正数。
- 梯形段的 `new_jerk[]` 返回 0，不能将其理解为真实切换点 jerk。
- 静止到静止时直接生成梯形轨迹。
- 运动中修改静止目标时，先用恒加速度阶段同步停车，再从停车点生成新的
  梯形轨迹；整个过程不使用多项式约束采样。
- 目标速度或目标加速度非零时，仍使用五次位置多项式。
- 运行中修改 `position_profile` 会触发在线重新规划。

完整示例见 [`demo/trapezoidal.c`](demo/trapezoidal.c)，其中包含运动中反向
修改双轴位置目标。

## 控制模式

### 位置控制

位置模式使用：

- 当前状态：`current_position[]`、`current_velocity[]`、`current_acceleration[]`
- 目标状态：`target_position[]`、`target_velocity[]`、`target_acceleration[]`
- 运动限制：`max_velocity[]`、`max_acceleration[]`、`max_jerk[]`

静止到静止时使用所选的 S 曲线或梯形速度曲线。S 曲线模式存在非零边界状态
时使用五次位置多项式，必要时尝试先平滑停车再执行 S 曲线。梯形模式在当前
状态非静止、目标状态静止时，使用解析的“恒加速度同步停车 + 梯形运动”；只有
目标速度或目标加速度非零时才使用五次位置多项式。

### 速度控制

速度控制可以选择两种速度过渡方式：

| 取值 | 速度曲线 | 加速度 | jerk | 适用场景 |
|---|---|---|---|---|
| `CTRAJ_VELOCITY_PROFILE_POLYNOMIAL` | 三次多项式 | 二次曲线 | 有限并受约束 | 默认；要求平滑过渡 |
| `CTRAJ_VELOCITY_PROFILE_LINEAR` | 线性斜坡 | 分段常数 | 切换点不连续 | 低算力 MCU、CSV 控制 |

默认的三次多项式速度轨迹：

```c
ctraj_input_init(&input, 1);
input.control_interface = CTRAJ_CONTROL_VELOCITY;
input.velocity_profile = CTRAJ_VELOCITY_PROFILE_POLYNOMIAL;
input.target_velocity[0] = CTRAJ_REAL(0.6);
input.target_acceleration[0] = CTRAJ_REAL(0.0);
input.max_acceleration[0] = CTRAJ_REAL(1.2);
input.max_jerk[0] = CTRAJ_REAL(4.0);
```

资源受限的 CSV 控制可以选择恒加速度速度斜坡：

```c
ctraj_input_init(&input, 1);
input.control_interface = CTRAJ_CONTROL_VELOCITY;
input.velocity_profile = CTRAJ_VELOCITY_PROFILE_LINEAR;
input.target_velocity[0] = CTRAJ_REAL(0.6);
input.max_acceleration[0] = CTRAJ_REAL(1.2);
input.max_jerk[0] = CTRAJ_REAL(0.0); /* 线性模式忽略 jerk。 */
```

速度模式的通用规则：

- 忽略 `target_position[]` 和 `max_velocity[]`
- 始终使用 `max_acceleration[]` 限制速度过渡
- `new_position[]` 是规划速度的积分结果
- `new_velocity[]` 可发送给电机速度环
- `new_acceleration[]` 是当前规划加速度

多项式模式使用 `max_jerk[]`，并解析检查加速度和 jerk 极值。线性模式忽略
`max_jerk[]`，允许其为零；各轴同步到最长加速时间，较快轴自动降低加速度。
其加速度在开始和结束处瞬时变化，`new_jerk[]` 返回 0，不代表真实切换点 jerk。

完整示例见 [`demo/velocity.c`](demo/velocity.c) 和
[`demo/velocity_linear.c`](demo/velocity_linear.c)。

## 在线重新规划

`ctraj_update_online()` 会在首次调用或以下输入变化时重新规划：

- 目标位置、速度或加速度
- 速度、加速度或 jerk 限制
- 控制模式、位置曲线类型或速度曲线类型
- 实际当前状态偏离上一周期的预期状态

每个成功周期后，应将输出回填为下一周期的当前状态：

```c
for (;;) {
    result = ctraj_update_online(&generator, &input, &output);
    if (result < 0) {
        /* output 不可用，切换到安全保持或停车逻辑。 */
        break;
    }

    motor_set_command(&output);
    ctraj_pass_output_to_input(&output, &input);

    if (result == CTRAJ_FINISHED) {
        break;
    }
}
```

`output.new_calculation == 1` 表示当前周期生成了新轨迹。多项式和 S 曲线重新
规划会保持位置、速度和加速度连续；梯形位置及线性速度模式保持位置、速度
连续，但允许加速度瞬时切换。完整示例见 [`demo/online.c`](demo/online.c) 和
[`demo/trapezoidal.c`](demo/trapezoidal.c)。

## 单片机配置

### Embedded 模式

```c
static ctraj_generator_t generator;
static ctraj_input_t input;
static ctraj_output_t output;

ctraj_config_t config;
ctraj_config_init(&config);
config.mode = CTRAJ_MODE_EMBEDDED;
ctraj_init_with_config(&generator, 1, CTRAJ_REAL(0.001), &config);
```

| 模式 | 多项式约束采样 | 时长二分次数 | 适用场景 |
|---|---:|---:|---|
| `CTRAJ_MODE_DESKTOP` | 1024 | 60 | PC、工控机、离线规划 |
| `CTRAJ_MODE_EMBEDDED` | 128 | 24 | STM32、GD32、ESP32 |

可覆盖默认值：

```c
config.constraint_samples = 64;          /* 0：使用模式默认值 */
config.duration_search_iterations = 20;  /* 0：使用模式默认值 */
config.maximum_duration = CTRAJ_REAL(60.0);
```

`constraint_samples` 和 `duration_search_iterations` 不能低于 8。它们只影响
非零边界位置多项式；解析 S 曲线、梯形速度曲线以及两种速度模式都不依赖
这些采样数。

### MCU 构建建议

默认使用 `float`。单轴固件可以关闭示例和测试，并缩减静态轨迹内存：

```bash
cmake -S . -B build-mcu \
    -DCTRAJECTORY_MAX_DOF=1 \
    -DCTRAJECTORY_REAL_TYPE=FLOAT \
    -DCTRAJECTORY_BUILD_DEMO=OFF \
    -DBUILD_TESTING=OFF \
    -DCMAKE_BUILD_TYPE=Release
cmake --build build-mcu
```

建议将规划器、输入和输出声明为全局或 `static`，在普通任务中规划，在定时
控制周期中调用 `ctraj_update()`。不要在电机定时器中断里执行复杂的在线重规划。

## 数值精度和 ABI

```bash
# 默认：float
cmake -S . -B build -DCTRAJECTORY_REAL_TYPE=FLOAT

# double
cmake -S . -B build-double -DCTRAJECTORY_REAL_TYPE=DOUBLE
```

公共数值类型统一为 `ctraj_real_t`，常量可使用 `CTRAJ_REAL()` 显式转换。
精度和 `CTRAJECTORY_MAX_DOF` 都会改变公开结构体布局，库与应用必须使用相同
配置并一起重新编译。通过 `CTrajectory::ctrajectory` 链接时，相关编译定义会
自动传递给应用。

## 错误和安全处理

| 返回值 | 含义 |
|---:|---|
| `CTRAJ_WORKING (0)` | 轨迹仍在运行 |
| `CTRAJ_FINISHED (1)` | 已到达目标状态 |
| `CTRAJ_ERROR_INVALID_INPUT (-100)` | 输入或配置无效 |
| `CTRAJ_ERROR_TRAJECTORY_DURATION (-101)` | 最大时长内没有可行轨迹 |
| `CTRAJ_ERROR_NOT_PLANNED (-2)` | 尚未成功规划轨迹 |

可使用 `ctraj_validate_input()` 获取输入错误原因：

```c
char message[128];
ctraj_validate_input(&generator, &input, message, sizeof(message));
```

所有规划和更新函数都必须检查返回值。`ctraj_update_online()` 返回错误时，本次
`output` 不保证有效，不能继续发送给电机。真实设备应保存上一条安全指令，并
配置独立的限位、停车或硬件急停机制。

## API 概览

| API | 用途 |
|---|---|
| `ctraj_config_init()` | 初始化 Desktop/Embedded 配置 |
| `ctraj_init()` | 使用默认配置初始化规划器 |
| `ctraj_init_with_config()` | 使用指定配置初始化规划器 |
| `ctraj_input_init()` | 初始化输入，默认位置控制和 S 曲线 |
| `ctraj_validate_input()` | 检查输入并返回错误原因 |
| `ctraj_plan()` | 生成新轨迹 |
| `ctraj_sample()` | 采样任意时刻的状态 |
| `ctraj_update()` | 按固定控制周期推进 |
| `ctraj_update_online()` | 检测输入变化并自动重新规划 |
| `ctraj_pass_output_to_input()` | 将输出回填为下一周期当前状态 |
| `ctraj_get_duration()` | 获取当前轨迹总时长 |

完整接口见 [`include/ctrajectory/ctrajectory.h`](include/ctrajectory/ctrajectory.h)。

## 构建选项

| CMake 选项 | 默认值 | 说明 |
|---|---|---|
| `CTRAJECTORY_MAX_DOF` | `16` | 最大轴数 |
| `CTRAJECTORY_REAL_TYPE` | `FLOAT` | `FLOAT` 或 `DOUBLE` |
| `CTRAJECTORY_BUILD_DEMO` | `ON` | 是否构建示例 |
| `BUILD_TESTING` | `ON` | 是否构建测试 |

## 安装和引用

```bash
cmake --install build --prefix "$PWD/install"
```

其他 CMake 项目：

```cmake
find_package(CTrajectory CONFIG REQUIRED)
target_link_libraries(your_target PRIVATE CTrajectory::ctrajectory)
```

配置引用项目时指定安装位置：

```bash
cmake -S . -B build -DCMAKE_PREFIX_PATH=/path/to/CTrajectory/install
```

## 当前限制

- 不支持非对称正负速度、加速度和 jerk 限制
- 不支持位置上下限、路径点和相位同步
- 任意边界位置轨迹不是解析时间最优解
- 任意边界位置多项式采用离散约束检查，采样点之间可能存在未检测峰值
- 梯形速度轨迹不限制加速度切换点的 jerk
- CSV 线性速度斜坡不限制加速度切换点的 jerk

高安全等级应用应提高约束采样数，并保留独立的软件限位和硬件保护。

## 目录结构

```text
include/ctrajectory/ctrajectory.h  公共 C API
src/ctrajectory.c                  轨迹规划和采样实现
demo/main.c                        多轴 S 曲线位置示例
demo/trapezoidal.c                 多轴梯形速度位置示例
demo/online.c                      在线位置目标示例
demo/velocity.c                    三次多项式速度示例
demo/velocity_linear.c             恒加速度 CSV 速度示例
tests/test_ctrajectory.c           自动测试
cmake/                             CMake 安装包配置
```

## 许可证

本项目采用 [MIT License](LICENSE)。
