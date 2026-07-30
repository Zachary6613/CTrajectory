# CTrajectory

CTrajectory 是一个面向电机控制、机器人和单片机的纯 C99 轨迹规划库。

它不使用动态内存，不依赖操作系统，支持 S 曲线、梯形曲线、多轴同步，以及运动中的目标修改和换向。

当前版本：0.9.0。

## 功能

- 1～16 轴，最大轴数可在编译期修改
- 七段 S 曲线
- 梯形或三角形速度曲线
- 多轴时间同步
- 固定控制周期更新
- 指定时间采样
- 运动中修改目标、停车和换向
- 位置控制
- 线性速度控制
- FLOAT、DOUBLE、INT32 三种数值后端
- Desktop、Embedded 两种规划模式

## 数值模式

| 模式 | 运动量 | 时间 | 推荐平台 |
|---|---|---|---|
| FLOAT | `float`，允许小数 | 秒 | 带单精度 FPU 的 MCU |
| DOUBLE | `double`，允许小数 | 秒 | PC、工控机、双精度平台 |
| INT32 | `int32_t` 普通整数 | `uint32_t` tick | 无 FPU 或直接使用编码器单位的 MCU |

INT32 模式不使用 Q16.16。业务代码直接使用实际整数单位：

```text
位置：pulse
速度：pulse/s
加速度：pulse/s²
jerk：pulse/s³
```

例如：

```c
input.target_position[0] = 927670;
input.max_velocity[0] = 52767;
input.max_acceleration[0] = 32767;
input.max_jerk[0] = 32767;
```

不需要 `POSITION_SCALE`、`CTRAJ_FIXED_SCALE`、`pulse_to_ctraj()` 或 `ctraj_to_pulse()`。

## INT32 时间单位

INT32 模式中：

```text
1 tick = 0.1 ms = 100 μs
10 ticks = 1 ms
10000 ticks = 1 s
```

请使用时间宏，不要在业务代码中手工换算：

```c
ctraj_time_t control_period = CTRAJ_TIME_MS(1);

config.maximum_duration = CTRAJ_TIME_SECONDS(60);

double time_s = CTRAJ_TIME_TO_SECONDS(output.time);
```

| 表达式 | INT32 实际值 | 含义 |
|---|---:|---|
| `CTRAJ_TIME_TICKS(1)` | 1 | 0.1 ms |
| `CTRAJ_TIME_MS(1)` | 10 | 1 ms |
| `CTRAJ_TIME_MS(10)` | 100 | 10 ms |
| `CTRAJ_TIME_SECONDS(1)` | 10000 | 1 s |
| `CTRAJ_TIME_SECONDS(60)` | 600000 | 60 s |

注意：`CTRAJ_TO_DOUBLE(output.time)` 只进行数值类型转换，不能把 INT32 tick 转换成秒。打印时间必须使用 `CTRAJ_TIME_TO_SECONDS()`。

## 在 MCU IDE 中集成

适用于 STM32CubeIDE、Keil、IAR、RT-Thread Studio 等 IDE。

把唯一的源文件加入工程：

```text
src/ctrajectory.c
```

把下面的目录加入头文件搜索路径：

```text
include
```

业务文件包含：

```c
#include "ctrajectory/ctrajectory.h"
```

`ctrajectory.c` 和业务代码必须包含同一份 `ctrajectory.h`。

## 在头文件中选择 INT32

打开：

```text
include/ctrajectory/ctrajectory.h
```

数值类型常量为：

```c
#define CTRAJ_REAL_TYPE_FLOAT  1
#define CTRAJ_REAL_TYPE_DOUBLE 2
#define CTRAJ_REAL_TYPE_INT32  3
```

选择 INT32：

```c
#ifndef CTRAJ_REAL_TYPE
#define CTRAJ_REAL_TYPE CTRAJ_REAL_TYPE_INT32
#endif
```

单轴 MCU 工程还可以减少最大轴数：

```c
#ifndef CTRAJ_MAX_DOF
#define CTRAJ_MAX_DOF 1
#endif
```

如果 IDE 的全局预处理器选项中已经定义了 `CTRAJ_REAL_TYPE` 或 `CTRAJ_MAX_DOF`，它会覆盖头文件中的设置。使用头文件配置时，应删除 IDE 中重复的宏定义。

修改数值类型后必须执行：

```text
Clean Project
Rebuild All
```

数值类型会改变公开结构体布局。只重新编译部分文件可能导致 ABI 不一致。

## MCU 推荐调用方式

对计算速度敏感的 MCU，推荐使用手动规划：

```text
初始化
  -> ctraj_plan()                 首次规划
  -> ctraj_update()              每个控制周期调用
  -> 修改目标或限制
  -> ctraj_plan()                 仅在变化时重新规划
  -> ctraj_update()              继续周期更新
```

普通控制周期不要调用 `ctraj_update_online()`。手动方式避免每周期执行输入变化检测和额外轨迹采样。

## INT32 单轴完整示例

下面的示例使用：

- 控制周期：1 ms
- 初始目标：927670 pulse
- 最大速度：52767 pulse/s
- 最大加速度：32767 pulse/s²
- 梯形速度曲线
- 每 3000 个周期，也就是每 3 秒，在运动中修改一次目标方向
- 修改目标后手动调用 `ctraj_plan()`

```c
#include <inttypes.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>

#include "ctrajectory/ctrajectory.h"

static ctraj_generator_t generator;
static ctraj_input_t input;
static ctraj_output_t output;
static ctraj_output_t last_safe_output;

int trajectory_run(void)
{
    ctraj_config_t config;
    ctraj_result_t result;
    uint64_t update_time_us;
    uint64_t t0;
    uint64_t t1;
    unsigned long cycle = 0;
    int has_safe_output = 0;
    int new_calculation = 1;

    ctraj_config_init(&config);
    config.mode = CTRAJ_MODE_EMBEDDED;
    config.maximum_duration = CTRAJ_TIME_SECONDS(60);

    result = ctraj_init_with_config(
        &generator,
        1,
        CTRAJ_TIME_MS(1),
        &config
    );

    if (result < 0) {
        fprintf(stderr,
                "轨迹初始化失败: %s\n",
                ctraj_result_string(result));
        return EXIT_FAILURE;
    }

    ctraj_input_init(&input, 1);

    input.position_profile =
        CTRAJ_POSITION_PROFILE_TRAPEZOIDAL;

    input.current_position[0] = 0;
    input.current_velocity[0] = 0;
    input.current_acceleration[0] = 0;

    input.target_position[0] = 927670;
    input.target_velocity[0] = 0;
    input.target_acceleration[0] = 0;

    input.max_velocity[0] = 52767;
    input.max_acceleration[0] = 32767;

    /* 梯形曲线不使用 jerk，但统一输入校验仍要求它大于零。 */
    input.max_jerk[0] = 32767;

    /* 第一次手动规划。 */
    result = ctraj_plan(&generator, &input);

    if (result < 0) {
        fprintf(stderr,
                "第一次规划失败: %s\n",
                ctraj_result_string(result));
        return EXIT_FAILURE;
    }

    puts("time_s,position_pulse,velocity_pulse_s,"
         "acceleration_pulse_s2,new_calculation,update_time_us");

    for (;;) {
        int replanned = new_calculation;
        new_calculation = 0;

        t0 = GetCurrentCommTime();

        /*
         * 已执行 3000 个 1 ms 控制周期。
         * 当前轴不一定已经停止，这是运动中的换向规划。
         */
        if (cycle >= 3000UL) {
            input.target_position[0] =
                -input.target_position[0];

            /*
             * input 中的 current_* 已由上一周期输出回填，
             * 因此这里从当前规划状态开始停车并反向。
             */
            result = ctraj_plan(&generator, &input);

            if (result < 0) {
                fprintf(stderr,
                        "换向规划失败: %s\n",
                        ctraj_result_string(result));

                if (has_safe_output) {
                    fprintf(stderr,
                            "保持上一条安全指令: "
                            "position=%" PRId32
                            ", velocity=%" PRId32 "\n",
                            last_safe_output.new_position[0],
                            last_safe_output.new_velocity[0]);
                }

                return EXIT_FAILURE;
            }

            cycle = 0;
            replanned = 1;
        }

        /* 普通周期只执行固定周期轨迹更新。 */
        result = ctraj_update(&generator, &output);

        t1 = GetCurrentCommTime();
        update_time_us = t1 - t0;

        if (result < 0) {
            fprintf(stderr,
                    "轨迹更新失败: %s\n",
                    ctraj_result_string(result));

            if (has_safe_output) {
                fprintf(stderr,
                        "保持上一条安全指令: "
                        "position=%" PRId32
                        ", velocity=%" PRId32 "\n",
                        last_safe_output.new_position[0],
                        last_safe_output.new_velocity[0]);
            }

            return EXIT_FAILURE;
        }

        /* ctraj_update() 不会自动设置该标志，由应用程序记录。 */
        output.new_calculation = replanned;

        last_safe_output = output;
        has_safe_output = 1;

        /* INT32 输出位置已经是 pulse。 */
        {
            int32_t motor_target_position =
                output.new_position[0];

            /* 替换为实际电机接口。 */
            /* motor_set_target_position(motor_target_position); */
            (void)motor_target_position;
        }

        if (cycle % 100UL == 0UL
            || output.new_calculation
            || result == CTRAJ_FINISHED) {
            printf("%.6f,%" PRId32 ",%" PRId32
                   ",%" PRId32 ",%d,%" PRIu64 "\n",
                   CTRAJ_TIME_TO_SECONDS(output.time),
                   output.new_position[0],
                   output.new_velocity[0],
                   output.new_acceleration[0],
                   output.new_calculation,
                   update_time_us);
        }

        /*
         * 必须回填输出状态。
         * 下一次手动规划会使用这些 current_* 字段作为起点。
         */
        ctraj_pass_output_to_input(&output, &input);

        ++cycle;
    }
}
```

`GetCurrentCommTime()` 是用户平台提供的计时函数，不属于 CTrajectory。没有性能测量需求时，可以删除 `t0`、`t1` 和 `update_time_us`。

## 修改目标并手动重新规划

每次修改以下任意内容后，都应重新调用 `ctraj_plan()`：

- `target_position[]`
- `target_velocity[]`
- `target_acceleration[]`
- 最大速度、最大加速度或最大 jerk
- 曲线类型
- 控制接口
- 使能轴

标准写法：

```c
input.target_position[0] = new_target_position;

result = ctraj_plan(&generator, &input);

if (result < 0) {
    /* 不使用本周期无效输出，进入独立安全处理。 */
}
```

运动中重新规划前，`input.current_position[]`、`current_velocity[]` 和 `current_acceleration[]` 必须是当前状态。使用规划输出作为控制指令时，每个成功周期都应调用：

```c
ctraj_pass_output_to_input(&output, &input);
```

如果控制器使用编码器反馈作为实际状态，也可以在规划前用测量值填写 `current_*`。测量值必须使用与轨迹限制相同的单位，并应处理噪声和速度估算误差。

## 换向行为

在轴仍在运动时把目标改到相反方向，再调用 `ctraj_plan()`：

```c
input.target_position[0] =
    -input.target_position[0];

result = ctraj_plan(&generator, &input);
```

INT32 后端会根据当前状态生成换向轨迹：

- S 曲线先生成受限停车段，再生成反向 S 曲线
- 梯形曲线先使用恒加速度停车，再生成反向梯形曲线
- 位置和速度保持连续
- S 曲线保持加速度连续
- 梯形曲线允许加速度瞬时变化
- 支持连续多次修改目标

INT32 采样可能出现 1 个整数单位的量化误差，例如速度限制为 52767 pulse/s 时，边界输出可能是 52768 pulse/s。输入校验允许这一单位的内部量化容差，以便库能够从自己的上一周期输出继续规划。

## `ctraj_update()` 与 `ctraj_update_online()`

### 手动方式：MCU 推荐

```c
ctraj_plan(&generator, &input);

for (;;) {
    ctraj_update(&generator, &output);
    ctraj_pass_output_to_input(&output, &input);
}
```

目标变化时由业务代码主动调用 `ctraj_plan()`。普通周期只采样一次，执行时间更容易控制。

### 自动检测方式

`ctraj_update_online()` 会检测目标、限制和当前状态是否变化，并在需要时自动调用规划：

```c
result = ctraj_update_online(
    &generator,
    &input,
    &output
);

if (result >= 0) {
    ctraj_pass_output_to_input(&output, &input);
}
```

这种方式调用简单，但每周期需要额外进行变化检测和状态采样。在计算资源有限的 MCU 上，推荐使用手动方式。

只有 `ctraj_update_online()` 会自动填写 `output.new_calculation`。使用 `ctraj_plan()` 加 `ctraj_update()` 时，如果业务代码需要这个标志，应自行记录。

## 不要滥用 `volatile`

下面这些轨迹变量通常不应该声明为 `volatile`：

```c
ctraj_generator_t generator;
ctraj_config_t config;
ctraj_input_t input;
ctraj_output_t output;
ctraj_result_t result;
```

`volatile` 不能提供线程安全或中断同步，反而会限制编译器优化。只有确实会被中断服务程序或硬件异步修改的标志才应使用 `volatile`。

如果换向命令来自中断，中断中只设置标志：

```c
static volatile int reverse_requested;
```

主控制循环读取并清除标志，然后调用 `ctraj_plan()`。不要在高优先级电机中断中执行复杂规划。

## 位置曲线

| 枚举值 | 说明 | 加速度 | jerk |
|---|---|---|---|
| `CTRAJ_POSITION_PROFILE_S_CURVE` | 七段 S 曲线 | 连续 | 有限并受限制 |
| `CTRAJ_POSITION_PROFILE_TRAPEZOIDAL` | 梯形或三角形速度曲线 | 分段常数 | 切换点不连续 |

选择 S 曲线：

```c
input.position_profile =
    CTRAJ_POSITION_PROFILE_S_CURVE;
```

选择梯形曲线：

```c
input.position_profile =
    CTRAJ_POSITION_PROFILE_TRAPEZOIDAL;
```

梯形中的“梯形”指速度曲线。梯形模式不使用 `max_jerk[]` 进行计算，但当前统一输入校验仍要求它大于零。

## `maximum_duration`

`config.maximum_duration` 是一次规划允许的最大轨迹时长，不是要求轨迹必须运行的时间。

INT32 示例：

```c
config.maximum_duration =
    CTRAJ_TIME_SECONDS(60);
```

换向时的总规划时长包括：

```text
从当前状态停车的时间 + 从停车点运动到新目标的时间
```

如果总时长超过 `maximum_duration`，规划返回 `CTRAJ_ERROR_TRAJECTORY_DURATION`。

从 +927670 pulse 运动到 -927670 pulse，在最大速度 52767 pulse/s、最大加速度 32767 pulse/s² 的条件下，梯形轨迹约需要 36.8 秒。因此 30 秒上限可能不足，建议使用 60 秒或更大的合理安全上限。

## FLOAT 和 DOUBLE

FLOAT/DOUBLE 模式的时间单位是秒，运动量允许小数：

```c
config.maximum_duration =
    CTRAJ_TIME_SECONDS(60);

ctraj_init_with_config(
    &generator,
    1,
    CTRAJ_TIME_MS(1),
    &config
);

input.target_position[0] = CTRAJ_REAL(1.25);
input.max_velocity[0] = CTRAJ_REAL(0.8);
input.max_acceleration[0] = CTRAJ_REAL(1.5);
input.max_jerk[0] = CTRAJ_REAL(5.0);
```

FLOAT/DOUBLE 同样可以使用手动 `ctraj_plan()` 加 `ctraj_update()` 的调用方式。

## 速度控制

| 曲线 | INT32 | FLOAT/DOUBLE |
|---|---|---|
| 三次多项式速度过渡 | 暂不支持 | 支持 |
| 恒加速度线性速度斜坡 | 支持 | 支持 |

INT32 线性速度模式：

```c
ctraj_input_init(&input, 1);

input.control_interface =
    CTRAJ_CONTROL_VELOCITY;

input.velocity_profile =
    CTRAJ_VELOCITY_PROFILE_LINEAR;

input.current_velocity[0] = 0;
input.target_velocity[0] = 600;
input.max_acceleration[0] = 1200;

result = ctraj_plan(&generator, &input);
```

速度模式忽略 `target_position[]` 和 `max_velocity[]`。

## 返回值

| 返回值 | 数值 | 说明 |
|---|---:|---|
| `CTRAJ_WORKING` | 0 | 轨迹正在运行 |
| `CTRAJ_FINISHED` | 1 | 已经到达目标 |
| `CTRAJ_ERROR` | -1 | 通用错误 |
| `CTRAJ_ERROR_NOT_PLANNED` | -2 | 尚未成功规划 |
| `CTRAJ_ERROR_INVALID_INPUT` | -100 | 输入或配置无效 |
| `CTRAJ_ERROR_TRAJECTORY_DURATION` | -101 | 轨迹超过最大时长或无法找到可行轨迹 |
| `CTRAJ_ERROR_UNSUPPORTED` | -102 | 当前数值后端不支持该轨迹 |

获取详细输入校验信息：

```c
char message[128];

result = ctraj_validate_input(
    &generator,
    &input,
    message,
    sizeof(message)
);
```

任何规划或更新接口返回负数时，都不要把本周期的未知输出继续发送给电机。应保持上一条安全指令，或切换到独立的安全减速、限位、急停逻辑。

## API

| API | 用途 |
|---|---|
| `ctraj_config_init()` | 初始化配置 |
| `ctraj_init()` | 使用默认配置初始化生成器 |
| `ctraj_init_with_config()` | 使用指定配置初始化生成器 |
| `ctraj_input_init()` | 初始化输入 |
| `ctraj_output_init()` | 初始化输出 |
| `ctraj_validate_input()` | 校验输入并获取错误原因 |
| `ctraj_plan()` | 使用当前输入规划或重新规划 |
| `ctraj_sample()` | 采样指定时间或 tick |
| `ctraj_update()` | 按固定控制周期推进一次 |
| `ctraj_update_online()` | 检测输入变化并自动重新规划 |
| `ctraj_pass_output_to_input()` | 将输出状态回填到输入 |
| `ctraj_get_duration()` | 获取当前轨迹总时长 |
| `ctraj_result_string()` | 获取返回值字符串 |

## INT32 支持范围

INT32 支持：

- 静止到静止的 S 曲线
- 静止到静止的梯形或三角形速度曲线
- 运动中修改静止位置目标
- 停车后重新生成 S 曲线或梯形曲线
- 连续换向
- 多轴时间同步
- 固定周期更新和任意 tick 采样
- 恒加速度线性速度模式

INT32 暂不支持：

- 位置轨迹的非零目标速度
- 位置轨迹的非零目标加速度
- 三次多项式速度模式

不支持的情况返回 `CTRAJ_ERROR_UNSUPPORTED`。

## CMake 构建

CMake 默认使用 FLOAT，并通过编译定义覆盖头文件中的 IDE 默认类型。

INT32：

```bash
cmake -S . -B build-int \
  -DCTRAJECTORY_REAL_TYPE=INT32
cmake --build build-int
ctest --test-dir build-int --output-on-failure
```

FLOAT：

```bash
cmake -S . -B build-float \
  -DCTRAJECTORY_REAL_TYPE=FLOAT
cmake --build build-float
ctest --test-dir build-float --output-on-failure
```

DOUBLE：

```bash
cmake -S . -B build-double \
  -DCTRAJECTORY_REAL_TYPE=DOUBLE
cmake --build build-double
ctest --test-dir build-double --output-on-failure
```

| CMake 选项 | 默认值 | 说明 |
|---|---|---|
| `CTRAJECTORY_REAL_TYPE` | FLOAT | FLOAT、DOUBLE 或 INT32 |
| `CTRAJECTORY_MAX_DOF` | 16 | 最大轴数 |
| `CTRAJECTORY_BUILD_DEMO` | ON | 是否构建示例 |
| `BUILD_TESTING` | ON | 是否构建测试 |

## 示例和测试

| 文件 | 内容 |
|---|---|
| `demo/main.c` | 多轴 S 曲线 |
| `demo/trapezoidal.c` | 梯形曲线和换向 |
| `demo/online.c` | 自动检测输入变化 |
| `demo/velocity.c` | FLOAT/DOUBLE 多项式速度控制 |
| `demo/velocity_linear.c` | 线性速度控制 |
| `tests/test_ctrajectory.c` | FLOAT/DOUBLE 测试 |
| `tests/test_ctrajectory_fixed.c` | INT32 时间、曲线、换向和大编码器位置测试 |

## 当前限制

- 不支持非对称的正负速度、加速度和 jerk 限制
- 不支持位置上下限、路径点和相位同步
- FLOAT/DOUBLE 任意边界轨迹不是解析时间最优解
- 梯形曲线不限制切换点的瞬时 jerk
- 线性速度模式不限制切换点的瞬时 jerk
- INT32 时间分辨率固定为 0.1 ms
- INT32 内部仍包含 64 位乘除运算，具体速度取决于 MCU 架构和编译器优化

高安全等级应用必须保留独立的软件限位、故障停车和硬件急停保护。

## 许可证

本项目采用 MIT License。
