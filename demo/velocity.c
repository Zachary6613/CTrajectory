#include <stdio.h>
#include <stdlib.h>

#include "ctrajectory/ctrajectory.h"

int main(void) {
    ctraj_generator_t generator;
    ctraj_input_t input;
    ctraj_output_t output;
    ctraj_result_t result = CTRAJ_WORKING;
    unsigned long cycle = 0;

    if (ctraj_init(&generator, 1, CTRAJ_TIME_MS(1)) < 0) {
        return EXIT_FAILURE;
    }
    ctraj_input_init(&input, 1);
    input.control_interface = CTRAJ_CONTROL_VELOCITY;
    input.current_position[0] = CTRAJ_REAL(0.0);
    input.current_velocity[0] = CTRAJ_REAL(0.0);
    input.current_acceleration[0] = CTRAJ_REAL(0.0);
    input.target_velocity[0] = CTRAJ_REAL(600);
    input.target_acceleration[0] = CTRAJ_REAL(0.0);
    input.max_acceleration[0] = CTRAJ_REAL(1200);
    input.max_jerk[0] = CTRAJ_REAL(4000);

    /*
     * 速度模式忽略 target_position 和 max_velocity。new_position 是对规划速度
     * 的积分结果，new_acceleration 是当前规划加速度。
     */
    puts("time,position,velocity,acceleration,jerk,new_calculation");
    while (result == CTRAJ_WORKING) {
        /* 运行中可以平滑修改速度目标。 */
        if (cycle == 500) {
            input.target_velocity[0] = -CTRAJ_REAL(300);
        }

        result = ctraj_update_online(&generator, &input, &output);
        if (result < 0) {
            fprintf(stderr, "速度轨迹规划失败: %s\n",
                    ctraj_result_string(result));
            /* 本次 output 不可用，实际设备应保持安全指令或停车。 */
            return EXIT_FAILURE;
        }

        if (cycle % 100 == 0 || output.new_calculation
            || result == CTRAJ_FINISHED) {
            printf("%.6f,%.6f,%.6f,%.6f,%.6f,%d\n",
                   output.time,
                   output.new_position[0],
                   output.new_velocity[0],
                   output.new_acceleration[0],
                   output.new_jerk[0],
                   output.new_calculation);
        }

        /* 将速度和加速度反馈为下一周期的当前运动状态。 */
        ctraj_pass_output_to_input(&output, &input);
        ++cycle;
    }
    return EXIT_SUCCESS;
}
