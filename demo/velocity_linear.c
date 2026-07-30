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
        fprintf(stderr, "线性速度规划器初始化失败\n");
        return EXIT_FAILURE;
    }

    ctraj_input_init(&input, 1);
    input.control_interface = CTRAJ_CONTROL_VELOCITY;
    input.velocity_profile = CTRAJ_VELOCITY_PROFILE_LINEAR;
    input.target_velocity[0] = CTRAJ_REAL(600);
    input.max_acceleration[0] = CTRAJ_REAL(1200);
    /* 线性速度模式不限制 jerk，因此允许设为零。 */
    input.max_jerk[0] = CTRAJ_REAL(0.0);

    puts("time,position,velocity,acceleration,new_calculation");
    while (result == CTRAJ_WORKING) {
        /* 0.25 s 时在线反转速度目标。 */
        if (cycle == 250UL) {
            input.target_velocity[0] = -CTRAJ_REAL(300);
        }

        result = ctraj_update_online(&generator, &input, &output);
        if (result < 0) {
            fprintf(stderr, "线性速度轨迹规划失败: %s\n",
                    ctraj_result_string(result));
            return EXIT_FAILURE;
        }

        if (cycle % 25UL == 0UL || output.new_calculation
            || result == CTRAJ_FINISHED) {
            printf("%.6f,%.6f,%.6f,%.6f,%d\n",
                   CTRAJ_TIME_TO_SECONDS(output.time),
                   CTRAJ_TO_DOUBLE(output.new_position[0]),
                   CTRAJ_TO_DOUBLE(output.new_velocity[0]),
                   CTRAJ_TO_DOUBLE(output.new_acceleration[0]),
                   output.new_calculation);
        }

        ctraj_pass_output_to_input(&output, &input);
        ++cycle;
    }

    return EXIT_SUCCESS;
}
