#include "ctrajectory/ctrajectory.h"

#include <stdio.h>

#define CHECK(condition, message) do { \
    if (!(condition)) { \
        fprintf(stderr, "FAIL: %s (line %d)\n", message, __LINE__); \
        return 0; \
    } \
} while (0)

static int32_t magnitude(int32_t value) {
    return value < 0 ? -value : value;
}

static int close_i32(int32_t actual, int32_t expected, int32_t tolerance) {
    return magnitude(actual - expected) <= tolerance;
}

static int run_position_profile(ctraj_position_profile_t kind) {
    ctraj_generator_t generator;
    ctraj_input_t input;
    ctraj_output_t output;
    ctraj_result_t result;
    unsigned long guard = 0;

    CHECK(ctraj_init(&generator, 2, CTRAJ_TIME_MS(1))
              == CTRAJ_FINISHED, "integer init");
    ctraj_input_init(&input, 2);
    input.position_profile = kind;
    input.target_position[0] = 10000;
    input.target_position[1] = -4000;
    input.max_velocity[0] = 8000;
    input.max_velocity[1] = 5000;
    input.max_acceleration[0] = 15000;
    input.max_acceleration[1] = 10000;
    input.max_jerk[0] = 50000;
    input.max_jerk[1] = 30000;

    CHECK(ctraj_plan(&generator, &input) == CTRAJ_WORKING,
          "integer position plan");
    do {
        result = ctraj_update(&generator, &output);
        CHECK(result >= 0, "integer position update");
        CHECK(magnitude(output.new_velocity[0])
                  <= input.max_velocity[0] + 2, "velocity limit");
        CHECK(magnitude(output.new_acceleration[0])
                  <= input.max_acceleration[0] + 2, "acceleration limit");
        CHECK(++guard < 20000UL, "trajectory did not finish");
    } while (result == CTRAJ_WORKING);

    CHECK(output.new_position[0] == input.target_position[0],
          "axis 0 endpoint");
    CHECK(output.new_position[1] == input.target_position[1],
          "axis 1 endpoint");
    CHECK(output.new_velocity[0] == 0, "endpoint velocity");
    return 1;
}

static int test_tick_time_and_sampling(void) {
    ctraj_generator_t generator;
    ctraj_input_t input;
    ctraj_output_t output;

    CHECK(CTRAJ_TIME_MS(1) == 10, "1 ms must equal 10 ticks");
    CHECK(CTRAJ_TIME_SECONDS(60) == 600000,
          "60 seconds must equal 600000 ticks");
    CHECK(ctraj_init(&generator, 1, CTRAJ_TIME_MS(1))
              == CTRAJ_FINISHED, "sampling init");

    ctraj_input_init(&input, 1);
    input.position_profile = CTRAJ_POSITION_PROFILE_TRAPEZOIDAL;
    input.target_position[0] = 6000;
    input.max_velocity[0] = 2000;
    input.max_acceleration[0] = 1000;
    input.max_jerk[0] = 4000;

    CHECK(ctraj_plan(&generator, &input) == CTRAJ_WORKING,
          "sampling plan");
    CHECK(ctraj_get_duration(&generator) == CTRAJ_TIME_SECONDS(5),
          "trapezoidal duration");
    CHECK(ctraj_sample(&generator, CTRAJ_TIME_SECONDS(1), &output)
              == CTRAJ_WORKING, "sample at one second");
    CHECK(close_i32(output.new_position[0], 500, 1),
          "sample position");
    CHECK(close_i32(output.new_velocity[0], 1000, 1),
          "sample velocity");
    return 1;
}

static int test_linear_velocity(void) {
    ctraj_generator_t generator;
    ctraj_input_t input;
    ctraj_output_t output;

    CHECK(ctraj_init(&generator, 1, CTRAJ_TIME_MS(1))
              == CTRAJ_FINISHED, "velocity init");
    ctraj_input_init(&input, 1);
    input.control_interface = CTRAJ_CONTROL_VELOCITY;
    input.velocity_profile = CTRAJ_VELOCITY_PROFILE_LINEAR;
    input.target_velocity[0] = 1000;
    input.max_acceleration[0] = 2000;

    CHECK(ctraj_plan(&generator, &input) == CTRAJ_WORKING,
          "velocity plan");
    CHECK(ctraj_sample(&generator, CTRAJ_TIME_MS(250), &output)
              == CTRAJ_WORKING, "velocity sample");
    CHECK(close_i32(output.new_velocity[0], 500, 1),
          "linear velocity");
    CHECK(close_i32(output.new_position[0], 63, 1),
          "linear velocity position");

    input.velocity_profile = CTRAJ_VELOCITY_PROFILE_POLYNOMIAL;
    CHECK(ctraj_plan(&generator, &input) == CTRAJ_ERROR_UNSUPPORTED,
          "polynomial velocity must be unsupported");
    return 1;
}

static int test_online_reversal(ctraj_position_profile_t kind) {
    ctraj_generator_t generator;
    ctraj_input_t input;
    ctraj_output_t output;
    ctraj_result_t result = CTRAJ_WORKING;
    int32_t position_before = 0;
    int32_t velocity_before = 0;
    int32_t acceleration_before = 0;
    unsigned long cycle = 0;
    unsigned int reversals = 0;

    CHECK(ctraj_init(&generator, 1, CTRAJ_TIME_MS(1))
              == CTRAJ_FINISHED, "reversal init");
    ctraj_input_init(&input, 1);
    input.position_profile = kind;
    input.target_position[0] = 3000;
    input.max_velocity[0] = 1000;
    input.max_acceleration[0] = 2000;
    input.max_jerk[0] = 5000;

    do {
        if ((cycle == 300UL || cycle == 600UL || cycle == 900UL)
            && reversals < 3U) {
            position_before = input.current_position[0];
            velocity_before = input.current_velocity[0];
            acceleration_before = input.current_acceleration[0];
            input.target_position[0] =
                reversals % 2U == 0U ? -500 : 3000;
            ++reversals;
        }

        result = ctraj_update_online(&generator, &input, &output);
        CHECK(result >= 0, "online reversal update");

        if (cycle == 300UL || cycle == 600UL || cycle == 900UL) {
            CHECK(output.new_calculation == 1, "reversal did not replan");
            CHECK(generator.multi_phase == 1, "reversal not two-phase");
            CHECK(close_i32(output.new_position[0], position_before, 3),
                  "reversal position discontinuity");
            CHECK(close_i32(output.new_velocity[0], velocity_before, 10),
                  "reversal velocity discontinuity");
            if (kind == CTRAJ_POSITION_PROFILE_S_CURVE)
                CHECK(close_i32(output.new_acceleration[0],
                                acceleration_before, 20),
                      "S-curve acceleration discontinuity");
        }

        CHECK(magnitude(output.new_velocity[0])
                  <= input.max_velocity[0] + 2,
              "reversal velocity limit");
        CHECK(magnitude(output.new_acceleration[0])
                  <= input.max_acceleration[0] + 2,
              "reversal acceleration limit");
        ctraj_pass_output_to_input(&output, &input);
        CHECK(++cycle < 20000UL, "reversal did not finish");
    } while (result == CTRAJ_WORKING);

    CHECK(reversals == 3U, "not all reversals executed");
    CHECK(output.new_position[0] == input.target_position[0],
          "reversal endpoint");
    CHECK(output.new_velocity[0] == 0, "reversal endpoint velocity");
    return 1;
}

static int test_large_encoder_reversal(void) {
    ctraj_generator_t generator;
    ctraj_config_t config;
    ctraj_input_t input;
    ctraj_output_t output;
    ctraj_result_t result = CTRAJ_WORKING;
    unsigned long cycle = 0;

    ctraj_config_init(&config);
    config.mode = CTRAJ_MODE_EMBEDDED;
    config.maximum_duration = CTRAJ_TIME_SECONDS(60);

    CHECK(ctraj_init_with_config(&generator, 1, CTRAJ_TIME_MS(1),
                                 &config) == CTRAJ_FINISHED,
          "large encoder init");
    ctraj_input_init(&input, 1);
    input.position_profile = CTRAJ_POSITION_PROFILE_TRAPEZOIDAL;
    input.target_position[0] = 927670;
    input.max_velocity[0] = 52767;
    input.max_acceleration[0] = 32767;
    input.max_jerk[0] = 32767;

    while (result == CTRAJ_WORKING) {
        /* 匀速段会出现 1 pulse/s 的整数取整误差，换向仍须可重规划。 */
        if (cycle == 3000UL) input.target_position[0] = -927670;
        result = ctraj_update_online(&generator, &input, &output);
        CHECK(result >= 0, "large encoder online reversal");
        ctraj_pass_output_to_input(&output, &input);
        CHECK(++cycle < 50000UL, "large encoder trajectory timeout");
    }

    CHECK(output.new_position[0] == -927670,
          "large encoder endpoint");
    return 1;
}

int main(void) {
    int passed = 0;
    passed += run_position_profile(CTRAJ_POSITION_PROFILE_S_CURVE);
    passed += run_position_profile(CTRAJ_POSITION_PROFILE_TRAPEZOIDAL);
    passed += test_tick_time_and_sampling();
    passed += test_linear_velocity();
    passed += test_online_reversal(CTRAJ_POSITION_PROFILE_S_CURVE);
    passed += test_online_reversal(CTRAJ_POSITION_PROFILE_TRAPEZOIDAL);
    passed += test_large_encoder_reversal();

    if (passed != 7) return 1;
    printf("All %d integer tick tests passed (1 tick = 0.1 ms).\n",
           passed);
    return 0;
}
