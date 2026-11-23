void Task2_Run(void) {
    const float OVERSHOOT_THRESHOLD = 100.0f;
    const float BOX_THRESHOLD = 50.0f;
    const int16_t CONFIRM_COUNT = 20;

    int16_t right_overshoot_count = 0;
    int16_t left_overshoot_count = 0;
    int16_t box_appearing_count = 0;

    // --- Phase 1: Follow right wall until wall ends ---
    Dev->I2cDevAddr = 0x32;
    VL53L0X_StartMeasurement(Dev);
    int16_t right_distance = Read_VL53L0X_mm(0x32, 60, 1);
    float right_wall_setpoint = (float)right_distance;
    printf("Initial right setpoint: %.1f mm\r\n", right_wall_setpoint);

    while (1) {
        right_distance = Read_VL53L0X_mm(0x32, right_distance, 0);
        float wall_error = right_distance - right_wall_setpoint;

        if (fabsf(wall_error) <= WALL_DEADBAND) {
            Gait_Step_Forward();
        } else {
            Gait_Turn_Proportional_Wall(wall_error, 0x32, right_wall_setpoint);
        }

        if (right_distance > OVERSHOOT_THRESHOLD) {
            right_overshoot_count++;
            if (right_overshoot_count > CONFIRM_COUNT) {
                break; // Move to Phase 2
            }
        } else {
            right_overshoot_count = 0;
        }
    }

    while (1) {
        // Test stop after Phase 1
    }

    // --- Phase 2: Follow left wall until wall ends ---
    Dev->I2cDevAddr = 0x38;
    VL53L0X_StartMeasurement(Dev);
    int16_t left_distance = Read_VL53L0X_mm(0x38, 60, 1);
    float left_wall_setpoint = (float)left_distance;

    while (1) {
        left_distance = Read_VL53L0X_mm(0x38, left_distance, 0);
        float wall_error = left_distance - left_wall_setpoint;

        if (fabsf(wall_error) <= WALL_DEADBAND) {
            Gait_Step_Forward();
        } else {
            Gait_Turn_Proportional_Wall(-wall_error, 0x38, left_wall_setpoint);
        }

        if (left_distance > OVERSHOOT_THRESHOLD) {
            left_overshoot_count++;
            if (left_overshoot_count > CONFIRM_COUNT) {
                break; // Move to Phase 3
            }
        } else {
            left_overshoot_count = 0;
        }
    }

    // --- Phase 3: Advance until box is detected in front ---
    Dev->I2cDevAddr = 0x30;
    VL53L0X_StartMeasurement(Dev);
    int16_t front_distance = 500;

    while (1) {
        front_distance = Read_VL53L0X_mm(0x30, front_distance, 0);
        Gait_Step_Forward();

        if (front_distance < BOX_THRESHOLD) {
            box_appearing_count++;
            if (box_appearing_count > CONFIRM_COUNT) {
                break; // Box confirmed; exit Task2_Run
            }
        } else {
            box_appearing_count = 0;
        }
    }
}
