#ifndef CONFIG_CONFIG_H_
#define CONFIG_CONFIG_H_

#define FW_VERSION_STR          "FC_F103 v1.0"

#define CTRL_HZ                 250U
#define CTRL_DT                 (1.0f / (float)CTRL_HZ)
#define CTRL_PERIOD_MS          (1000U / CTRL_HZ)

#define DSHOT_CMD_DISARM        0U
#define DSHOT_THROTTLE_MIN      48U
#define DSHOT_THROTTLE_MAX      2047U
#define DSHOT_THROTTLE_SPAN     (DSHOT_THROTTLE_MAX - DSHOT_THROTTLE_MIN)
#define MOTOR_IDLE_NORM         0.055f
#define THR_MAX_NORM            0.800f

#define DSHOT_BIT_0_TICKS       90U
#define DSHOT_BIT_1_TICKS       180U
#define DSHOT_FRAME_BITS        16U
#define DSHOT_DMA_SLOTS         18U
#define DSHOT_DMA_BUF_LEN       (DSHOT_DMA_SLOTS * 4U)
#define ESC_REFRESH_US          1000U
#define ESC_MIN_GAP_US          500U
#define ESC_CMD_TIMEOUT_MS      20U
#define ESC_KILL_WAIT_US        150U

#define RC_MIN_CHANNELS         4U
#define RC_MAX_CHANNELS         8U
#define RC_VALID_MIN_US         900U
#define RC_VALID_MAX_US         2100U
#define RC_CENTER_US            1500U
#define RC_MIN_US               1000U
#define RC_MAX_US               2000U
#define RC_FRAME_TIMEOUT_MS     100U
#define RC_DEADBAND_US          16U
#define ARM_THR_MAX_NORM        0.050f
#define ARM_SW_CH               5U
#define ARM_SW_ACTIVE_HIGH      1
#define ARM_SW_ON_US            1700U
#define ARM_SW_OFF_US           1300U
#define ARM_SW_OFF_FRAMES       2U
#define ARM_SW_ON_HOLD_MS       100U
#define ARM_SW_DISARM_IN_FLIGHT 1

#define ALT_SW_CH               6U
#define ALT_SW_ACTIVE_HIGH      1
#define ALT_SW_ON_US            1700U
#define ALT_SW_OFF_US           1300U
#define ALT_SW_FRAMES           2U
#define LAND_SW_CH              8U
#define LAND_SW_ACTIVE_HIGH     1
#define LAND_SW_ON_US           1700U
#define LAND_SW_OFF_US          1300U
#define LAND_SW_FRAMES          2U

#define PPM_SYNC_MIN_US         2500U
#define PPM_PULSE_MIN_US        800U
#define PPM_PULSE_MAX_US        2200U

#define FAILSAFE_RECOVER_FRAMES   10U
#define FAILSAFE_RECOVER_BLEND_MS 300U
#define FAILSAFE_START_THR_MAX_NORM 0.220f
#define FAILSAFE_LAND_THR_NORM      0.150f
#define FAILSAFE_DESCENT_MS       6000U
#define IMU_ERR_DISARM_LIMIT    10U
#define IMU_STALE_MS            20U

#define PID_ROLL_PITCH_P        0.00090f
#define PID_ROLL_PITCH_I        0.000025f
#define PID_ROLL_PITCH_D        0.0035f
#define PID_D_LPF_HZ            28.0f
#define PID_YAW_P               0.0025f
#define PID_YAW_I               0.000015f
#define PID_YAW_D               0.0f
#define I_LIM_ROLLPITCH         0.080f
#define I_LIM_YAW               0.080f
#define PID_OUT_LIM             0.400f
#define ITERM_GATE_OPEN_NORM    0.160f
#define ITERM_GATE_HYST_NORM    0.050f
#define ITERM_RAMP_MS           500U
#define ANGLE_P                 5.0f
#define MAX_ANGLE_DEG           18.0f
#define MAX_RATE_DPS            164.0f

#define THR_CURVE_MID_NORM      0.265f
#define THR_CURVE_EXPO_LO       0.30f
#define THR_CURVE_EXPO_HI       0.69f

#ifndef IMU_ROTATE_YAW_180
#define IMU_ROTATE_YAW_180      1
#endif
#define COMP_GYRO_WEIGHT        0.9992f
#define ATT_ACCEL_LPF_HZ        5.0f
#define ATT_ACCEL_SHOCK_G_SQ    16.0f
#define GYRO_CALIB_SAMPLES      2000U
#define GYRO_LSB_PER_DPS        65.5f
#define ACCEL_LSB_PER_G         4096.0f

#define MPU6050_I2C_ADDR        0x68U
#define MS5611_I2C_ADDR         0x77U
#define OLED_I2C_ADDR           0x3CU
#define QMC5883P_I2C_ADDR       0x2CU
#define I2C_QUEUE_DEPTH         16U
#define I2C_HIGH_TIMEOUT_MS     5U
#define I2C_LOW_TIMEOUT_MS      20U

#define OLED_SETUP_ONLY         1
#define OLED_READY_HOLD_MS      3000U
#define OLED_DISARMED_KEEP_ON   1
#define OLED_DISARMED_REFRESH_MS 500U

#define FEATURE_BARO            1
#define MS5611_D1_PER_D2        1U
#define FEATURE_COMPASS         1
#define FEATURE_ALT_HOLD        1
#define FEATURE_GPS             1
#define FEATURE_POS_EST         1
#define FEATURE_POS_CTRL        1

#define COMPASS_READ_MS         20U
#define COMPASS_QMC_CHIP_ID     0x80U
#define COMPASS_QMC_XYZ_SIGN    0x06U
#define COMPASS_QMC_CTRL1       0xC7U
#define COMPASS_QMC_CTRL2       0x08U
#define COMPASS_LSB_PER_GAUSS   1000.0f
#define COMPASS_ERR_BACKOFF_MS  500U
#define COMPASS_CONSEC_ERR_MAX  5U
#define COMPASS_RECFG_MAX       5U
#define MAG_TELEM_HZ            10U
#define COMPASS_BODY_X_SIGN     (-1)
#define COMPASS_BODY_Y_SIGN     (-1)
#define COMPASS_BODY_Z_SIGN     (-1)
#define COMPASS_BODY_SWAP_XY    1
#define COMPASS_DEFAULT_OFF_X   244.0f
#define COMPASS_DEFAULT_OFF_Y   124.0f
#define COMPASS_DEFAULT_OFF_Z   (-230.0f)
#define COMPASS_DECLINATION_DEG 0.0f
#define COMPASS_NORM_MIN_MG     150U
#define COMPASS_NORM_MAX_MG     900U
#define COMPASS_STALE_MS        200U
#define COMPASS_YAW_GAIN_DISARM 0.04f
#define COMPASS_YAW_GAIN_ARMED  0.005f
#define COMPASS_FLASH_PAGE_ADDR 0x0800FC00U
#define COMPASS_CAL_HOLD_MS     1500U
#define COMPASS_CAL_DUR_MS      30000U
#define COMPASS_CAL_DONE_MS     3000U
#define COMPASS_CAL_MIN_SAMPLES 200U
#define COMPASS_CAL_MIN_SPAN    200
#define COMPASS_CAL_MAX_SPAN    4000
#define COMPASS_CAL_SPIKE_LSB   400

#define GPS_BAUD_INIT           9600U
#define GPS_BAUD_FAST           115200U
#define GPS_UPDATE_HZ           5U
#define GPS_UBX_CONFIG_ENABLE   1
#define GPS_UBX_BOOT_DELAY_MS   800U
#define GPS_UBX_VERIFY_MS       1500U
#define GPS_UBX_RETRY_MS        2500U
#define GPS_UBX_PKT_GAP_MS      15U
#define GPS_DMA_RX_BUF_SZ       256U
#define GPS_TIMEOUT_MS          2500U
#define GPS_TELEM_MAX_HZ        5U
#define GPS_TELEM_MIN_GAP_MS    180U
#define GPS_TELEM_HEARTBEAT_MS  1000U

#define POS_ACCEL_LPF_HZ        6.0f
#define POS_GPS_MIN_SATS        6U
#define POS_GPS_MAX_HDOP        250U
#define POS_GPS_TIMEOUT_MS      2500U
#define POS_GPS_GLITCH_M        15.0f
#define POS_GPS_GLITCH_RESET    5U
#define POS_KP_POS              2.0f
#define POS_KI_POS              0.8f
#define POS_KP_VEL              1.8f
#define POS_KB_POS              0.08f
#define POS_KB_VEL              0.15f
#define POS_BIAS_MAX_MS2        1.5f
#define POS_VEL_MAX_MS          25.0f
#define POS_TELEM_HZ            10U

#define POS_CTRL_DIV                10U
#define POS_CTRL_POS_P              0.68f
#define POS_CTRL_MAX_VEL_MS         2.0f
#define POS_CTRL_VEL_P              1.10f
#define POS_CTRL_VEL_I              0.18f
#define POS_CTRL_VEL_I_VIB_SCALE    0.50f
#define POS_CTRL_ACC_I_MAX_MS2      1.20f
#define POS_CTRL_I_POS_GATE_M       3.0f
#define POS_CTRL_I_VEL_GATE_MS      1.0f
#define POS_CTRL_MAX_TILT_DEG       8.0f
#define POS_CTRL_TILT_SLEW_DEG_S    25.0f
#define POS_CTRL_STICK_DB           0.10f
#define POS_CTRL_REANCHOR_MS        400U
#define POS_CTRL_REANCHOR_VEL_MS    0.50f
#define POS_CTRL_POS_EXPO           0.25f
#define POS_CTRL_VEL_D              0.16f
#define POS_CTRL_VEL_D_LPF_HZ       2.0f
#define POS_CTRL_VEL_D_MAX_MS2      0.80f
#define POS_CTRL_VEL_I_KT           1.0f
#define POS_CTRL_DECEL_TIME_S       0.60f

#define FEATURE_ALT_EST         1
#define ALT_GRAVITY_MS2         9.80665f
#define ALT_ACCEL_LPF_HZ        6.0f
#define ALT_VIB_HP_HZ           4.0f
#define ALT_VIB_ATK_S           0.06f
#define ALT_VIB_REL_S           0.35f
#define ALT_VIB_THRESH_MS2      2.00f
#define ALT_VIB_SCALE_MS2       0.35f
#define ALT_KF_QA_BASE          0.0005f
#define ALT_KF_QA_MAX_MULT      25.0f
#define ALT_KF_FADE_MAX_MULT    500.0f
#define ALT_KF_VIB_FADE_MULT    16.0f
#define ALT_KF_W_ACC_MIN        0.18f
#define ALT_AIR_CUSHION_MID_THR 0.180f
#define ALT_AIR_CUSHION_BAND_M  0.20f
#define ALT_AIR_CUSHION_EXIT_M  1.00f
#define ALT_KF_QB_BASE          0.00018f
#define ALT_KF_R_BARO           0.0144f
#define ALT_KF_P0_H             0.10f
#define ALT_KF_P0_V             0.10f
#define ALT_KF_P0_B             0.25f
#define ALT_BARO_OUTLIER_M      2.5f
#define ALT_BARO_OUTLIER_RESET  20U
#define ALT_BARO_TIMEOUT_MS     500U
#define ALT_GROUND_AVG_MS       1000U
#define ALT_GROUND_MIN_SAMPLES  10U
#define ALT_GROUND_EARLY_THR_NORM 0.250f
#define ALT_VZ_MAX_MS           10.0f
#define ALT_BIAS_MAX_MS2        2.0f
#define ALT_TELEM_HZ            25U

#define ALT_HOVER_DEFAULT_NORM  0.265f
#define ALT_HOVER_MIN_NORM      0.150f
#define ALT_HOVER_MAX_NORM      0.560f
#define ALT_HOVER_LPF_HZ        0.15f
#define ALT_HOVER_LEARN_MIN_NORM 0.210f
#define ALT_HOVER_HOLD_TAU_S    8.0f
#define ALT_HOVER_HOLD_ERR_M    0.80f
#define ALT_HOVER_HOLD_VZ_MS    0.50f
#define ALT_ENTRY_THR_MIN_NORM  0.160f
#define ALT_LAND_ENTRY_MIN_NORM 0.050f
#define ALT_STICK_DB_NORM       0.120f
#define ALT_VZ_CLIMB_MAX_MS     1.2f
#define ALT_VZ_DESC_MAX_MS      0.8f
#define ALT_POS_P               0.65f
#define ALT_POS_SQRT_ACCEL_MS2  0.80f
#define ALT_VZ_ACCEL_UP_MS2     (ALT_GRAVITY_MS2 * 0.50f)
#define ALT_VZ_ACCEL_DOWN_MS2   (ALT_GRAVITY_MS2 * 0.80f)
#define ALT_VEL_P               0.056f
#define ALT_VEL_I               0.029f
#define ALT_VEL_I_VIB_SCALE     0.5f
#define ALT_VEL_P_VIB_SCALE     0.75f
#define ALT_VEL_D               0.008f
#define ALT_VEL_I_MAX_NORM      0.160f
#define ALT_VEL_I_LAND_MIN_NORM (-0.280f)
#define ALT_VEL_I_LAND_MAX_NORM 0.050f
#define ALT_LAND_THR_HEADROOM_NORM 0.065f
#define ALT_VEL_D_MAX_NORM      0.025f
#define ALT_ACC_D_LPF_HZ        2.5f
#define ALT_VEL_I_BACKCALC_KT   1.5f
#define ALT_THR_LPF_HZ          4.0f
#define ALT_THR_DELTA_MAX_NORM  0.300f
#define ALT_THR_MIN_NORM        0.090f
#define ALT_THR_MAX_NORM        0.750f
#define ALT_THR_SLEW_NORM_S     0.450f
#define ALT_EXIT_BLEND_MS       250U
#define ALT_ABORT_BLEND_MS      500U
#define ALT_TILT_MAX_DEG        30.0f
#define ALT_TILT_COMP_MAX_NORM  0.060f
#define ALT_LAND_VZ_MS          (-0.45f)
#define ALT_LAND_ABORT_THR_NORM 0.750f
#define ALT_LAND_MAX_MS         45000U
#define ALT_LAND_BLOCK_I_MULT   5.0f
#define ALT_LAND_DETECT_THR_NORM 0.170f
#define ALT_LAND_DETECT_REL_NORM 0.120f
#define ALT_LAND_DETECT_VZ_MS   0.22f
#define ALT_LAND_DETECT_ACC_MS2 2.2f
#define ALT_LAND_CONFIRM_MS     800U
#define ALT_CRASH_INV_ROLL_DEG   100.0f
#define ALT_CRASH_INV_PITCH_DEG  70.0f
#define ALT_CRASH_INV_VZ_MS      2.0f
#define ALT_CRASH_INV_CONFIRM_MS 2500U
#define ALT_CEILING_M           100.0f
#define ALT_CEILING_HYST_M      1.5f
#define ALT_FS_HOLD_EXIT_MIN_NORM 0.100f

#define TLM_UART_ENABLE         1
#define TLM_UART_ONLY_WHEN_ARMED 1

#define FC_DEBUG_FREEZE_IWDG    0

#endif
