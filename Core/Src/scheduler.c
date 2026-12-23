#include "scheduler.h"
#include "i2c.h"
#include "spi.h"
#include "usart.h"
#include "bmi323.h"
#include "dps310.h"
#include "lis3mdl.h"
#include "pmw3901.h"
#include "neo6m.h"
#include "vl53l0x_api.h"
#include <math.h>
#include "pid.h"
#include "mixer.h"
#include "safety.h"

volatile BMI323_Sample imu;
volatile DPS310_Sample baro;
volatile LIS3MDL_Sample mag;

volatile uint32_t mag_updates;
volatile uint32_t mag_changes;
volatile int16_t mag_min[3] = {32767, 32767, 32767};
volatile int16_t mag_max[3] = {-32768, -32768, -32768};
volatile float mag_corrected[3];

volatile PMW3901_Sample flow;
volatile HAL_StatusTypeDef gps_init_status;

static VL53L0X_Dev_t lidar = {
    .I2cDevAddr = 0x52
};

volatile int32_t lidar_status;
volatile uint16_t lidar_mm;
volatile uint8_t lidar_range_status = 255;
volatile uint32_t lidar_updates;

volatile float roll_deg;
volatile float pitch_deg;
volatile float mag_heading_deg;

volatile float yaw_deg;
static uint8_t yaw_initialized;

typedef struct {
    HAL_StatusTypeDef (*read)(void);
    uint32_t period_ms;
    uint32_t last_release_ms;
    volatile uint32_t missed;
    volatile HAL_StatusTypeDef init_status;
    volatile HAL_StatusTypeDef read_status;
} SensorTask;

#define GYRO_CAL_SAMPLES 500U

static int32_t gyro_sum[3];
volatile uint32_t gyro_cal_count;
volatile float gyro_bias[3];
volatile float gyro_corrected[3];

static PID roll_pid = {
    .kp = 0.01f,
    .ki = 0.0f,
    .kd = 0.0f,
    .limit = 0.3f
};

static PID pitch_pid = {
    .kp = 0.01f,
    .ki = 0.0f,
    .kd = 0.0f,
    .limit = 0.3f
};

static PID yaw_pid = {
    .kp = 0.01f,
    .ki = 0.0f,
    .kd = 0.0f,
    .limit = 0.3f
};

static SafetySystem safety;

volatile MotorOutputs motors;
volatile SafetyState safety_state;

volatile float roll_output;
volatile float pitch_output;
volatile float yaw_output;

volatile float target_roll;
volatile float target_pitch;
volatile float target_yaw;

volatile float sim_throttle;
volatile bool sim_arm;
volatile bool sim_receiver_valid;


static void Control_Update(float dt, bool imu_valid)
{
    safety.receiver_valid = sim_receiver_valid;
    safety.imu_valid = imu_valid;
    safety.calibration_complete =
        gyro_cal_count == GYRO_CAL_SAMPLES &&
        yaw_initialized;

    safety.arm_requested = sim_arm;
    safety.throttle = sim_throttle;

    Safety_Update(&safety);
    safety_state = safety.state;

    if (!Safety_IsArmed(&safety)) {
        PID_Reset(&roll_pid);
        PID_Reset(&pitch_pid);
        PID_Reset(&yaw_pid);

        motors = (MotorOutputs){0};

        roll_output = 0.0f;
        pitch_output = 0.0f;
        yaw_output = 0.0f;

        return;
    }

    roll_output = PID_Update(
        &roll_pid, target_roll, roll_deg, dt
    );

    pitch_output = PID_Update(
        &pitch_pid, target_pitch, pitch_deg, dt
    );

    float yaw_error = remainderf(
        target_yaw - yaw_deg, 360.0f
    );

    yaw_output = PID_Update(
        &yaw_pid, yaw_error, 0.0f, dt
    );

    motors = Mixer_Update(
        safety.throttle,
        roll_output,
        pitch_output,
        yaw_output
    );
}


static HAL_StatusTypeDef ReadImu(void)
{
    BMI323_Sample sample;
    HAL_StatusTypeDef status = BMI323_Read(&hi2c1, &sample);

    if (status != HAL_OK) {
        Control_Update(0.0f, false);
        return status;
    }

    imu = sample;

    float ax = sample.accel[0];
    float ay = sample.accel[1];
    float az = sample.accel[2];

    float accel_roll = atan2f(-ax, -az) * 57.29578f;
    float accel_pitch = atan2f(-ay, sqrtf(ax * ax + az * az))
                      * 57.29578f;

    if (gyro_cal_count < GYRO_CAL_SAMPLES) {
        for (unsigned axis = 0; axis < 3; ++axis) {
            gyro_sum[axis] += sample.gyro[axis];
        }

        ++gyro_cal_count;

        if (gyro_cal_count == GYRO_CAL_SAMPLES) {
            for (unsigned axis = 0; axis < 3; ++axis) {
                gyro_bias[axis] = (float)gyro_sum[axis]
                                / GYRO_CAL_SAMPLES;
            }
        }
    }

    if (gyro_cal_count == GYRO_CAL_SAMPLES) {
        for (unsigned axis = 0; axis < 3; ++axis) {
            gyro_corrected[axis] = (float)sample.gyro[axis]
                                 - gyro_bias[axis];
        }
    }

    static uint32_t last_tick;
    uint32_t now = HAL_GetTick();
    uint32_t elapsed_ms = now - last_tick;
    last_tick = now;

    if (gyro_cal_count < GYRO_CAL_SAMPLES || elapsed_ms > 100U) {
        roll_deg = accel_roll;
        pitch_deg = accel_pitch;
    } else {
        float dt = elapsed_ms * 0.001f;
        float scale = 2000.0f / 32768.0f;

        float roll_rate = -gyro_corrected[1] * scale;
        float pitch_rate = gyro_corrected[0] * scale;
        float yaw_rate = gyro_corrected[2] * scale;

        float blend = 0.5f / (0.5f + dt);

        roll_deg = blend * (roll_deg + roll_rate * dt)
                 + (1.0f - blend) * accel_roll;

        pitch_deg = blend * (pitch_deg + pitch_rate * dt)
                  + (1.0f - blend) * accel_pitch;

        if (yaw_initialized) {
            yaw_deg += yaw_rate * dt;

            if (yaw_deg >= 360.0f) yaw_deg -= 360.0f;
            if (yaw_deg < 0.0f) yaw_deg += 360.0f;
        }
    }

    Control_Update(
        elapsed_ms * 0.001f,
        elapsed_ms > 0U && elapsed_ms <= 100U
    );

    return HAL_OK;
}


static HAL_StatusTypeDef ReadFlow(void)
{
    PMW3901_Sample sample;
    HAL_StatusTypeDef status = PMW3901_Read(&hspi1, &sample);

    if (status == HAL_OK) {
        flow = sample;
    }

    return status;
}


static HAL_StatusTypeDef ReadMag(void)
{
    LIS3MDL_Sample sample;

    HAL_StatusTypeDef status = LIS3MDL_Read(&hspi1, &sample);

    if (status == HAL_OK) {

        if (sample.x != mag.x ||
            sample.y != mag.y ||
            sample.z != mag.z) {
            ++mag_changes;
        }

        mag = sample;

        mag_corrected[0] = sample.x + 165.0f;
        mag_corrected[1] = sample.y + 1359.0f;
        mag_corrected[2] = sample.z - 7879.5f;

        float roll = roll_deg * 0.017453293f;
        float pitch = pitch_deg * 0.017453293f;

        float mx = -mag_corrected[0];
        float my = -mag_corrected[1];
        float mz = mag_corrected[2];

        float hx = mx * cosf(pitch)
                 + my * sinf(roll) * sinf(pitch)
                 + mz * cosf(roll) * sinf(pitch);

        float hy = my * cosf(roll)
                 - mz * sinf(roll);

        float heading = atan2f(-hy, hx) * 57.29578f;

        if (heading < 0.0f)
            heading += 360.0f;

        mag_heading_deg = heading;

        if (gyro_cal_count == GYRO_CAL_SAMPLES) {
            if (!yaw_initialized) {
                yaw_deg = heading;
                yaw_initialized = 1;
            } else {
                float error = heading - yaw_deg;

                if (error > 180.0f) error -= 360.0f;
                if (error < -180.0f) error += 360.0f;

                yaw_deg += 0.05f * error;

                if (yaw_deg >= 360.0f) yaw_deg -= 360.0f;
                if (yaw_deg < 0.0f) yaw_deg += 360.0f;
            }
        }

        int16_t v[3] = {sample.x, sample.y, sample.z};

        for (int i = 0; i < 3; i++) {
            if (v[i] < mag_min[i]) mag_min[i] = v[i];
            if (v[i] > mag_max[i]) mag_max[i] = v[i];
        }

        ++mag_updates;
    }

    return status;
}


static HAL_StatusTypeDef ReadBaro(void)
{
    DPS310_Sample sample;
    HAL_StatusTypeDef status = DPS310_Read(&hi2c1, &sample);

    if (status == HAL_OK) {
        baro = sample;
    }

    return status;
}


static HAL_StatusTypeDef InitLidar(void)
{
    uint32_t spad_count;
    uint8_t aperture, vhv, phase;

    HAL_Delay(10);

    if (HAL_I2C_IsDeviceReady(&hi2c1, 0x52, 3, 100) != HAL_OK) {
        lidar_status = -20;
        return HAL_ERROR;
    }

    lidar_status = VL53L0X_DataInit(&lidar);

    if (lidar_status == 0)
        lidar_status = VL53L0X_StaticInit(&lidar);

    if (lidar_status == 0)
        lidar_status = VL53L0X_PerformRefSpadManagement(
            &lidar, &spad_count, &aperture);

    if (lidar_status == 0)
        lidar_status = VL53L0X_PerformRefCalibration(
            &lidar, &vhv, &phase);

    if (lidar_status == 0)
        lidar_status = VL53L0X_SetDeviceMode(
            &lidar, VL53L0X_DEVICEMODE_CONTINUOUS_RANGING);

    if (lidar_status == 0)
        lidar_status = VL53L0X_StartMeasurement(&lidar);

    return lidar_status == 0 ? HAL_OK : HAL_ERROR;
}


static HAL_StatusTypeDef ReadLidar(void)
{
    uint8_t ready = 0;
    VL53L0X_RangingMeasurementData_t reading;

    lidar_status = VL53L0X_GetMeasurementDataReady(
        &lidar, &ready);

    if (lidar_status != 0) {
        lidar_range_status = 255;
        return HAL_ERROR;
    }

    if (!ready)
        return HAL_BUSY;

    lidar_status = VL53L0X_GetRangingMeasurementData(
        &lidar, &reading);

    if (lidar_status == 0)
        lidar_status = VL53L0X_ClearInterruptMask(&lidar, 0);

    if (lidar_status != 0) {
        lidar_range_status = 255;
        return HAL_ERROR;
    }

    lidar_range_status = reading.RangeStatus;

    if (lidar_range_status == 0) {
        lidar_mm = reading.RangeMilliMeter;
        ++lidar_updates;
    }

    return HAL_OK;
}


static SensorTask tasks[] = {
    {.read = ReadImu,   .period_ms = 10},
    {.read = ReadFlow,  .period_ms = 20},
    {.read = ReadMag,   .period_ms = 20},
    {.read = ReadBaro,  .period_ms = 50},
    {.read = ReadLidar, .period_ms = 50},
};


void Scheduler_Init(void)
{
    tasks[0].init_status = BMI323_Init(&hi2c1);
    tasks[1].init_status = PMW3901_Init(&hspi1);
    tasks[2].init_status = LIS3MDL_Init(&hspi1);
    tasks[3].init_status = DPS310_Init(&hi2c1);
    tasks[4].init_status = InitLidar();

    gps_init_status = NEO6M_Init(&huart1);

    Safety_Init(&safety);

    uint32_t now = HAL_GetTick();

    for (unsigned i = 0; i < sizeof tasks / sizeof tasks[0]; ++i) {
        tasks[i].last_release_ms = now;
    }
}


void Scheduler_Run(void)
{
    for (unsigned i = 0; i < sizeof tasks / sizeof tasks[0]; ++i) {
        SensorTask *task = &tasks[i];

        if (task->init_status != HAL_OK) {
            continue;
        }

        uint32_t elapsed = HAL_GetTick() - task->last_release_ms;

        if (elapsed >= task->period_ms) {
            uint32_t periods = elapsed / task->period_ms;

            task->last_release_ms += periods * task->period_ms;
            task->missed += periods - 1U;
            task->read_status = task->read();
        }
    }

    NEO6M_Poll();
}
