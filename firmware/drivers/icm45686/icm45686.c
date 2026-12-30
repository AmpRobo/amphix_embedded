/*
 * SPDX-License-Identifier: Apache-2.0
 */

#include <amphix/icm45686.h>
#include <amphix/robot_base.h>

#include <errno.h>
#include <math.h>

#include <zephyr/device.h>
#include <zephyr/devicetree.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/util.h>

#if IS_ENABLED(CONFIG_AMPHIX_AHRS)
#include <amphix/fusion/FusionAhrs.h>
#include <amphix/fusion/FusionAxes.h>
#endif

LOG_MODULE_REGISTER(amphix_icm45686, LOG_LEVEL_INF);

#define AMPHIX_ICM45686_LOG_INTERVAL_MS 1000

BUILD_ASSERT(AMPHIX_ICM45686_COUNT == UNIT_STATUS_IMU_COUNT, "unit_status needs one entry per IMU");

/* NULL without an enabled devicetree node */
static const struct device *const imu_devs[AMPHIX_ICM45686_COUNT] = {
    [AMPHIX_ICM45686_IMU] = DEVICE_DT_GET_OR_NULL(DT_NODELABEL(icm45686)),
    [AMPHIX_ICM45686_IMU2] = DEVICE_DT_GET_OR_NULL(DT_NODELABEL(icm45686_2)),
};

static const char *const imu_names[AMPHIX_ICM45686_COUNT] = {
    [AMPHIX_ICM45686_IMU] = "IMU",
    [AMPHIX_ICM45686_IMU2] = "IMU2",
};

static int64_t last_log_ms[AMPHIX_ICM45686_COUNT];

static bool imu_id_valid(enum amphix_icm45686_id id)
{
    return (unsigned int)id < AMPHIX_ICM45686_COUNT;
}

const char *amphix_icm45686_name(enum amphix_icm45686_id id)
{
    return imu_id_valid(id) ? imu_names[id] : "?";
}

/* --- cached sample ------------------------------------------------------- */

static struct amphix_icm45686_sample cached_samples[AMPHIX_ICM45686_COUNT];
static bool cached_sample_valid[AMPHIX_ICM45686_COUNT];
static K_MUTEX_DEFINE(cached_sample_mutex);

int amphix_icm45686_get_latest(enum amphix_icm45686_id id, struct amphix_icm45686_sample *sample)
{
    int ret = -ENODATA;

    if (!imu_id_valid(id) || (sample == NULL))
    {
        return -EINVAL;
    }

    k_mutex_lock(&cached_sample_mutex, K_FOREVER);
    if (cached_sample_valid[id])
    {
        *sample = cached_samples[id];
        ret = 0;
    }
    k_mutex_unlock(&cached_sample_mutex);
    return ret;
}

/* --- sensor access ------------------------------------------------------- */

int amphix_icm45686_init(enum amphix_icm45686_id id)
{
    if (!imu_id_valid(id) || (imu_devs[id] == NULL))
    {
        return -ENOENT;
    }

    if (!device_is_ready(imu_devs[id]))
    {
        LOG_ERR("%s device not ready", imu_names[id]);
        return -ENODEV;
    }

    return 0;
}

int amphix_icm45686_read(enum amphix_icm45686_id id, struct amphix_icm45686_sample *sample)
{
    int ret;

    if (!imu_id_valid(id) || (sample == NULL))
    {
        return -EINVAL;
    }

    if (imu_devs[id] == NULL)
    {
        return -ENOENT;
    }

    ret = sensor_sample_fetch(imu_devs[id]);
    if (ret < 0)
    {
        return ret;
    }

    sample->timestamp_ms = k_uptime_get();

    ret = sensor_channel_get(imu_devs[id], SENSOR_CHAN_ACCEL_XYZ, sample->accel);
    if (ret < 0)
    {
        return ret;
    }

    ret = sensor_channel_get(imu_devs[id], SENSOR_CHAN_GYRO_XYZ, sample->gyro);
    if (ret < 0)
    {
        return ret;
    }

    return sensor_channel_get(imu_devs[id], SENSOR_CHAN_DIE_TEMP, &sample->temp);
}

int amphix_icm45686_update(enum amphix_icm45686_id id)
{
    struct amphix_icm45686_sample sample;
    sensor_imu_float_t data;
    int ret;

    ret = amphix_icm45686_read(id, &sample);
    if (ret < 0)
    {
        return ret;
    }

    k_mutex_lock(&cached_sample_mutex, K_FOREVER);
    cached_samples[id] = sample;
    cached_sample_valid[id] = true;
    k_mutex_unlock(&cached_sample_mutex);

    for (int i = 0; i < 3; i++)
    {
        data.accel[i] = sensor_value_to_float(&sample.accel[i]);
        data.gyro[i] = sensor_value_to_float(&sample.gyro[i]);
    }
    data.temperature = sensor_value_to_float(&sample.temp);

    k_mutex_lock(&unit_status_mutex, K_FOREVER);
    unit_status.imu_float_data[id] = data;
    k_mutex_unlock(&unit_status_mutex);

    int64_t now_ms = k_uptime_get();

    if ((now_ms - last_log_ms[id]) >= AMPHIX_ICM45686_LOG_INTERVAL_MS)
    {
        last_log_ms[id] = now_ms;
        LOG_INF("%s accel [m/s2]: X=%10.4f  Y=%10.4f  Z=%10.4f", imu_names[id], (double)data.accel[0],
                (double)data.accel[1], (double)data.accel[2]);
        LOG_INF("%s gyro [rad/s]: X=%10.4f  Y=%10.4f  Z=%10.4f", imu_names[id], (double)data.gyro[0],
                (double)data.gyro[1], (double)data.gyro[2]);
        LOG_INF("%s die temp: %.1f C", imu_names[id], (double)data.temperature);
        LOG_INF("------------------------------------------");
    }

    return 0;
}

/* --- AHRS --------------------------------------------------------------- */

#if IS_ENABLED(CONFIG_AMPHIX_AHRS)

#define AMPHIX_AHRS_GRAVITY_MPS2 9.80665f
#define AMPHIX_AHRS_GAIN 0.5f
#define AMPHIX_AHRS_SAMPLE_PERIOD_S ((float)CONFIG_AMPHIX_ICM45686_PERIOD_MS / 1000.0f)
#define AMPHIX_AHRS_SAMPLE_RATE_HZ MAX(1U, DIV_ROUND_CLOSEST(1000U, CONFIG_AMPHIX_ICM45686_PERIOD_MS))
#define AMPHIX_AHRS_AXES_ALIGNMENT FusionAxesAlignmentPXPYPZ

struct ahrs_instance
{
    fusion_ahrs_t state;
    bool initialised;
    struct amphix_ahrs_sample latest_sample;
    bool latest_sample_valid;
};

static struct ahrs_instance ahrs_instances[AMPHIX_ICM45686_COUNT];
static K_MUTEX_DEFINE(ahrs_mutex);

static FusionVector amphix_ahrs_make_vector(const float values[3], float scale)
{
    const FusionVector vector = {
        .axis = {
            .x = values[0] * scale,
            .y = values[1] * scale,
            .z = values[2] * scale,
        },
    };

    return FusionAxesSwap(vector, AMPHIX_AHRS_AXES_ALIGNMENT);
}

static void amphix_ahrs_store_vector(float out[3], FusionVector vector, float scale)
{
    out[0] = vector.axis.x * scale;
    out[1] = vector.axis.y * scale;
    out[2] = vector.axis.z * scale;
}

static float amphix_ahrs_wrap_degrees(float degrees)
{
    while (degrees > 180.0f)
    {
        degrees -= 360.0f;
    }

    while (degrees <= -180.0f)
    {
        degrees += 360.0f;
    }

    return degrees;
}

static void amphix_ahrs_fill_latest_sample(struct ahrs_instance *ahrs)
{
    struct amphix_ahrs_sample *latest = &ahrs->latest_sample;
    const FusionQuaternion quaternion = FusionAhrsGetQuaternion(&ahrs->state);
    const FusionEuler euler = FusionQuaternionToEuler(quaternion);
    const FusionVector gravity = FusionAhrsGetGravity(&ahrs->state);
    const FusionVector linear_accel = FusionAhrsGetLinearAcceleration(&ahrs->state);
    const FusionVector earth_accel = FusionAhrsGetEarthAcceleration(&ahrs->state);
    const FusionAhrsFlags flags = FusionAhrsGetFlags(&ahrs->state);
    const float gravity_yz = sqrtf(gravity.axis.y * gravity.axis.y + gravity.axis.z * gravity.axis.z);
    const float raw_roll = FusionRadiansToDegrees(atan2f(gravity.axis.y, gravity.axis.z));

    latest->quaternion[0] = quaternion.element.w;
    latest->quaternion[1] = quaternion.element.x;
    latest->quaternion[2] = quaternion.element.y;
    latest->quaternion[3] = quaternion.element.z;

    latest->euler_deg[0] = amphix_ahrs_wrap_degrees(raw_roll + 180.0f);
    latest->euler_deg[1] = FusionRadiansToDegrees(atan2f(-gravity.axis.x, gravity_yz));
    latest->euler_deg[2] = euler.angle.yaw;

    amphix_ahrs_store_vector(latest->gravity, gravity, AMPHIX_AHRS_GRAVITY_MPS2);
    /* Negative like the acceleration in amphix_ahrs_update_from_imu() */
    amphix_ahrs_store_vector(latest->linear_accel, linear_accel, -AMPHIX_AHRS_GRAVITY_MPS2);
    amphix_ahrs_store_vector(latest->earth_accel, earth_accel, -AMPHIX_AHRS_GRAVITY_MPS2);

    latest->initialising = flags.initialising;
    latest->angular_rate_recovery = flags.angularRateRecovery;
    latest->acceleration_recovery = flags.accelerationRecovery;
    latest->magnetic_recovery = flags.magneticRecovery;
    ahrs->latest_sample_valid = true;
}

int amphix_ahrs_init(enum amphix_icm45686_id id)
{
    const FusionAhrsSettings settings = {
        .convention = FusionConventionNwu,
        .sample_rate = AMPHIX_AHRS_SAMPLE_RATE_HZ,
        .sample_period = AMPHIX_AHRS_SAMPLE_PERIOD_S,
        .gain = AMPHIX_AHRS_GAIN,
        .gyroscopeRange = 0.0f,
        .accelerationRejection = 90.0f,
        .magneticRejection = 90.0f,
        .recoveryTriggerPeriod = 0,
    };
    struct ahrs_instance *ahrs;

    if (!imu_id_valid(id))
    {
        return -EINVAL;
    }
    ahrs = &ahrs_instances[id];

    k_mutex_lock(&ahrs_mutex, K_FOREVER);
    fusion_ahrs_init(&ahrs->state, AMPHIX_AHRS_SAMPLE_RATE_HZ);
    fusionAhrs_set_settings(&ahrs->state, &settings);
    fusion_ahrs_reset(&ahrs->state);
    ahrs->initialised = true;
    ahrs->latest_sample = (struct amphix_ahrs_sample){0};
    ahrs->latest_sample_valid = false;
    k_mutex_unlock(&ahrs_mutex);

    LOG_INF("%s AHRS initialised, period: %u ms", imu_names[id], CONFIG_AMPHIX_ICM45686_PERIOD_MS);
    return 0;
}

int amphix_ahrs_reset(enum amphix_icm45686_id id)
{
    struct ahrs_instance *ahrs;
    int ret = -EAGAIN;

    if (!imu_id_valid(id))
    {
        return -EINVAL;
    }
    ahrs = &ahrs_instances[id];

    k_mutex_lock(&ahrs_mutex, K_FOREVER);
    if (ahrs->initialised)
    {
        fusion_ahrs_reset(&ahrs->state);
        ahrs->latest_sample = (struct amphix_ahrs_sample){0};
        ahrs->latest_sample_valid = false;
        ret = 0;
    }
    k_mutex_unlock(&ahrs_mutex);
    return ret;
}

int amphix_ahrs_update_from_imu(enum amphix_icm45686_id id, const float accel_mps2[3], const float gyro_rads[3],
                                float dt_s)
{
    struct ahrs_instance *ahrs;

    if (!imu_id_valid(id) || (accel_mps2 == NULL) || (gyro_rads == NULL))
    {
        return -EINVAL;
    }
    ahrs = &ahrs_instances[id];

    if (dt_s <= 0.0f)
    {
        dt_s = AMPHIX_AHRS_SAMPLE_PERIOD_S;
    }

    /*
     * An accelerometer at rest measures 1 g upwards. It is negated, because the Z axis of
     * the earth frame points down here.
     */
    FusionVector accelerometer = amphix_ahrs_make_vector(accel_mps2, -1.0f / AMPHIX_AHRS_GRAVITY_MPS2);
    FusionVector gyroscope = amphix_ahrs_make_vector(gyro_rads, 180.0f / ((float)M_PI));

    k_mutex_lock(&ahrs_mutex, K_FOREVER);
    gyroscope = fusion_offset_update(&ahrs->state.offset, gyroscope);
    fusion_ahrs_update_no_magnetometer(&ahrs->state, gyroscope, accelerometer, dt_s);
    amphix_ahrs_fill_latest_sample(ahrs);
    k_mutex_unlock(&ahrs_mutex);

    return 0;
}

int amphix_ahrs_get_latest(enum amphix_icm45686_id id, struct amphix_ahrs_sample *sample)
{
    int ret = -ENODATA;

    if (!imu_id_valid(id) || (sample == NULL))
    {
        return -EINVAL;
    }

    k_mutex_lock(&ahrs_mutex, K_FOREVER);
    if (ahrs_instances[id].latest_sample_valid)
    {
        *sample = ahrs_instances[id].latest_sample;
        ret = 0;
    }
    k_mutex_unlock(&ahrs_mutex);

    return ret;
}

bool amphix_ahrs_is_ready(enum amphix_icm45686_id id)
{
    bool ready;

    if (!imu_id_valid(id))
    {
        return false;
    }

    k_mutex_lock(&ahrs_mutex, K_FOREVER);
    ready = ahrs_instances[id].latest_sample_valid;
    k_mutex_unlock(&ahrs_mutex);

    return ready;
}

#else

int amphix_ahrs_init(enum amphix_icm45686_id id)
{
    ARG_UNUSED(id);
    LOG_ERR("AHRS support not enabled");
    return -ENODEV;
}

int amphix_ahrs_reset(enum amphix_icm45686_id id)
{
    ARG_UNUSED(id);
    return -ENODEV;
}

int amphix_ahrs_update_from_imu(enum amphix_icm45686_id id, const float accel_mps2[3], const float gyro_rads[3],
                                float dt_s)
{
    ARG_UNUSED(id);
    ARG_UNUSED(accel_mps2);
    ARG_UNUSED(gyro_rads);
    ARG_UNUSED(dt_s);
    return -ENODEV;
}

int amphix_ahrs_get_latest(enum amphix_icm45686_id id, struct amphix_ahrs_sample *sample)
{
    ARG_UNUSED(id);
    ARG_UNUSED(sample);
    return -ENODEV;
}

bool amphix_ahrs_is_ready(enum amphix_icm45686_id id)
{
    ARG_UNUSED(id);
    return false;
}

#endif
