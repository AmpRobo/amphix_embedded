/*
 * SPDX-License-Identifier: Apache-2.0
 */

#include <amphix/icm45686.h>
#include <amphix/icm45686_thread.h>
#include <amphix/robot_base.h>

#include <errno.h>

#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/util.h>

LOG_MODULE_DECLARE(amphix_icm45686, LOG_LEVEL_INF);

#define ICM45686_THREAD_STACK_SIZE 2048U
#define ICM45686_THREAD_PRIO 7
#define ICM45686_STARTUP_DELAY_MS CONFIG_AMPHIX_ICM45686_STARTUP_DELAY_MS
#define ICM45686_THREAD_PERIOD_MS CONFIG_AMPHIX_ICM45686_PERIOD_MS
#define AMPHIX_AHRS_LOG_INTERVAL_MS 1000

BUILD_ASSERT(ICM45686_THREAD_PERIOD_MS > 0U, "CONFIG_AMPHIX_ICM45686_PERIOD_MS must be > 0");

static K_THREAD_STACK_DEFINE(icm45686_thread_stack, ICM45686_THREAD_STACK_SIZE);
static struct k_thread icm45686_thread_data;
static bool icm45686_thread_initialized;
static bool icm45686_thread_started;

static K_SEM_DEFINE(icm45686_tick_sem, 0, 1);
static struct k_timer icm45686_timer;

static bool imu_ready[AMPHIX_ICM45686_COUNT];

#if IS_ENABLED(CONFIG_AMPHIX_AHRS)
static bool ahrs_ready[AMPHIX_ICM45686_COUNT];
static int64_t last_ahrs_update_ms[AMPHIX_ICM45686_COUNT];
static int64_t last_ahrs_log_ms[AMPHIX_ICM45686_COUNT];

static void icm45686_copy_ahrs_sample_to_status(enum amphix_icm45686_id id, const struct amphix_ahrs_sample *sample)
{
    sensor_ahrs_t *ahrs = &unit_status.ahrs[id];
    sensor_ahrs_flags_t *flags = &unit_status.ahrs_flags[id];

    for (int i = 0; i < 4; i++)
    {
        ahrs->quaternion[i] = sample->quaternion[i];
    }

    for (int i = 0; i < 3; i++)
    {
        ahrs->euler_deg[i] = sample->euler_deg[i];
        ahrs->gravity[i] = sample->gravity[i];
        ahrs->linear_accel[i] = sample->linear_accel[i];
        ahrs->earth_accel[i] = sample->earth_accel[i];
    }

    ahrs->ready = true;
    flags->initialising = sample->initialising;
    flags->angular_rate_recovery = sample->angular_rate_recovery;
    flags->acceleration_recovery = sample->acceleration_recovery;
    flags->magnetic_recovery = sample->magnetic_recovery;
}

static void icm45686_update_ahrs(enum amphix_icm45686_id id)
{
    struct amphix_icm45686_sample imu_sample;
    struct amphix_ahrs_sample ahrs_sample;
    float accel_mps2[3];
    float gyro_rads[3];
    float dt_s;
    int64_t now_ms;

    if (amphix_icm45686_get_latest(id, &imu_sample) < 0)
    {
        return;
    }

    for (int i = 0; i < 3; i++)
    {
        accel_mps2[i] = sensor_value_to_float(&imu_sample.accel[i]);
        gyro_rads[i] = sensor_value_to_float(&imu_sample.gyro[i]);
    }

    now_ms = k_uptime_get();
    if (last_ahrs_update_ms[id] == 0)
    {
        dt_s = (float)ICM45686_THREAD_PERIOD_MS / 1000.0f;
    }
    else
    {
        dt_s = (float)(now_ms - last_ahrs_update_ms[id]) / 1000.0f;
    }
    last_ahrs_update_ms[id] = now_ms;

    if (amphix_ahrs_update_from_imu(id, accel_mps2, gyro_rads, dt_s) < 0)
    {
        LOG_ERR("%s AHRS update failed", amphix_icm45686_name(id));
        return;
    }

    if (amphix_ahrs_get_latest(id, &ahrs_sample) < 0)
    {
        return;
    }

    k_mutex_lock(&unit_status_mutex, K_FOREVER);
    icm45686_copy_ahrs_sample_to_status(id, &ahrs_sample);
    k_mutex_unlock(&unit_status_mutex);

    if ((now_ms - last_ahrs_log_ms[id]) >= AMPHIX_AHRS_LOG_INTERVAL_MS)
    {
        last_ahrs_log_ms[id] = now_ms;
        LOG_INF("%s euler [deg]: roll=%10.4f  pitch=%10.4f  yaw=%10.4f", amphix_icm45686_name(id),
                (double)ahrs_sample.euler_deg[0], (double)ahrs_sample.euler_deg[1], (double)ahrs_sample.euler_deg[2]);
    }
}
#endif

/* Start the IMUs that are present. Returns the number of IMUs to sample. */
static unsigned int icm45686_start_imus(void)
{
    unsigned int count = 0;

    for (enum amphix_icm45686_id id = 0; id < AMPHIX_ICM45686_COUNT; id++)
    {
        if (amphix_icm45686_init(id) < 0)
        {
            continue;
        }

        imu_ready[id] = true;
        count++;
        LOG_INF("%s device ready, period: %u ms", amphix_icm45686_name(id), ICM45686_THREAD_PERIOD_MS);

#if IS_ENABLED(CONFIG_AMPHIX_AHRS)
        int ret = amphix_ahrs_init(id);

        if (ret < 0)
        {
            LOG_ERR("%s AHRS init failed: %d", amphix_icm45686_name(id), ret);
        }
        else
        {
            ahrs_ready[id] = true;
        }
#endif
    }

    return count;
}

static void icm45686_timer_expiry(struct k_timer *timer)
{
    ARG_UNUSED(timer);
    k_sem_give(&icm45686_tick_sem);
}

static void icm45686_thread_entry(void *p1, void *p2, void *p3)
{
    ARG_UNUSED(p1);
    ARG_UNUSED(p2);
    ARG_UNUSED(p3);

    if (ICM45686_STARTUP_DELAY_MS > 0U)
    {
        k_sleep(K_MSEC(ICM45686_STARTUP_DELAY_MS));
    }

    if (icm45686_start_imus() == 0U)
    {
        LOG_ERR("no IMU available, IMU thread stops");
        return;
    }

    k_timer_init(&icm45686_timer, icm45686_timer_expiry, NULL);
    k_timer_start(&icm45686_timer, K_MSEC(ICM45686_THREAD_PERIOD_MS), K_MSEC(ICM45686_THREAD_PERIOD_MS));

    for (;;)
    {
        k_sem_take(&icm45686_tick_sem, K_FOREVER);

        for (enum amphix_icm45686_id id = 0; id < AMPHIX_ICM45686_COUNT; id++)
        {
            if (!imu_ready[id])
            {
                continue;
            }

            if (amphix_icm45686_update(id) < 0)
            {
                LOG_ERR("%s read failed", amphix_icm45686_name(id));
                continue;
            }

#if IS_ENABLED(CONFIG_AMPHIX_AHRS)
            if (ahrs_ready[id])
            {
                icm45686_update_ahrs(id);
            }
#endif
        }
    }
}

int amphix_icm45686_thread_init(void)
{
    if (icm45686_thread_initialized)
    {
        LOG_WRN("IMU thread already initialised");
        return -EALREADY;
    }

    k_thread_create(&icm45686_thread_data, icm45686_thread_stack, K_THREAD_STACK_SIZEOF(icm45686_thread_stack),
                    icm45686_thread_entry, NULL, NULL, NULL, ICM45686_THREAD_PRIO, 0, K_FOREVER);
    k_thread_name_set(&icm45686_thread_data, "icm45686_thread");
    icm45686_thread_initialized = true;
    LOG_INF("IMU thread initialised (suspended), prio %d", k_thread_priority_get(&icm45686_thread_data));
    return 0;
}

int amphix_icm45686_thread_start(void)
{
    if (!icm45686_thread_initialized)
    {
        LOG_ERR("IMU thread not initialised");
        return -EINVAL;
    }

    if (icm45686_thread_started)
    {
        LOG_WRN("IMU thread already started");
        return -EALREADY;
    }

    icm45686_thread_started = true;
    LOG_INF("IMU thread started");
    k_thread_start(&icm45686_thread_data);
    return 0;
}

int amphix_ahrs_thread_init(void)
{
    return amphix_icm45686_thread_init();
}

int amphix_ahrs_thread_start(void)
{
    return amphix_icm45686_thread_start();
}
