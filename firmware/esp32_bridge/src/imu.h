/**
 * @file imu.h
 * @brief LSM6DSV IMU on I2C (GPIO 6 SDA, GPIO 7 SCL): its own task reads one
 *        sample per cycle into g_bridge. A missing or failed IMU only clears
 *        IMU_OK in STATE; it never stops the bridge.
 */
#ifndef IMU_H
#define IMU_H

/**
 * Start the IMU task. Never fails the boot: if the IMU is absent the task
 * keeps retrying in the background, about once a second.
 */
void imu_start(void);

/**
 * Ask the IMU task for one sample. Called by the cycle task every cycle; it
 * only gives a task notification, so it never blocks.
 */
void imu_kick(void);

#endif /* IMU_H */
