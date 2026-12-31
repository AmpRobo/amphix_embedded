/*
 * SPDX-License-Identifier: Apache-2.0
 *
 * CAN protocol of the screw controller, see firmware/lib/can_protocol/CAN_PROTOCOL.md.
 *
 * Every function of the board is a module with a number. The frame ID is
 * (command << 8) | controller ID, always an extended (29 bit) ID:
 *
 *   host to controller:  command = 0x10 x module + n, n = 0 to 15
 *   controller to host:  command = 0x80 + 8 x module + n, n = 0 to 7 ("report")
 *
 * The host requests reports with CAN_CMD_POLL: byte m of the data belongs to module m,
 * its bit n requests report n. Every other command is answered with one
 * CAN_REPORT_ANSWER. The only report that is sent without a request is
 * CAN_REPORT_MOTOR_DETECT at the end of a detection. All values are big-endian.
 */

#ifndef AMPHIX_CAN_PROTOCOL_H_
#define AMPHIX_CAN_PROTOCOL_H_

#ifdef __cplusplus
extern "C" {
#endif

#define CAN_PROTOCOL_VERSION 1

/* Controller ID that addresses all controllers */
#define CAN_ID_ALL 255

/* Module numbers */
#define CAN_MODULE_SYSTEM 0
#define CAN_MODULE_MOTOR  1
#define CAN_MODULE_IMU    2
#define CAN_MODULE_IMU2   3
#define CAN_MODULE_ENV    4 /* Barometer and magnetometer */
#define CAN_MODULE_SERVO  5
#define CAN_MODULE_COUNT  8

#define CAN_CMD(module, n)    (0x10 * (module) + (n))
#define CAN_REPORT(module, n) (0x80 + 8 * (module) + (n))

/* System */
#define CAN_CMD_POLL        CAN_CMD(CAN_MODULE_SYSTEM, 0)
#define CAN_CMD_SET_BITRATE CAN_CMD(CAN_MODULE_SYSTEM, 8)
#define CAN_REPORT_INFO     CAN_REPORT(CAN_MODULE_SYSTEM, 0)
#define CAN_REPORT_ANSWER   CAN_REPORT(CAN_MODULE_SYSTEM, 1) /* Cannot be requested */

/* Result in CAN_REPORT_ANSWER */
#define CAN_RESULT_OK          0
#define CAN_RESULT_UNKNOWN     1 /* There is no such command */
#define CAN_RESULT_INVALID     2 /* Wrong length or value */
#define CAN_RESULT_NOT_READY   3 /* The motor controller, IMU or servo is not set up */
#define CAN_RESULT_NOT_ALLOWED 4 /* Motor control is disabled, or locked in the firmware */
#define CAN_RESULT_BUSY        5 /* Not possible at the moment */
#define CAN_RESULT_REPLACED    6 /* Not executed because of a later command */
#define CAN_RESULT_NO_REPLY    7 /* The servo does not reply */
#define CAN_RESULT_FAILED      8 /* Another error, see the console */

/* Motor */
#define CAN_CMD_MOTOR_ENABLE       CAN_CMD(CAN_MODULE_MOTOR, 0)
#define CAN_CMD_MOTOR_DUTY         CAN_CMD(CAN_MODULE_MOTOR, 1)
#define CAN_CMD_MOTOR_CURRENT      CAN_CMD(CAN_MODULE_MOTOR, 2)
#define CAN_CMD_MOTOR_BRAKE        CAN_CMD(CAN_MODULE_MOTOR, 3)
#define CAN_CMD_MOTOR_SPEED        CAN_CMD(CAN_MODULE_MOTOR, 4)
#define CAN_CMD_MOTOR_HANDBRAKE    CAN_CMD(CAN_MODULE_MOTOR, 5)
#define CAN_CMD_MOTOR_DETECT       CAN_CMD(CAN_MODULE_MOTOR, 8)
#define CAN_CMD_MOTOR_LIMITS       CAN_CMD(CAN_MODULE_MOTOR, 9)
#define CAN_CMD_MOTOR_INPUT_LIMITS CAN_CMD(CAN_MODULE_MOTOR, 10)
#define CAN_CMD_MOTOR_OPENLOOP     CAN_CMD(CAN_MODULE_MOTOR, 11)
#define CAN_CMD_MOTOR_BATTERY_CUT  CAN_CMD(CAN_MODULE_MOTOR, 12)
#define CAN_CMD_MOTOR_STORE        CAN_CMD(CAN_MODULE_MOTOR, 15)
#define CAN_REPORT_MOTOR_SPEED     CAN_REPORT(CAN_MODULE_MOTOR, 0)
#define CAN_REPORT_MOTOR_STATE     CAN_REPORT(CAN_MODULE_MOTOR, 1)
#define CAN_REPORT_MOTOR_HEALTH    CAN_REPORT(CAN_MODULE_MOTOR, 2)
#define CAN_REPORT_MOTOR_CHARGE    CAN_REPORT(CAN_MODULE_MOTOR, 3)
#define CAN_REPORT_MOTOR_ENERGY    CAN_REPORT(CAN_MODULE_MOTOR, 4)
#define CAN_REPORT_MOTOR_DETECT    CAN_REPORT(CAN_MODULE_MOTOR, 5)

/* Flags in CAN_REPORT_MOTOR_STATE */
#define CAN_MOTOR_READY   0x01 /* The motor controller has started */
#define CAN_MOTOR_ENABLED 0x02 /* See CAN_CMD_MOTOR_ENABLE */
#define CAN_MOTOR_RUNNING 0x04 /* The motor is driven */

/* State in CAN_REPORT_MOTOR_DETECT */
#define CAN_DETECT_NONE    0 /* Not started since the reset */
#define CAN_DETECT_RUNNING 1
#define CAN_DETECT_DONE    2

/* IMU, the commands and reports of CAN_MODULE_IMU2 have the same order */
#define CAN_CMD_IMU_RESET_ATTITUDE  CAN_CMD(CAN_MODULE_IMU, 0)
#define CAN_REPORT_IMU_ACCEL        CAN_REPORT(CAN_MODULE_IMU, 0)
#define CAN_REPORT_IMU_GYRO         CAN_REPORT(CAN_MODULE_IMU, 1)
#define CAN_REPORT_IMU_QUATERNION   CAN_REPORT(CAN_MODULE_IMU, 2)
#define CAN_REPORT_IMU_EULER        CAN_REPORT(CAN_MODULE_IMU, 3)
#define CAN_REPORT_IMU_TEMPERATURE  CAN_REPORT(CAN_MODULE_IMU, 4)
#define CAN_REPORT_IMU_LINEAR_ACCEL CAN_REPORT(CAN_MODULE_IMU, 5) /* Without gravity */

/* Environment */
#define CAN_REPORT_BARO CAN_REPORT(CAN_MODULE_ENV, 0)
#define CAN_REPORT_MAG  CAN_REPORT(CAN_MODULE_ENV, 1)

/* Servos 0 to 7. The first data byte of the commands is the servo number. */
#define CAN_CMD_SERVO_TORQUE    CAN_CMD(CAN_MODULE_SERVO, 0)
#define CAN_CMD_SERVO_POSITION  CAN_CMD(CAN_MODULE_SERVO, 1)
#define CAN_CMD_SERVO_INIT      CAN_CMD(CAN_MODULE_SERVO, 2)
#define CAN_CMD_SERVO_POSITIONS CAN_CMD(CAN_MODULE_SERVO, 3)
#define CAN_REPORT_SERVO(servo) CAN_REPORT(CAN_MODULE_SERVO, servo)

/* Servo number that addresses all servos */
#define CAN_SERVO_ALL 255

/* CAN_CMD_SERVO_POSITIONS moves this many servos, beginning with the one in the first byte */
#define CAN_SERVO_POSITIONS_COUNT 3
/* Position in CAN_CMD_SERVO_POSITIONS for a servo that is not moved */
#define CAN_SERVO_POSITION_NONE   0xFFFF

/* Flags in CAN_REPORT_SERVO */
#define CAN_SERVO_READY  0x01 /* The servo has been set up */
#define CAN_SERVO_TORQUE 0x02 /* The torque is on */
#define CAN_SERVO_FAILED 0x04 /* The last servo command was not executed */

/* Age of a value that has never been read, in the reports of the sensors and the servo */
#define CAN_AGE_NO_DATA 0xFFFF

/**
 * Start the CAN interface (zephyr,canbus) and all modules. Commands for a driver that has
 * not been started yet are answered with CAN_RESULT_NOT_READY, so this can be called
 * before the drivers start.
 *
 * Call it after amphix_storage_start(). It waits up to 5 s for the external flash, where
 * the ID and the bitrate are stored. If they cannot be read, the defaults are used.
 *
 * @return 0 on success, -EALREADY if already started, another negative errno if the CAN
 *         controller did not start.
 */
int amphix_can_protocol_init(void);

#ifdef __cplusplus
}
#endif

#endif /* AMPHIX_CAN_PROTOCOL_H_ */
