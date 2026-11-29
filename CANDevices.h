#pragma once

#define CAN_UUID_BROADCAST             ((CANDeviceUUID_t)0x00)
#define CAN_UUID_JETSON                ((CANDeviceUUID_t)0x01)

// BLDCs
#define CAN_UUID_BLDC_DRIVE_BACK_LEFT    ((CANDeviceUUID_t)0x30)
#define CAN_UUID_BLDC_SWERVE_BACK_LEFT   ((CANDeviceUUID_t)0x31)
#define CAN_UUID_BLDC_DRIVE_FRONT_LEFT   ((CANDeviceUUID_t)0x32)
#define CAN_UUID_BLDC_SWERVE_FRONT_LEFT  ((CANDeviceUUID_t)0x33)
#define CAN_UUID_BLDC_DRIVE_BACK_RIGHT   ((CANDeviceUUID_t)0x34)
#define CAN_UUID_BLDC_SWERVE_BACK_RIGHT  ((CANDeviceUUID_t)0x35)
#define CAN_UUID_BLDC_DRIVE_FRONT_RIGHT  ((CANDeviceUUID_t)0x36)
#define CAN_UUID_BLDC_SWERVE_FRONT_RIGHT ((CANDeviceUUID_t)0x37)


#define CAN_UUID_BLDC_BASE             ((CANDeviceUUID_t)0x38)
#define CAN_UUID_BLDC_SHOULDER         ((CANDeviceUUID_t)0x39)
#define CAN_UUID_BLDC_ELBOW            ((CANDeviceUUID_t)0x3A)

#define CAN_UUID_BLDC_FOREARM          ((CANDeviceUUID_t)0x3B)
#define CAN_UUID_BLDC_WRIST_LEFT       ((CANDeviceUUID_t)0x3C)
#define CAN_UUID_BLDC_WRIST_RIGHT      ((CANDeviceUUID_t)0x3D)

// MISC
#define CAN_UUID_TELEMETRY             ((CANDeviceUUID_t)0x50)
#define CAN_UUID_HAND                  ((CANDeviceUUID_t)0x60)

#define CAN_UUID_DEBUG1                ((CANDeviceUUID_t)0x70)
#define CAN_UUID_DEBUG2                ((CANDeviceUUID_t)0x71)
