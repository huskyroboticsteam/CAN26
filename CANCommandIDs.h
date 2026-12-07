#pragma once

// Universal packets
#define CAN_COMMAND_ID__E_STOP                              ((CANCommand_t)0x00)
#define CAN_COMMAND_ID__ACKNOWLEDGE                         ((CANCommand_t)0x01)
#define CAN_COMMAND_ID__HEARTBEAT                           ((CANCommand_t)0x02)
#define CAN_COMMAND_ID__VERSION_GET                         ((CANCommand_t)0x03)
#define CAN_COMMAND_ID__VERSION                             ((CANCommand_t)0x04)

// Motor packets
#define CAN_COMMAND_ID__LIMIT_SWITCH_ALERT                  ((CANCommand_t)0x05)
#define CAN_COMMAND_ID__STEPPER_DRIVE_REVS                  ((CANCommand_t)0x06)
#define CAN_COMMAND_ID__BLDC_CONFIG_WRITE                   ((CANCommand_t)0x0a)
#define CAN_COMMAND_ID__BLDC_CONFIG_READ                    ((CANCommand_t)0x0b)
#define CAN_COMMAND_ID__BLDC_CONFIG_READ_RESULT             ((CANCommand_t)0x0c)
#define CAN_COMMAND_ID__BLDC_INPUT_POSITION                 ((CANCommand_t)0x08)
#define CAN_COMMAND_ID__BLDC_INPUT_VELOCITY                 ((CANCommand_t)0x09)
#define CAN_COMMAND_ID__BLDC_IDLE                           ((CANCommand_t)0x1b)
#define CAN_COMMAND_ID__ENCODER_VALUE_GET                   ((CANCommand_t)0x1c)
#define CAN_COMMAND_ID__ENCODER_VALUE                       ((CANCommand_t)0x2d)

// ODrive Packets (Motor packets) (To be deleted in the future)
#define CAN_COMMAND_ID__BLDC_INPUT_MODE_ODRIVE              ((CANCommand_t)0x07)
#define CAN_COMMAND_ID__BLDC_ENCODER_ESTIMATE_GET_ODRIVE    ((CANCommand_t)0x0d)
#define CAN_COMMAND_ID__BLDC_ENCODER_ESTIMATE_ODRIVE        ((CANCommand_t)0x0e)
#define CAN_COMMAND_ID__BLDC_AXIS_STATE_ODRIVE              ((CANCommand_t)0x11)

// Peripheral packets
#define CAN_COMMAND_ID__PWM_DUTY_CYCLE                      ((CANCommand_t)0x0f)
#define CAN_COMMAND_ID__ROVER_LED_COLOR                     ((CANCommand_t)0x10)
#define CAN_COMMAND_ID__LINEAR_ACTUATOR_CONTROL             ((CANCommand_t)0x12)
#define CAN_COMMAND_ID__SET_BRAKE_CONTROL                   ((CANCommand_t)0x13)
#define CAN_COMMAND_ID__SET_LED_RED                         ((CANCommand_t)0x14)
#define CAN_COMMAND_ID__SET_LED_BLUE                        ((CANCommand_t)0x15)
#define CAN_COMMAND_ID__SET_LED_GREEN_FLASH                 ((CANCommand_t)0x16)
#define CAN_COMMAND_ID__RESET                               ((CANCommand_t)0x17)
#define CAN_COMMAND_ID__SERVO_ANGLE                         ((CANCommand_t)0x18)

// Power packets
#define CAN_COMMAND_ID__POWER_STATUS                        ((CANCommand_t)0x19)
#define CAN_COMMAND_ID__POWER_STATUS_GET                    ((CANCommand_t)0x1a)

