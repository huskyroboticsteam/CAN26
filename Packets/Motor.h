#pragma once

/**
 * This file consists of helper functions for packet types from the Motor domain
 */

#include <stdbool.h>

#include "../CANPacket.h"
#include "../CANCommandIDs.h"

// General

/**
 * Constructs a packet to send an update from a limit switch to the given device
 * Limit switch alerts should be repeatedly sent at some interval of time
 */
inline static CANPacket_t CANMotorPacket_LimitSwitchAlert(CANDevice_t sender, CANDevice_t device, uint8_t motorId, bool switchStatus) {
    return (CANPacket_t){
        .device = device,
        .contentsLength = 2,
        .command = CAN_ACK(CAN_COMMAND_ID__LIMIT_SWITCH_ALERT),
        .senderUUID = ((CANDeviceUUID_t)sender.deviceUUID),
        .contents = {motorId, switchStatus}
    };
}

// DC Motors

// Stepper Motors

/**
 * Constructs a packet to tell a stepper motor to move a given number of revolutions from the current position
 * Positive number of revolutions should be clockwise, negative number should be counter-clockwise
 */
inline static CANPacket_t CANMotorPacket_Stepper_DriveRevolutions(CANDevice_t sender, CANDevice_t device, float numRevolutions) {
    CANPacket_t result = {
        .device = device,
        .contentsLength = 4,
        .command = CAN_COMMAND_ID__STEPPER_DRIVE_REVS,
        .senderUUID = ((CANDeviceUUID_t)sender.deviceUUID),
    };
    CANStoreFloat32(result.contents + 0, numRevolutions);
    return result;
}

// BLDC Motors

/**
 * Constructs a packet that sets the destination position of the bldc motor
 * Automatically places the motor into position control mode
 * position is in units of rev
 */
inline static CANPacket_t CANMotorPacket_BLDC_SetInputPosition(CANDevice_t sender, CANDevice_t device, float position) {
    CANPacket_t result = {
        .device = device,
        .contentsLength = 4,
        // 6 is here for backwards compatability with ODrive
        // should be lowered to 4 in the future
        .command = CAN_COMMAND_ID__BLDC_INPUT_POSITION,
        .senderUUID = ((CANDeviceUUID_t)sender.deviceUUID)
    };
    CANStoreFloat32(result.contents + 0, position);
    return result;
}

/**
 * Constructs a packet that sets the destination velocity and feed forward torque of the bldc motor
 * Automatically places the motor into velocity control mode
 * velocity in units of rev/s
 */
inline static CANPacket_t CANMotorPacket_BLDC_SetInputVelocity(CANDevice_t sender, CANDevice_t device, float velocity) {
    CANPacket_t result = {
        .device = device,
        // 6 is here for backwards compatability with ODrive
        // should be lowered to 4 in the future
        .contentsLength = 6,
        .command = CAN_COMMAND_ID__BLDC_INPUT_VELOCITY,
        .senderUUID = ((CANDeviceUUID_t)sender.deviceUUID)
    };
    CANStoreFloat32(result.contents + 0, velocity);
    return result;
}

/**
 * Constructs a packet to put the BLDC motor into the idle state
 * Not equivalent to setting the velocity to 0
 */
inline static CANPacket_t CANMotorPacket_BLDC_SetIdle(CANDevice_t sender, CANDevice_t device) {
    return (CANPacket_t){
        .device = device,
        .contentsLength = 0,
        .command = CAN_COMMAND_ID__BLDC_IDLE,
        .senderUUID = ((CANDeviceUUID_t)sender.deviceUUID)
    };
}

/**
 * Constructs a packet to write to config registers, setting the given option given by configID to value
 * The configID mapping depends on the board, see board specific documentation for details
 * Typically used for writing PID constants, motor parameters, control mode, etc.
 *
 * Corresponds to DirectWrite on ODrive
 */
inline static CANPacket_t CANMotorPacket_BLDC_ConfigWrite(CANDevice_t sender, CANDevice_t device, uint16_t configID, CANFloatInt_t value) {
    CANPacket_t result = {
        .device = device,
        .contentsLength = 6,
        .command = CAN_COMMAND_ID__BLDC_CONFIG_WRITE,
        .senderUUID = ((CANDeviceUUID_t)sender.deviceUUID)
    };
    CANStoreUInt16(result.contents + 0, configID);
    CANStoreUInt32(result.contents + 2, value.i);
}

/**
 * Constructs a packet to request to read a config option (given by configID)
 *
 * Implies a reponse in the form of CANMotorPacket_BLDC_ConfigReadResult
 */
inline static CANPacket_t CANMotorPacket_BLDC_ConfigRead(CANDevice_t sender, CANDevice_t device, uint16_t configID) {
    CANPacket_t result = {
        .device = device,
        .contentsLength = 2,
        .command = CAN_ACK(CAN_COMMAND_ID__BLDC_CONFIG_READ),
        .senderUUID = ((CANDeviceUUID_t)sender.deviceUUID)
    };
    CANStoreUInt16(result.contents + 0, configID);
    return result;
}

/**
 * Constructs a packet intended as a response to a CANMotorPacket_BLDC_DirectRead
 * Contains the value of the config option that the read was requested from, as well as which config it is
 * The configID is sent to ensure ordering in case multiple requests were sent back to back
 */
inline static CANPacket_t CANMotorPacket_BLDC_ConfigReadResult(CANDevice_t sender, CANDevice_t device, uint16_t configID, CANFloatInt_Tag_t type, CANFloatInt_t value) {
    CANPacket_t result = {
        .device = device,
        .contentsLength = 6,
        .command = CAN_COMMAND_ID__BLDC_CONFIG_READ_RESULT,
        .senderUUID = ((CANDeviceUUID_t)sender.deviceUUID)
    };
    CANStoreUInt16(result.contents + 0, configID);
    CANStoreUInt32(result.contents + 2, value.i);
    return result;
}

// Odrive backwards compatability packets
// Odrive motors also support SetInputVelocity, SetInputPosition, and Config packets

#define ODRIVE_BLDC_VOLTAGE_CONTROL  0x00
#define ODRIVE_BLDC_TORQUE_CONTROL   0x01
#define ODRIVE_BLDC_VELOCITY_CONTROL 0x02
#define ODRIVE_BLDC_POSITION_CONTROL 0x03

#define ODRIVE_BLDC_INACTIVE_INPUT     0x00
#define ODRIVE_BLDC_PASSTHROUGH_INPUT  0x01
#define ODRIVE_BLDC_VEL_RAMP_INPUT     0x02
#define ODRIVE_BLDC_POS_FILTER_INPUT   0x03
#define ODRIVE_BLDC_MIX_CHANNELS_INPUT 0x04
#define ODRIVE_BLDC_TRAP_TRAJ_INPUT    0x05
#define ODRIVE_BLDC_TORQUE_RAMP_INPUT  0x06
#define ODRIVE_BLDC_MIRROR_INPUT       0x07
#define ODRIVE_BLDC_TUNING_INPUT       0x08

/**
 * Constructs a packet to set the input mode of an ODrive motor
 * controlMode should be one of the BLDC_x_CONTROL macros
 * inputMode should be one of the BLDC_x_INPUT macros
 */
inline static CANPacket_t CANMotorPacket_BLDC_SetInputMode_ODrive(CANDevice_t sender, CANDevice_t device, uint8_t controlMode, uint8_t inputMode) {
    return (CANPacket_t){
        .device = device,
        .contentsLength = 2,
        .command = CAN_COMMAND_ID__BLDC_INPUT_MODE_ODRIVE,
        .senderUUID = ((CANDeviceUUID_t)sender.deviceUUID),
        .contents = {controlMode, inputMode}
    };
}

/**
 * Constructs a packet to request encoder estimates from the device
 * encoderID is the encoder to read from
 *
 * Implies a response in the form of CANMotorPacket_BLDC_EncoderEstimates
 */
inline static CANPacket_t CANMotorPacket_BLDC_GetEncoderEstimates_ODrive(CANDevice_t sender, CANDevice_t device, uint8_t encoderID) {
    return (CANPacket_t){
        .device = device,
        .contentsLength = 1,
        .command = CAN_ACK(CAN_COMMAND_ID__BLDC_ENCODER_ESTIMATE_GET_ODRIVE),
        .senderUUID = ((CANDeviceUUID_t)sender.deviceUUID),
        .contents = {encoderID}
    };
}

/**
 * Constructs a packet containing encoder estimates from a given encoder
 * Sent as a response to CANMotorPacket_BLDC_GetEncoderEstimates
 *
 * position should be in units of rev
 * velocity should be in units of rev/s
 */
inline static CANPacket_t CANMotorPacket_BLDC_EncoderEstimates_ODrive(CANDevice_t sender, CANDevice_t device, float position, float velocity) {
    CANPacket_t result = {
        .device = device,
        .contentsLength = 6,
        .command = CAN_COMMAND_ID__BLDC_ENCODER_ESTIMATE_ODRIVE,
        .senderUUID = ((CANDeviceUUID_t)sender.deviceUUID)
    };
    CANStoreBFloat24(result.contents + 0, position);
    CANStoreBFloat24(result.contents + 3, velocity);
    return result;
}

#define ODRIVE_BLDC_AXIS_UNDEFINED                         0
#define ODRIVE_BLDC_AXIS_IDLE                              1
#define ODRIVE_BLDC_AXIS_STARTUP_SEQUENCE                  2
#define ODRIVE_BLDC_AXIS_FULL_CALIBRATION_SEQUENCE         3
#define ODRIVE_BLDC_AXIS_MOTOR_CALIBRATION                 4
#define ODRIVE_BLDC_AXIS_ENCODER_INDEX_SEARCH              5
#define ODRIVE_BLDC_AXIS_ENCODER_OFFSET_CALIBRATION        6
#define ODRIVE_BLDC_AXIS_CLOSED_LOOP_CONTROL               8
#define ODRIVE_BLDC_AXIS_LOCKIN_SPIN                       9
#define ODRIVE_BLDC_AXIS_ENCODER_DIR_FIND                  10
#define ODRIVE_BLDC_AXIS_HOMING                            11
#define ODRIVE_BLDC_AXIS_ENCODER_HALL_POLARITY_CALIBRATION 12
#define ODRIVE_BLDC_AXIS_ENCODER_HALL_PHASE_CALIBRATION    13
#define ODRIVE_BLDC_AXIS_ANTICOGGING_CALIBRATION           14
#define ODRIVE_BLDC_AXIS_HARMONIC_CALIBRATION              15

/**
 * Constructs a packet to set the axis state of an ODrive bldc
 * axisState should be one of the BLDC_AXIS_ macros
 */
inline static CANPacket_t CANMotorPacket_BLDC_SetAxisState_ODrive(CANDevice_t sender, CANDevice_t device, uint32_t axisState) {
    CANPacket_t result = {
        .device = device,
        .contentsLength = 4,
        .command = CAN_COMMAND_ID__BLDC_AXIS_STATE_ODRIVE,
        .senderUUID = ((CANDeviceUUID_t)sender.deviceUUID)
    };
    CANStoreUInt32(result.contents, axisState);
    return result;
}

// Encoders

typedef struct {
    uint8_t raw : 1; // Available on all
    uint8_t abs_pos : 1; // Available on absolute encoders
    uint8_t rel_pos : 1; // Available on quadrature encoders, hall
    uint8_t velocity : 1; // Available on all
} CANEncoderTypeBitfield_t;

SMALL_ENUM {
} CANEncoderType_t;

// Tagged union of type and value
typedef struct {
    SMALL_ENUM {
        CAN_ENCODER_RAW,     // uint32
        CAN_ENCODER_ABS_POS, // float
        CAN_ENCODER_REL_POS, // float
        CAN_ENCODER_VELOCITY // float
    } type;
    union {
        uint32_t raw;
        float abs_pos;
        float rel_pos;
        float velocity;
    };
} CANEncoderValue_t;


/**
 * Constructs a packet to request to read the value of an encoder in the given formats
 * The response is a sequence of EncoderValue packets for each of the requested types
 *
 * If the device doesn't support a requested type, the corresponding return packet should be RAW
 * This allows software to reliably determine which packet types were unsupported, while still acknowledging
 * all of the packets
 *
 * The "spam" options determines whether spam mode is enabled for the given types
 * In spam mode, the values are continuously sent back at some interval, vs non-spam where it just returns one result
 *
 * Example usage:
 * CANEncoderTypeBitfield_t types = {.abs_pos = true, .velocity = true}; // we want both position and velocity
 * CANPacket packet = CANMotorPacket_ReadEncoderValue(self, dest, 0, false, type:);
 * This requests both the position and the velocity from the encoder
 */
inline static CANPacket_t CANMotorPacket_ReadEncoderValue(CANDevice_t sender, CANDevice_t device, uint8_t encoderID, bool spam, CANEncoderTypeBitfield_t types) {
    CANPacket_t result = {
        .device = device,
        .contentsLength = 2,
        .command = CAN_COMMAND_ID__ENCODER_VALUE_GET,
        .senderUUID = ((CANDeviceUUID_t)sender.deviceUUID),
        .contents = {encoderID}
    };
    uint8_t types_u8;
    memcpy(&types_u8, &types, sizeof(uint8_t));
    result.contents[1] = types_u8 & 0xF | spam << 4;
    return result;
}

/**
 * Constructs a packet in response to ReadEncoderValue
 *
 * If the device doesn't support the requested type, this packet should be a raw result
 * Note that one ReadEncoderValue might correspond to multiple EncoderValue
 * Also sent continuously in spam mode
 *
 * Example usage:
 *
 * CANEncoderValue_t value = {.type = CAN_ENCODER_VELOCITY, .velocity = vel};
 * CANPacket_t packet = CANMotorPacket_EncoderValue(self, dest, 0, value);
 */
inline static CANPacket_t CANMotorPacket_EncoderValue(CANDevice_t sender, CANDevice_t device, uint8_t encoderID, CANEncoderValue_t value) {
    CANPacket_t result = {
        .device = device,
        .contentsLength = 6,
        .command = CAN_COMMAND_ID__ENCODER_VALUE,
        .senderUUID = ((CANDeviceUUID_t)sender.deviceUUID),
        .contents = {encoderID, value.type}
    };
    CANStoreUInt32(result.contents + 2, value.raw);
    return result;
}
