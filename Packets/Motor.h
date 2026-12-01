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
        .command = CAN_COMMAND_ID__LIMIT_SWITCH_ALERT,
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
// All packets currently correspond to Odrive functions

#define BLDC_VOLTAGE_CONTROL  0x00
#define BLDC_TORQUE_CONTROL   0x01
#define BLDC_VELOCITY_CONTROL 0x02
#define BLDC_POSITION_CONTROL 0x03

#define BLDC_INACTIVE_INPUT     0x00
#define BLDC_PASSTHROUGH_INPUT  0x01
#define BLDC_VEL_RAMP_INPUT     0x02
#define BLDC_POS_FILTER_INPUT   0x03
#define BLDC_MIX_CHANNELS_INPUT 0x04
#define BLDC_TRAP_TRAJ_INPUT    0x05
#define BLDC_TORQUE_RAMP_INPUT  0x06
#define BLDC_MIRROR_INPUT       0x07
#define BLDC_TUNING_INPUT       0x08

/**
 * Constructs a packet to set the input mode of the motor
 * controlMode should be one of the BLDC_x_CONTROL macros
 * inputMode should be one of the BLDC_x_INPUT macros
 */
inline static CANPacket_t CANMotorPacket_BLDC_SetInputMode(CANDevice_t sender, CANDevice_t device, uint8_t controlMode, uint8_t inputMode) {
    return (CANPacket_t){
        .device = device,
        .contentsLength = 2,
        .command = CAN_COMMAND_ID__BLDC_INPUT_MODE,
        .senderUUID = ((CANDeviceUUID_t)sender.deviceUUID),
        .contents = {controlMode, inputMode}
    };
}

/**
 * Constructs a packet that sets the destination position and feed forward velocity of the bldc motor
 * The motor should be placed into the BLDC_POSITION_CONTROL mode before this packet is sent
 * position is in units of rev, feedForwardVelocity is in units of rev/s
 * 
 * Feed forward velocity is actually in multiples of 0.001 rev/s, values are clipped into range
 */
inline static CANPacket_t CANMotorPacket_BLDC_SetInputPosition(CANDevice_t sender, CANDevice_t device, float position, float feedForwardVelocity) {
    uint16_t feedForwardVelocityInt;
    // (the != acts as a NaN check here)
    if (feedForwardVelocity != feedForwardVelocity || feedForwardVelocity < 0) {
        feedForwardVelocityInt = 0;
    } else if (feedForwardVelocity >= 65536.0 * 0.001) {
        feedForwardVelocityInt = 65535;
    } else {
        feedForwardVelocityInt = (uint16_t)(feedForwardVelocity / 0.001);
    }
    CANPacket_t result = {
        .device = device,
        .contentsLength = 6,
        .command = CAN_COMMAND_ID__BLDC_INPUT_POSITION,
        .senderUUID = ((CANDeviceUUID_t)sender.deviceUUID)
    };
    CANStoreFloat32(result.contents + 0, position);
    CANStoreInt16  (result.contents + 4, feedForwardVelocityInt);
    return result;
}

/**
 * Constructs a packet that sets the destination velocity and feed forward torque of the bldc motor
 * The motor should be placed into the BLDC_VELOCITY_CONTROL mode before this packet is sent
 * velocity in units of rev/s, feedForwardTorque is in units of Nm
 */
inline static CANPacket_t CANMotorPacket_BLDC_SetInputVelocity(CANDevice_t sender, CANDevice_t device, float velocity, float feedForwardTorque) {
    CANPacket_t result = {
        .device = device,
        .contentsLength = 6,
        .command = CAN_COMMAND_ID__BLDC_INPUT_VELOCITY,
        .senderUUID = ((CANDeviceUUID_t)sender.deviceUUID)
    };
    CANStoreFloat32(result.contents + 0, velocity);
    CANStoreFloat16(result.contents + 4, feedForwardTorque);
    return result;
}

/**
 * Constructs a packet to directly write to ODrive registers, setting the endpointID to the given value
 */
inline static CANPacket_t CANMotorPacket_BLDC_DirectWrite(CANDevice_t sender, CANDevice_t device, uint16_t endpointID, uint32_t value) {
    CANPacket_t result = {
        .device = device,
        .contentsLength = 6,
        .command = CAN_COMMAND_ID__BLDC_DIRECT_WRITE,
        .senderUUID = ((CANDeviceUUID_t)sender.deviceUUID)
    };
    CANStoreUInt16(result.contents + 0, endpointID);
    CANStoreUInt32(result.contents + 2, value);
    return result;
}

/**
 * Constructs a packet to request to directly read from ODrive registers (to read the endpointID register)
 *
 * Implies a reponse in the form of CANMotorPacket_BLDC_DirectReadResult
 */
inline static CANPacket_t CANMotorPacket_BLDC_DirectRead(CANDevice_t sender, CANDevice_t device, uint16_t endpointID) {
    CANPacket_t result = {
        .device = device,
        .contentsLength = 2,
        .command = CAN_ACK(CAN_COMMAND_ID__BLDC_DIRECT_READ),
        .senderUUID = ((CANDeviceUUID_t)sender.deviceUUID)
    };
    CANStoreUInt16(result.contents + 0, endpointID);
    return result;
}

/**
 * Constructs a packet intended as a response to a CANMotorPacket_BLDC_DirectRead
 * Contains the value of the ODrive register that the read was requested from, as well as the endpoint it was requested from
 * The endpoint is sent to ensure ordering in case multiple requests were sent that got reordered for some reason
 */
inline static CANPacket_t CANMotorPacket_BLDC_DirectReadResult(CANDevice_t sender, CANDevice_t device, uint16_t endpointID, uint32_t value) {
    CANPacket_t result = {
        .device = device,
        .contentsLength = 6,
        .command = CAN_COMMAND_ID__BLDC_DIRECT_READ_RESULT,
        .senderUUID = ((CANDeviceUUID_t)sender.deviceUUID)
    };
    CANStoreUInt16(result.contents + 0, endpointID);
    CANStoreUInt32(result.contents + 2, value);
    return result;
}

/**
 * Which measurments to stream. Packs into one byte, bit 0 first.
 * raw
 * abs_pos: absolute angle
 * rel_pos: quadrature ticks or hall counts
 * velocity: velocity of the sensor this board is using
*/
typedef struct {
    uint8_t raw;
    uint8_t abs_pos;
    uint8_t rel_pos;
    uint8_t velocity;
} BLDC_EncoderSelect_t;

inline static uint8_t BLDC_EncoderSelect_Pack(BLDC_EncoderSelect_t select) {
    return (uint8_t)(
        ((select.raw ? 1u : 0u) << 0) |
        ((select.abs_pos? 1u : 0u) << 1) |
        ((select.rel_pos? 1u : 0u) << 2) |
        ((select.velocity ? 1u : 0u) << 3));
}

/**
 * Turns streaming on or off for the selected measurements.
 * state nonzero: firmware sends EncoderEstimates for each set field.
 * state zero: firmware stops those fields. Cleared fields are left as they were.
 */
inline static CANPacket_t CANMotorPacket_BLDC_GetEncoderEstimates(CANDevice_t sender, CANDevice_t device, BLDC_EncoderSelect_t encoderID, bool state) {
    return (CANPacket_t) {
        .device = device,
        .contentsLength = 2,
        .command = CAN_COMMAND_ID__BLDC_ENCODER_ESTIMATE_GET,
        .senderUUID = ((CANDeviceUUID_t)sender.deviceUUID),
        .contents = {BLDC_EncoderSelect_Pack(encoderID), (uint8_t)(state ? 1 : 0)}
    };
}

// /**
//  * Constructs a packet to request encoder estimates from the device
//  * encoderID is the encoder to read from
//  *
//  * Implies a response in the form of CANMotorPacket_BLDC_EncoderEstimates
//  */
// inline static CANPacket_t CANMotorPacket_BLDC_GetEncoderEstimates(CANDevice_t sender, CANDevice_t device, uint8_t encoderID) {
//     return (CANPacket_t){
//         .device = device,
//         .contentsLength = 1,
//         .command = CAN_ACK(CAN_COMMAND_ID__BLDC_ENCODER_ESTIMATE_GET),
//         .senderUUID = ((CANDeviceUUID_t)sender.deviceUUID),
//         .contents = {encoderID}
//     };
// }

SMALL_ENUM {
    BLDC_ENCODER_ID_RAW = 0,
    BLDC_ENCODER_ID_ABS_POS = 1,
    BLDC_ENCODER_ID_REL_POS = 2,
    BLDC_ENCODER_ID_VELOCITY = 3
} BLDC_EncoderID_t;

/**
 * One measurement. Read the member that matches encoderID.
 * abs_pos is revolutions. rel_pos is ticks. velocity is rev/s.
 */
typedef union {
    uint32_t raw;
    float abs_pos;
    int32_t rel_pos;
    float velocity;
    uint32_t bits;
} BLDC_EncoderEstimateData_t;

/**
 * One encoder measurement. encoderID is a BLDC_EncoderID_t.
 * Firmware sends one of these per enabled field while streaming is on.
 */
inline static CANPacket_t CANMotorPacket_BLDC_EncoderEstimates(CANDevice_t sender, CANDevice_t device, uint8_t encoderID, BLDC_EncoderEstimateData_t data) {
    CANPacket_t result = {
        .device = device,
        .contentsLength = 5,
        .command = CAN_COMMAND_ID__BLDC_ENCODER_ESTIMATE,
        .senderUUID = ((CANDeviceUUID_t)sender.deviceUUID)
    };
    result.contents[0] = encoderID;
    CANStoreUInt32(result.contents + 1, data.bits);
    return result;
}

// /**
//  * Constructs a packet containing encoder estimates from a given encoder
//  * Sent as a response to CANMotorPacket_BLDC_GetEncoderEstimates
//  *
//  * position should be in units of rev
//  * velocity should be in units of rev/s
//  */
// inline static CANPacket_t CANMotorPacket_BLDC_EncoderEstimates(CANDevice_t sender, CANDevice_t device, float position, float velocity) {
//     CANPacket_t result = {
//         .device = device,
//         .contentsLength = 6,
//         .command = CAN_COMMAND_ID__BLDC_ENCODER_ESTIMATE,
//         .senderUUID = ((CANDeviceUUID_t)sender.deviceUUID)
//     };
//     CANStoreBFloat24(result.contents + 0, position);
//     CANStoreBFloat24(result.contents + 3, velocity);
//     return result;
// }

#define BLDC_AXIS_UNDEFINED                         0
#define BLDC_AXIS_IDLE                              1
#define BLDC_AXIS_STARTUP_SEQUENCE                  2
#define BLDC_AXIS_FULL_CALIBRATION_SEQUENCE         3
#define BLDC_AXIS_MOTOR_CALIBRATION                 4
#define BLDC_AXIS_ENCODER_INDEX_SEARCH              5
#define BLDC_AXIS_ENCODER_OFFSET_CALIBRATION        6
#define BLDC_AXIS_CLOSED_LOOP_CONTROL               8
#define BLDC_AXIS_LOCKIN_SPIN                       9
#define BLDC_AXIS_ENCODER_DIR_FIND                  10
#define BLDC_AXIS_HOMING                            11
#define BLDC_AXIS_ENCODER_HALL_POLARITY_CALIBRATION 12
#define BLDC_AXIS_ENCODER_HALL_PHASE_CALIBRATION    13
#define BLDC_AXIS_ANTICOGGING_CALIBRATION           14
#define BLDC_AXIS_HARMONIC_CALIBRATION              15

/**
 * Constructs a packet to set the axis state of an ODrive bldc
 * axisState should be one of the BLDC_AXIS_ macros
 */
inline static CANPacket_t CANMotorPacket_BLDC_SetAxisState(CANDevice_t sender, CANDevice_t device, uint32_t axisState) {
    CANPacket_t result = {
        .device = device,
        .contentsLength = 4,
        .command = CAN_COMMAND_ID__BLDC_AXIS_STATE,
        .senderUUID = ((CANDeviceUUID_t)sender.deviceUUID)
    };
    CANStoreUInt32(result.contents, axisState);
    return result;
}
