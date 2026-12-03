#pragma once

/**
 * This file contains helper functions to decode packets from the motor domain
 */

#include "Motor.h"

// General

typedef struct {
    CANDevice_t sender;
    CANDevice_t receiver;
    uint8_t motorID;
    bool switchStatus;
} CANMotorPacket_LimitSwitchAlert_Decoded_t;

/**
 * Decodes a limit switch packet into the sender, motor id, and status of the switch
 */
inline static CANMotorPacket_LimitSwitchAlert_Decoded_t
CANMotorPacket_LimitSwitchAlert_Decode(const CANPacket_t *packet) {
    return (CANMotorPacket_LimitSwitchAlert_Decoded_t){
        .sender = (CANDevice_t){.deviceUUID = packet->senderUUID},
        .receiver = packet->device,
        .motorID = packet->contents[0],
        .switchStatus = (bool)packet->contents[1]
    };
}

// Stepper

typedef struct {
    CANDevice_t sender;
    CANDevice_t receiver;
    float numRevolutions;
} CANMotorPacket_Stepper_DriveRevolutions_Decoded_t;

/**
 * Decodes a drive revolutions packet into the sender and number of revolutions
 */
inline static CANMotorPacket_Stepper_DriveRevolutions_Decoded_t
CANMotorPacket_Stepper_DriveRevolutions_Decode(const CANPacket_t *packet) {
    float numRevolutions = CANLoadFloat32(packet->contents + 0);
    return (CANMotorPacket_Stepper_DriveRevolutions_Decoded_t){
        .sender = (CANDevice_t){.deviceUUID = packet->senderUUID},
        .receiver = packet->device,
        .numRevolutions = numRevolutions
    };
}

// BLDC (ODrive)

typedef struct {
    CANDevice_t sender;
    CANDevice_t receiver;
    float position;
} CANMotorPacket_BLDC_SetInputPosition_Decoded_t;

/**
 * Decodes a set input position packet into the sender, position, and feed forward velocity
 */
inline static CANMotorPacket_BLDC_SetInputPosition_Decoded_t
CANMotorPacket_BLDC_SetInputPosition_Decode(const CANPacket_t *packet) {
    float position = CANLoadFloat32(packet->contents + 0);
    return (CANMotorPacket_BLDC_SetInputPosition_Decoded_t){
        .sender = (CANDevice_t){.deviceUUID = packet->senderUUID},
        .receiver = packet->device,
        .position = position,
    };
}

typedef struct {
    CANDevice_t sender;
    CANDevice_t receiver;
    float velocity;
} CANMotorPacket_BLDC_SetInputVelocity_Decoded_t;

/**
 * Decodes a set input velocity packet into the sender, velocity, and feed forward torque
 */
inline static CANMotorPacket_BLDC_SetInputVelocity_Decoded_t
CANMotorPacket_BLDC_SetInputVelocity_Decode(const CANPacket_t *packet) {
    float velocity = CANLoadFloat32(packet->contents + 0);
    return (CANMotorPacket_BLDC_SetInputVelocity_Decoded_t){
        .sender = (CANDevice_t){.deviceUUID = packet->senderUUID},
        .receiver = packet->device,
        .velocity = velocity,
    };
}

typedef struct {
    CANDevice_t sender;
    CANDevice_t receiver;
} CANMotorPacket_BLDC_SetIdle_Decoded_t;

/**
 * Decodes a set idle packet into sender and receiver
 */
inline static CANMotorPacket_BLDC_SetIdle_Decoded_t
CANMotorPacket_BLDC_SetIdle_Decode(const CANPacket_t *packet) {
    return (CANMotorPacket_BLDC_SetIdle_Decoded_t){
        .sender = (CANDevice_t){.deviceUUID = packet->senderUUID},
        .receiver = packet->device
    };
}

typedef struct {
    CANDevice_t sender;
    CANDevice_t receiver;
    uint16_t configID;
    CANFloatInt_t value;
} CANMotorPacket_BLDC_ConfigWrite_Decoded_t;

/**
 * Decodes a direct write packet into the sender, endpointID, and value to write
 */
inline static CANMotorPacket_BLDC_ConfigWrite_Decoded_t
CANMotorPacket_BLDC_ConfigWrite_Decode(const CANPacket_t *packet) {
    uint16_t configID = CANLoadUInt16(packet->contents + 0);
    uint32_t value    = CANLoadUInt32(packet->contents + 2);
    return (CANMotorPacket_BLDC_ConfigWrite_Decoded_t){
        .sender = (CANDevice_t){.deviceUUID = packet->senderUUID},
        .receiver = packet->device,
        .configID = configID,
        .value = (CANFloatInt_t){.i = value}
    };
}

typedef struct {
    CANDevice_t sender;
    CANDevice_t receiver;
    uint16_t configID;
} CANMotorPacket_BLDC_ConfigRead_Decoded_t;

/**
 * Decodes a direct read packet into the sender and endpointID
 * Note that this is the request to read, not the response
 */
inline static CANMotorPacket_BLDC_ConfigRead_Decoded_t
CANMotorPacket_BLDC_ConfigRead_Decode(const CANPacket_t *packet) {
    uint16_t configID = CANLoadUInt16(packet->contents + 0);
    return (CANMotorPacket_BLDC_ConfigRead_Decoded_t){
        .sender = (CANDevice_t){.deviceUUID = packet->senderUUID},
        .receiver = packet->device,
        .configID = configID
    };
}

typedef struct {
    CANDevice_t sender;
    CANDevice_t receiver;
    uint16_t configID;
    CANFloatInt_t value;
} CANMotorPacket_BLDC_ConfigReadResult_Decoded_t;

/**
 * Decodes a direct read result packet into the sender, endpointID, and value
 * This is the response to the direct read packet
 */
inline static CANMotorPacket_BLDC_ConfigReadResult_Decoded_t
CANMotorPacket_BLDC_ConfigReadResult_Decode(const CANPacket_t *packet) {
    uint16_t configID = CANLoadUInt16(packet->contents + 0);
    uint32_t value    = CANLoadUInt32(packet->contents + 2);
    return (CANMotorPacket_BLDC_ConfigReadResult_Decoded_t){
        .sender = (CANDevice_t){.deviceUUID = packet->senderUUID},
        .receiver = packet->device,
        .configID = configID,
        .value = (CANFloatInt_t){.i = value}
    };
}

// ODrive specific packets

typedef struct {
    CANDevice_t sender;
    CANDevice_t receiver;
    uint8_t controlMode;
    uint8_t inputMode;
} CANMotorPacket_BLDC_SetInputMode_ODrive_Decoded_t;

/**
 * Decodes an input mode packet into the sender, control mode, and input mode
 */
inline static CANMotorPacket_BLDC_SetInputMode_ODrive_Decoded_t
CANMotorPacket_BLDC_SetInputMode_ODrive_Decode(const CANPacket_t *packet) {
    return (CANMotorPacket_BLDC_SetInputMode_ODrive_Decoded_t){
        .sender = (CANDevice_t){.deviceUUID = packet->senderUUID},
        .receiver = packet->device,
        .controlMode = packet->contents[0],
        .inputMode = packet->contents[1]
    };
}

typedef struct {
    CANDevice_t sender;
    CANDevice_t receiver;
    uint8_t encoderID;
} CANMotorPacket_BLDC_GetEncoderEstimates_ODrive_Decoded_t;

/**
 * Decodes an encoder value request packet into the sender and encoderID
 * Note that this the request to read the encoder estimates, not the response
 */
inline static CANMotorPacket_BLDC_GetEncoderEstimates_ODrive_Decoded_t
CANMotorPacket_BLDC_GetEncoderEstimates_ODrive_Decode(const CANPacket_t *packet) {
    return (CANMotorPacket_BLDC_GetEncoderEstimates_ODrive_Decoded_t){
        .sender = (CANDevice_t){.deviceUUID = packet->senderUUID},
        .receiver = packet->device,
        .encoderID = packet->contents[0]
    };
}

typedef struct {
    CANDevice_t sender;
    CANDevice_t receiver;
    float position;
    float velocity;
} CANMotorPacket_BLDC_EncoderEstimates_ODrive_Decoded_t;

/**
 * Decodes an encoder estimates packet into the sender, position, and velocity
 * These are the encoder estimates from the encoder
 */
inline static CANMotorPacket_BLDC_EncoderEstimates_ODrive_Decoded_t
CANMotorPacket_BLDC_EncoderEstimates_ODrive_Decode(const CANPacket_t *packet) {
    float position = CANLoadBFloat24(packet->contents + 0);
    float velocity = CANLoadBFloat24(packet->contents + 3);
    return (CANMotorPacket_BLDC_EncoderEstimates_ODrive_Decoded_t){
        .sender = (CANDevice_t){.deviceUUID = packet->senderUUID},
        .receiver = packet->device,
        .position = position,
        .velocity = velocity
    };
}

typedef struct {
    CANDevice_t sender;
    CANDevice_t receiver;
    uint32_t axisState;
} CANMotorPacket_BLDC_SetAxisState_ODrive_Decoded_t;

/**
 * Decodes a set axis state packet into the sender, receiver, and axis state
 */
inline static CANMotorPacket_BLDC_SetAxisState_ODrive_Decoded_t
CANMotorPacket_BLDC_SetAxisState_ODrive_Decode(const CANPacket_t *packet) {
    uint32_t axisState = CANLoadUInt32(packet->contents);
    return (CANMotorPacket_BLDC_SetAxisState_ODrive_Decoded_t){
        .sender = (CANDevice_t){.deviceUUID = packet->senderUUID},
        .receiver = packet->device,
        .axisState = axisState
    };
}

// Encoders

// See Motor.h for the definitions of these encoder types

typedef struct {
    CANDevice_t sender;
    CANDevice_t receiver;
    uint8_t encoderID;
    bool spam_enable;
    CANEncoderTypeBitfield_t requested_types;
} CANMotorPacket_ReadEncoderValue_Decoded_t;

/**
 * Decodes a read encoder packet into the sender, receiver, encoder id, spam state, and requested types
 * Note that this is the request to read, not the response
 */
inline static CANMotorPacket_ReadEncoderValue_Decoded_t
CANMotorPacket_ReadEncoderValue_Decode(const CANPacket_t *packet) {
    CANEncoderTypeBitfield_t types;
    uint8_t types_u8 = packet->contents[1] & 0xF;
    memcpy(&types, &types_u8, sizeof(CANEncoderTypeBitfield_t));
    bool spam = packet->contents[1] & 0x10;
    return (CANMotorPacket_ReadEncoderValue_Decoded_t){
        .sender = (CANDevice_t){.deviceUUID = packet->senderUUID},
        .receiver = packet->device,
        .encoderID = packet->contents[0],
        .spam_enable = spam,
        .requested_types = types
    };
}

typedef struct {
    CANDevice_t sender;
    CANDevice_t receiver;
    uint8_t encoderID;
    CANEncoderValue_t value;
} CANMotorPacket_EncoderValue_Decoded_t;

/**
 * Decodes an encoder value packet into the sender, receiver, encoderId, and encoder value
 * The encoder value is a tagged union that can be either a raw value, absolute pos, relative pos, or velocity
 * These values originate from some physical encoder attached to a motor
 */
inline static CANMotorPacket_EncoderValue_Decoded_t
CANMotorPacket_EncoderValue_Decode(const CANPacket_t *packet) {
    CANEncoderValue_t result_val;
    result_val.type = packet->contents[1];
    result_val.raw = CANLoadUInt32(packet->contents + 2);
    return (CANMotorPacket_EncoderValue_Decoded_t){
        .sender = (CANDevice_t){.deviceUUID = packet->senderUUID},
        .receiver = packet->device,
        .encoderID = packet->contents[0],
        .value = result_val
    };
}
