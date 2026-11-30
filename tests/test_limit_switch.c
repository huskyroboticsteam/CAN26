
#include <assert.h>
#include <stdio.h>

#include "CANDevices.h"
#include "Packets/DecodeMotor.h"
#include "Packets/DecodeUniversal.h"

int main(void) {

    CANDevice_t hand = {
        .deviceUUID = CAN_UUID_HAND
    };

    CANDevice_t jetson = {
        .deviceUUID = CAN_UUID_JETSON
    };

    // Construct a limit-switch activation alert.
    CANPacket_t alert =
        CANMotorPacket_LimitSwitchAlert(
            hand,
            jetson,
            0,       // Switch/motor ID
            true     // Switch activated
        );

    // Verify the alert.
    assert(alert.command ==
           CAN_COMMAND_ID__LIMIT_SWITCH_ALERT);

    assert(alert.contentsLength == 2);

    // Decode the alert.
    CANMotorPacket_LimitSwitchAlert_Decoded_t decoded =
        CANMotorPacket_LimitSwitchAlert_Decode(&alert);

    assert(decoded.motorID == 0);
    assert(decoded.switchStatus == true);

    printf("PASS: Limit-switch alert\n");

    // Construct a generic acknowledgment.
    CANPacket_t ack =
        CANUniversalPacket_Acknowledge(
            jetson,
            hand,
            false,
            CAN_COMMAND_ID__LIMIT_SWITCH_ALERT
        );

    // Decode the acknowledgment.
    CANUniversalPacket_Acknowledge_Decoded_t decodedAck =
        CANUniversalPacket_Acknowledge_Decode(&ack);

    assert(decodedAck.failure == false);
    assert(decodedAck.commandID ==
           CAN_COMMAND_ID__LIMIT_SWITCH_ALERT);

    assert(decodedAck.sender.deviceUUID ==
           CAN_UUID_JETSON);

    assert(decodedAck.receiver.deviceUUID ==
           CAN_UUID_HAND);

    printf("PASS: Generic acknowledgment packet\n");

    return 0;
}