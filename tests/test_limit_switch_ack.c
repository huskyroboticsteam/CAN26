
#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "CANDevices.h"
#include "Packets/DecodeMotor.h"

int main(void) {
    CANDevice_t hand = {
        .deviceUUID = CAN_UUID_HAND
    };

    CANDevice_t jetson = {
        .deviceUUID = CAN_UUID_JETSON
    };

    // Hand reports that switch 2 has activated.
    CANPacket_t alert =
        CANMotorPacket_LimitSwitchAlertRequestAck(
            hand, jetson, 2, true
        );

    assert(alert.command ==
           CAN_ACK(CAN_COMMAND_ID__LIMIT_SWITCH_ALERT));
    assert(alert.contentsLength == 2);
    assert(CANGetDlc(&alert) == 4);

    // The receiver extracts the original command.
    assert((alert.command & 0x7F) ==
           CAN_COMMAND_ID__LIMIT_SWITCH_ALERT);

    CANMotorPacket_LimitSwitchAlert_Decoded_t alertData =
        CANMotorPacket_LimitSwitchAlert_Decode(&alert);

    assert(alertData.motorID == 2);
    assert(alertData.switchStatus == true);

    printf("PASS: Alert requests acknowledgment\n");

    // Jetson acknowledges the reported switch state.
    CANPacket_t ack =
        CANMotorPacket_LimitSwitchAck(
            jetson,
            hand,
            alertData.motorID,
            alertData.switchStatus,
            false
        );

    const uint8_t expected[] = {
        0x1F, 0x01, 0x02, 0x01, 0x00
    };

    assert(CANGetDlc(&ack) == 5);
    assert(memcmp(
        CANGetDataConst(&ack),
        expected,
        sizeof(expected)
    ) == 0);

    assert(CANMotorPacket_LimitSwitchAck_IsValid(&ack));

    CANMotorPacket_LimitSwitchAck_Decoded_t decoded =
        CANMotorPacket_LimitSwitchAck_Decode(&ack);

    // Check sender, recipient, and alert identity.
    assert(decoded.sender.deviceUUID == CAN_UUID_JETSON);
    assert(decoded.receiver.deviceUUID == CAN_UUID_HAND);
    assert(decoded.motorID == alertData.motorID);
    assert(decoded.switchStatus == alertData.switchStatus);
    assert(decoded.failure == false);

    printf("PASS: Switch-specific ACK\n");

    // A release event has a different status.
    CANPacket_t releaseAck =
        CANMotorPacket_LimitSwitchAck(
            jetson, hand, 2, false, false
        );

    CANMotorPacket_LimitSwitchAck_Decoded_t releaseData =
        CANMotorPacket_LimitSwitchAck_Decode(&releaseAck);

    assert(releaseData.switchStatus == false);
    printf("PASS: Released-state ACK\n");

    // Another switch should not match switch 2.
    CANPacket_t otherAck =
        CANMotorPacket_LimitSwitchAck(
            jetson, hand, 1, true, false
        );

    CANMotorPacket_LimitSwitchAck_Decoded_t otherData =
        CANMotorPacket_LimitSwitchAck_Decode(&otherAck);

    assert(otherData.motorID != alertData.motorID);
    printf("PASS: Different switch distinguished\n");

    // Reject an incorrectly sized acknowledgment.
    CANPacket_t truncated = ack;
    truncated.contentsLength = 2;

    assert(!CANMotorPacket_LimitSwitchAck_IsValid(
        &truncated
    ));

    printf("PASS: Truncated ACK rejected\n");

    // Reject an invalid Boolean encoding.
    CANPacket_t invalid = ack;
    invalid.contents[1] = 2;

    assert(!CANMotorPacket_LimitSwitchAck_IsValid(
        &invalid
    ));

    printf("PASS: Invalid state rejected\n");

    return 0;
}
