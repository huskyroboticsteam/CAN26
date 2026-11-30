
#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "Packets/DecodeMotor.h"

int main(void) {

    CANDevice_t jetson = {
        .deviceUUID = 0x01
    };

    CANDevice_t drive = {
        .motorDomain = 1,
        .deviceUUID = 0x32
    };

    CANPacket_t packet =
        CANMotorPacket_BLDC_ConfigWrite(
            jetson,
            drive,
            2,       // Controller ID
            1,       // Config ID: proposed KP
            1.5f     // New Kp value
        );

    // Check the packet metadata.
    assert(packet.command ==
           CAN_COMMAND_ID__BLDC_CONFIG_WRITE);

    assert(packet.contentsLength == 6);
    assert(CANGetDlc(&packet) == 8);
    assert(packet.device.deviceUUID == 0x32);

    // Check all eight transmitted data bytes.
    const uint8_t expected[8] = {
        0x1B, 0x01, 0x02, 0x01,
        0x00, 0x00, 0xC0, 0x3F
    };

    assert(memcmp(
        CANGetDataConst(&packet),
        expected,
        sizeof(expected)
    ) == 0);

    // Decode the packet.
    CANMotorPacket_BLDC_ConfigWrite_Decoded_t decoded =
        CANMotorPacket_BLDC_ConfigWrite_Decode(&packet);

    // Check the recovered information.
    assert(decoded.sender.deviceUUID == 0x01);
    assert(decoded.receiver.deviceUUID == 0x32);
    assert(decoded.controllerID == 2);
    assert(decoded.configID == 1);
    assert(decoded.value == 1.5f);

    printf("PASS: PID configuration write packet\n");

    return 0;
}
