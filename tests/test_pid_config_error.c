
#include <assert.h>
#include <stdio.h>
#include "Packets/DecodeMotor.h"

int main(void) {
    CANDevice_t jetson = {.deviceUUID = 0x01};

    CANDevice_t drive = {
        .motorDomain = 1,
        .deviceUUID = 0x32
    };

    CANPacket_t packet =
        CANMotorPacket_BLDC_ConfigError(
            drive,
            jetson,
            9,
            1,
            CAN_BLDC_CONFIG_ERROR_INVALID_CONTROLLER
        );

    assert(packet.command ==
           CAN_COMMAND_ID__BLDC_CONFIG_ERROR);

    assert(packet.contentsLength == 3);
    assert(CANGetDlc(&packet) == 5);

    CANMotorPacket_BLDC_ConfigError_Decoded_t decoded =
        CANMotorPacket_BLDC_ConfigError_Decode(&packet);

    assert(decoded.sender.deviceUUID == 0x32);
    assert(decoded.receiver.deviceUUID == 0x01);
    assert(decoded.controllerID == 9);
    assert(decoded.configID == 1);
    assert(decoded.errorCode ==
           CAN_BLDC_CONFIG_ERROR_INVALID_CONTROLLER);

    printf("PASS: PID config error packet\n");
    return 0;
}
