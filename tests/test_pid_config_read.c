
#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "Packets/DecodeMotor.h"

int main(void) {
    CANDevice_t jetson = {.deviceUUID = 0x01};

    CANDevice_t drive = {
        .motorDomain = 1,
        .deviceUUID = 0x32
    };

    // 1. Jetson requests controller 2's Kp.
    CANPacket_t request =
        CANMotorPacket_BLDC_ConfigRead(
            jetson, drive, 2, 1
        );

    const uint8_t expectedRequest[] = {
        0x9C, 0x01, 0x02, 0x01
    };

    assert(CANGetDlc(&request) == 4);
    assert(memcmp(CANGetDataConst(&request),
                  expectedRequest, 4) == 0);

    // 2. Decode the request.
    CANMotorPacket_BLDC_ConfigRead_Decoded_t decoded =
        CANMotorPacket_BLDC_ConfigRead_Decode(&request);

    assert(decoded.controllerID == 2);
    assert(decoded.configID == 1);

    // 3. Simulate firmware returning Kp = 1.5.
    CANPacket_t response =
        CANMotorPacket_BLDC_ConfigValue(
            drive, jetson, 2, 1, 1.5f
        );

    const uint8_t expectedResponse[] = {
        0x1D, 0x32, 0x02, 0x01,
        0x00, 0x00, 0xC0, 0x3F
    };

    assert(CANGetDlc(&response) == 8);
    assert(memcmp(CANGetDataConst(&response),
                  expectedResponse, 8) == 0);

    // 4. Decode the returned value.
    CANMotorPacket_BLDC_ConfigValue_Decoded_t value =
        CANMotorPacket_BLDC_ConfigValue_Decode(
            &response
        );

    assert(value.sender.deviceUUID == 0x32);
    assert(value.receiver.deviceUUID == 0x01);
    assert(value.controllerID == 2);
    assert(value.configID == 1);
    assert(value.value == 1.5f);

    printf("PASS: PID configuration read/response\n");
    return 0;
}
