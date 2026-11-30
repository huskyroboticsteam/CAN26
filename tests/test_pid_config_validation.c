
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

    // TEST 1: Check the exact Write Config bytes.
    CANPacket_t write =
        CANMotorPacket_BLDC_ConfigWrite(
            jetson, drive, 2, 1, 1.5f
        );

    const uint8_t expected[8] = {
        0x1B, 0x01, 0x02, 0x01,
        0x00, 0x00, 0xC0, 0x3F
    };

    assert(CANMotorPacket_BLDC_ConfigWrite_IsValid(&write));
    fprintf(stderr, "Actual CAN ID: 0x%03X\n",
        CANGetPacketHeader(&write));
    assert(CANGetDlc(&write) == 8);
    assert(CANGetPacketHeader(&write) == 0x592);

    assert(memcmp(
        CANGetDataConst(&write),
        expected,
        sizeof(expected)
    ) == 0);

    printf("PASS: Exact write packet format\n");

    // TEST 2: Test multiple controllers and gains.
    const float values[] = {
        0.0f, 0.125f, 1.5f, -2.5f
    };

    int testCount = 0;

    for (uint8_t controller = 0; controller < 4; controller++) {
        for (uint8_t config = 1; config <= 3; config++) {
            for (int i = 0; i < 4; i++) {

                CANPacket_t packet =
                    CANMotorPacket_BLDC_ConfigWrite(
                        jetson,
                        drive,
                        controller,
                        config,
                        values[i]
                    );

                assert(CANMotorPacket_BLDC_ConfigWrite_IsValid(
                    &packet
                ));

                CANMotorPacket_BLDC_ConfigWrite_Decoded_t decoded =
                    CANMotorPacket_BLDC_ConfigWrite_Decode(
                        &packet
                    );

                assert(decoded.controllerID == controller);
                assert(decoded.configID == config);
                assert(decoded.value == values[i]);

                testCount++;
            }
        }
    }

    printf("PASS: %d write round-trip cases\n", testCount);

    // TEST 3: Verify Read Config.
    CANPacket_t read =
        CANMotorPacket_BLDC_ConfigRead(
            jetson, drive, 3, 2
        );

    assert(CANMotorPacket_BLDC_ConfigRead_IsValid(&read));
    assert(CANGetDlc(&read) == 4);

    CANMotorPacket_BLDC_ConfigRead_Decoded_t readDecoded =
        CANMotorPacket_BLDC_ConfigRead_Decode(&read);

    assert(readDecoded.controllerID == 3);
    assert(readDecoded.configID == 2);

    printf("PASS: Read Config\n");

    // TEST 4: Verify Config Value response.
    CANPacket_t response =
        CANMotorPacket_BLDC_ConfigValue(
            drive, jetson, 3, 2, 0.125f
        );

    assert(CANMotorPacket_BLDC_ConfigValue_IsValid(
        &response
    ));

    CANMotorPacket_BLDC_ConfigValue_Decoded_t valueDecoded =
        CANMotorPacket_BLDC_ConfigValue_Decode(
            &response
        );

    assert(valueDecoded.sender.deviceUUID == 0x32);
    assert(valueDecoded.receiver.deviceUUID == 0x01);
    assert(valueDecoded.controllerID == 3);
    assert(valueDecoded.configID == 2);
    assert(valueDecoded.value == 0.125f);

    printf("PASS: Config Value response\n");

    // TEST 5: Reject a truncated packet.
    CANPacket_t truncated = write;
    truncated.contentsLength = 2;

    assert(!CANMotorPacket_BLDC_ConfigWrite_IsValid(
        &truncated
    ));

    printf("PASS: Truncated packet rejected\n");

    // TEST 6: Reject an unexpected command.
    CANPacket_t wrongCommand = write;
    wrongCommand.command = CAN_COMMAND_ID__BLDC_CONFIG_VALUE;

    assert(!CANMotorPacket_BLDC_ConfigWrite_IsValid(
        &wrongCommand
    ));

    printf("PASS: Wrong command rejected\n");

    // TEST 7: Reject a null pointer.
    assert(!CANMotorPacket_BLDC_ConfigWrite_IsValid(NULL));

    printf("PASS: Null packet rejected\n");

    printf("\nAll PID configuration validation tests passed!\n");

    return 0;
}
