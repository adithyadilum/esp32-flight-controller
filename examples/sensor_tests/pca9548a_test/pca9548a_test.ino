#include <Arduino.h>
#include <Wire.h>

constexpr uint8_t MULTIPLEXER_ADDRESS = 0x70;
constexpr uint8_t CHANNEL_COUNT = 8;

uint8_t writeChannelMask(uint8_t mask)
{
    Wire.beginTransmission(MULTIPLEXER_ADDRESS);
    Wire.write(mask);
    return Wire.endTransmission();
}

void setup()
{
    Serial.begin(115200);
    Wire.begin(21, 22);

    for (uint8_t channel = 0; channel < CHANNEL_COUNT; channel++)
    {
        const uint8_t mask = 1U << channel;
        const uint8_t result = writeChannelMask(mask);
        if (result != 0)
        {
            Serial.printf("Channel %u: I2C write failed (status %u)\n", channel, result);
            break;
        }
        if (Wire.requestFrom(MULTIPLEXER_ADDRESS, static_cast<uint8_t>(1)) != 1 || Wire.read() != mask)
        {
            Serial.printf("Channel %u: could not verify the control register\n", channel);
            break;
        }
        Serial.printf("Channel %u: selection verified\n", channel);
    }

    const uint8_t result = writeChannelMask(0);
    if (result != 0)
        Serial.printf("Could not deselect all channels (I2C status %u)\n", result);
}

void loop() {}
