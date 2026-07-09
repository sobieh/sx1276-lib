# radio-sx1276

SX1276 radio driver for Arduino-compatible frameworks.

## Usage

```cpp
#include <Arduino.h>
#include <radio_sx1276.h>

constexpr uint8_t pin_cs = 10;
constexpr uint8_t pin_reset = 9;
constexpr uint8_t pin_dio0 = 2;
constexpr uint8_t pin_dio1 = 3;

RadioSX1276 radio(SPI, pin_cs, pin_reset, pin_dio0, pin_dio1);

void setup()
{
    Serial.begin(115200);
    SPI.begin();
    if (!radio.init())
    {
        Serial.println("SX1276 not detected (RegVersion != 0x12)");
        while (true) { delay(1000); }
    }
    radio.setup_lora(868.0f, RadioSX1276::LoRaBandwidth::BW_125kHz, RadioSX1276::SpreadingFactor::SF7, RadioSX1276::CodingRate::CR_4_5);
}

void loop()
{
}
```
