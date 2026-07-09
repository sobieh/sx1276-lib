#include <Arduino.h>
#include <radio_sx1276.h>

constexpr uint8_t PIN_CS    = 10;
constexpr uint8_t PIN_RESET = 9;
constexpr uint8_t PIN_DIO0  = 2;
constexpr uint8_t PIN_DIO1  = 3;

RadioSX1276 radio(SPI, PIN_CS, PIN_RESET, PIN_DIO0, PIN_DIO1);

static uint8_t counter = 0;

void setup()
{
    Serial.begin(115200);
    SPI.begin();

    if (!radio.init())
    {
        Serial.println("SX1276 not detected (RegVersion != 0x12). Check wiring.");
        while (true) { delay(1000); }
    }
    radio.setup_fsk(868.0f, 4.8f, 5.0f, 10.4f);
    radio.set_packet_type(RadioSX1276::PacketType::Variable, 32);
    radio.set_syncword((const uint8_t[]){0xAA, 0xBB}, 2);
    radio.set_crc(true);
    radio.set_power(14);

    Serial.println("FSK TX ready");
}

void loop()
{
    uint8_t payload[4] = {0xDE, 0xAD, 0xBE, counter++};
    auto status = radio.transmit(payload, sizeof(payload));

    if (status == RadioSX1276::Status::Success)
    {
        Serial.print("TX ok, counter=");
        Serial.println(counter);
    }
    else
    {
        Serial.print("TX error: ");
        Serial.println((uint8_t)status);
    }

    delay(1000);
}
