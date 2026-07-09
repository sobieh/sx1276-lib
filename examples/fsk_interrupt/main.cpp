#include <Arduino.h>
#include <radio_sx1276.h>

constexpr uint8_t PIN_CS    = 10;
constexpr uint8_t PIN_RESET = 9;
constexpr uint8_t PIN_DIO0  = 2;
constexpr uint8_t PIN_DIO1  = 3;

RadioSX1276 radio(SPI, PIN_CS, PIN_RESET, PIN_DIO0, PIN_DIO1);

volatile bool    packet_received = false;
volatile bool    packet_sent     = false;
volatile uint8_t rx_buf[64];
volatile uint8_t rx_len = 0;

void on_dio0() { radio.handle_dio0_irq(); }

void on_rx_done()
{
    uint8_t len = 0;
    radio.receive((uint8_t *)rx_buf, sizeof(rx_buf), len);
    rx_len          = len;
    packet_received = true;
    radio.start_rx();
}

void on_tx_done()
{
    packet_sent = true;
    radio.start_rx();
}

void setup()
{
    Serial.begin(115200);
    SPI.begin();

    if (!radio.init())
    {
        Serial.println("SX1276 not detected (RegVersion != 0x12). Check wiring.");
        while (true) { delay(1000); }
    }
    radio.setup_fsk(
        868.0f,
        4.8f,
        5.0f,
        10.4f
    );
    radio.set_packet_type(RadioSX1276::PacketType::Variable, 64);
    radio.set_syncword((const uint8_t[]){0xAA, 0xBB}, 2);
    radio.set_crc(true);

    radio.set_on_payload_ready(on_rx_done);
    radio.set_on_packet_sent(on_tx_done);
    radio.set_dio0_interrupt(on_dio0);

    radio.start_rx();
    Serial.println("FSK RX ready");
}

void loop()
{
    radio.handle_dio0();

    if (packet_received)
    {
        packet_received = false;
        Serial.print("RX (");
        Serial.print(rx_len);
        Serial.print(" bytes): ");
        for (uint8_t i = 0; i < rx_len; i++)
        {
            if (rx_buf[i] < 0x10) Serial.print('0');
            Serial.print(rx_buf[i], HEX);
            Serial.print(' ');
        }
        Serial.println();
    }

    if (packet_sent)
    {
        packet_sent = false;
        Serial.println("TX done");
    }
}
