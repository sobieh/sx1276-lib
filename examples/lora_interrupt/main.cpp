#include <Arduino.h>
#include <radio_sx1276.h>

constexpr uint8_t PIN_CS    = 10;
constexpr uint8_t PIN_RESET = 9;
constexpr uint8_t PIN_DIO0  = 2;
constexpr uint8_t PIN_DIO1  = 3;

RadioSX1276 radio(SPI, PIN_CS, PIN_RESET, PIN_DIO0, PIN_DIO1);

volatile bool    packet_received = false;
volatile bool    packet_sent     = false;
volatile uint8_t rx_buf[255];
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

static uint32_t last_tx_ms   = 0;
static uint32_t tx_interval  = 5000;
static uint8_t  tx_counter   = 0;

void setup()
{
    Serial.begin(115200);
    SPI.begin();

    if (!radio.init())
    {
        Serial.println("SX1276 not detected (RegVersion != 0x12). Check wiring.");
        while (true) { delay(1000); }
    }
    radio.setup_lora(
        868.0f,
        RadioSX1276::LoRaBandwidth::BW_125kHz,
        RadioSX1276::SpreadingFactor::SF7,
        RadioSX1276::CodingRate::CR_4_5
    );
    radio.set_preamble_length(8);
    radio.set_crc(true);
    radio.set_power(14);

    radio.set_on_payload_ready(on_rx_done);
    radio.set_on_packet_sent(on_tx_done);
    radio.set_dio0_interrupt(on_dio0);

    radio.start_rx();
    Serial.println("LoRa node ready");
}

void loop()
{
    radio.handle_dio0();

    if (packet_received)
    {
        packet_received = false;
        int16_t rssi = radio.get_packet_rssi();
        float   snr  = radio.get_packet_snr();

        Serial.print("RX (");
        Serial.print(rx_len);
        Serial.print(" bytes) RSSI=");
        Serial.print(rssi);
        Serial.print(" dBm SNR=");
        Serial.print(snr);
        Serial.print(" dB: ");
        for (uint8_t i = 0; i < rx_len; i++)
        {
            if (rx_buf[i] >= 0x20 && rx_buf[i] < 0x7F)
                Serial.print((char)rx_buf[i]);
            else
            {
                Serial.print('[');
                if (rx_buf[i] < 0x10) Serial.print('0');
                Serial.print(rx_buf[i], HEX);
                Serial.print(']');
            }
        }
        Serial.println();
    }

    if (packet_sent)
    {
        packet_sent = false;
        Serial.println("TX done, back to RX");
    }

    uint32_t now = millis();
    if (now - last_tx_ms >= tx_interval)
    {
        last_tx_ms = now;

        char msg[32];
        int  len = snprintf(msg, sizeof(msg), "ping #%u", tx_counter++);

        Serial.print("TX: ");
        Serial.println(msg);
        radio.transmit((const uint8_t *)msg, (uint8_t)len);
    }
}
