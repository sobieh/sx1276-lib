#include "radio_sx1276.h"
#include <math.h>

RadioSX1276::RadioSX1276(SPIClass &spi, uint8_t cs_pin, uint8_t reset_pin, uint8_t dio0_pin, uint8_t dio1_pin)
    : m_spi(spi)
    , m_cs_pin(cs_pin)
    , m_reset_pin(reset_pin)
    , m_dio0_pin(dio0_pin)
    , m_dio1_pin(dio1_pin)
    , m_rf_modulation(Modulation::FSK)
    , m_rf_frequency(0.0f)
    , m_rf_bitrate(0.0f)
    , m_rf_bandwidth(0.0f)
    , m_rf_packet_type(PacketType::Variable)   // matches chip reset (PacketConfig1 = 0x90)
    , m_rf_fixed_packet_length(0)
    , m_rf_lora_bw(LoRaBandwidth::BW_125kHz)
    , m_rf_sf(SpreadingFactor::SF7)
{
}

bool RadioSX1276::init()
{
    pinMode(m_cs_pin, OUTPUT);
    pinMode(m_reset_pin, OUTPUT);
    pinMode(m_dio0_pin, INPUT);
    pinMode(m_dio1_pin, INPUT);

    digitalWrite(m_cs_pin, HIGH);
    digitalWrite(m_reset_pin, LOW);
    delay(10);
    digitalWrite(m_reset_pin, HIGH);
    delay(10);

    // Verify the silicon is present and talking over SPI. RegVersion reads 0x12
    // on the SX1276/77/78/79 family; anything else means no chip, wrong wiring,
    // or a bad SPI bus, so abort setup to avoid configuring a phantom radio.
    if (read_reg(Register::VERSION) != 0x12)
        return false;

    RegOpMode op_mode;
    op_mode.raw = 0x00;
    op_mode.bits.mode       = RegOpMode_Mode_Standby;
    op_mode.bits.modulation = RegOpMode_Modulation_FSK;
    write_reg(Register::OP_MODE, op_mode.raw);

    // Select crystal oscillator input (clear TcxoInputOn, bit 4); preserve reserved bits.
    uint8_t tcxo = read_reg(Register::TCXO);
    write_reg(Register::TCXO, tcxo & ~0x10);

    // Explicitly set max LNA gain with HF boost (150% LNA current for HF band).
    // LnaBoostHF default is 00 (100% current); we set 11 (150%) for better sensitivity.
    uint8_t lna = read_reg(Register::LNA);
    write_reg(Register::LNA, lna | 0x03);                // bits[1:0]: LnaBoostHF = 11

    RegPaConfig pa_config;
    pa_config.raw = 0x00;
    pa_config.bits.pa_select    = 1;
    pa_config.bits.max_power    = 0;
    pa_config.bits.output_power = 0x0F;
    write_reg(Register::PA_CONFIG, pa_config.raw);
    return true;
}

// =========================================================
// Setup helpers
// =========================================================

RadioSX1276::Status RadioSX1276::setup_fsk(float frequency, float bitrate, float fdev, float bandwidth)
{
    Status s;
    if ((s = set_modulation(Modulation::FSK))  != Status::Success) return s;
    if ((s = set_frequency(frequency))          != Status::Success) return s;
    if ((s = set_bitrate(bitrate))              != Status::Success) return s;
    if ((s = set_deviation(fdev))               != Status::Success) return s;
    if ((s = set_bandwidth(bandwidth))          != Status::Success) return s;
    return Status::Success;
}

RadioSX1276::Status RadioSX1276::setup_ook(float frequency, float bitrate, float bandwidth)
{
    Status s;
    if ((s = set_modulation(Modulation::OOK))  != Status::Success) return s;
    if ((s = set_frequency(frequency))          != Status::Success) return s;
    if ((s = set_bitrate(bitrate))              != Status::Success) return s;
    if ((s = set_bandwidth(bandwidth))          != Status::Success) return s;
    return Status::Success;
}

RadioSX1276::Status RadioSX1276::setup_lora(float frequency, LoRaBandwidth bw, SpreadingFactor sf, CodingRate cr)
{
    Status s;
    if ((s = set_modulation(Modulation::LoRa))     != Status::Success) return s;
    if ((s = set_frequency(frequency))              != Status::Success) return s;
    if ((s = set_lora_bandwidth(bw))                != Status::Success) return s;
    if ((s = set_lora_spreading_factor(sf))         != Status::Success) return s;
    if ((s = set_lora_coding_rate(cr))              != Status::Success) return s;
    return Status::Success;
}

// =========================================================
// Radio parameters
// =========================================================

void RadioSX1276::write_frequency_reg(float frequency_mhz)
{
    uint32_t freq_reg = (uint32_t)((frequency_mhz * RF_DIV_EXPONENT_F) / RF_CRYSTAL_FREQ_MHZ);
    write_reg(Register::FRF_MSB, (freq_reg >> 16) & 0xFF);
    write_reg(Register::FRF_MID, (freq_reg >>  8) & 0xFF);
    write_reg(Register::FRF_LSB,  freq_reg        & 0xFF);
}

RadioSX1276::Status RadioSX1276::set_frequency(float frequency_mhz)
{
    if (frequency_mhz < RF_FREQUENCY_MIN_MHZ || frequency_mhz > RF_FREQUENCY_MAX_MHZ)
        return Status::Invalid_Frequency;

    write_frequency_reg(frequency_mhz);

    RegOpMode reg;
    reg.raw = read_reg(Register::OP_MODE);
    reg.bits.low_frequency_mode = (frequency_mhz < 525.0f) ? 1 : 0;
    write_reg(Register::OP_MODE, reg.raw);

    m_rf_frequency = frequency_mhz;
    return Status::Success;
}

RadioSX1276::Status RadioSX1276::set_deviation(float fdev_khz)
{
    if (m_rf_modulation == Modulation::LoRa || m_rf_modulation == Modulation::OOK)
        return Status::Unsupported_Modulation;
    if (fdev_khz < 0.6f || fdev_khz > 250.0f)
        return Status::Invalid_Frequency_Deviation;
    if (m_rf_bitrate == 0.0f)
        return Status::Bitrate_Not_Set;
    if (!((fdev_khz + m_rf_bitrate / 2.0f <= 250.0f) && (fdev_khz <= 200.0f)))
        return Status::Invalid_Frequency_Deviation;

    uint16_t fdev_reg = (uint16_t)((fdev_khz * RF_DIV_EXPONENT_F) / RF_CRYSTAL_FREQ_KHZ);
    write_reg(Register::FDEV_MSB, (fdev_reg >> 8) & 0xFF);
    write_reg(Register::FDEV_LSB,  fdev_reg       & 0xFF);
    return Status::Success;
}

RadioSX1276::Status RadioSX1276::set_bandwidth(float bandwidth_khz)
{
    if (m_rf_modulation == Modulation::LoRa)
        return Status::Unsupported_Modulation;
    if (bandwidth_khz < 2.6f || bandwidth_khz > 250.0f)
        return Status::Invalid_Bandwidth;

    uint8_t bw_value = calculate_bandwidth(bandwidth_khz);
    if (bw_value == 0xFF)
        return Status::Invalid_Bandwidth;

    write_reg(Register::FSK_RX_BW, bw_value);
    m_rf_bandwidth = bandwidth_khz;
    return Status::Success;
}

RadioSX1276::Status RadioSX1276::set_bitrate(float bitrate_kbps)
{
    if (m_rf_modulation == Modulation::LoRa)
        return Status::Unsupported_Modulation;
    // OOK is limited to 32.768 kbps; FSK to 300 kbps (datasheet section 4.1.1).
    float max_bitrate = (m_rf_modulation == Modulation::OOK) ? 32.768f : 300.0f;
    if (bitrate_kbps <= 0.0f || bitrate_kbps > max_bitrate)
        return Status::Invalid_Bitrate;

    uint16_t bitrate_reg = (uint16_t)roundf(RF_CRYSTAL_FREQ_KHZ / bitrate_kbps);
    write_reg(Register::BITRATE_MSB, (bitrate_reg >> 8) & 0xFF);
    write_reg(Register::BITRATE_LSB,  bitrate_reg       & 0xFF);
    m_rf_bitrate = bitrate_kbps;
    return Status::Success;
}

RadioSX1276::Status RadioSX1276::set_modulation(Modulation mod)
{
    if (m_rf_modulation != mod && (mod == Modulation::LoRa || m_rf_modulation == Modulation::LoRa))
    {
        if (!sleep())
            return Status::Mode_Transition_Failed;
    }

    RegOpMode op_mode;
    op_mode.raw = read_reg(Register::OP_MODE);

    switch (mod)
    {
        case Modulation::FSK:  op_mode.bits.modulation = RegOpMode_Modulation_FSK;  break;
        case Modulation::OOK:  op_mode.bits.modulation = RegOpMode_Modulation_OOK;  break;
        case Modulation::LoRa: op_mode.bits.modulation = RegOpMode_Modulation_LoRa; break;
        default: return Status::Invalid_Modulation;
    }

    write_reg(Register::OP_MODE, op_mode.raw);
    // Update cached modulation before standby() so wait_for_modeready()/set_mode()
    // poll the register set that matches the mode we just switched into.
    m_rf_modulation = mod;
    if (!standby())
        return Status::Mode_Transition_Failed;

    if (mod != Modulation::LoRa)
        set_dio0_mode(Dio0Mode::PayloadReady_PacketSent);
    else
        set_lora_dio0_mode(Dio0ModeLoRa::RxDone);

    return Status::Success;
}

RadioSX1276::Status RadioSX1276::set_overcurrent_protection(uint8_t imax_ma, bool enable)
{
    imax_ma = imax_ma < 45 ? 45 : (imax_ma > 240 ? 240 : imax_ma);
    uint8_t trim = (imax_ma <= 120) ? (imax_ma - 45) / 5 : (imax_ma + 30) / 10;
    trim &= 0x1F;

    RegOCP reg;
    reg.raw = read_reg(Register::OCP);
    reg.bits.ocp_on   = enable ? 1 : 0;
    reg.bits.ocp_trim = trim;
    write_reg(Register::OCP, reg.raw);
    return Status::Success;
}

RadioSX1276::Status RadioSX1276::set_address_filtering(AddressFiltering mode, uint8_t address)
{
    if (m_rf_modulation == Modulation::LoRa)
        return Status::Unsupported_Modulation;

    RegPktConfig1 reg;
    reg.raw = read_reg(Register::FSK_PACKET_CONFIG1);
    reg.bits.address_filtering = (uint8_t)mode;
    write_reg(Register::FSK_PACKET_CONFIG1, reg.raw);
    write_reg(Register::FSK_NODE_ADDRESS, address);
    return Status::Success;
}

RadioSX1276::Status RadioSX1276::set_packet_encoding(PacketEncoding encoding)
{
    if (m_rf_modulation == Modulation::LoRa)
        return Status::Unsupported_Modulation;

    RegPktConfig1 reg;
    reg.raw = read_reg(Register::FSK_PACKET_CONFIG1);
    reg.bits.dc_free = (uint8_t)encoding;
    write_reg(Register::FSK_PACKET_CONFIG1, reg.raw);
    return Status::Success;
}

RadioSX1276::Status RadioSX1276::set_data_shaping(DataShaping shaping)
{
    if (m_rf_modulation == Modulation::LoRa)
        return Status::Unsupported_Modulation;

    RegPaRamp reg;
    reg.raw = read_reg(Register::PA_RAMP);
    reg.bits.modulation_shaping = (uint8_t)shaping;
    write_reg(Register::PA_RAMP, reg.raw);
    return Status::Success;
}

RadioSX1276::Status RadioSX1276::set_power(int8_t power_dbm, bool pa_boost)
{
    RegPaConfig reg;
    reg.raw = read_reg(Register::PA_CONFIG);
    reg.bits.pa_select = pa_boost ? 1 : 0;

    if (!pa_boost)
    {
        // RFO path: Pout = Pmax - (15 - OutputPower), Pmax = 10.8 + 0.6*MaxPower.
        // Use MaxPower = 7 (Pmax = 15 dBm) so Pout = OutputPower, spanning 0..+14 dBm.
        if (power_dbm < 0 || power_dbm > 14) return Status::Invalid_Power;
        reg.bits.max_power    = 7;
        reg.bits.output_power = (uint8_t)power_dbm;
    }
    else
    {
        // PA_BOOST path: Pout = 17 - (15 - OutputPower) = 2 + OutputPower, spans +2..+17 dBm.
        // (+20 dBm requires RegPaDac high-power mode, not enabled here.)
        if (power_dbm < 2 || power_dbm > 17) return Status::Invalid_Power;
        reg.bits.max_power    = 7;
        reg.bits.output_power = (uint8_t)(power_dbm - 2);
    }

    write_reg(Register::PA_CONFIG, reg.raw);
    return Status::Success;
}

RadioSX1276::Status RadioSX1276::set_lna(uint8_t gain, bool boost_hf)
{
    if (gain < 1 || gain > 6) return Status::Invalid_LNA_Gain;

    RegLna reg;
    reg.raw = read_reg(Register::LNA);
    reg.bits.lna_gain     = gain;
    reg.bits.lna_boost_hf = boost_hf ? 0b11 : 0b00;
    write_reg(Register::LNA, reg.raw);

    // Manual LNA gain is ignored while AGC is enabled; disable AGC for the active modem.
    if (m_rf_modulation == Modulation::LoRa)
    {
        RegModemConfig3 cfg;
        cfg.raw = read_reg(Register::LR_MODEM_CONFIG3);
        cfg.bits.agc_auto_on = 0;
        write_reg(Register::LR_MODEM_CONFIG3, cfg.raw);
        m_lora_agc_enabled = false;
    }
    else
    {
        RegRxConfig cfg;
        cfg.raw = read_reg(Register::FSK_RX_CONFIG);
        cfg.bits.agc_auto_on = 0;
        write_reg(Register::FSK_RX_CONFIG, cfg.raw);
    }
    return Status::Success;
}

RadioSX1276::Status RadioSX1276::set_crc(bool enable)
{
    if (m_rf_modulation == Modulation::LoRa)
    {
        RegModemConfig2 reg;
        reg.raw = read_reg(Register::LR_MODEM_CONFIG2);
        reg.bits.rx_payload_crc_on = enable ? 1 : 0;
        write_reg(Register::LR_MODEM_CONFIG2, reg.raw);
    }
    else
    {
        RegPktConfig1 reg;
        reg.raw = read_reg(Register::FSK_PACKET_CONFIG1);
        reg.bits.crc_on = enable ? 1 : 0;
        write_reg(Register::FSK_PACKET_CONFIG1, reg.raw);
    }
    return Status::Success;
}

RadioSX1276::Status RadioSX1276::set_whitening_mode(WhiteningMode mode)
{
    if (m_rf_modulation == Modulation::LoRa)
        return Status::Unsupported_Modulation;

    RegPktConfig1 reg;
    reg.raw = read_reg(Register::FSK_PACKET_CONFIG1);
    reg.bits.crc_whitening_type = (uint8_t)mode;
    write_reg(Register::FSK_PACKET_CONFIG1, reg.raw);
    return Status::Success;
}

RadioSX1276::Status RadioSX1276::set_syncword(const uint8_t *sync_word, size_t length)
{
    if (sync_word == nullptr) return Status::Invalid_SyncWord_Length;

    if (m_rf_modulation != Modulation::LoRa)
    {
        if (length == 0 || length > 8) return Status::Invalid_SyncWord_Length;
        // SyncValue bytes of 0x00 are not allowed (datasheet 4.2.13.2).
        for (size_t i = 0; i < length; i++)
            if (sync_word[i] == 0x00) return Status::Invalid_SyncWord_Length;
        for (size_t i = 0; i < length; i++)
            write_reg((Register)((uint8_t)Register::FSK_SYNC_WORD1 + i), sync_word[i]);

        RegSyncConfig reg;
        reg.raw = read_reg(Register::FSK_SYNC_CONFIG);
        reg.bits.sync_size = length - 1;
        reg.bits.sync_on   = 1;
        write_reg(Register::FSK_SYNC_CONFIG, reg.raw);
    }
    else
    {
        if (length != 1) return Status::Invalid_SyncWord_Length;
        write_reg(Register::LR_SYNC_WORD, sync_word[0]);
    }
    return Status::Success;
}

RadioSX1276::Status RadioSX1276::set_packet_type(PacketType type, uint16_t max_length)
{
    if (m_rf_modulation != Modulation::LoRa)
    {
        RegPktConfig1 reg;
        reg.raw = read_reg(Register::FSK_PACKET_CONFIG1);
        reg.bits.packet_format = (type == PacketType::Variable) ? 1 : 0;
        write_reg(Register::FSK_PACKET_CONFIG1, reg.raw);
        write_reg(Register::FSK_PAYLOAD_LENGTH, max_length & 0xFF);

        RegPktConfig2 reg2;
        reg2.raw = read_reg(Register::FSK_PACKET_CONFIG2);
        reg2.bits.payload_length_msb = (max_length >> 8) & 0x07;
        write_reg(Register::FSK_PACKET_CONFIG2, reg2.raw);
    }
    else
    {
        // SF6 only works with implicit (fixed) header; reject explicit header at SF6.
        if (type == PacketType::Variable && m_rf_sf == SpreadingFactor::SF6)
            return Status::Invalid_Packet_Length;

        // LoRa payload length is a single 8-bit register (max 255 bytes, which is
        // also the FIFO size). Reject anything larger instead of silently truncating.
        if (max_length > RF_MAX_PACKET_LENGTH_LORA)
            return Status::Invalid_Packet_Length;

        RegModemConfig1 reg;
        reg.raw = read_reg(Register::LR_MODEM_CONFIG1);
        reg.bits.implicit_header_mode_on = (type == PacketType::Fixed) ? 1 : 0;
        write_reg(Register::LR_MODEM_CONFIG1, reg.raw);
        write_reg(Register::LR_PAYLOAD_LENGTH, (uint8_t)max_length);
    }

    m_rf_fixed_packet_length = (type == PacketType::Fixed) ? max_length : 0;
    m_rf_packet_type = type;
    return Status::Success;
}

RadioSX1276::Status RadioSX1276::set_preamble_length(uint16_t bits)
{
    if (m_rf_modulation != Modulation::LoRa)
    {
        if (bits < 8) return Status::Invalid_Preamble_Length;
        uint16_t bytes = (bits + 7) / 8;
        write_reg(Register::FSK_PREAMBLE_LSB,  bytes       & 0xFF);
        write_reg(Register::FSK_PREAMBLE_MSB, (bytes >> 8) & 0xFF);
    }
    else
    {
        if (bits < 6) return Status::Invalid_Preamble_Length;
        write_reg(Register::LR_PREAMBLE_LSB,  bits       & 0xFF);
        write_reg(Register::LR_PREAMBLE_MSB, (bits >> 8) & 0xFF);
    }
    return Status::Success;
}

RadioSX1276::Status RadioSX1276::set_image_auto_calibration(bool enable)
{
    if (m_rf_modulation == Modulation::LoRa)
        return Status::Unsupported_Modulation;
    RegImageCal reg;
    reg.raw = read_reg(Register::FSK_IMAGE_CAL);
    reg.bits.auto_image_cal_on = enable ? 1 : 0;
    write_reg(Register::FSK_IMAGE_CAL, reg.raw);
    return Status::Success;
}

RadioSX1276::Status RadioSX1276::set_rx_trigger(RxTrigger trigger, bool agc, bool afc)
{
    if (m_rf_modulation == Modulation::LoRa)
        return Status::Unsupported_Modulation;
    RegRxConfig reg;
    reg.raw = read_reg(Register::FSK_RX_CONFIG);
    reg.bits.rx_trigger  = (uint8_t)trigger;
    reg.bits.agc_auto_on = agc ? 1 : 0;
    reg.bits.afc_auto_on = afc ? 1 : 0;
    write_reg(Register::FSK_RX_CONFIG, reg.raw);
    return Status::Success;
}

RadioSX1276::Status RadioSX1276::set_fifo_threshold(uint8_t threshold, bool tx_start_condition)
{
    if (m_rf_modulation == Modulation::LoRa)
        return Status::Unsupported_Modulation;
    if (threshold > 0x7F) return Status::Invalid_Fifo_Threshold;

    RegFifoThresh reg;
    reg.raw = read_reg(Register::FSK_FIFO_THRESH);
    reg.bits.tx_threshold       = threshold;
    reg.bits.tx_start_condition = tx_start_condition ? 1 : 0;
    write_reg(Register::FSK_FIFO_THRESH, reg.raw);
    return Status::Success;
}

// =========================================================
// DIO mapping
// =========================================================

RadioSX1276::Status RadioSX1276::set_dio0_mode(Dio0Mode mode)
{
    RegDioMapping1 reg;
    reg.raw = read_reg(Register::DIO_MAPPING1);
    reg.bits.dio0_mapping = static_cast<uint8_t>(mode) & 3;
    write_reg(Register::DIO_MAPPING1, reg.raw);
    return Status::Success;
}

RadioSX1276::Status RadioSX1276::set_dio1_mode(Dio1Mode mode)
{
    RegDioMapping1 reg;
    reg.raw = read_reg(Register::DIO_MAPPING1);
    reg.bits.dio1_mapping = static_cast<uint8_t>(mode) & 3;
    write_reg(Register::DIO_MAPPING1, reg.raw);
    return Status::Success;
}

RadioSX1276::Status RadioSX1276::set_lora_dio0_mode(Dio0ModeLoRa mode)
{
    RegDioMapping1 reg;
    reg.raw = read_reg(Register::DIO_MAPPING1);
    reg.bits.dio0_mapping = static_cast<uint8_t>(mode) & 3;
    write_reg(Register::DIO_MAPPING1, reg.raw);
    return Status::Success;
}

RadioSX1276::Status RadioSX1276::set_lora_dio1_mode(Dio1ModeLoRa mode)
{
    RegDioMapping1 reg;
    reg.raw = read_reg(Register::DIO_MAPPING1);
    reg.bits.dio1_mapping = static_cast<uint8_t>(mode) & 3;
    write_reg(Register::DIO_MAPPING1, reg.raw);
    return Status::Success;
}

// =========================================================
// Mode control
// =========================================================

bool RadioSX1276::sleep()   { return set_mode(RegOpMode_Mode_Sleep);   }
bool RadioSX1276::standby() { return set_mode(RegOpMode_Mode_Standby); }

bool RadioSX1276::start_rx()
{
    if (m_rf_modulation == Modulation::LoRa)
    {
        set_lora_dio0_mode(Dio0ModeLoRa::RxDone);
        write_reg(Register::LR_FIFO_RX_BASE_ADDR, 0x00);
        write_reg(Register::LR_FIFO_ADDR_PTR,     0x00);

        // SX1276 Errata 2.3 — Receiver Spurious Reception of a LoRa Signal.
        // Registers 0x2F/0x30 (IF frequency, undocumented) default to 0x00 but must
        // be set per bandwidth before each RX entry; otherwise the chip can detect a
        // LoRa preamble but fails to complete packet reception (receiver is deaf).
        // For BW < 62.5 kHz the carrier must additionally be offset by the bandwidth.
        // Reference: loramac-node SX1276SetRx(), AN1200.23B Section 2.3.
        //
        // Note: only RegTest2F (0x2F) / RegTest30 (0x30) are involved. Bit7 of
        // LR_DETECT_OPTIMIZE (0x31) is the detection-optimize MSB, NOT the 500 kHz
        // errata flag, so it must not be touched here.
        if (m_rf_lora_bw == LoRaBandwidth::BW_500kHz) {
            write_reg(static_cast<Register>(0x30), 0x00);          // RegTest30
            write_reg(static_cast<Register>(0x2F), 0x40);          // RegTest2F (500 kHz value)
        } else {
            write_reg(static_cast<Register>(0x30), 0x00);          // RegTest30

            // RegTest2F value and carrier offset (MHz) per bandwidth index.
            uint8_t reg2f;
            float   offset_mhz = 0.0f;
            switch (m_rf_lora_bw) {
                case LoRaBandwidth::BW_7_8kHz:   reg2f = 0x48; offset_mhz = 0.00781f; break;
                case LoRaBandwidth::BW_10_4kHz:  reg2f = 0x44; offset_mhz = 0.01042f; break;
                case LoRaBandwidth::BW_15_6kHz:  reg2f = 0x44; offset_mhz = 0.01562f; break;
                case LoRaBandwidth::BW_20_8kHz:  reg2f = 0x44; offset_mhz = 0.02083f; break;
                case LoRaBandwidth::BW_31_25kHz: reg2f = 0x44; offset_mhz = 0.03125f; break;
                case LoRaBandwidth::BW_41_7kHz:  reg2f = 0x44; offset_mhz = 0.04167f; break;
                default:                         reg2f = 0x40; offset_mhz = 0.0f;     break; // 62.5/125/250 kHz
            }
            write_reg(static_cast<Register>(0x2F), reg2f);         // RegTest2F
            if (offset_mhz != 0.0f)
                write_frequency_reg(m_rf_frequency + offset_mhz);
        }
    }
    return set_mode(RegOpMode_Mode_RX);
}

bool RadioSX1276::start_tx()
{
    if (m_rf_modulation == Modulation::LoRa)
    {
        set_lora_dio0_mode(Dio0ModeLoRa::TxDone);
        // Undo any carrier offset applied by start_rx() for narrow-BW errata handling.
        write_frequency_reg(m_rf_frequency);
    }
    return set_mode(RegOpMode_Mode_TX);
}

// =========================================================
// FIFO / packet TX/RX
// =========================================================

uint8_t RadioSX1276::read_fifo()
{
    return read_reg(Register::FIFO);
}

RadioSX1276::Status RadioSX1276::read_fifo(uint8_t *buffer, size_t length)
{
    size_t max_len = (m_rf_modulation == Modulation::LoRa) ? RF_MAX_PACKET_LENGTH_LORA : RF_MAX_PACKET_LENGTH_FSK;
    if (!buffer || length == 0 || length > max_len) return Status::Invalid_Packet_Length;
    read_reg_burst(Register::FIFO, buffer, length);
    return Status::Success;
}

RadioSX1276::Status RadioSX1276::write_fifo(const uint8_t *buffer, size_t length)
{
    size_t max_len = (m_rf_modulation == Modulation::LoRa) ? RF_MAX_PACKET_LENGTH_LORA : RF_MAX_PACKET_LENGTH_FSK;
    if (!buffer || length == 0 || length > max_len) return Status::Invalid_Packet_Length;
    write_reg_burst(Register::FIFO, buffer, length);
    return Status::Success;
}

RadioSX1276::Status RadioSX1276::write_fifo_prefix_length(const uint8_t *buffer, size_t length)
{
    // Prefix byte + payload must fit in the 64-byte FIFO (no FIFO-level refill here).
    if (!buffer || length == 0 || length > RF_MAX_PACKET_LENGTH_FSK - 1) return Status::Invalid_Packet_Length;
    write_reg_burst_prefix(Register::FIFO, (uint8_t)length, buffer, length);
    return Status::Success;
}

RadioSX1276::Status RadioSX1276::transmit(const uint8_t *data, uint8_t length)
{
    if (length == 0) return Status::Invalid_Packet_Length;
    if (m_rf_modulation != Modulation::LoRa)
    {
        // Variable mode prepends a length byte, so payload must stay under the FIFO size.
        uint8_t fsk_max = (m_rf_packet_type == PacketType::Variable)
                          ? (RF_MAX_PACKET_LENGTH_FSK - 1) : RF_MAX_PACKET_LENGTH_FSK;
        if (length > fsk_max) return Status::Invalid_Packet_Length;
    }
    if (!standby()) return Status::Mode_Transition_Failed;

    #ifdef RF_DEBUG
    Serial.print("TX: ");
    for (uint8_t i = 0; i < length; i++) { char h[4]; sprintf(h, "%02X ", data[i]); Serial.print(h); }
    Serial.println();
    #endif

    if (m_rf_modulation == Modulation::LoRa)
    {
        if (m_rf_packet_type == PacketType::Fixed)
        {
            if (length != m_rf_fixed_packet_length) return Status::Invalid_Packet_Length;
        }
        else
        {
            write_reg(Register::LR_PAYLOAD_LENGTH, length);
        }
        write_reg(Register::LR_FIFO_TX_BASE_ADDR, 0x00);
        write_reg(Register::LR_FIFO_ADDR_PTR,     0x00);
        write_fifo(data, length);
    }
    else
    {
        if (m_rf_packet_type == PacketType::Variable)
        {
            write_fifo_prefix_length(data, length);
        }
        else
        {
            if (length != m_rf_fixed_packet_length) return Status::Invalid_Packet_Length;
            write_fifo(data, m_rf_fixed_packet_length);
        }
    }

    if (!start_tx()) return Status::Mode_Transition_Failed;
    return Status::Success;
}

RadioSX1276::Status RadioSX1276::receive(uint8_t *buffer, size_t buffer_size, uint8_t &received_length)
{
    if (!standby()) return Status::Mode_Transition_Failed;

    if (m_rf_modulation == Modulation::LoRa)
    {
        uint8_t nb_bytes = read_reg(Register::LR_RX_NB_BYTES);
        if (m_rf_packet_type == PacketType::Fixed && nb_bytes != m_rf_fixed_packet_length)
            return Status::Invalid_Packet_Length;
        if (nb_bytes == 0 || buffer_size < nb_bytes) return Status::Invalid_Packet_Length;

        uint8_t rx_addr = read_reg(Register::LR_FIFO_RX_CURR_ADDR);
        write_reg(Register::LR_FIFO_ADDR_PTR, rx_addr);
        read_reg_burst(Register::FIFO, buffer, nb_bytes);
        received_length = nb_bytes;
        return Status::Success;
    }

    if (m_rf_packet_type == PacketType::Variable)
    {
        uint8_t payload_length = read_fifo();
        if (payload_length == 0 || payload_length > RF_MAX_PACKET_LENGTH_FSK) return Status::Invalid_Packet_Length;
        if (buffer_size < payload_length) return Status::Invalid_Packet_Length;
        read_reg_burst(Register::FIFO, buffer, payload_length);
        received_length = payload_length;
    }
    else
    {
        if (buffer_size < m_rf_fixed_packet_length) return Status::Invalid_Packet_Length;
        read_reg_burst(Register::FIFO, buffer, m_rf_fixed_packet_length);
        received_length = m_rf_fixed_packet_length;
    }
    return Status::Success;
}

// =========================================================
// IRQ / callbacks
// =========================================================

uint8_t RadioSX1276::read_irq1_flags()     { return read_reg(Register::FSK_IRQ_FLAGS1); }
uint8_t RadioSX1276::read_irq2_flags()     { return read_reg(Register::FSK_IRQ_FLAGS2); }
uint8_t RadioSX1276::read_lora_irq_flags() { return read_reg(Register::LR_IRQ_FLAGS);   }
uint8_t RadioSX1276::read_raw_reg(uint8_t addr) { return read_reg(static_cast<Register>(addr)); }

void RadioSX1276::clear_lora_irq_flags(uint8_t flags)
{
    write_reg(Register::LR_IRQ_FLAGS, flags);
}

void RadioSX1276::set_dio0_interrupt(void (*func)(void))
{
    attachInterrupt(digitalPinToInterrupt(m_dio0_pin), func, RISING);
}

void RadioSX1276::set_dio1_interrupt(void (*func)(void))
{
    attachInterrupt(digitalPinToInterrupt(m_dio1_pin), func, RISING);
}

void RadioSX1276::set_on_packet_sent(void (*func)(void))   { on_packet_sent    = func; }
void RadioSX1276::set_on_payload_ready(void (*func)(void)) { on_payload_ready  = func; }

void RadioSX1276::handle_dio0_irq()
{
    // Called from the DIO0 pin ISR. Do NOT touch SPI here: the SPI bus may be in
    // use in user context (e.g. transmit()/start_rx()), and an ISR transaction
    // would tear it. Just latch the pending flag; handle_dio0() processes it from
    // user context.
    m_dio0_pending = true;
}

void RadioSX1276::handle_dio0()
{
    // Process a pending DIO0 event from user context. Safe to use SPI here.
    if (!m_dio0_pending)
        return;
    m_dio0_pending = false;

    if (m_rf_modulation == Modulation::LoRa)
    {
        uint8_t flags = read_reg(Register::LR_IRQ_FLAGS);
        if (flags & LoRaIrqFlag_TxDone)
        {
            clear_lora_irq_flags(LoRaIrqFlag_TxDone);
            if (on_packet_sent) on_packet_sent();
        }
        if (flags & LoRaIrqFlag_RxDone)
        {
            bool crc_error = (flags & LoRaIrqFlag_PayloadCrcError) != 0;
            clear_lora_irq_flags(LoRaIrqFlag_RxDone | LoRaIrqFlag_PayloadCrcError);
            if (!crc_error && on_payload_ready) on_payload_ready();
        }
    }
    else
    {
        uint8_t flags2 = read_reg(Register::FSK_IRQ_FLAGS2);
        if      (flags2 & IrqFlag2_PacketSent   && on_packet_sent)   on_packet_sent();
        if (flags2 & IrqFlag2_PayloadReady && on_payload_ready) on_payload_ready();
    }
}

// =========================================================
// Image calibration
// =========================================================

void RadioSX1276::set_image_calibration(bool disable_temp_monitor, bool auto_calibrate)
{
    // RegImageCal (0x3B) aliases the LoRa InvertIQ2 errata register; never touch it in LoRa.
    if (m_rf_modulation == Modulation::LoRa) return;
    RegImageCal reg;
    reg.raw = read_reg(Register::FSK_IMAGE_CAL);
    reg.bits.temp_monitor_off  = disable_temp_monitor ? 1 : 0;
    reg.bits.auto_image_cal_on = auto_calibrate ? 1 : 0;
    write_reg(Register::FSK_IMAGE_CAL, reg.raw);
}

void RadioSX1276::start_image_calibration()
{
    if (m_rf_modulation == Modulation::LoRa) return;
    RegImageCal reg;
    reg.raw = read_reg(Register::FSK_IMAGE_CAL);
    reg.bits.image_cal_start = 1;
    write_reg(Register::FSK_IMAGE_CAL, reg.raw);
}

bool RadioSX1276::is_image_calibration_running()
{
    RegImageCal reg;
    reg.raw = read_reg(Register::FSK_IMAGE_CAL);
    return reg.bits.image_cal_running == 1;
}

// =========================================================
// OOK
// =========================================================

RadioSX1276::Status RadioSX1276::set_ook_threshold_type(OokThresholdType type)
{
    if (m_rf_modulation != Modulation::OOK) return Status::Unsupported_Modulation;
    RegOokPeak reg;
    reg.raw = read_reg(Register::FSK_OOK_PEAK);
    reg.bits.ook_thresh_type = (uint8_t)type;
    write_reg(Register::FSK_OOK_PEAK, reg.raw);
    return Status::Success;
}

RadioSX1276::Status RadioSX1276::set_ook_fixed_threshold(uint8_t threshold)
{
    if (m_rf_modulation != Modulation::OOK) return Status::Unsupported_Modulation;
    write_reg(Register::FSK_OOK_FIX, threshold);
    return Status::Success;
}

RadioSX1276::Status RadioSX1276::set_ook_peak_config(OokPeakStep step, OokPeakDecrement decrement)
{
    if (m_rf_modulation != Modulation::OOK) return Status::Unsupported_Modulation;
    RegOokPeak reg;
    reg.raw = read_reg(Register::FSK_OOK_PEAK);
    reg.bits.ook_peak_thresh_step = (uint8_t)step;
    reg.bits.ook_peak_thresh_dec  = (uint8_t)decrement;
    write_reg(Register::FSK_OOK_PEAK, reg.raw);
    return Status::Success;
}

RadioSX1276::Status RadioSX1276::set_ook_average_config(OokAvgOffset offset, OokAvgFilter filter)
{
    if (m_rf_modulation != Modulation::OOK) return Status::Unsupported_Modulation;
    RegOokAvg reg;
    reg.raw = read_reg(Register::FSK_OOK_AVG);
    reg.bits.ook_avg_offset      = (uint8_t)offset;
    reg.bits.ook_avg_thresh_filt = (uint8_t)filter;
    write_reg(Register::FSK_OOK_AVG, reg.raw);
    return Status::Success;
}

// =========================================================
// LoRa
// =========================================================

RadioSX1276::Status RadioSX1276::set_lora_bandwidth(LoRaBandwidth bw)
{
    if (m_rf_modulation != Modulation::LoRa) return Status::Unsupported_Modulation;
    RegModemConfig1 reg;
    reg.raw = read_reg(Register::LR_MODEM_CONFIG1);
    reg.bits.bw = (uint8_t)bw;
    write_reg(Register::LR_MODEM_CONFIG1, reg.raw);
    m_rf_lora_bw = bw;
    _update_low_data_rate_optimize();
    return Status::Success;
}

RadioSX1276::Status RadioSX1276::set_lora_spreading_factor(SpreadingFactor sf)
{
    if (m_rf_modulation != Modulation::LoRa) return Status::Unsupported_Modulation;

    uint8_t sf_val = (uint8_t)sf;
    RegModemConfig1 cfg;
    cfg.raw = read_reg(Register::LR_MODEM_CONFIG1);
    if (sf_val == 6)
    {
        // LR_DETECT_OPTIMIZE (0x31): only bits[2:0] are defined (0x05 for SF6);
        // bits[7:3] are reserved and bit7 is reused by start_rx() for the 500 kHz
        // errata path, so preserve them with a read-modify-write.
        uint8_t det = read_reg(Register::LR_DETECT_OPTIMIZE);
        write_reg(Register::LR_DETECT_OPTIMIZE, (det & ~0x07) | 0x05);
        write_reg(Register::LR_DETECTION_THRESHOLD, 0x0C);
        // SF6 mandates implicit (fixed-length) header in hardware. Do not flip the
        // cached m_rf_packet_type to Fixed here: that would leave
        // m_rf_fixed_packet_length at 0 and make transmit()/receive() reject every
        // packet. The variable-length TX path writes LR_PAYLOAD_LENGTH per packet,
        // which is exactly what implicit header expects.
        cfg.bits.implicit_header_mode_on = 1;
        write_reg(Register::LR_MODEM_CONFIG1, cfg.raw);
    }
    else
    {
        uint8_t det = read_reg(Register::LR_DETECT_OPTIMIZE);
        write_reg(Register::LR_DETECT_OPTIMIZE, (det & ~0x07) | 0x03);
        write_reg(Register::LR_DETECTION_THRESHOLD, 0x0A);
        // Restore explicit (variable-length) header when leaving SF6, in case a
        // prior SF6 selection set the implicit-header bit.
        cfg.bits.implicit_header_mode_on = 0;
        write_reg(Register::LR_MODEM_CONFIG1, cfg.raw);
    }

    RegModemConfig2 reg;
    reg.raw = read_reg(Register::LR_MODEM_CONFIG2);
    reg.bits.spreading_factor = sf_val;
    write_reg(Register::LR_MODEM_CONFIG2, reg.raw);
    m_rf_sf = sf;
    _update_low_data_rate_optimize();
    return Status::Success;
}

RadioSX1276::Status RadioSX1276::set_lora_coding_rate(CodingRate cr)
{
    if (m_rf_modulation != Modulation::LoRa) return Status::Unsupported_Modulation;
    RegModemConfig1 reg;
    reg.raw = read_reg(Register::LR_MODEM_CONFIG1);
    reg.bits.coding_rate = (uint8_t)cr;
    write_reg(Register::LR_MODEM_CONFIG1, reg.raw);
    return Status::Success;
}

RadioSX1276::Status RadioSX1276::set_lora_iq_inversion(bool enable)
{
    if (m_rf_modulation != Modulation::LoRa) return Status::Unsupported_Modulation;
    // SX1276 errata: both registers must be written to exact values.
    // Bit0 of 0x33 must also change (0x66 for downlink RX, 0x27 for uplink TX).
    // A read-modify-write on only bit6 leaves bit0 wrong and RX does not work.
    write_reg(Register::LR_INVERT_IQ,          enable ? 0x66 : 0x27);
    write_reg(static_cast<Register>(0x3B),      enable ? 0x19 : 0x1D);
    return Status::Success;
}

int16_t RadioSX1276::get_packet_rssi()
{
    if (m_rf_modulation == Modulation::LoRa)
    {
        int16_t offset = (m_rf_frequency >= 779.0f) ? -157 : -164;
        int16_t rssi   = offset + (int16_t)read_reg(Register::LR_PKT_RSSI_VALUE);
        // For packets below the noise floor (SNR < 0) add the SNR contribution.
        float snr = get_packet_snr();
        if (snr < 0.0f) rssi += (int16_t)snr;
        return rssi;
    }
    return -(int16_t)read_reg(Register::FSK_RSSI_VALUE) / 2;
}

float RadioSX1276::get_packet_snr()
{
    if (m_rf_modulation != Modulation::LoRa) return 0.0f;
    return (int8_t)read_reg(Register::LR_PKT_SNR_VALUE) / 4.0f;
}

// =========================================================
// Wait / debug
// =========================================================

bool RadioSX1276::wait_for_modeready()
{
    uint32_t start = millis();
    while (millis() - start < 100)
    {
        if (m_rf_modulation == Modulation::LoRa)
        {
            RegOpMode reg;
            reg.raw = read_reg(Register::OP_MODE);
            if (reg.bits.modulation == RegOpMode_Modulation_LoRa) return true;
        }
        else
        {
            // ModeReady is 0 in FSK sleep mode by design (synthesizer is off).
            // Accept sleep as a valid "ready" state so FSK→LoRa transitions work.
            RegOpMode mode_reg;
            mode_reg.raw = read_reg(Register::OP_MODE);
            if (mode_reg.bits.mode == RegOpMode_Mode_Sleep) return true;
            if (read_irq1_flags() & IrqFlag_ModeReady) return true;
        }
        delay(1);
    }
    return false;
}

void RadioSX1276::print_irq_flags()
{
    #ifdef RF_DEBUG
    uint8_t f1 = read_irq1_flags(), f2 = read_irq2_flags();
    TRACE("IRQ1: ");
    if (f1 & IrqFlag_ModeReady)        TRACE("ModeReady ");
    if (f1 & IrqFlag_RxReady)          TRACE("RxReady ");
    if (f1 & IrqFlag_TxReady)          TRACE("TxReady ");
    if (f1 & IrqFlag_PLLLock)          TRACE("PLLLock ");
    if (f1 & IrqFlag_Rssi)             TRACE("Rssi ");
    if (f1 & IrqFlag_Timeout)          TRACE("Timeout ");
    if (f1 & IrqFlag_PreambleDetect)   TRACE("PreambleDetect ");
    if (f1 & IrqFlag_SyncAddressMatch) TRACE("SyncAddressMatch ");
    TRACE_LN("");
    TRACE("IRQ2: ");
    if (f2 & IrqFlag2_FifoFull)     TRACE("FifoFull ");
    if (f2 & IrqFlag2_FifoEmpty)    TRACE("FifoEmpty ");
    if (f2 & IrqFlag2_FifoLevel)    TRACE("FifoLevel ");
    if (f2 & IrqFlag2_FifoOverrun)  TRACE("FifoOverrun ");
    if (f2 & IrqFlag2_PacketSent)   TRACE("PacketSent ");
    if (f2 & IrqFlag2_PayloadReady) TRACE("PayloadReady ");
    if (f2 & IrqFlag2_CrcOk)        TRACE("CrcOk ");
    if (f2 & IrqFlag2_LowBat)       TRACE("LowBat ");
    TRACE_LN("");
    #endif
}

void RadioSX1276::print_opmode()
{
    #ifdef RF_DEBUG
    RegOpMode reg;
    reg.raw = read_reg(Register::OP_MODE);
    TRACE("Mode: ");
    switch (reg.bits.mode) {
        case RegOpMode_Mode_Sleep:    TRACE("Sleep");    break;
        case RegOpMode_Mode_Standby:  TRACE("Standby");  break;
        case RegOpMode_Mode_SynthTX:  TRACE("SynthTX");  break;
        case RegOpMode_Mode_TX:       TRACE("TX");       break;
        case RegOpMode_Mode_SynthRX:  TRACE("SynthRX");  break;
        case RegOpMode_Mode_RX:       TRACE("RX");       break;
        case RegOpMode_Mode_SingleRX: TRACE("SingleRX"); break;
        case RegOpMode_Mode_CAD:      TRACE("CAD");      break;
        default:                      TRACE("Unknown");  break;
    }
    TRACE(" Mod: ");
    switch (reg.bits.modulation) {
        case RegOpMode_Modulation_FSK:  TRACE("FSK");  break;
        case RegOpMode_Modulation_OOK:  TRACE("OOK");  break;
        case RegOpMode_Modulation_LoRa: TRACE("LoRa"); break;
        default:                        TRACE("?");     break;
    }
    TRACE(" LF:"); TRACE_LN(reg.bits.low_frequency_mode ? "Y" : "N");
    #endif
}

void RadioSX1276::print_lora_irq_flags()
{
    #ifdef RF_DEBUG
    uint8_t flags = read_lora_irq_flags();
    TRACE("LoRa IRQ: ");
    if (flags & LoRaIrqFlag_RxTimeout)       TRACE("RxTimeout ");
    if (flags & LoRaIrqFlag_RxDone)          TRACE("RxDone ");
    if (flags & LoRaIrqFlag_PayloadCrcError) TRACE("CrcError ");
    if (flags & LoRaIrqFlag_ValidHeader)     TRACE("ValidHeader ");
    if (flags & LoRaIrqFlag_TxDone)          TRACE("TxDone ");
    if (flags & LoRaIrqFlag_CadDone)         TRACE("CadDone ");
    if (flags & LoRaIrqFlag_FhssChangeCh)    TRACE("FhssCh ");
    if (flags & LoRaIrqFlag_CadDetected)     TRACE("CadDetected ");
    TRACE_LN("");
    #endif
}

void RadioSX1276::dump_registers()
{
    #ifdef RF_DEBUG
    TRACE_LN("SX1276 Register Dump:");
    for (uint8_t addr = 0x00; addr <= 0x4F; addr++)
    {
        uint8_t value = read_reg((Register)addr);
        TRACE("0x"); TRACE(addr, HEX);
        TRACE(": 0x"); TRACE_LN(value, HEX);
    }
    #endif
}

// =========================================================
// Private
// =========================================================

bool RadioSX1276::set_mode(RegOpMode_Mode mode)
{
    RegOpMode reg;
    reg.raw = read_reg(Register::OP_MODE);
    reg.bits.mode = mode;
    write_reg(Register::OP_MODE, reg.raw);

    // For LoRa mode, wait_for_modeready() only checks the modulation bit, which is
    // already set, so it returns immediately without confirming the mode transition.
    // Poll the mode bits directly until the chip confirms the requested mode.
    if (m_rf_modulation == Modulation::LoRa) {
        uint32_t start = millis();
        while (millis() - start < 100) {
            RegOpMode r;
            r.raw = read_reg(Register::OP_MODE);
            if (r.bits.mode == mode) return true;
            delayMicroseconds(100);
        }
        return false;
    }

    return wait_for_modeready();
}

void RadioSX1276::cs_select()   { digitalWrite(m_cs_pin, LOW);  }
void RadioSX1276::cs_deselect() { digitalWrite(m_cs_pin, HIGH); }

void RadioSX1276::write_reg(Register reg, uint8_t value)
{
    cs_select();
    m_spi.beginTransaction(m_spi_settings);
    m_spi.transfer(uint8_t(reg) | SPI_WRITE_BIT);
    m_spi.transfer(value);
    m_spi.endTransaction();
    cs_deselect();
}

uint8_t RadioSX1276::read_reg(Register reg)
{
    cs_select();
    m_spi.beginTransaction(m_spi_settings);
    m_spi.transfer(uint8_t(reg) & SPI_WRITE_MASK);
    uint8_t value = m_spi.transfer(0x00);
    m_spi.endTransaction();
    cs_deselect();
    return value;
}

void RadioSX1276::read_reg_burst(Register reg, uint8_t *buffer, size_t length)
{
    cs_select();
    m_spi.beginTransaction(m_spi_settings);
    m_spi.transfer(uint8_t(reg) & SPI_WRITE_MASK);
    for (size_t i = 0; i < length; i++) buffer[i] = m_spi.transfer(0x00);
    m_spi.endTransaction();
    cs_deselect();
}

void RadioSX1276::write_reg_burst(Register reg, const uint8_t *buffer, size_t length)
{
    cs_select();
    m_spi.beginTransaction(m_spi_settings);
    m_spi.transfer(uint8_t(reg) | SPI_WRITE_BIT);
    for (size_t i = 0; i < length; i++) m_spi.transfer(buffer[i]);
    m_spi.endTransaction();
    cs_deselect();
}

void RadioSX1276::write_reg_burst_prefix(Register reg, uint8_t prefix, const uint8_t *buffer, size_t length)
{
    cs_select();
    m_spi.beginTransaction(m_spi_settings);
    m_spi.transfer(uint8_t(reg) | SPI_WRITE_BIT);
    m_spi.transfer(prefix);
    for (size_t i = 0; i < length; i++) m_spi.transfer(buffer[i]);
    m_spi.endTransaction();
    cs_deselect();
}

void RadioSX1276::_update_low_data_rate_optimize()
{
    static const uint32_t bw_hz[10] = {7800, 10400, 15600, 20800, 31250, 41700, 62500, 125000, 250000, 500000};
    uint8_t  bw_idx = (uint8_t)m_rf_lora_bw;
    if (bw_idx > 9) bw_idx = 9;
    uint8_t  sf     = (uint8_t)m_rf_sf;
    bool     enable = ((1UL << sf) > (bw_hz[bw_idx] / 62));

    RegModemConfig3 reg;
    reg.raw = read_reg(Register::LR_MODEM_CONFIG3);
    reg.bits.low_data_rate_optimize = enable ? 1 : 0;
    reg.bits.agc_auto_on = m_lora_agc_enabled ? 1 : 0;
    write_reg(Register::LR_MODEM_CONFIG3, reg.raw);
}

uint8_t RadioSX1276::calculate_bandwidth(float bandwidth)
{
    for (int8_t e = 7; e >= 1; e--)
    {
        for (int8_t m = 2; m >= 0; m--)
        {
            float point = RF_CRYSTAL_FREQ_HZ / (((4 * m) + 16) * ((uint32_t)1 << (e + 2)));
            if (fabsf(bandwidth - (point / 1000.0f)) <= 0.5f)
                return (m << 3) | e;
        }
    }
    return 0xFF;
}
