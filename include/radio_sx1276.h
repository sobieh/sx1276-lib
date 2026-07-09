#pragma once

#include <Arduino.h>
#include <SPI.h>

#ifdef RF_DEBUG
    #define TRACE(...) Serial.print(__VA_ARGS__)
    #define TRACE_LN(...) Serial.println(__VA_ARGS__)
#else
    #define TRACE(...)
    #define TRACE_LN(...)
#endif

class RadioSX1276
{
    private:
        static constexpr uint8_t  SPI_WRITE_BIT             = 0x80;
        static constexpr uint8_t  SPI_WRITE_MASK            = 0x7F;

        static constexpr uint8_t  RF_MAX_PACKET_LENGTH_FSK  = 64;
        static constexpr uint8_t  RF_MAX_PACKET_LENGTH_LORA = 255;
        static constexpr float    RF_CRYSTAL_FREQ_MHZ       = 32.0;
        static constexpr float    RF_CRYSTAL_FREQ_KHZ       = 32000.0;
        static constexpr float    RF_CRYSTAL_FREQ_HZ        = 32000000.0;
        static constexpr float    RF_DIV_EXPONENT_F         = float(1 << 19);
        static constexpr float    RF_FREQUENCY_MIN_MHZ      = 137.0;
        static constexpr float    RF_FREQUENCY_MAX_MHZ      = 1020.0;

        enum class Register : uint8_t
        {
            FIFO                  = 0x00,
            OP_MODE               = 0x01,
            BITRATE_MSB           = 0x02,
            BITRATE_LSB           = 0x03,
            FDEV_MSB              = 0x04,
            FDEV_LSB              = 0x05,
            FRF_MSB               = 0x06,
            FRF_MID               = 0x07,
            FRF_LSB               = 0x08,
            PA_CONFIG             = 0x09,
            PA_RAMP               = 0x0A,
            OCP                   = 0x0B,
            LNA                   = 0x0C,
            DIO_MAPPING1          = 0x40,
            DIO_MAPPING2          = 0x41,
            VERSION               = 0x42,
            TCXO                  = 0x4B,
            PA_DAC                = 0x4D,
            FORMER_TEMP           = 0x5B,
            AGC_REF               = 0x61,
            AGC_THRESH1           = 0x62,
            AGC_THRESH2           = 0x63,
            AGC_THRESH3           = 0x64,
            PLL                   = 0x70,

            LR_FIFO_ADDR_PTR      = 0x0D,
            LR_FIFO_TX_BASE_ADDR  = 0x0E,
            LR_FIFO_RX_BASE_ADDR  = 0x0F,
            LR_FIFO_RX_CURR_ADDR  = 0x10,
            LR_IRQ_FLAGS_MASK     = 0x11,
            LR_IRQ_FLAGS          = 0x12,
            LR_RX_NB_BYTES        = 0x13,
            LR_RX_HEADER_CNT_MSB  = 0x14,
            LR_RX_HEADER_CNT_LSB  = 0x15,
            LR_RX_PKT_CNT_MSB     = 0x16,
            LR_RX_PKT_CNT_LSB     = 0x17,
            LR_MODEM_STAT         = 0x18,
            LR_PKT_SNR_VALUE      = 0x19,
            LR_PKT_RSSI_VALUE     = 0x1A,
            LR_RSSI_VALUE         = 0x1B,
            LR_HOP_CHANNEL        = 0x1C,
            LR_MODEM_CONFIG1      = 0x1D,
            LR_MODEM_CONFIG2      = 0x1E,
            LR_SYMB_TIMEOUT_LSB   = 0x1F,
            LR_PREAMBLE_MSB       = 0x20,
            LR_PREAMBLE_LSB       = 0x21,
            LR_PAYLOAD_LENGTH     = 0x22,
            LR_MAX_PAYLOAD_LENGTH = 0x23,
            LR_HOP_PERIOD         = 0x24,
            LR_FIFO_RX_BYTE_ADDR  = 0x25,
            LR_MODEM_CONFIG3      = 0x26,
            LR_FEI_MSB            = 0x28,
            LR_FEI_MID            = 0x29,
            LR_FEI_LSB            = 0x2A,
            LR_RSSI_WIDEBAND      = 0x2C,
            LR_DETECT_OPTIMIZE    = 0x31,
            LR_INVERT_IQ          = 0x33,
            LR_DETECTION_THRESHOLD= 0x37,
            LR_SYNC_WORD          = 0x39,

            FSK_RX_CONFIG         = 0x0D,
            FSK_RSSI_CONFIG       = 0x0E,
            FSK_RSSI_COLLISION    = 0x0F,
            FSK_RSSI_THRESH       = 0x10,
            FSK_RSSI_VALUE        = 0x11,
            FSK_RX_BW             = 0x12,
            FSK_AFC_BW            = 0x13,
            FSK_OOK_PEAK          = 0x14,
            FSK_OOK_FIX           = 0x15,
            FSK_OOK_AVG           = 0x16,
            FSK_AFC_FEI           = 0x1A,
            FSK_AFC_MSB           = 0x1B,
            FSK_AFC_LSB           = 0x1C,
            FSK_FEI_MSB           = 0x1D,
            FSK_FEI_LSB           = 0x1E,
            FSK_PREAMBLE_DETECT   = 0x1F,
            FSK_RX_TIMEOUT1       = 0x20,
            FSK_RX_TIMEOUT2       = 0x21,
            FSK_RX_TIMEOUT3       = 0x22,
            FSK_RX_DELAY          = 0x23,
            FSK_OSC               = 0x24,
            FSK_PREAMBLE_MSB      = 0x25,
            FSK_PREAMBLE_LSB      = 0x26,
            FSK_SYNC_CONFIG       = 0x27,
            FSK_SYNC_WORD1        = 0x28,
            FSK_SYNC_WORD2        = 0x29,
            FSK_SYNC_WORD3        = 0x2A,
            FSK_SYNC_WORD4        = 0x2B,
            FSK_SYNC_WORD5        = 0x2C,
            FSK_SYNC_WORD6        = 0x2D,
            FSK_SYNC_WORD7        = 0x2E,
            FSK_SYNC_WORD8        = 0x2F,
            FSK_PACKET_CONFIG1    = 0x30,
            FSK_PACKET_CONFIG2    = 0x31,
            FSK_PAYLOAD_LENGTH    = 0x32,
            FSK_NODE_ADDRESS      = 0x33,
            FSK_BROADCAST_ADDR    = 0x34,
            FSK_FIFO_THRESH       = 0x35,
            FSK_SEQ_CONFIG1       = 0x36,
            FSK_SEQ_CONFIG2       = 0x37,
            FSK_TIMER_RESOL       = 0x38,
            FSK_TIMER1_COEF       = 0x39,
            FSK_TIMER2_COEF       = 0x3A,
            FSK_IMAGE_CAL         = 0x3B,
            FSK_TEMP              = 0x3C,
            FSK_LOW_BAT           = 0x3D,
            FSK_IRQ_FLAGS1        = 0x3E,
            FSK_IRQ_FLAGS2        = 0x3F
        };

        enum IrqFlags1 : uint8_t
        {
            IrqFlag_ModeReady        = 0x80,
            IrqFlag_RxReady          = 0x40,
            IrqFlag_TxReady          = 0x20,
            IrqFlag_PLLLock          = 0x10,
            IrqFlag_Rssi             = 0x08,
            IrqFlag_Timeout          = 0x04,
            IrqFlag_PreambleDetect   = 0x02,
            IrqFlag_SyncAddressMatch = 0x01
        };

        enum IrqFlags2 : uint8_t
        {
            IrqFlag2_FifoFull     = 0x80,
            IrqFlag2_FifoEmpty    = 0x40,
            IrqFlag2_FifoLevel    = 0x20,
            IrqFlag2_FifoOverrun  = 0x10,
            IrqFlag2_PacketSent   = 0x08,
            IrqFlag2_PayloadReady = 0x04,
            IrqFlag2_CrcOk        = 0x02,
            IrqFlag2_LowBat       = 0x01
        };

        union RegOCP {
            uint8_t raw;
            struct { uint8_t ocp_trim : 5; uint8_t ocp_on : 1; uint8_t reserved : 2; } bits;
        };

        union RegOpMode {
            uint8_t raw;
            struct {
                uint8_t mode               : 3;
                uint8_t low_frequency_mode : 1;
                uint8_t reserved           : 1;
                uint8_t modulation         : 3;
            } bits;
        };

        enum RegOpMode_Modulation {
            RegOpMode_Modulation_FSK  = 0b000,
            RegOpMode_Modulation_OOK  = 0b001,
            RegOpMode_Modulation_LoRa = 0b100,
        };

        enum RegOpMode_Mode {
            RegOpMode_Mode_Sleep    = 0b000,
            RegOpMode_Mode_Standby  = 0b001,
            RegOpMode_Mode_SynthTX  = 0b010,
            RegOpMode_Mode_TX       = 0b011,
            RegOpMode_Mode_SynthRX  = 0b100,
            RegOpMode_Mode_RX       = 0b101,
            RegOpMode_Mode_SingleRX = 0b110,
            RegOpMode_Mode_CAD      = 0b111,
        };

        union RegPktConfig1 {
            uint8_t raw;
            struct {
                uint8_t crc_whitening_type : 1;
                uint8_t address_filtering  : 2;
                uint8_t crc_autoclear_off  : 1;
                uint8_t crc_on             : 1;
                uint8_t dc_free            : 2;
                uint8_t packet_format      : 1;
            } bits;
        };

        union RegPktConfig2 {
            uint8_t raw;
            struct {
                uint8_t payload_length_msb : 3;
                uint8_t beacon             : 1;
                uint8_t io_home_powerframe : 1;
                uint8_t io_home_on         : 1;
                uint8_t data_mode          : 1;
                uint8_t unused             : 1;
            } bits;
        };

        union RegPaConfig {
            uint8_t raw;
            struct { uint8_t output_power : 4; uint8_t max_power : 3; uint8_t pa_select : 1; } bits;
        };

        union RegPaRamp {
            uint8_t raw;
            struct {
                uint8_t pa_ramp            : 4;
                uint8_t reserved1          : 1;
                uint8_t modulation_shaping : 2;
                uint8_t reserved2          : 1;
            } bits;
        };

        union RegLna {
            uint8_t raw;
            struct {
                uint8_t lna_boost_hf : 2;
                uint8_t reserved     : 1;
                uint8_t lna_boost_lf : 2;
                uint8_t lna_gain     : 3;
            } bits;
        };

        union RegModemConfig1 {
            uint8_t raw;
            struct {
                uint8_t implicit_header_mode_on : 1;
                uint8_t coding_rate             : 3;
                uint8_t bw                      : 4;
            } bits;
        };

        union RegModemConfig2 {
            uint8_t raw;
            struct {
                uint8_t symb_timeout_msb   : 2;
                uint8_t rx_payload_crc_on  : 1;
                uint8_t tx_continuous_mode : 1;
                uint8_t spreading_factor   : 4;
            } bits;
        };

        union RegModemConfig3 {
            uint8_t raw;
            struct {
                uint8_t reserved               : 2;
                uint8_t agc_auto_on            : 1;
                uint8_t low_data_rate_optimize : 1;
                uint8_t unused                 : 4;
            } bits;
        };

        union RegSyncConfig {
            uint8_t raw;
            struct {
                uint8_t sync_size            : 3;
                uint8_t reserved             : 1;
                uint8_t sync_on              : 1;
                uint8_t preamble_polarity    : 1;
                uint8_t auto_restart_rx_mode : 2;
            } bits;
        };

        union RegOokPeak {
            uint8_t raw;
            struct {
                uint8_t ook_peak_thresh_dec  : 3;
                uint8_t ook_peak_thresh_step : 3;
                uint8_t ook_thresh_type      : 2;
            } bits;
        };

        union RegOokAvg {
            uint8_t raw;
            struct {
                uint8_t reserved            : 4;
                uint8_t ook_avg_thresh_filt : 2;
                uint8_t ook_avg_offset      : 2;
            } bits;
        };

        union RegImageCal {
            uint8_t raw;
            struct {
                uint8_t temp_monitor_off       : 1;
                uint8_t temp_threshold         : 2;
                uint8_t temp_monitor_indicator : 1;
                uint8_t reserved               : 1;
                uint8_t image_cal_running      : 1;
                uint8_t image_cal_start        : 1;
                uint8_t auto_image_cal_on      : 1;
            } bits;
        };

        union RegDioMapping1 {
            uint8_t raw;
            struct {
                uint8_t dio3_mapping : 2;
                uint8_t dio2_mapping : 2;
                uint8_t dio1_mapping : 2;
                uint8_t dio0_mapping : 2;
            } bits;
        };

        union RegDioMapping2 {
            uint8_t raw;
            struct {
                uint8_t preamble_detect : 1;
                uint8_t reserved        : 3;
                uint8_t dio4_mapping    : 2;
                uint8_t dio5_mapping    : 2;
            } bits;
        };

        union RegRxConfig {
            uint8_t raw;
            struct {
                uint8_t rx_trigger              : 3;
                uint8_t agc_auto_on             : 1;
                uint8_t afc_auto_on             : 1;
                uint8_t restart_rx_with_pll     : 1;
                uint8_t restart_rx_no_pll       : 1;
                uint8_t restart_rx_on_collision : 1;
            } bits;
        };

        union RegFifoThresh {
            uint8_t raw;
            struct {
                uint8_t tx_threshold       : 7;
                uint8_t tx_start_condition : 1;
            } bits;
        };

        union RegInvertIQ {
            uint8_t raw;
            struct {
                uint8_t reserved  : 6;
                uint8_t invert_iq : 1;
                uint8_t reserved2 : 1;
            } bits;
        };

    public:
        enum class RxTrigger : uint8_t
        {
            None          = 0b000,
            RSSI          = 0b001,
            Preamble      = 0b110,
            RSSI_Preamble = 0b111
        };

        enum class AddressFiltering : uint8_t
        {
            None                  = 0b00,
            NodeAddress           = 0b01,
            NodeAddress_Broadcast = 0b10
        };

        enum class PacketEncoding : uint8_t
        {
            NRZ        = 0b00,
            Manchester = 0b01,
            Whitening  = 0b10
        };

        enum class Modulation : uint8_t { FSK, OOK, LoRa };

        enum class WhiteningMode : uint8_t { CCITT = 0, IBM = 1 };

        enum class PacketType { Fixed = 0, Variable = 1 };

        enum class Status : uint8_t
        {
            Success = 0,
            Invalid_Frequency_Deviation,
            Invalid_Bandwidth,
            Invalid_Bitrate,
            Invalid_Modulation,
            Invalid_Frequency,
            Invalid_Power,
            Invalid_SyncWord_Length,
            Invalid_LNA_Gain,
            Invalid_Packet_Length,
            Invalid_Fifo_Threshold,
            Invalid_Preamble_Length,
            Bitrate_Not_Set,
            SPI_Error,
            Unsupported_Modulation,
            Mode_Transition_Failed
        };

        enum class LoRaBandwidth : uint8_t
        {
            BW_7_8kHz   = 0,
            BW_10_4kHz  = 1,
            BW_15_6kHz  = 2,
            BW_20_8kHz  = 3,
            BW_31_25kHz = 4,
            BW_41_7kHz  = 5,
            BW_62_5kHz  = 6,
            BW_125kHz   = 7,
            BW_250kHz   = 8,
            BW_500kHz   = 9
        };

        enum class SpreadingFactor : uint8_t
        {
            SF6  = 6,
            SF7  = 7,
            SF8  = 8,
            SF9  = 9,
            SF10 = 10,
            SF11 = 11,
            SF12 = 12
        };

        enum class CodingRate : uint8_t
        {
            CR_4_5 = 1,
            CR_4_6 = 2,
            CR_4_7 = 3,
            CR_4_8 = 4
        };

        // NOTE: FSK and OOK shaping values share the same bit patterns in RegPaRamp.
        enum DataShaping
        {
            None             = 0b00,
            FSK_Gaussian_1_0 = 0b01,
            FSK_Gaussian_0_5 = 0b10,
            FSK_Gaussian_0_3 = 0b11,
            OOK_Filter_BR    = 0b01,
            OOK_Filter_2BR   = 0b10,
        };

        enum class OokThresholdType : uint8_t { Fixed = 0b00, Peak = 0b01, Average = 0b10 };

        enum class OokPeakStep : uint8_t
        {
            Step_0_5dB = 0b000,
            Step_1_0dB = 0b001,
            Step_1_5dB = 0b010,
            Step_2_0dB = 0b011,
            Step_3_0dB = 0b100,
            Step_4_0dB = 0b101,
            Step_5_0dB = 0b110,
            Step_6_0dB = 0b111
        };

        enum class OokPeakDecrement : uint8_t
        {
            OncePerChip     = 0b000,
            OnceEvery2Chips = 0b001,
            OnceEvery4Chips = 0b010,
            OnceEvery8Chips = 0b011,
            TwicePerChip    = 0b100,
            FourPerChip     = 0b101,
            EightPerChip    = 0b110,
            SixteenPerChip  = 0b111
        };

        enum class OokAvgOffset : uint8_t
        {
            Offset_0dB = 0b00,
            Offset_2dB = 0b01,
            Offset_4dB = 0b10,
            Offset_6dB = 0b11
        };

        enum class OokAvgFilter : uint8_t
        {
            ChipRate_Over_32Pi = 0b00,
            ChipRate_Over_8Pi  = 0b01,
            ChipRate_Over_4Pi  = 0b10,
            ChipRate_Over_2Pi  = 0b11
        };

        enum LoRaIrqFlags : uint8_t
        {
            LoRaIrqFlag_CadDetected     = 0x01,
            LoRaIrqFlag_FhssChangeCh    = 0x02,
            LoRaIrqFlag_CadDone         = 0x04,
            LoRaIrqFlag_TxDone          = 0x08,
            LoRaIrqFlag_ValidHeader     = 0x10,
            LoRaIrqFlag_PayloadCrcError = 0x20,
            LoRaIrqFlag_RxDone          = 0x40,
            LoRaIrqFlag_RxTimeout       = 0x80
        };

        enum class Dio0Mode : uint8_t
        {
            PayloadReady_PacketSent = 0b00,
            CrcOk                   = 0b01,
            TempChange_LowBat       = 0b10
        };

        enum class Dio1Mode : uint8_t
        {
            FifoLevel = 0b00,
            FifoEmpty = 0b01,
            FifoFull  = 0b10
        };

        enum class Dio0ModeLoRa : uint8_t
        {
            RxDone  = 0b00,
            TxDone  = 0b01,
            CadDone = 0b10
        };

        enum class Dio1ModeLoRa : uint8_t
        {
            RxTimeout         = 0b00,
            FhssChangeChannel = 0b01,
            CadDetected       = 0b10
        };

    public:
        RadioSX1276(SPIClass &spi, uint8_t cs_pin, uint8_t reset_pin, uint8_t dio0_pin, uint8_t dio1_pin);

        void init();

        Status setup_fsk(float frequency, float bitrate, float fdev, float bandwidth);
        Status setup_ook(float frequency, float bitrate, float bandwidth);
        Status setup_lora(float frequency, LoRaBandwidth bw, SpreadingFactor sf, CodingRate cr);

        Status set_frequency(float frequency_mhz);
        Status set_deviation(float fdev_khz);
        Status set_bandwidth(float bandwidth_khz);
        Status set_bitrate(float bitrate_kbps);
        Status set_modulation(Modulation mod);
        Status set_overcurrent_protection(uint8_t imax_ma, bool enable = true);
        Status set_address_filtering(AddressFiltering mode, uint8_t address = 0);
        Status set_packet_encoding(PacketEncoding encoding);
        Status set_data_shaping(DataShaping shaping);
        Status set_power(int8_t power_dbm, bool pa_boost = true);
        Status set_lna(uint8_t gain, bool boost_hf = false);
        Status set_crc(bool enable);
        Status set_whitening_mode(WhiteningMode mode);
        Status set_syncword(const uint8_t *sync_word, size_t length);
        Status set_packet_type(PacketType type, uint16_t max_length = 0);
        Status set_preamble_length(uint16_t bits);
        Status set_image_auto_calibration(bool enable);
        Status set_rx_trigger(RxTrigger trigger, bool agc = true, bool afc = false);
        Status set_fifo_threshold(uint8_t threshold, bool tx_start_condition = false);
        Status set_dio0_mode(Dio0Mode mode);
        Status set_dio1_mode(Dio1Mode mode);
        Status set_lora_dio0_mode(Dio0ModeLoRa mode);
        Status set_lora_dio1_mode(Dio1ModeLoRa mode);
        Status set_lora_bandwidth(LoRaBandwidth bw);
        Status set_lora_spreading_factor(SpreadingFactor sf);
        Status set_lora_coding_rate(CodingRate cr);
        Status set_lora_iq_inversion(bool enable);
        Status set_ook_threshold_type(OokThresholdType type);
        Status set_ook_fixed_threshold(uint8_t threshold);
        Status set_ook_peak_config(OokPeakStep step, OokPeakDecrement decrement);
        Status set_ook_average_config(OokAvgOffset offset, OokAvgFilter filter);

        Status transmit(const uint8_t *data, uint8_t length);
        Status receive(uint8_t *buffer, size_t buffer_size, uint8_t &received_length);
        Status read_fifo(uint8_t *buffer, size_t length);
        Status write_fifo(const uint8_t *buffer, size_t length);
        Status write_fifo_prefix_length(const uint8_t *buffer, size_t length);

        bool sleep();
        bool standby();
        bool start_rx();
        bool start_tx();
        bool wait_for_modeready();
        bool is_image_calibration_running();

        uint8_t read_fifo();
        uint8_t read_irq1_flags();
        uint8_t read_irq2_flags();
        uint8_t read_lora_irq_flags();
        uint8_t read_raw_reg(uint8_t addr);

        int16_t get_packet_rssi();
        float   get_packet_snr();

        void clear_lora_irq_flags(uint8_t flags = 0xFF);
        void handle_dio0_irq();
        void handle_dio0();
        void set_image_calibration(bool disable_temp_monitor = true, bool auto_calibrate = false);
        void start_image_calibration();
        void dump_registers();
        void print_irq_flags();
        void print_opmode();
        void print_lora_irq_flags();
        void set_dio0_interrupt(void (*func)(void));
        void set_dio1_interrupt(void (*func)(void));
        void set_on_packet_sent(void (*func)(void));
        void set_on_payload_ready(void (*func)(void));

    private:
        bool    set_mode(RegOpMode_Mode mode);
        void    cs_select();
        void    cs_deselect();
        void    write_reg(Register reg, uint8_t value);
        uint8_t read_reg(Register reg);
        void    read_reg_burst(Register reg, uint8_t *buffer, size_t length);
        void    write_reg_burst(Register reg, const uint8_t *buffer, size_t length);
        void    write_reg_burst_prefix(Register reg, uint8_t prefix, const uint8_t *buffer, size_t length);
        void    _update_low_data_rate_optimize();
        void    write_frequency_reg(float frequency_mhz);
        uint8_t calculate_bandwidth(float bandwidth);

    private:
        SPISettings m_spi_settings = SPISettings(2000000, MSBFIRST, SPI_MODE0);

        SPIClass &m_spi;
        uint8_t   m_cs_pin;
        uint8_t   m_reset_pin;
        uint8_t   m_dio0_pin;
        uint8_t   m_dio1_pin;

        Modulation    m_rf_modulation;
        float         m_rf_frequency;
        float         m_rf_bitrate;
        float         m_rf_bandwidth;
        PacketType    m_rf_packet_type;
        uint16_t      m_rf_fixed_packet_length;
        LoRaBandwidth m_rf_lora_bw;
        SpreadingFactor m_rf_sf;
        bool           m_lora_agc_enabled = true;

        void (*on_packet_sent)()    = nullptr;
        void (*on_payload_ready)()  = nullptr;

        volatile bool m_dio0_pending = false;
};
