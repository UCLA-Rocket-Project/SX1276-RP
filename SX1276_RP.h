#ifndef SX1276_RP_H
#define SX1276_RP_H

#include "esp32-hal-spi.h"
#include <Arduino.h>
#include <SPI.h>
#include <cstdint>
#include <stdint.h>
#include <sys/types.h>

#define SX1276_RP_FIFO_MAX_LEN      255

#define SX1276_RP_REG_FIFO          0x00
#define SX1276_RP_REG_OP_MODE       0x01

// sets to:
// Long range mode
// Access LoRa registers page 0x0D: 0x3F
// high frequency mode (assumes 868Mhz - 915 Mhz)
#define SX1276_RP_MODE_REG_DEFAULTS 0b1000'0000

// configure frequency
#define SX1276_RP_REG_FR_MSB        0x06
#define SX1276_RP_REG_FR_MID        0x07
#define SX1276_RP_REG_FR_LSB        0x08
// frequency calculations
constexpr float sx1276_rp_step = (static_cast<float>(32E6) / (1 << 19));
#define SX1276_RP_FREQ_CONFIG_SIZE 3

// configure output power
// TODO: try output power of 17dbm and see if it gives better SNR
#define SX1276_RP_REG_PA_CONFIG    0x09
enum SX1276_RP_TX_POWER : uint8_t { TX_17_DBM = 15, TX_20_DBM = 17 };

#define SX1276_RP_REG_PA_DAC               0x4D

#define SX1276_RP_REG_OCP                  0x0B
#define SX1276_RP_REG_LNA                  0x0C

// page registers
#define SX1276_RP_REG_FIFO_ADDR_PTR        0x0D
#define SX1276_RP_REG_FIFO_TX_BASE_ADDR    0x0E
#define SX1276_RP_REG_FIFO_RX_BASE_ADDR    0x0F
#define SX1276_RP_REG_FIFO_RX_CURRENT_ADDR 0x10

#define SX1276_RP_REG_IRQ_FLAGS_MASK       0x11
#define SX1276_RP_REG_IRQ_FLAGS            0x12
#define IRQ_RX_TIMEOUT_MASK                (1 << 7)
#define IRQ_RX_DONE_MASK                   (1 << 6)
#define IRQ_PAYLOAD_CRC_ERROR_MASK         (1 << 5)
#define IRQ_VALID_HEADER_MASK              (1 << 4)
#define IRQ_TX_DONE_MASK                   (1 << 3)
#define IRQ_CAD_DONE_MASK                  (1 << 2)
#define IRQ_FHSS_CHANGE_CHAN_MASK          (1 << 1)
#define IRQ_CAD_DETECTED_MASK              (1 << 0)

#define SX1276_RP_REG_RX_NB_BYTES          0x13

// status registers
#define SX1276_RP_REG_MODEM_STAT           0x18
#define SX1276_RP_REG_PKT_SNR_VAL          0x19
#define SX1276_RP_REG_PKT_RSSI_VAL         0x1A

// signal configuration registers
#define SX1276_RP_REG_MODEM_CONFIG_1       0x1D
enum SX1276_RP_SIGNAL_BANDWIDTH : uint8_t {
    BW_7_8_KHZ = (0b0000 << 4),
    BW_10_4_KHZ = (0b0001 << 4),
    BW_15_6_KHZ = (0b0010 << 4),
    BW_20_8_KHZ = (0b0011 << 4),
    BW_31_25_KHZ = (0b0100 << 4),
    BW_41_7_KHZ = (0b0101 << 4),
    BW_62_5_KHZ = (0b0110 << 4),
    BW_125_0_KHZ = (0b0111 << 4),
    BW_250_0_KHZ = (0b1000 << 4),
    BW_500_0_KHZ = (0b1001 << 4)
};
enum SX1276_RP_CODING_RATE : uint8_t {
    CR_4_5 = (0b001 << 1),
    CR_4_6 = (0b010 << 1),
    CR_4_7 = (0b011 << 1),
    CR_4_8 = (0b100 << 1),
};
enum SX1276_RP_HEADER_MODE : uint8_t { EXPLICIT = 0, IMPLICIT = 1 };

#define SX1276_RP_REG_MODEM_CONFIG_2 0x1E
enum SX1276_RP_SPREADING_FACTOR : uint8_t {
    SF_6 = (6 << 4),
    SF_7 = (7 << 4),
    SF_8 = (8 << 4),
    SF_9 = (9 << 4),
    SF_10 = (10 << 4),
    SF_11 = (11 << 4),
    SF_12 = (12 << 4)
};
enum SX1276_RP_TX_MODE : uint8_t { TX_MODE_SINGLE = (0 << 3), TX_MODE_CONTINUOUS = (1 << 3) };
enum SX1276_RP_RX_CRC : uint8_t { RX_CRC_DISABLE = (0 << 2), RX_CRC_ENABLE = (1 << 2) };

#define SX1276_RP_REG_MODEM_CONFIG_3 0x26
enum SX1276_RP_LOW_DATA_RATE_OPTIMIZE : uint8_t { LDR_DISABLE = (0 << 3), LDR_ENABLE = (1 << 3) };
enum SX1276_RP_AGC_AUTO_ON : uint8_t { AGC_DISABLE = (0 << 2), AGC_ENABLE = (1 << 2) };

#define SX1276_RP_REG_TX_PAYLOAD_LEN     0x22
#define SX1276_RX_REG_TX_MAX_PAYLOAD_LEN 0x23
#define SX1276_RP_REG_FIFO_RX_BYTE_ADDR  0x25

#define SX1276_RP_REG_SYNC_WORD          0x39

#define SX1276_RP_REG_DIO_MAPPING        0x40

#define SX1276_RP_REG_VERSION            0x42
#define SX1276_RP_REG_VERSION_EXPECTED   0x12

#define SX1276_RP_DEFAULT_SYNC_WORD      0x72

// data transfer
enum SX1276_RP_SPI_TRANSACTION_MODE : uint8_t { SPI_WRITE = (1 << 7), SPI_READ = (0 << 7) };

// config setup
struct SX1276_RP_Config {
    float frequency{915E6};
    uint8_t sync_word{SX1276_RP_DEFAULT_SYNC_WORD};

    // these settings are sort of a mix between clarity of signal and data rate
    // max would be about 67 bytes per second (haha) (should be able to keep most things to
    // that)
    SX1276_RP_CODING_RATE coding_rate{CR_4_7};
    SX1276_RP_SIGNAL_BANDWIDTH signal_bandwidth{BW_62_5_KHZ};
    SX1276_RP_SPREADING_FACTOR spreading_factor{SF_9};
    SX1276_RP_RX_CRC tx_crc{RX_CRC_ENABLE};

    SX1276_RP_TX_POWER tx_power{SX1276_RP_TX_POWER::TX_17_DBM};

    uint8_t inter_enable_flags{IRQ_RX_DONE_MASK | IRQ_PAYLOAD_CRC_ERROR_MASK | IRQ_TX_DONE_MASK};
};

enum sx1276_rp_status {
    SX1276_OK,
    CHIP_VERSION_ERROR,
    SYNC_WORD_SET_ERROR,
    TX_PAYLOAD_MAX_LEN_EXCEEDED,
    RX_CRC_ERROR,
    RX_BUFFER_MAX_LEN_EXCEEDED
};

typedef void (*sx1276_rp_on_rx_intr)(void);

class SX1276_RP {
  public:
    SX1276_RP(
        SPIClass &spi, uint8_t cs, uint8_t rst, uint8_t tx_en, uint8_t rx_en, uint8_t di0,
        SX1276_RP_Config &config, sx1276_rp_on_rx_intr rx_intr_handler = nullptr
    );

    sx1276_rp_status begin();

    void set_coding_rate(SX1276_RP_CODING_RATE new_coding_rate);
    void set_bandwidth(SX1276_RP_SIGNAL_BANDWIDTH new_bandwidth);
    void set_spreading_factor(SX1276_RP_SPREADING_FACTOR new_spreading_factor);

    /**
     * TX Sequence
     * 1. mode stand by
     * 2. tx init
     * 3. write data FIFO
     * 4. mode request tx
     * 5. wait for IRQ done
     *
     * AUTO reversion back to stand by mode
     */
    void begin_packet();
    // NOTE that the total data length should not exceed 256 bytes!
    sx1276_rp_status write(uint8_t tx_byte);
    sx1276_rp_status write(uint8_t tx_buffer[], size_t tx_buffer_size);
    void transmit_packet();

    void put_into_receive_mode();
    size_t read(uint8_t rx_buffer[], size_t rx_buffer_size, sx1276_rp_status &ret_status);

    /**
     * TODO - quick software filtering based on RegFifoRxByteAddr
     * TODO - set up interrupts and check for them
     */

    enum MODE : uint8_t {
        STANDBY_MODE = 0b001,
        TRANSMIT_MODE = 0b011,
        // pg 41: The LoRa continuous reception mode is used in systems which do not have power
        // restrictions or on system where the use of a companion MCU timer is preferred over
        // the radio embedded timeout system We dont have the need for the single reception
        // system, so I dont think we have to implement this
        CONTINUOUS_RECEPTION_MODE = 0b101,
    };

    void attach_radio_intr();
    void detach_radio_intr();

    float get_packet_snr();
    int32_t get_packet_rssi();

  private:
    SPIClass *_spi = nullptr;
    uint8_t _cs{};
    uint8_t _rst{};
    uint8_t _tx_en{};
    uint8_t _rx_en{};
    uint8_t _di0{};
    uint8_t _intr_enable_flags{};

    sx1276_rp_on_rx_intr _rx_intr = nullptr;

    uint8_t _tx_idx{};
    uint8_t _tx_max_len{};

    uint8_t _frequency_config[SX1276_RP_FREQ_CONFIG_SIZE];

    SX1276_RP_Config *_config;
    SPISettings _spi_settings{8000000, MSBFIRST, SPI_MODE0};

    uint8_t _current_tx_idx{};

    // spi read write
    void _write_single(uint8_t addr, uint8_t data);
    uint8_t _read_single(uint8_t addr);

    void _write_burst(uint8_t start_addr, uint8_t tx_buffer[], size_t tx_buffer_len);
    void _read_burst(uint8_t start_addr, uint8_t rx_buffer[], size_t rx_buffer_len);

    void _set_device_mode(MODE mode);
};

#endif