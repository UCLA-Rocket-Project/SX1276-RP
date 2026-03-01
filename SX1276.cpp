#include "SX1276_RP.h"
#include "esp32-hal-gpio.h"
#include "esp32-hal.h"
#include <cstdint>

SX1276_RP::SX1276_RP(
    SPIClass &spi, uint8_t cs, uint8_t rst, uint8_t tx_en, uint8_t rx_en, float desired_frequency,
    uint8_t sync_word
)
    : _spi(&spi), _cs(cs), _rst(rst), _tx_en(tx_en), _rx_en(rx_en), _sync_word(sync_word) {
    pinMode(_cs, OUTPUT);
    pinMode(_rst, OUTPUT);

    // pg 36: carrier frequency is Fstep * 24 bit Frf value
    uint32_t _frequency_value = static_cast<uint32_t>(desired_frequency / sx1276_rp_step);

    _frequency_config[2] = (_frequency_value & 0xFF);
    _frequency_config[1] = ((_frequency_value >> 8) & 0xFF);
    _frequency_config[0] = ((_frequency_value >> 16) & 0xFF);
}

bool SX1276_RP::begin() {
    // pg 117: Pin 7 should be pulled low for a hundred microseconds, and then released. The user
    // should then wait for 5 ms before using the chip
    digitalWrite(_rst, LOW);
    delayMicroseconds(150);
    digitalWrite(_rst, HIGH);
    delay(10);

    if (_read_single(SX1276_RP_REG_VERSION) != SX1276_RP_REG_VERSION_EXPECTED) {
        return false;
    }

    _set_device_mode(STANDBY);

    _write_single(SX1276_RP_REG_SYNC_WORD, _sync_word);
    if (_read_single(SX1276_RP_REG_SYNC_WORD) != _sync_word) {
        return false;
    }

    _write_burst(SX1276_RP_REG_FR_MSB, _frequency_config, SX1276_RP_FREQ_CONFIG_SIZE);

    // set startup power
    // pg 109: PA_BOOST + next 3 bits ignored + Output power = 15
    _write_single(SX1276_RP_REG_PA_CONFIG, 0b11111111);
    // pg 105
    if (_power == SX1276_RP_TX_POWER::TX_20_DBM) {
        _write_single(SX1276_RP_REG_PA_DAC, (0x10 | 0b111));
        // turn OCP on to 140 mA
        _write_single(SX1276_RP_REG_OCP, (0x20 | 0x11));
    } else {
        // turn OCP on to 100 mA for 17 dbm
        _write_single(SX1276_RP_REG_OCP, (0x20 | 0x0B));
    }

    // HF LNA adjustment
    _write_single(SX1276_RP_REG_LNA, (0b11));

    // enable auto AGC
    _write_single(SX1276_RP_REG_MODEM_CONFIG_3, (LDR_DISABLE | AGC_ENABLE));

    // set cr, bw, and explicit header mode (since our packets vary in size)
    _write_single(SX1276_RP_REG_MODEM_CONFIG_1, (_signal_bw | _coding_rate | EXPLICIT));

    // set sf, enable crc
    _write_single(
        SX1276_RP_REG_MODEM_CONFIG_2, (_spreading_factor | TX_MODE_SINGLE | RX_CRC_ENABLE)
    );

    return true;
}

void SX1276_RP::set_coding_rate(SX1276_RP_CODING_RATE new_coding_rate) {
    uint8_t modem_config_1 = _read_single(SX1276_RP_REG_MODEM_CONFIG_1);

    modem_config_1 &= 0b1111'0001;
    modem_config_1 |= new_coding_rate;

    _write_single(SX1276_RP_REG_MODEM_CONFIG_1, modem_config_1);
}

void SX1276_RP::set_bandwidth(SX1276_RP_SIGNAL_BANDWIDTH new_bandwidth) {
    uint8_t modem_config_1 = _read_single(SX1276_RP_REG_MODEM_CONFIG_1);

    modem_config_1 &= 0b0000'1111;
    modem_config_1 |= new_bandwidth;

    _write_single(SX1276_RP_REG_MODEM_CONFIG_1, modem_config_1);
}

void SX1276_RP::set_spreading_factor(SX1276_RP_SPREADING_FACTOR new_spreading_factor) {
    uint8_t modem_config_2 = _read_single(SX1276_RP_REG_MODEM_CONFIG_2);

    modem_config_2 &= 0b0000'1111;
    modem_config_2 |= new_spreading_factor;

    _write_single(SX1276_RP_REG_MODEM_CONFIG_2, modem_config_2);
}

void SX1276_RP::_write_single(uint8_t addr, uint8_t data) {
    _spi->beginTransaction(_spi_settings);
    digitalWrite(_cs, LOW);
    _spi->transfer((SX1276_RP_SPI_TRANSACTION_MODE::SPI_WRITE | addr));
    _spi->transfer(data);
    digitalWrite(_cs, HIGH);
    _spi->endTransaction();
}

uint8_t SX1276_RP::_read_single(uint8_t addr) {
    digitalWrite(_cs, LOW);
    _spi->beginTransaction(_spi_settings);
    _spi->transfer(SX1276_RP_SPI_TRANSACTION_MODE::SPI_READ | addr);
    uint8_t res = _spi->transfer(0x00);
    _spi->endTransaction();
    digitalWrite(_cs, HIGH);

    return res;
}

void SX1276_RP::_set_device_mode(MODE mode) {
    _write_single(SX1276_RP_REG_OP_MODE, (SX1276_RP_MODE_REG_DEFAULTS | mode));
}

void SX1276_RP::_write_burst(uint8_t start_addr, uint8_t tx_buffer[], size_t tx_buffer_len) {
    digitalWrite(_cs, LOW);
    _spi->beginTransaction(_spi_settings);

    _spi->transfer((SX1276_RP_SPI_TRANSACTION_MODE::SPI_WRITE | start_addr));
    for (int i = 0; i < tx_buffer_len; ++i) {
        _spi->transfer(tx_buffer[i]);
    }

    _spi->endTransaction();
    digitalWrite(_cs, HIGH);
}

void SX1276_RP::_read_burst(uint8_t start_addr, uint8_t rx_buffer[], size_t rx_buffer_len) {
    digitalWrite(_cs, LOW);
    _spi->beginTransaction(_spi_settings);

    _spi->transfer((SX1276_RP_SPI_TRANSACTION_MODE::SPI_READ | start_addr));
    for (int i = 0; i < rx_buffer_len; ++i) {
        rx_buffer[i] = _spi->transfer(0x00);
    }

    _spi->endTransaction();
    digitalWrite(_cs, HIGH);
}