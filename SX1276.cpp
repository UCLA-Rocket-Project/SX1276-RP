#include "SX1276_RP.h"
#include "esp32-hal-gpio.h"
#include "esp32-hal.h"
#include <cstdint>

// frequency calculations
constexpr float sx1276_rp_step = (static_cast<float>(32E6) / (1 << 19));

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

    return true;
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