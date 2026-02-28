#include "SX1276_RP.h"
#include "esp32-hal-gpio.h"
#include "esp32-hal.h"
#include <cstdint>

SX1276_RP::SX1276_RP(SPIClass &spi, uint8_t cs, uint8_t rst, uint8_t sync_word)
    : _spi(&spi), _cs(cs), _rst(rst), _sync_word(sync_word) {
    pinMode(_cs, OUTPUT);
    pinMode(_rst, OUTPUT);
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

    _write_single(SX1276_RP_REG_SYNC_WORD, _sync_word);
    if (_read_single(SX1276_RP_REG_SYNC_WORD) != _sync_word) {
        return false;
    }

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