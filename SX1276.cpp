#include "Arduino.h"
#include "SX1276_RP.h"
#include "esp32-hal-gpio.h"
#include "esp32-hal.h"
#include "pins_arduino.h"
#include <cstdint>

SX1276_RP::SX1276_RP(
    SPIClass &spi, uint8_t cs, uint8_t rst, uint8_t tx_en, uint8_t rx_en, uint8_t di0,
    SX1276_RP_Config &config, sx1276_rp_on_rx_intr rx_intr_handler
)
    : _spi(&spi), _cs(cs), _rst(rst), _tx_en(tx_en), _rx_en(rx_en), _tx_idx(0), _tx_max_len(0),
      _config(&config), _current_tx_idx(0), _di0(di0), _rx_intr(rx_intr_handler) {

    pinMode(_cs, OUTPUT);
    pinMode(_rst, OUTPUT);
    pinMode(_tx_en, OUTPUT);
    pinMode(_rx_en, OUTPUT);

    // pg 36: carrier frequency is Fstep * 24 bit Frf value
    uint32_t _frequency_value = static_cast<uint32_t>(_config->frequency / sx1276_rp_step);

    _frequency_config[2] = (_frequency_value & 0xFF);
    _frequency_config[1] = ((_frequency_value >> 8) & 0xFF);
    _frequency_config[0] = ((_frequency_value >> 16) & 0xFF);
}

sx1276_rp_status SX1276_RP::begin() {
    // pg 117: Pin 7 should be pulled low for a hundred microseconds, and then released. The user
    // should then wait for 5 ms before using the chip
    digitalWrite(_rst, LOW);
    delayMicroseconds(150);
    digitalWrite(_rst, HIGH);
    delay(10);

    if (_read_single(SX1276_RP_REG_VERSION) != SX1276_RP_REG_VERSION_EXPECTED) {
        return CHIP_VERSION_ERROR;
    }

    _set_device_mode(STANDBY_MODE);

    _write_single(SX1276_RP_REG_SYNC_WORD, _config->sync_word);
    if (_read_single(SX1276_RP_REG_SYNC_WORD) != _config->sync_word) {
        return SYNC_WORD_SET_ERROR;
    }

    _write_burst(SX1276_RP_REG_FR_MSB, _frequency_config, SX1276_RP_FREQ_CONFIG_SIZE);

    // set startup power
    // pg 109: PA_BOOST + next 3 bits ignored + Output power = 15
    _write_single(SX1276_RP_REG_PA_CONFIG, 0b11111111);
    // pg 105
    if (_config->tx_power == SX1276_RP_TX_POWER::TX_20_DBM) {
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
    _write_single(
        SX1276_RP_REG_MODEM_CONFIG_1, (_config->signal_bandwidth | _config->coding_rate | EXPLICIT)
    );

    // set sf, enable crc
    _write_single(
        SX1276_RP_REG_MODEM_CONFIG_2, (_config->spreading_factor | TX_MODE_SINGLE | _config->tx_crc)
    );

    // the LORA only ever operates in half-duplex, so both TX and RX can use the full buffer
    _write_single(SX1276_RP_REG_FIFO_RX_BASE_ADDR, 0);
    _write_single(SX1276_RP_REG_FIFO_TX_BASE_ADDR, 0);

    _write_single(SX1276_RP_REG_IRQ_FLAGS_MASK, _intr_enable_flags);

    // register the RxDone mapping on DI0
    _write_single(SX1276_RP_REG_DIO_MAPPING, 0);

    attach_radio_intr();

    return SX1276_OK;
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

void SX1276_RP::begin_packet() {
    _set_device_mode(STANDBY_MODE);

    // point the fifo addr resgiter at the base of the TX buffer
    _write_single(SX1276_RP_REG_FIFO_ADDR_PTR, 0);

    _write_single(SX1276_RP_REG_TX_PAYLOAD_LEN, 0);
    _tx_idx = 0;
}

sx1276_rp_status SX1276_RP::write(uint8_t byte) {
    if (_tx_idx + 1 > SX1276_RP_FIFO_MAX_LEN) {
        return TX_PAYLOAD_MAX_LEN_EXCEEDED;
    }

    _write_single(SX1276_RP_REG_FIFO, byte);
    _tx_idx++;
    return SX1276_OK;
}

// write usually returns the length, but there is nothing about the write failing here, so I am
// going to ignore that possibility
sx1276_rp_status SX1276_RP::write(uint8_t tx_buffer[], size_t tx_buffer_size) {
    if (_tx_idx + tx_buffer_size > SX1276_RP_FIFO_MAX_LEN) {
        return TX_PAYLOAD_MAX_LEN_EXCEEDED;
    }

    _write_burst(SX1276_RP_REG_FIFO, tx_buffer, tx_buffer_size);
    _tx_idx += tx_buffer_size;
    return SX1276_OK;
}

void SX1276_RP::transmit_packet() {
    _write_single(SX1276_RP_REG_TX_PAYLOAD_LEN, _tx_idx);

    digitalWrite(_tx_en, HIGH);
    digitalWrite(_rx_en, LOW);

    _set_device_mode(TRANSMIT_MODE);

    // spin until the transmission is done
    while ((_read_single(SX1276_RP_REG_IRQ_FLAGS) & IRQ_TX_DONE_MASK) == 0)
        ;

    // clear the TX done flag
    _write_single(SX1276_RP_REG_IRQ_FLAGS, IRQ_TX_DONE_MASK);

    digitalWrite(_tx_en, LOW);
    digitalWrite(_rx_en, HIGH);
}

void SX1276_RP::put_into_receive_mode() {
    _set_device_mode(CONTINUOUS_RECEPTION_MODE);
    _write_single(SX1276_RP_REG_FIFO_ADDR_PTR, 0);
}

size_t SX1276_RP::read(uint8_t rx_buffer[], size_t rx_buffer_size, sx1276_rp_status &ret_status) {
    // assume that this will be triggered by the IRQ, so we are going to continue this
    uint8_t payload_size = _read_single(SX1276_RP_REG_RX_NB_BYTES);
    ret_status = SX1276_OK;

    if (payload_size > rx_buffer_size) {
        ret_status = RX_BUFFER_MAX_LEN_EXCEEDED;
        payload_size = 0;
    } else if (_read_single(SX1276_RP_REG_IRQ_FLAGS) & IRQ_PAYLOAD_CRC_ERROR_MASK) {
        ret_status = RX_CRC_ERROR;
        payload_size = 0;
    } else {
        _write_single(
            SX1276_RP_REG_FIFO_ADDR_PTR, _read_single(SX1276_RP_REG_FIFO_RX_CURRENT_ADDR)
        );
        _read_burst(SX1276_RP_REG_FIFO, rx_buffer, payload_size);
    }

    // reset the IRQ flags
    _write_single(SX1276_RP_REG_IRQ_FLAGS, (IRQ_RX_DONE_MASK | IRQ_PAYLOAD_CRC_ERROR_MASK));

    // reset the FIFO address
    // this is something that I have to end up testing for myself, I should not trust this just yet
    // this unfortunately means that the LoRa cannot fly at TR :(
    _write_single(SX1276_RP_REG_FIFO_ADDR_PTR, 0);

    // the alternative method of resetting this is to move into standby at the end, and wait for

    return payload_size;
}

void SX1276_RP::attach_radio_intr() {
    if (_rx_intr)
        return;
    attachInterrupt(digitalPinToInterrupt(_di0), _rx_intr, RISING);
}

void SX1276_RP::detach_radio_intr() { detachInterrupt(digitalPinToInterrupt(_di0)); }

float SX1276_RP::get_packet_snr() {
    return (static_cast<float>(_read_single(SX1276_RP_REG_PKT_SNR_VAL)) / 4);
}

int32_t SX1276_RP::get_packet_rssi() {
    // assume we only use high frequency
    return -157 + _read_single(SX1276_RP_REG_PKT_RSSI_VAL);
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