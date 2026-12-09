#ifndef LORA_PHY_SX126X_H
#define LORA_PHY_SX126X_H

#include "esp_err.h"
#include "phy.h"
#include <stddef.h>
#include <stdint.h>

#define STDBY_RC 0x00
#define STDBY_XOSC 0x01

esp_err_t lora_phy_gpio_setup(void);
esp_err_t lora_phy_spi_setup(void);
esp_err_t lora_phy_radio_reset(void);

esp_err_t lora_phy_get_status(uint8_t *status);
esp_err_t lora_phy_read_reg(uint16_t addr, uint8_t *val);
esp_err_t lora_phy_write_reg(uint16_t addr, const uint8_t *data, size_t n);
esp_err_t lora_phy_set_standby(uint8_t cfg);
esp_err_t lora_phy_init(void);
esp_err_t lora_phy_tx(const uint8_t *buf, size_t len);
esp_err_t lora_phy_rx(uint8_t *buf, size_t cap, phy_rx_info_t *info,
                      uint32_t timeout_ms);

#endif
