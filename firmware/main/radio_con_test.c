#include "radio_con_test.h"
#include "esp_err.h"
#include "esp_log.h"
#include "lora_phy_sx126x.h"
#include <stddef.h>
#include <stdint.h>

static void test_sync_write(void) {
  const uint8_t pub[2] = {0x34, 0x44};
  const uint8_t priv[2] = {0x14, 0x24};
  uint8_t msb, lsb;
  esp_err_t err;

  err = lora_phy_write_reg(0x0740, pub, 2);
  if (err != ESP_OK) {
    ESP_LOGE("radio", "Write pub %s", esp_err_to_name(err));
    return;
  }

  err = lora_phy_read_reg(0x740, &msb);
  if (err == ESP_OK) {
    err = lora_phy_read_reg(0x0741, &lsb);
  }
  if (err != ESP_OK) {
    ESP_LOGE("radio", "readback: %s", esp_err_to_name(err));
    return;
  }
  ESP_LOGI("radio", "wrote 0x3444, read 0x%02X%02X (%s)", msb, lsb,
           (msb == 0x34 && lsb == 0x44) ? "PASS" : "FAIL");

  err = lora_phy_write_reg(0x0740, priv, 2); // restore default
  if (err != ESP_OK) {
    ESP_LOGE("radio", "write priv: %s", esp_err_to_name(err));
    return;
  }
}

static void test_standby(void) {
  uint8_t st;
  esp_err_t err = lora_phy_set_standby(STDBY_XOSC);
  if (err == ESP_OK) {
    err = lora_phy_get_status(&st);
  }
  if (err != ESP_OK) {
    ESP_LOGE("radio", "xosc: %s", esp_err_to_name(err));
    return;
  }
  ESP_LOGI("radio", "after STDBY_XOSC mode=%d (expect 3)", (st >> 4) & 7);

  err = lora_phy_set_standby(STDBY_RC);
  if (err == ESP_OK) {
    err = lora_phy_get_status(&st);
  }
  if (err != ESP_OK) {
    ESP_LOGE("radio", "rc: %s", esp_err_to_name(err));
    return;
  }
  ESP_LOGI("radio", "after STDBY_RC mode=%d (expect 2)", (st >> 4) & 7);
}
void radio_con_test(void) {

  lora_phy_gpio_setup();
  esp_err_t err = lora_phy_spi_setup();
  if (err != ESP_OK) {
    ESP_LOGE("radio", "spi_setup: %s", esp_err_to_name(err));
    return;
  }
  err = lora_phy_radio_reset();
  if (err != ESP_OK) {
    ESP_LOGE("radio", "reset: %s", esp_err_to_name(err));
    return;
  }
  uint8_t st;
  err = lora_phy_get_status(&st);
  if (err == ESP_OK) {
    ESP_LOGI("radio", "status=0x%02X mode=%d (expect 2)", st, (st >> 4) & 7);
  } else {
    ESP_LOGE("radio", "get_status: %s", esp_err_to_name(err));
  }

  uint8_t msb, lsb;
  err = lora_phy_read_reg(0x0740, &msb);
  if (err != ESP_OK) {
    ESP_LOGE("radio", "read 0x0740: %s", esp_err_to_name(err));
    return;
  }
  err = lora_phy_read_reg(0x0741, &lsb);
  if (err != ESP_OK) {
    ESP_LOGE("radio", "read 0x0741: %s", esp_err_to_name(err));
    return;
  }

  ESP_LOGI("radio", "sync_word=0x%02X%02X (expect 0x1424)", msb, lsb);
  test_sync_write();
  test_standby();
}
