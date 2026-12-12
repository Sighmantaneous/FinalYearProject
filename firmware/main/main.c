#include "esp_log.h"
#include "esp_system.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "lora_phy_sx126x.h"
#include "phy.h"
// #include "radio_con_test.h"

void app_main(void) {
  esp_reset_reason_t reason = esp_reset_reason();
  ESP_LOGI("boot", "reset reason: %d%s", (int)reason,
           reason == ESP_RST_BROWNOUT ? " (BROWNOUT)" : "");

  esp_err_t err = lora_phy_init();
  if (err != ESP_OK) {
    ESP_LOGE("main", "lora_phy_init failed: %s", esp_err_to_name(err));
    return; // stop here; don't run the test on a bad radio
  }
  // radio_con_test();
  /*
    uint32_t counter = 0;
    while (1) {
      uint8_t payload[4] = {counter & 0xFF, (counter >> 8) & 0xFF,
                            (counter >> 16) & 0xFF,
                            (counter >> 24) & 0xFF}; // little-endian

      esp_err_t tx_err = lora_phy_tx(payload, sizeof payload);
      if (tx_err != ESP_OK)
        ESP_LOGE("main", "tx %lu failed: %s", (unsigned long)counter,
                 esp_err_to_name(tx_err));
      else
        ESP_LOGI("main", "tx %lu ok", (unsigned long)counter);

      counter++;
      vTaskDelay(pdMS_TO_TICKS(5000));
    }
  */

  uint8_t buf[PHY_MAX_FRAME];
  phy_rx_info_t info;
  while (1) {
    esp_err_t err = lora_phy_rx(buf, sizeof buf, &info, 10000);
    if (err == ESP_OK) {
      if (err == ESP_OK && info.len >= 4) {
        uint32_t counter = (uint32_t)buf[0] | ((uint32_t)buf[1] << 8) |
                           ((uint32_t)buf[2] << 16) | ((uint32_t)buf[3] << 24);
        ESP_LOGI("main", "rx counter=%lu", (unsigned long)counter);
      }
    }
  }
}
