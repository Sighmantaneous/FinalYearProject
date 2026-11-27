#include "esp_log.h"
#include "esp_system.h"
#include "lora_phy_sx126x.h"
#include "radio_con_test.h"

void app_main(void) {
  esp_reset_reason_t reason = esp_reset_reason();
  ESP_LOGI("boot", "reset reason: %d%s", (int)reason,
           reason == ESP_RST_BROWNOUT ? " (BROWNOUT)" : "");

  esp_err_t err = lora_phy_init();
  if (err != ESP_OK) {
    ESP_LOGE("main", "lora_phy_init failed: %s", esp_err_to_name(err));
    return; // stop here; don't run the test on a bad radio
  }
  radio_con_test();
}
