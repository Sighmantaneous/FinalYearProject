idf_component_register(
  SRCS "lora_phy_sx126x.c"
  INCLUDE_DIRS "include"
  REQUIRES mesh                      # phy.h lives in mesh/include
  PRIV_REQUIRES esp_driver_spi esp_driver_gpio esp_timer
)
