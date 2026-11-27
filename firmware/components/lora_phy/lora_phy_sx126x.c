#include "lora_phy_sx126x.h"
#include "driver/gpio.h"
#include "driver/spi_common.h"
#include "driver/spi_master.h"
#include "esp_check.h"
#include "esp_err.h"
#include "esp_log.h"
#include "esp_rom_sys.h"
#include "esp_timer.h"
#include "hal/spi_types.h"
#include "phy.h"
#include "soc/clk_tree_defs.h"
#include <stddef.h>
#include <stdint.h>

#define SCK_PIN 18   // Serial clock
#define MOSI_PIN 23  // Serial Data In
#define MISO_PIN 19  // Serial Data Out
#define NSS_PIN 5    // nSEL
#define RESET_PIN 14 // RESET
#define BUSY_PIN 26  // BUSY
#define RX_PIN 32    // RX
#define TX_PIN 33    // TX

#define TIMEOUT_BUSY_MS 100
#define SPI_CLOCK_HZ 1000000 // 1 Mhz

#define CMD_GET_STATUS 0xC0
#define CMD_READ_REG 0x1D
#define CMD_WRITE_REG 0x0D
#define CMD_SET_STANDBY 0x80

#define CMD_SET_PACKET_TYPE 0x8A
#define CMD_GET_PACKET_TYPE 0x11
#define CMD_CALIBRATE_IMAGE 0x98
#define CMD_SET_RF_FREQUENCY 0x86
#define CMD_SET_MOD_PARAMS 0x8B
#define CMD_SET_PKT_PARAMS 0x8C
#define CMD_SET_BUF_BASE 0x8F
#define CMD_SET_DIO_IRQ 0x08

static spi_device_handle_t radio;
static const char *TAG = "lora_phy";

#define LORA_PHY_BUF_LEN (PHY_MAX_FRAME + 3) // PHY_MAX_FRAME + READBUF_OVERHEAD
static uint8_t spi_tx_buf[LORA_PHY_BUF_LEN];
static uint8_t spi_rx_buf[LORA_PHY_BUF_LEN];

static esp_err_t wait_busy_low(uint32_t timeout_ms) {
  int64_t deadline = esp_timer_get_time() + (int64_t)timeout_ms * 1000;
  while (gpio_get_level(BUSY_PIN)) {
    if (esp_timer_get_time() > deadline) {
      return ESP_ERR_TIMEOUT;
    }
    esp_rom_delay_us(10);
  }
  return ESP_OK;
}

static esp_err_t radio_trans(const uint8_t *tx, uint8_t *rx, size_t len) {
  esp_err_t err = wait_busy_low(TIMEOUT_BUSY_MS);
  if (err != ESP_OK) {
    return err;
  }
  spi_transaction_t t = {
      .flags = 0,
      .cmd = 0,
      .addr = 0,
      .length = len * 8,
      .rxlength = 0,
      .override_freq_hz = 0,
      .user = NULL,
      .tx_buffer = tx,
      .rx_buffer = rx,
  };
  return spi_device_polling_transmit(radio, &t);
}

/***************HELPERS******************* */

// rx[1] is the status byte; bits 3:1 = command status (Table 13-76)
static esp_err_t check_status(uint8_t status) {
  uint8_t cmd_status = (status >> 1) & 0x07;
  if (cmd_status == 0x3 || cmd_status == 0x4 || cmd_status == 0x5)
    return ESP_FAIL;
  return ESP_OK;
}

// write-type: opcode + n parameter bytes
static esp_err_t cmd_write(uint8_t op, const uint8_t *params, size_t n) {
  size_t total = 1 + n;
  if (total > LORA_PHY_BUF_LEN)
    return ESP_ERR_INVALID_SIZE;

  spi_tx_buf[0] = op;
  for (size_t i = 0; i < n; i++)
    spi_tx_buf[1 + i] = params[i];

  esp_err_t err = radio_trans(spi_tx_buf, spi_rx_buf, total);
  if (err != ESP_OK)
    return err;
  return (total >= 2) ? check_status(spi_rx_buf[1]) : ESP_OK;
}

// read-type: opcode + n params, then one NOP for the status, then nout NOPs for
// data
static esp_err_t cmd_read(uint8_t op, const uint8_t *params, size_t n,
                          uint8_t *out, size_t nout) {
  size_t total = 1 + n + 1 + nout;
  if (total > LORA_PHY_BUF_LEN)
    return ESP_ERR_INVALID_SIZE;

  spi_tx_buf[0] = op;
  for (size_t i = 0; i < n; i++)
    spi_tx_buf[1 + i] = params[i];
  for (size_t i = 1 + n; i < total; i++)
    spi_tx_buf[i] = 0x00; // NOPs

  esp_err_t err = radio_trans(spi_tx_buf, spi_rx_buf, total);
  if (err != ESP_OK)
    return err;
  err = check_status(spi_rx_buf[1]);
  if (err != ESP_OK)
    return err;

  for (size_t i = 0; i < nout; i++)
    out[i] = spi_rx_buf[1 + n + 1 + i];
  return ESP_OK;
}

esp_err_t lora_phy_gpio_setup(void) {

  gpio_config_t out_cfg = {

      .pin_bit_mask = (1ULL << RESET_PIN) | (1ULL << RX_PIN) | (1ULL << TX_PIN),
      .mode = GPIO_MODE_OUTPUT,
      .pull_down_en = 0,
      .pull_up_en = 0,
      .intr_type = 0,
  };
  esp_err_t err = gpio_config(&out_cfg);
  if (err != ESP_OK) {
    return err;
  }

  err = gpio_set_level(RESET_PIN, 1);
  if (err != ESP_OK) {
    return err;
  }
  err = gpio_set_level(RX_PIN, 0);
  if (err != ESP_OK) {
    return err;
  }
  err = gpio_set_level(TX_PIN, 0);
  if (err != ESP_OK) {
    return err;
  }

  gpio_config_t in_cfg = {
      .pin_bit_mask = (1ULL << BUSY_PIN),
      .mode = GPIO_MODE_INPUT,
  };

  return gpio_config(&in_cfg);
}

esp_err_t lora_phy_spi_setup(void) {
  spi_bus_config_t bus_cfg = {
      .mosi_io_num = MOSI_PIN,
      .miso_io_num = MISO_PIN,
      .sclk_io_num = SCK_PIN,
      .quadwp_io_num = -1,
      .quadhd_io_num = -1,
      .data4_io_num = -1,
      .data5_io_num = -1,
      .data6_io_num = -1,
      .data7_io_num = -1,
      .data_io_default_level = false,
      .max_transfer_sz = LORA_PHY_BUF_LEN,
      .flags = 0,
      .isr_cpu_id = ESP_INTR_CPU_AFFINITY_AUTO,
  };
  esp_err_t err = spi_bus_initialize(SPI3_HOST, &bus_cfg, SPI_DMA_CH_AUTO);
  if (err != ESP_OK) {
    return err;
  }

  spi_device_interface_config_t dev_cfg = {
      .command_bits = 0,
      .address_bits = 0,
      .dummy_bits = 0,
      .mode = 0,
      .clock_source = SPI_CLK_SRC_DEFAULT,
      .duty_cycle_pos = 0,
      .cs_ena_pretrans = 0,
      .cs_ena_posttrans = 0,
      .clock_speed_hz = SPI_CLOCK_HZ,
      .input_delay_ns = 0,
      .sample_point = SPI_SAMPLING_POINT_PHASE_0,
      .spics_io_num = NSS_PIN,
      .flags = 0,
      .queue_size = 1,
      .pre_cb = NULL,
      .post_cb = NULL,
  };
  return spi_bus_add_device(SPI3_HOST, &dev_cfg, &radio);
}

esp_err_t lora_phy_radio_reset(void) {
  gpio_set_level(RESET_PIN, 0);
  esp_rom_delay_us(200);
  gpio_set_level(RESET_PIN, 1);
  return wait_busy_low(TIMEOUT_BUSY_MS);
}

esp_err_t lora_phy_get_status(uint8_t *status) {
  uint8_t tx[2] = {CMD_GET_STATUS, 0x00};
  uint8_t rx[2] = {0};

  esp_err_t err = radio_trans(tx, rx, 2);
  if (err != ESP_OK) {
    return err;
  }
  *status = rx[1];
  return ESP_OK;
}

esp_err_t lora_phy_read_reg(uint16_t addr, uint8_t *val) {
  uint8_t addr_bytes[2] = {addr >> 8, addr & 0xFF};
  return cmd_read(CMD_READ_REG, addr_bytes, 2, val, 1);
}

esp_err_t lora_phy_write_reg(uint16_t addr, const uint8_t *data, size_t n) {
  if (n > 13) {
    return ESP_ERR_INVALID_SIZE;
  }
  uint8_t write_bytes[15]; // address and data bytes
  write_bytes[0] = addr >> 8;
  write_bytes[1] = addr & 0xFF;
  for (size_t i = 0; i < n; i++) {
    write_bytes[2 + i] = data[i];
  }
  return cmd_write(CMD_WRITE_REG, write_bytes, 2 + n);
}

esp_err_t lora_phy_set_standby(uint8_t cfg) {
  return cmd_write(CMD_SET_STANDBY, &cfg, 1);
}

esp_err_t lora_phy_init(void) {
  ESP_RETURN_ON_ERROR(lora_phy_gpio_setup(), TAG, "gpio setup");
  ESP_RETURN_ON_ERROR(lora_phy_spi_setup(), TAG, "spi setup");
  ESP_RETURN_ON_ERROR(lora_phy_radio_reset(), TAG, "radio reset");

  ESP_RETURN_ON_ERROR(lora_phy_set_standby(STDBY_RC), TAG, "set standby");

  uint8_t lora_status;
  ESP_RETURN_ON_ERROR(lora_phy_get_status(&lora_status), TAG, "get status");
  if (((lora_status >> 4) & 7) != 2) {
    ESP_LOGE(TAG, "Not in standby after init Status= 0x%02X", lora_status);
    return ESP_FAIL;
  }

  return ESP_OK;
}
