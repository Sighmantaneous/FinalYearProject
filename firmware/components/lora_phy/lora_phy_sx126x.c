#include "lora_phy_sx126x.h"
#include "driver/gpio.h"
#include "driver/spi_common.h"
#include "driver/spi_master.h"
#include "esp_check.h"
#include "esp_err.h"
#include "esp_log.h"
#include "esp_rom_sys.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "hal/spi_types.h"
#include "phy.h"
#include "soc/clk_tree_defs.h"
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#define SCK_PIN 18   // Serial clock
#define MOSI_PIN 23  // Serial Data In
#define MISO_PIN 19  // Serial Data Out
#define NSS_PIN 5    // nSEL
#define RESET_PIN 14 // RESET
#define BUSY_PIN 26  // BUSY
#define RX_PIN 32    // RX
#define TX_PIN 33    // TX

#define LORA_SF 0x07   // SF7               13-47
#define LORA_BW 0x04   // 125 kHz
#define LORA_CR 0x01   // 4/5
#define LORA_LDRO 0x00 // off

#define LORA_PREAMBLE 12       // symbols           13-66
#define LORA_HDR_EXPLICIT 0x00 // explicit header
#define LORA_CRC_ON 0x01
#define LORA_IQ_STANDARD 0x00

#define CMD_SET_MOD_PARAMS 0x8B
#define CMD_SET_PKT_PARAMS 0x8C

#define TIMEOUT_BUSY_MS 100
#define SPI_CLOCK_HZ 1000000     // 1 Mhz
#define LORA_FREQ_HZ 868100000UL // 868.1Mhz
#define XTAL_HZ 32000000ULL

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

#define CMD_SET_PACKET_TYPE 0x8A
#define CMD_GET_PACKET_TYPE 0x11
#define PACKET_TYPE_LORA 0x01

#define CMD_CALIBRATE_IMAGE 0x98
#define CMD_GET_DEVICE_ERRORS 0x17
#define CMD_CLEAR_DEVICE_ERRORS 0x07
#define IMG_CALIB_ERR_BIT (1u << 4)

#define IRQ_TX_DONE (1u << 0)
#define IRQ_RX_DONE (1u << 1)
#define IRQ_HEADER_ERR (1u << 5)
#define IRQ_CRC_ERR (1u << 6)
#define IRQ_TIMEOUT (1u << 9)
#define IRQ_MASK_ALL                                                           \
  (IRQ_TX_DONE | IRQ_RX_DONE | IRQ_HEADER_ERR | IRQ_CRC_ERR | IRQ_TIMEOUT)

#define REG_TX_CLAMP_CONFIG 0x08D8
#define TX_CLAMP_MASK 0x1E // bits 4-1

#define CMD_SET_PA_CONFIG 0x95 // 11-4
#define CMD_SET_TX_PARAMS 0x8E
#define CMD_SET_TX 0x83
#define CMD_WRITE_BUFFER 0x0E
#define CMD_GET_IRQ_STATUS 0x12
#define CMD_CLR_IRQ_STATUS 0x02
#define REG_TX_MODULATION 0x0889

#define CMD_SET_RX 0x82
#define CMD_GET_RX_BUF_STATUS 0x13
#define CMD_GET_PKT_STATUS 0x14
#define CMD_READ_BUFFER 0x1E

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
  if (cmd_status == 0x3 || cmd_status == 0x4 || cmd_status == 0x5) {
    ESP_LOGW(TAG, "status check failed: raw=0x%02X mode=%u cmd=%u", status,
             (status >> 4) & 0x07, cmd_status);
    return ESP_FAIL;
  }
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

// Config seq

static esp_err_t set_packet_type(uint8_t type) {
  return cmd_write(CMD_SET_PACKET_TYPE, &type, 1);
}

static esp_err_t get_packet_type(uint8_t *type) {
  return cmd_read(CMD_GET_PACKET_TYPE, NULL, 0, type, 1);
}

static esp_err_t calibrate_image(uint8_t freq1, uint8_t freq2) {
  uint8_t a_freq[2] = {freq1, freq2};
  return cmd_write(CMD_CALIBRATE_IMAGE, a_freq, 2);
}

static esp_err_t get_device_errors(uint16_t *errors) {
  uint8_t a_error[2];
  esp_err_t err = cmd_read(CMD_GET_DEVICE_ERRORS, NULL, 0, a_error, 2);
  if (err == ESP_OK) {
    *errors = ((uint16_t)a_error[0] << 8) | a_error[1]; // OpError 13-85
  }
  return err;
}

static esp_err_t clear_device_errors(void) {
  uint8_t a_error[2] = {0x00, 0x00}; // Zero Bytes 13-87
  return cmd_write(CMD_CLEAR_DEVICE_ERRORS, a_error, 2);
}

static esp_err_t set_rf_frequency(uint32_t hz) {
  uint32_t reg = (uint32_t)(((uint64_t)hz << 25) / XTAL_HZ); // 13-36 formula
  uint8_t a_freq[4] = {
      (uint8_t)(reg >> 24), // MSB  13-36
      (uint8_t)(reg >> 16),
      (uint8_t)(reg >> 8),
      (uint8_t)(reg),
  };
  ESP_LOGI(TAG, "RfFreq=0x%08lX", (unsigned long)reg); // expect 0x36419999
  return cmd_write(CMD_SET_RF_FREQUENCY, a_freq, 4);
}

// 13-42
static esp_err_t set_mod_params(uint8_t sf, uint8_t bw, uint8_t cr,
                                uint8_t ldro) {
  uint8_t a_mode[4] = {sf, bw, cr, ldro};
  return cmd_write(CMD_SET_MOD_PARAMS, a_mode, 4);
}

// 13-51
static esp_err_t set_pkt_params(uint16_t preamble, uint8_t hdr_type,
                                uint8_t payload_len, uint8_t crc,
                                uint8_t inv_iq) {
  uint8_t a_pkt[6] = {
      (uint8_t)(preamble >> 8),   // preamble high byte
      (uint8_t)(preamble & 0xFF), // preamble low byte
      hdr_type,
      payload_len,
      crc,
      inv_iq,
  };
  return cmd_write(CMD_SET_PKT_PARAMS, a_pkt, 6);
}

static esp_err_t set_buffer_base(uint8_t tx_base, uint8_t rx_base) {
  uint8_t a_base[2] = {tx_base, rx_base};
  return cmd_write(CMD_SET_BUF_BASE, a_base, 2);
}

static esp_err_t set_dio_irq(uint16_t irq, uint16_t dio1, uint16_t dio2,
                             uint16_t dio3) {
  uint8_t a_irq[8] = {irq >> 8,  irq & 0xFF,  dio1 >> 8, dio1 & 0xFF,
                      dio2 >> 8, dio2 & 0xFF, dio3 >> 8, dio3 & 0xFF};
  return cmd_write(CMD_SET_DIO_IRQ, a_irq, 8);
}

static esp_err_t apply_tx_clamp_fix(void) {
  uint8_t v;
  esp_err_t err = lora_phy_read_reg(REG_TX_CLAMP_CONFIG, &v);
  if (err != ESP_OK)
    return err;
  ESP_LOGI(TAG, "TxClampConfig before: 0x%02X", v); // expect 0xC8
  v |= TX_CLAMP_MASK;
  err = lora_phy_write_reg(REG_TX_CLAMP_CONFIG, &v, 1);
  if (err != ESP_OK)
    return err;
  err = lora_phy_read_reg(REG_TX_CLAMP_CONFIG, &v);
  ESP_LOGI(TAG, "TxClampConfig after:  0x%02X", v); // expect 0xDE
  return err;
}

// 13-21
static esp_err_t set_pa_config_14dbm(void) {
  uint8_t a_pa[4] = {0x02, 0x02, 0x00, 0x01};
  return cmd_write(CMD_SET_PA_CONFIG, a_pa, 4);
}
// 13-41
static esp_err_t set_tx_params(int8_t power, uint8_t ramp) {
  uint8_t a_txpa[2] = {(uint8_t)power, ramp}; // 0x16,
  return cmd_write(CMD_SET_TX_PARAMS, a_txpa, 2);
}
static esp_err_t get_irq_status(uint16_t *irq) {
  uint8_t a_irq[2];
  esp_err_t err = cmd_read(CMD_GET_IRQ_STATUS, NULL, 0, a_irq, 2);
  if (err == ESP_OK)
    *irq = ((uint16_t)a_irq[0] << 8) | a_irq[1];
  return err;
}

static esp_err_t clear_irq(uint16_t mask) {
  uint8_t a_cirq[2] = {mask >> 8, mask & 0xFF};
  return cmd_write(CMD_CLR_IRQ_STATUS, a_cirq, 2);
}

static esp_err_t write_buffer(uint8_t offset, const uint8_t *data, size_t n) {
  uint8_t tmp[1 + PHY_MAX_FRAME]; // offset byte + payload
  tmp[0] = offset;
  memcpy(&tmp[1], data, n);
  return cmd_write(CMD_WRITE_BUFFER, tmp, 1 + n);
}

static esp_err_t set_tx_errata(void) { // 15.1.2
  uint8_t value;
  esp_err_t err = lora_phy_read_reg(REG_TX_MODULATION, &value);
  if (err != ESP_OK)
    return err;
  value |= (1u << 2);
  err = lora_phy_write_reg(REG_TX_MODULATION, &value, 1);
  if (err != ESP_OK)
    return err;
  err = lora_phy_read_reg(REG_TX_MODULATION,
                          &value); // verify, status byte unreliable
  if (err != ESP_OK)
    return err;
  return (value & (1u << 2)) ? ESP_OK : ESP_FAIL;
}

static void rf_switch_tx(bool tx) {
  gpio_set_level(RX_PIN, !tx);
  gpio_set_level(TX_PIN, tx);
}

// rx

// 13-8, 13-9: timeout in 15.625 us steps; 0x000000 = single/no timeout,
// 0xFFFFFF = continuous
static esp_err_t set_rx(uint32_t timeout_steps) {
  uint8_t a_rx[3] = {timeout_steps >> 16, timeout_steps >> 8, timeout_steps};
  return cmd_write(CMD_SET_RX, a_rx, 3);
}

// 13-78
static esp_err_t get_rx_buffer_status(uint8_t *len, uint8_t *start) {
  uint8_t b[2];
  esp_err_t err = cmd_read(CMD_GET_RX_BUF_STATUS, NULL, 0, b, 2);
  if (err == ESP_OK) {
    *len = b[0];
    *start = b[1];
  }
  return err;
}

// 13-79  13-80
static esp_err_t get_packet_status(uint8_t *rssi, int8_t *snr) {
  uint8_t b[3];
  esp_err_t err = cmd_read(CMD_GET_PKT_STATUS, NULL, 0, b, 3);
  if (err == ESP_OK) {
    *rssi = b[0];
    *snr = (int8_t)b[1];
  }
  return err;
}

static esp_err_t read_buffer(uint8_t offset, uint8_t *out, size_t n) {
  return cmd_read(CMD_READ_BUFFER, &offset, 1, out, n);
}
static void rf_switch_rx(bool rx) {
  gpio_set_level(RX_PIN, rx);
  gpio_set_level(TX_PIN, 0);
}

// Lora Init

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

  uint8_t pkt_type;

  ESP_RETURN_ON_ERROR(get_packet_type(&pkt_type), TAG, " get packet type");
  ESP_LOGI(TAG, "packet type before set: 0x%02X", pkt_type);

  ESP_RETURN_ON_ERROR(set_packet_type(PACKET_TYPE_LORA), TAG,
                      "set packet type");

  ESP_RETURN_ON_ERROR(get_packet_type(&pkt_type), TAG,
                      "get packet type - post set");
  if (pkt_type != PACKET_TYPE_LORA) {
    ESP_LOGE(TAG, "packet type read-back 0x%02X, expected 0x%02X", pkt_type,
             PACKET_TYPE_LORA);
    return ESP_FAIL;
  }

  uint16_t device_err;

  ESP_RETURN_ON_ERROR(get_device_errors(&device_err), TAG, "device errors");
  ESP_LOGI(TAG, "device errors before calibrate: 0x%04X", device_err);

  if (device_err != 0) {
    ESP_RETURN_ON_ERROR(clear_device_errors(), TAG, "clear device errors");
    ESP_RETURN_ON_ERROR(get_device_errors(&device_err), TAG,
                        "device errors (re-read)");
    ESP_LOGI(TAG, "device errors after clear: 0x%04X", device_err); // expect 0
  }

  ESP_RETURN_ON_ERROR(calibrate_image(0xD7, 0xDB), TAG, "calibrate image");

  ESP_RETURN_ON_ERROR(get_device_errors(&device_err), TAG,
                      "device errors (after)");
  if (device_err & IMG_CALIB_ERR_BIT) {
    ESP_LOGE(TAG, "image calibration error, OpError=0x%04X", device_err);
    return ESP_FAIL;
  }

  ESP_RETURN_ON_ERROR(set_rf_frequency(LORA_FREQ_HZ), TAG, "set rf frequency");

  ESP_RETURN_ON_ERROR(set_pa_config_14dbm(), TAG, "pa config");
  ESP_RETURN_ON_ERROR(set_tx_params(0x16, 0x04), TAG, "tx params");

  uint8_t ocp;
  ESP_RETURN_ON_ERROR(lora_phy_read_reg(0x08E7, &ocp), TAG, "read ocp");
  ESP_LOGI(TAG, "OCP after SetPaConfig: 0x%02X",
           ocp); // log it, datasheet default 0x38

  ESP_RETURN_ON_ERROR(set_mod_params(LORA_SF, LORA_BW, LORA_CR, LORA_LDRO), TAG,
                      "mod params");

  ESP_RETURN_ON_ERROR(set_pkt_params(LORA_PREAMBLE, LORA_HDR_EXPLICIT,
                                     PHY_MAX_FRAME, LORA_CRC_ON,
                                     LORA_IQ_STANDARD),
                      TAG, "pkt params");

  ESP_RETURN_ON_ERROR(set_buffer_base(0x00, 0x00), TAG, "buffer base");
  ESP_RETURN_ON_ERROR(set_dio_irq(IRQ_MASK_ALL, 0, 0, 0), TAG, "dio irq");
  ESP_RETURN_ON_ERROR(apply_tx_clamp_fix(), TAG, "tx clamp");
  return ESP_OK;
}
// LoRa tx
esp_err_t lora_phy_tx(const uint8_t *buf, size_t len) {
  if (!buf || len == 0 || len > PHY_MAX_FRAME)
    return ESP_ERR_INVALID_ARG;

  esp_err_t err;

  err = set_pkt_params(LORA_PREAMBLE, LORA_HDR_EXPLICIT, len, LORA_CRC_ON,
                       LORA_IQ_STANDARD);
  if (err != ESP_OK)
    return err;

  err = set_tx_errata();
  if (err != ESP_OK)
    return err;

  err = write_buffer(0, buf, len);
  if (err != ESP_OK)
    return err;

  err = clear_irq(IRQ_MASK_ALL);
  if (err != ESP_OK)
    return err;

  // From here on the RF switch is in TX, so every path must reach the cleanup.
  rf_switch_tx(true);
  int64_t t0 = esp_timer_get_time();

  uint8_t t[3] = {0x00, 0xFA, 0x00}; // 13-6
  err = cmd_write(CMD_SET_TX, t, 3);

  uint16_t irq = 0;
  while (err == ESP_OK) {
    err = get_irq_status(&irq);
    if (err != ESP_OK)
      break;

    if (irq & (IRQ_TX_DONE | IRQ_TIMEOUT))
      break;

    if (esp_timer_get_time() - t0 > 1200000) {
      err = ESP_ERR_TIMEOUT;
      break;
    }

    vTaskDelay(1); // 10 ms
  }
  int64_t dt = esp_timer_get_time() - t0;

  // Cleanup runs on success and on every failure above.
  rf_switch_tx(false);
  clear_irq(IRQ_MASK_ALL);

  if (err == ESP_OK && (irq & IRQ_TIMEOUT))
    err = ESP_ERR_TIMEOUT;

  ESP_LOGI(TAG, "tx len=%u irq=0x%04X dt=%lld us err=%d", (unsigned)len, irq,
           (long long)dt, err);
  return err;
}

// LoRa rx
esp_err_t lora_phy_rx(uint8_t *buf, size_t cap, phy_rx_info_t *info,
                      uint32_t timeout_ms) {
  if (!buf || !info || cap == 0 || timeout_ms == 0)
    return ESP_ERR_INVALID_ARG;

  // 1 ms = 64 steps of 15.625 us. Clamp below 0xFFFFFF (continuous).
  uint32_t steps = timeout_ms * 64;
  if (steps > 0xFFFFFE)
    steps = 0xFFFFFE;

  esp_err_t err;

  // max-length trap: TX may have left a short length in SetPacketParams
  err = set_pkt_params(LORA_PREAMBLE, LORA_HDR_EXPLICIT, PHY_MAX_FRAME,
                       LORA_CRC_ON, LORA_IQ_STANDARD);
  if (err != ESP_OK)
    return err;

  err = clear_irq(IRQ_MASK_ALL);
  if (err != ESP_OK)
    return err;

  rf_switch_rx(true);
  int64_t t0 = esp_timer_get_time();
  err = set_rx(steps);

  uint16_t irq = 0;
  // chip stops its timer once a header is seen, so a long frame can run past
  // timeout_ms; the host deadline leaves room for that (255 bytes = ~404 ms)
  int64_t deadline_us = (int64_t)timeout_ms * 1000 + 500000;
  while (err == ESP_OK) {
    err = get_irq_status(&irq);
    if (err != ESP_OK) {
      ESP_LOGW(TAG, "get_irq_status failed in rx poll");
      break;
    }
    if (irq & (IRQ_RX_DONE | IRQ_TIMEOUT))
      break;
    if (esp_timer_get_time() - t0 > deadline_us) {
      lora_phy_set_standby(STDBY_RC); // host abort: chip would still be in RX
      err = ESP_ERR_TIMEOUT;
      break;
    }
    vTaskDelay(1);
  }

  rf_switch_rx(false); // idle state, see note below

  uint8_t len = 0, start = 0, rssi = 0;
  int8_t snr = 0;
  if (err == ESP_OK) {
    if (irq & IRQ_TIMEOUT)
      err = ESP_ERR_TIMEOUT;
    else if (irq & (IRQ_CRC_ERR | IRQ_HEADER_ERR))
      err = ESP_ERR_INVALID_CRC;
  }
  if (err == ESP_OK) {
    err = get_rx_buffer_status(&len, &start);
    if (err == ESP_OK && len > cap)
      err = ESP_ERR_INVALID_SIZE;
  }
  if (err == ESP_OK)
    err = read_buffer(start, buf, len);
  if (err == ESP_OK)
    err = get_packet_status(&rssi, &snr);

  clear_irq(IRQ_MASK_ALL);

  if (err == ESP_OK) {
    info->len = len;
    info->rssi_x2 = -(int16_t)rssi;
    info->snr_x4 = snr;
  }
  ESP_LOGI(TAG, "rx irq=0x%04X len=%u rssi=%d(x0.5dBm) snr=%d(x0.25dB) err=%d",
           irq, len, -(int)rssi, snr, err);
  return err;
}
