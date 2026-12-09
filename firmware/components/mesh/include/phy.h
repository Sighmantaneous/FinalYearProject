#ifndef PHY_H
#define PHY_H
#include <stddef.h>
#include <stdint.h>

#define PHY_MAX_FRAME 255

// Single caller
int phy_send(const uint8_t *buff, size_t len);

int phy_rec(uint8_t *buff, size_t cap);

typedef struct {
  uint8_t len;     // bytes received
  int16_t rssi_x2; // -RssiPkt, i.e. dBm * 2   (Table 13-80)
  int8_t snr_x4;   // SnrPkt as read, dB * 4   (Table 13-80)
} phy_rx_info_t;

#endif
