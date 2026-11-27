#ifndef PHY_H
#define PHY_H
#include <stddef.h>
#include <stdint.h>

#define PHY_MAX_FRAME 255

// Single caller
int phy_send(const uint8_t *buff, size_t len);

int phy_rec(uint8_t *buff, size_t cap);
#endif
