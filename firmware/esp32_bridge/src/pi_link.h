/**
 * @file pi_link.h
 * @brief The Pi link over the C3's USB-Serial-JTAG: framed packets out, a
 *        receive task that decodes packets in and hands them to the bridge.
 */
#ifndef PI_LINK_H
#define PI_LINK_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/** Install the USB-Serial-JTAG driver and start the receive task. */
bool pi_link_start(void);

/**
 * Frame and send one packet. Never blocks: if the Pi isn't reading and the
 * USB buffer is full, the packet is dropped and counted. Safe from any task.
 */
void pi_link_send(uint8_t type, const uint8_t *payload, size_t len);

/** Send a LOG packet (truncated to ZB_LOG_MAX bytes). */
void pi_link_log(const char *text);

/** Packets dropped because the USB buffer was full, and bad frames received. */
uint32_t pi_link_dropped(void);
uint32_t pi_link_bad_frames(void);

#endif /* PI_LINK_H */
