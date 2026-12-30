#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

// Ethernet control link (IP101 PHY on the ESP32-P4-NANO RJ45).
// The TCP stream carries exactly the same bytes as the CH343 UART:
// text command lines and FF A6 <n> <PCM16LE> audio frames.
#define NET_TCP_PORT 7300
// UDP discovery: a datagram "QO100?" is answered with one status line.
#define NET_DISCOVERY_PORT 7301

typedef void (*net_rx_cb_t)(const uint8_t *data, int len);
typedef void (*net_event_cb_t)(void);

// DHCP (default): DHCP client; without a lease after NET_FALLBACK_S the P4
// quietly takes NET_FALLBACK_IP (no server), DHCP again after link loss.
// AUTO (opt-in): as DHCP, but the fallback also runs a DHCP server so a
// directly cabled PC needs no setup. Never use AUTO where the cable may end
// in a router's WAN port or a LAN whose DHCP server can be down.
typedef enum { NET_AUTO = 0, NET_DHCP = 1, NET_STATIC = 2 } net_mode_t;
#define NET_FALLBACK_S 10
#define NET_FALLBACK_IP "192.168.77.2"

typedef struct {
    uint8_t mode;            // net_mode_t
    uint32_t ip, mask, gw;   // network byte order, used for NET_STATIC
} net_config_t;

// Starts Ethernet and the TCP/UDP servers. Returns false if the PHY or
// driver could not be initialised; USB control keeps working regardless.
bool net_start(const net_config_t *cfg, net_rx_cb_t on_rx, net_event_cb_t on_disconnect);

// Sends to the connected TCP client, if any. Never blocks for long.
void net_send(const char *data, size_t len);

bool net_client_connected(void);
bool net_link_up(void);
bool net_have_ip(void);     // link up and an address (DHCP, fallback or static)
// IPv4 address (network order) of the connected TCP control client, 0 if none.
uint32_t net_client_ip(void);
// Fills e.g. "NET board=p4 eth=1 link=1 ip=192.168.1.50 mode=auto client=0 port=7300\r\n".
void net_status_line(char *out, size_t size);

bool net_load_config(net_config_t *cfg);
bool net_save_config(const net_config_t *cfg);
