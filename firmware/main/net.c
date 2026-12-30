#include "net.h"
#include "board.h"

#include <errno.h>
#include <stdio.h>
#include <string.h>

#include "esp_eth.h"
#include "esp_event.h"
#include "esp_netif.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/stream_buffer.h"
#include "freertos/task.h"
#include "lwip/inet.h"
#include "lwip/netdb.h"
#include "lwip/sockets.h"
#include "nvs.h"

// ESP32-P4-NANO: IP101GRI at SMI address 1, same wiring as Espressif's
// P4 reference design (MDC 31, MDIO 52, PHY reset 51, RMII clock in on 50,
// TX_EN 49, TXD0/1 34/35, CRS_DV 28, RXD0/1 29/30). None of these pins is
// used by the transmitter or reserved for the Core2021.
#define ETH_PHY_ADDR 1
#define ETH_PHY_RESET_GPIO 51
#define TX_BUFFER 8192
#define NVS_NET_MAGIC 0x4E455432u

static esp_netif_t *netif;
static esp_eth_handle_t eth;
static esp_eth_netif_glue_handle_t glue;
static volatile bool serving;        // NET_AUTO fallback: static IP + DHCP server
static volatile bool quiet_ip;       // NET_DHCP fallback: static IP only
static volatile int64_t link_since;  // ms tick of the last link-up
static net_config_t config;
static net_rx_cb_t rx_cb;
static net_event_cb_t disconnect_cb;
static volatile bool started, link_up, have_ip;
static volatile int client = -1;
static SemaphoreHandle_t send_lock;
static StreamBufferHandle_t tx_stream;

static void eth_event(void *arg, esp_event_base_t base, int32_t id, void *data)
{
    if (id == ETHERNET_EVENT_CONNECTED) {
        link_up = true;
        link_since = xTaskGetTickCount();
        if (config.mode == NET_STATIC) {
            esp_netif_dhcpc_stop(netif);
            esp_netif_ip_info_t info = {
                .ip.addr = config.ip, .netmask.addr = config.mask, .gw.addr = config.gw};
            esp_netif_set_ip_info(netif, &info);
            have_ip = true;
        }
    } else if (id == ETHERNET_EVENT_DISCONNECTED || id == ETHERNET_EVENT_STOP) {
        link_up = false;
        if (config.mode != NET_STATIC && !serving && !quiet_ip) have_ip = false;
    }
}

static void ip_event(void *arg, esp_event_base_t base, int32_t id, void *data)
{
    if (id == IP_EVENT_ETH_GOT_IP) have_ip = true;
    else if (id == IP_EVENT_ETH_LOST_IP) have_ip = false;
}

static void close_client(void)
{
    xSemaphoreTake(send_lock, portMAX_DELAY);
    int s = client;
    client = -1;
    xStreamBufferReset(tx_stream);
    xSemaphoreGive(send_lock);
    if (s >= 0) {
        shutdown(s, SHUT_RDWR);
        close(s);
        if (disconnect_cb) disconnect_cb();
    }
}

static void sender_task(void *arg)
{
    uint8_t buf[512];
    while (true) {
        size_t n = xStreamBufferReceive(tx_stream, buf, sizeof(buf), portMAX_DELAY);
        int s = client;
        size_t off = 0;
        while (s >= 0 && off < n) {
            int w = send(s, buf + off, n - off, 0);
            if (w <= 0) { close_client(); break; }
            off += (size_t)w;
        }
    }
}

static void client_options(int s)
{
    int one = 1, idle = 5, intvl = 1, cnt = 3;
    setsockopt(s, IPPROTO_TCP, TCP_NODELAY, &one, sizeof(one));
    setsockopt(s, SOL_SOCKET, SO_KEEPALIVE, &one, sizeof(one));
    setsockopt(s, IPPROTO_TCP, TCP_KEEPIDLE, &idle, sizeof(idle));
    setsockopt(s, IPPROTO_TCP, TCP_KEEPINTVL, &intvl, sizeof(intvl));
    setsockopt(s, IPPROTO_TCP, TCP_KEEPCNT, &cnt, sizeof(cnt));
    struct timeval tv = {.tv_sec = 0, .tv_usec = 500000};
    setsockopt(s, SOL_SOCKET, SO_SNDTIMEO, &tv, sizeof(tv));
}

static void tcp_task(void *arg)
{
    int listener = socket(AF_INET, SOCK_STREAM, IPPROTO_IP);
    int one = 1;
    setsockopt(listener, SOL_SOCKET, SO_REUSEADDR, &one, sizeof(one));
    struct sockaddr_in addr = {
        .sin_family = AF_INET, .sin_port = htons(NET_TCP_PORT), .sin_addr.s_addr = htonl(INADDR_ANY)};
    if (bind(listener, (struct sockaddr *)&addr, sizeof(addr)) || listen(listener, 2)) {
        close(listener);
        vTaskDelete(NULL);
        return;
    }
    uint8_t buf[512];
    while (true) {
        fd_set rd;
        FD_ZERO(&rd);
        FD_SET(listener, &rd);
        int s = client, maxfd = listener;
        if (s >= 0) { FD_SET(s, &rd); if (s > maxfd) maxfd = s; }
        struct timeval tv = {.tv_sec = 1, .tv_usec = 0};
        if (select(maxfd + 1, &rd, NULL, NULL, &tv) <= 0) continue;
        if (FD_ISSET(listener, &rd)) {
            int c = accept(listener, NULL, NULL);
            if (c >= 0) {
                if (client >= 0) {
                    // One controlling host at a time.
                    static const char busy[] = "ERR: another network client is connected\r\n";
                    send(c, busy, sizeof(busy) - 1, 0);
                    close(c);
                } else {
                    client_options(c);
                    client = c;
                }
            }
        }
        if (s >= 0 && FD_ISSET(s, &rd)) {
            int n = recv(s, buf, sizeof(buf), 0);
            if (n <= 0) close_client();
            else if (rx_cb) rx_cb(buf, n);
        }
    }
}

static void discovery_task(void *arg)
{
    int s = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
    struct sockaddr_in addr = {
        .sin_family = AF_INET, .sin_port = htons(NET_DISCOVERY_PORT), .sin_addr.s_addr = htonl(INADDR_ANY)};
    if (s < 0 || bind(s, (struct sockaddr *)&addr, sizeof(addr))) {
        if (s >= 0) close(s);
        vTaskDelete(NULL);
        return;
    }
    char buf[32], line[160];
    while (true) {
        struct sockaddr_in from;
        socklen_t len = sizeof(from);
        int n = recvfrom(s, buf, sizeof(buf) - 1, 0, (struct sockaddr *)&from, &len);
        if (n < 6 || memcmp(buf, "QO100?", 6)) continue;
        net_status_line(line, sizeof(line));
        sendto(s, line, strlen(line), 0, (struct sockaddr *)&from, len);
    }
}

static esp_netif_t *make_netif(bool server)
{
    if (!server) {
        esp_netif_config_t c = ESP_NETIF_DEFAULT_ETH();
        return esp_netif_new(&c);
    }
    static esp_netif_ip_info_t ip;
    ip.ip.addr = ipaddr_addr(NET_FALLBACK_IP);
    ip.netmask.addr = ipaddr_addr("255.255.255.0");
    ip.gw.addr = 0;
    esp_netif_inherent_config_t base = ESP_NETIF_INHERENT_DEFAULT_ETH();
    base.flags = ESP_NETIF_DHCP_SERVER | ESP_NETIF_FLAG_GARP;
    base.ip_info = &ip;
    esp_netif_config_t c = {.base = &base, .stack = ESP_NETIF_NETSTACK_DEFAULT_ETH};
    esp_netif_t *n = esp_netif_new(&c);
    if (n) {
        // Point-to-point helper only: never offer a gateway or DNS, so the
        // PC keeps its internet route (e.g. via WLAN).
        uint8_t off = 0;
        esp_netif_dhcps_option(n, ESP_NETIF_OP_SET, ESP_NETIF_ROUTER_SOLICITATION_ADDRESS, &off, sizeof(off));
        esp_netif_dhcps_option(n, ESP_NETIF_OP_SET, ESP_NETIF_DOMAIN_NAME_SERVER, &off, sizeof(off));
    }
    return n;
}

static bool switch_netif(bool server)
{
    esp_eth_stop(eth);
    if (glue) esp_eth_del_netif_glue(glue);
    glue = NULL;
    if (netif) esp_netif_destroy(netif);
    netif = make_netif(server);
    if (!netif) return false;
    glue = esp_eth_new_netif_glue(eth);
    if (!glue || esp_netif_attach(netif, glue) != ESP_OK) return false;
    serving = server;
    have_ip = server;
    link_up = false;
    link_since = xTaskGetTickCount();
    return esp_eth_start(eth) == ESP_OK;
}

static void manager_task(void *arg)
{
    bool was_up = false;
    while (true) {
        vTaskDelay(pdMS_TO_TICKS(250));
        bool up = link_up;
        TickType_t now = xTaskGetTickCount();
        bool no_lease = up && !have_ip && now - link_since > pdMS_TO_TICKS(NET_FALLBACK_S * 1000);
        if (!serving) {
            if (config.mode == NET_AUTO && no_lease) {
                switch_netif(true);
                was_up = false;
            } else if (config.mode == NET_DHCP && no_lease && !quiet_ip) {
                // Only take an address, never serve one: harmless on any
                // network, and a PC set to 192.168.77.x reaches the P4.
                esp_netif_dhcpc_stop(netif);
                esp_netif_ip_info_t info = {.ip.addr = ipaddr_addr(NET_FALLBACK_IP),
                                            .netmask.addr = ipaddr_addr("255.255.255.0")};
                esp_netif_set_ip_info(netif, &info);
                quiet_ip = true;
                have_ip = true;
            } else if (quiet_ip && !up) {
                quiet_ip = false;
                have_ip = false;
                esp_netif_ip_info_t zero = {0};
                esp_netif_set_ip_info(netif, &zero);
                esp_netif_dhcpc_start(netif);
            }
        } else {
            if (up && esp_netif_is_netif_up(netif)) {
                esp_netif_dhcp_status_t st;
                if (esp_netif_dhcps_get_status(netif, &st) == ESP_OK && st != ESP_NETIF_DHCP_STARTED)
                    esp_netif_dhcps_start(netif);
            }
            // Cable unplugged: next time ask for DHCP first, so the P4 never
            // keeps serving addresses on a network that has its own server.
            if (was_up && !up) switch_netif(false);
            was_up = up;
        }
    }
}

bool net_start(const net_config_t *cfg, net_rx_cb_t on_rx, net_event_cb_t on_disconnect)
{
    config = *cfg;
    rx_cb = on_rx;
    disconnect_cb = on_disconnect;
    send_lock = xSemaphoreCreateMutex();
    tx_stream = xStreamBufferCreate(TX_BUFFER, 1);
    if (!send_lock || !tx_stream) return false;
    if (esp_netif_init() != ESP_OK) return false;
    esp_err_t err = esp_event_loop_create_default();
    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) return false;
    netif = make_netif(false);
    if (!netif) return false;

    eth_mac_config_t mac_cfg = ETH_MAC_DEFAULT_CONFIG();
    eth_esp32_emac_config_t emac_cfg = ETH_ESP32_EMAC_DEFAULT_CONFIG();
    esp_eth_mac_t *mac = esp_eth_mac_new_esp32(&emac_cfg, &mac_cfg);
    eth_phy_config_t phy_cfg = ETH_PHY_DEFAULT_CONFIG();
    phy_cfg.phy_addr = ETH_PHY_ADDR;
    phy_cfg.reset_gpio_num = ETH_PHY_RESET_GPIO;
    esp_eth_phy_t *phy = esp_eth_phy_new_ip101(&phy_cfg);
    if (!mac || !phy) return false;
    esp_eth_config_t eth_cfg = ETH_DEFAULT_CONFIG(mac, phy);
    if (esp_eth_driver_install(&eth_cfg, &eth) != ESP_OK) return false;
    glue = esp_eth_new_netif_glue(eth);
    if (!glue || esp_netif_attach(netif, glue) != ESP_OK) return false;
    esp_event_handler_register(ETH_EVENT, ESP_EVENT_ANY_ID, eth_event, NULL);
    esp_event_handler_register(IP_EVENT, ESP_EVENT_ANY_ID, ip_event, NULL);
    if (esp_eth_start(eth) != ESP_OK) return false;
    started = true;

    // Network tasks stay on core 0; the radio task owns core 1.
    xTaskCreatePinnedToCore(sender_task, "net_tx", 4096, NULL, 7, NULL, 0);
    xTaskCreatePinnedToCore(tcp_task, "net_rx", 6144, NULL, 8, NULL, 0);
    xTaskCreatePinnedToCore(discovery_task, "net_disc", 3072, NULL, 3, NULL, 0);
    xTaskCreatePinnedToCore(manager_task, "net_mgr", 4096, NULL, 4, NULL, 0);
    return true;
}

void net_send(const char *data, size_t len)
{
    if (!started || client < 0 || !len) return;
    // Whole messages only: a message that does not fit is dropped rather
    // than split, so the host never sees half a line. Never blocks.
    xSemaphoreTake(send_lock, portMAX_DELAY);
    if (client >= 0 && xStreamBufferSpacesAvailable(tx_stream) >= len)
        xStreamBufferSend(tx_stream, data, len, 0);
    xSemaphoreGive(send_lock);
}

bool net_client_connected(void) { return client >= 0; }
bool net_link_up(void) { return link_up; }
bool net_have_ip(void) { return started && link_up && have_ip; }

void net_status_line(char *out, size_t size)
{
    char ip[16] = "0.0.0.0";
    if (started && have_ip) {
        esp_netif_ip_info_t info;
        if (esp_netif_get_ip_info(netif, &info) == ESP_OK)
            snprintf(ip, sizeof(ip), IPSTR, IP2STR(&info.ip));
    }
    uint8_t mac[6] = {0};
    esp_netif_dhcp_status_t dc = ESP_NETIF_DHCP_INIT;
    if (started) {
        esp_netif_get_mac(netif, mac);
        if (!serving) esp_netif_dhcpc_get_status(netif, &dc);
    }
    eth_speed_t speed = ETH_SPEED_10M;
    eth_duplex_t duplex = ETH_DUPLEX_HALF;
    if (started && link_up) {
        esp_eth_ioctl(eth, ETH_CMD_G_SPEED, &speed);
        esp_eth_ioctl(eth, ETH_CMD_G_DUPLEX_MODE, &duplex);
    }
    static const char *const modes[] = {"auto", "dhcp", "static"};
    const char *mode = config.mode <= NET_STATIC ? modes[config.mode] : "?";
    snprintf(out, size, "NET board=p4 eth=%u link=%u ip=%s mode=%s%s client=%u port=%u "
             "mac=%02x:%02x:%02x:%02x:%02x:%02x dhcpc=%d phy=%s%s\r\n",
             started, link_up, ip, mode, serving ? " fallback=dhcps" : quiet_ip ? " fallback=ip" : "", client >= 0, NET_TCP_PORT,
             mac[0], mac[1], mac[2], mac[3], mac[4], mac[5], (int)dc,
             !link_up ? "-" : speed == ETH_SPEED_100M ? "100" : "10",
             !link_up ? "" : duplex == ETH_DUPLEX_FULL ? "FD" : "HD");
}

typedef struct { uint32_t magic; net_config_t cfg; } stored_t;

bool net_load_config(net_config_t *cfg)
{
    *cfg = (net_config_t){.mode = NET_DHCP};
    nvs_handle_t h;
    if (nvs_open("net", NVS_READONLY, &h) != ESP_OK) return false;
    stored_t st;
    size_t len = sizeof(st);
    bool ok = nvs_get_blob(h, "cfg", &st, &len) == ESP_OK && len == sizeof(st) &&
              st.magic == NVS_NET_MAGIC;
    nvs_close(h);
    if (ok) *cfg = st.cfg;
    return ok;
}

bool net_save_config(const net_config_t *cfg)
{
    if (!board_flash_ok()) return false;
    nvs_handle_t h;
    if (nvs_open("net", NVS_READWRITE, &h) != ESP_OK) return false;
    stored_t st = {.magic = NVS_NET_MAGIC, .cfg = *cfg};
    bool ok = nvs_set_blob(h, "cfg", &st, sizeof(st)) == ESP_OK && nvs_commit(h) == ESP_OK;
    nvs_close(h);
    return ok;
}

uint32_t net_client_ip(void)
{
    struct sockaddr_in a; socklen_t l = sizeof(a);
    int c = client;
    if (c < 0 || getpeername(c, (struct sockaddr *)&a, &l)) return 0;
    return a.sin_addr.s_addr;
}
