#include "../new_common.h"
#include "../new_pins.h"
#include "../new_cfg.h"
#include "../cmnds/cmd_public.h"
#include "../logging/logging.h"
#include "drv_local.h"
#include "drv_public.h"
#include "drv_bl_shared.h"

#include "lwip/sockets.h"
#include "lwip/inet.h"

#define RING_SIZE 3600       // 2 byte campione  (era 1440 campioni * 5s = 7200s (2 ore offline) -> 2880 byte)
#define SAMPLE_INTERVAL_SEC 1
#define SCALE_FACTOR 10.0f      // Decimi di Volt
#define MAX_BURST_PER_SEC 50 // era 25    // Max pacchetti di recupero inviati al secondo

typedef struct __attribute__((packed)) {
    uint32_t seq_id;            // Numero progressivo del campione
    int16_t voltage_dv;         // Tensione in decimi di Volt
} udp_sample_pkt_t;

static int16_t g_ring_buf[RING_SIZE];
static uint16_t g_head = 0;
static uint16_t g_tail = 0;
static uint16_t g_count = 0;
static uint32_t g_total_seq = 0;
static uint8_t g_sec_counter = 0;

static char g_target_ip[32] = "192.168.1.100";
static int g_target_port = 5005;

extern int Main_HasWiFiConnected(void);

static bool UDPBuffer_SendSingle(uint32_t seq, int16_t val) {
    int sock = lwip_socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
    if (sock < 0) return false;

    struct sockaddr_in dest_addr;
    memset(&dest_addr, 0, sizeof(dest_addr));
    dest_addr.sin_family = AF_INET;
    dest_addr.sin_port = htons(g_target_port);
    dest_addr.sin_addr.s_addr = inet_addr(g_target_ip);

    udp_sample_pkt_t pkt;
    pkt.seq_id = seq;
    pkt.voltage_dv = val;

    int sent = lwip_sendto(sock, &pkt, sizeof(pkt), 0,
                           (struct sockaddr *)&dest_addr, sizeof(dest_addr));
    lwip_close(sock);

    return (sent == sizeof(pkt));
}

static commandResult_t CMD_UDPBuffer_SetTarget(const void *context, const char *cmd, const char *args, int cmdFlags) {
    Tokenizer_TokenizeString(args, 0);
    if (Tokenizer_GetArgsCount() < 1) return CMD_RES_NOT_ENOUGH_ARGUMENTS;

    strncpy(g_target_ip, Tokenizer_GetArg(0), sizeof(g_target_ip) - 1);
    g_target_ip[sizeof(g_target_ip) - 1] = '\0';
    if (Tokenizer_GetArgsCount() >= 2) {
        g_target_port = Tokenizer_GetArgInteger(1);
    }
    ADDLOG_INFO(LOG_FEATURE_DRV, "UDPBuffer target: %s:%d", g_target_ip, g_target_port);
    return CMD_RES_OK;
}

void UDPBuffer_Init(void) {
    memset(g_ring_buf, 0, sizeof(g_ring_buf));
    g_head = 0;
    g_tail = 0;
    g_count = 0;
    g_total_seq = 0;
    g_sec_counter = 0;

    CMD_RegisterCommand("UDPBuffer_SetTarget", CMD_UDPBuffer_SetTarget, NULL);
    ADDLOG_INFO(LOG_FEATURE_DRV, "UDPBuffer RingBuffer avviato (2880 byte = 2h offline)");
}

void UDPBuffer_OnEverySecond(void) {
    g_sec_counter++;
    if (g_sec_counter >= SAMPLE_INTERVAL_SEC) {
        g_sec_counter = 0;

        float voltage = DRV_GetReading(OBK_VOLTAGE);
        float scaled = voltage * SCALE_FACTOR;
        if (scaled > 32767.0f) scaled = 32767.0f;
        if (scaled < -32768.0f) scaled = -32768.0f;
        int16_t val_fixed = (int16_t)(scaled >= 0 ? (scaled + 0.5f) : (scaled - 0.5f));

        g_ring_buf[g_head] = val_fixed;
        g_head = (g_head + 1) % RING_SIZE;
        g_total_seq++;

        if (g_count < RING_SIZE) {
            g_count++;
        } else {
            g_tail = (g_tail + 1) % RING_SIZE;
        }
    }

    if (g_count > 0 && Main_HasWiFiConnected()) {
        int sent_this_tick = 0;
        while (g_count > 0 && sent_this_tick < MAX_BURST_PER_SEC) {
            uint32_t sample_seq = g_total_seq - g_count;
            int16_t sample_val = g_ring_buf[g_tail];

            if (UDPBuffer_SendSingle(sample_seq, sample_val)) {
                g_tail = (g_tail + 1) % RING_SIZE;
                g_count--;
                sent_this_tick++;
            } else {
                break;
            }
        }
    }
}
