/** @file car_net.c
 *
 * @brief Buddy 1 Wi-Fi / MQTT client state machine (approved statechart:
 *        DISCONNECTED -> CONNECTING_WIFI -> CONNECTING_MQTT -> CONNECTED,
 *        any loss -> BACKOFF 1 s, 2 s, 4 s, 8 s cap -> retry).
 *
 * Runs INSIDE the kernel's CYW43 radio service task (car_net_poll() is
 * called from its 2 ms loop), because lwIP and the CYW43 driver are not
 * thread-safe and that task already owns them.  It never blocks: every
 * step is a poll, so a lost access point costs only a few microseconds per
 * loop (NFR9) and never delays the control tasks, which all run at higher
 * priority than the radio task.
 *
 *   robot/telemetry  21-byte binary frames (telem_codec.h), QoS 0
 *   robot/status     9-byte binary heartbeat, QoS 0
 *   robot/cmd        3-byte binary command, subscribed; forwarded to the
 *                    Mission Controller within one radio loop (<= ~2 ms,
 *                    NFR7 asks <= 50 ms)
 */
#if TM_WIFI_MQTT

#include <stdbool.h>
#include "lwip/apps/mqtt.h"
#include "lwip/ip_addr.h"
#include "wifi_secrets.h"
#define CAR_MQTT_BROKER_IP        MQTT_BROKER_IP
#define CAR_MQTT_BROKER_PORT      MQTT_BROKER_PORT
#define CAR_MQTT_CLIENT_ID        MQTT_CLIENT_ID
#define CAR_MQTT_TOPIC_CMD        "robot/cmd"
#define CAR_MQTT_TOPIC_MAP        "robot/barcode/map"
#define CAR_MQTT_TOPIC_MAP_STATUS "robot/barcode/map/status"
#define CAR_MQTT_TOPIC_STATUS     "robot/status"
#define CAR_MQTT_TOPIC_TELEMETRY  "robot/telemetry"
#include "car_config.h"
#include "car_net.h"
#include "barcode_frame.h"
#include "telem_codec.h"
#include "telem_ring.h"
#include "drv_gpio.h"

#define WIFI_WAIT_MS (20000U) /* first join includes a scan    */
#define MQTT_WAIT_MS (10000U)
/* 2026-11-18: 4 -> 8, empties a backlog after a stall faster */
#define PUBLISH_PER_POLL (8)
#define KEEP_ALIVE_S     (10U)

extern int32_t cyw43_utk_join_again(void);

static comms_state_t   g_state       = COMMS_DISCONNECTED;
static uint32_t        g_t0_ms       = 0U;
static uint32_t        g_backoff_ms  = CAR_BACKOFF_MIN_MS;
static mqtt_client_t * gp_cli        = NULL;
static volatile int    g_conn_result = -1; /* set by connect callback */
static bool            gb_cmd_topic  = false;
static bool            gb_map_topic  = false;
static uint8_t         g_map_data[BARCODE_MAP_FRAME_BYTES];
static uint16_t        g_map_len    = 0U;
static bool            gb_announced = false;
static uint32_t        g_pub_fail   = 0U;

static bool
streq (const char * p_a, const char * p_b)
{
    while ((*p_a != '\0') && (*p_a == *p_b))
    {
        p_a++;
        p_b++;
    }
    return (*p_a == *p_b);
}

static uint32_t
now_ms (void)
{
    return (hal_time_us() / 1000U);
}

static void
set_state (comms_state_t s_val)
{
    car_fault_t loss = 0U;

    g_state = s_val;
    g_t0_ms = now_ms();
    if (s_val != COMMS_CONNECTED)
    {
        /* Cast: constant fits car_fault_t. */
        loss = (COMMS_CONNECTING_MQTT == s_val)
                   ? FAULT_MQTT_LOSS
                   : (FAULT_WIFI_LOSS | FAULT_MQTT_LOSS);
    }
    /* Casts: every comms_state_t value fits uint32_t; widening, car_fault_t
     * always fits uint32_t. */
    car_net_bridge_state((uint32_t)s_val, (uint32_t)loss);
}

static void
on_connection (mqtt_client_t * p_client, void * p_arg,
               mqtt_connection_status_t status)
{
    /* Cast: result deliberately unused. */
    (void)p_client;
    /* Cast: result deliberately unused. */
    (void)p_arg;
    /* Cast: every mqtt_connection_status_t value fits int. */
    g_conn_result = (int)status;
}

static void
publish_barcode_map (void)
{
    uint8_t frame[BARCODE_MAP_FRAME_BYTES];

    /* Echo only the applied map (3-byte binary frame, see barcode_map.h).
     * Three zero bytes mean unconfigured. */
    barcode_map_encode(car_net_bridge_get_barcode_map(), frame);
    /* Cast: result deliberately unused. */
    (void)mqtt_publish(gp_cli, CAR_MQTT_TOPIC_MAP_STATUS, frame,
                       BARCODE_MAP_FRAME_BYTES, 1U, 0U, NULL, NULL);
}

static void
on_incoming_publish (void * p_arg, const char * p_topic, u32_t tot_len)
{
    /* Cast: result deliberately unused. */
    (void)p_arg;
    gb_cmd_topic =
        (COMMAND_FRAME_BYTES == tot_len) && streq(p_topic, CAR_MQTT_TOPIC_CMD);
    gb_map_topic = (BARCODE_MAP_FRAME_BYTES == tot_len) &&
                   streq(p_topic, CAR_MQTT_TOPIC_MAP);
    g_map_len    = 0U;
}

static void
on_incoming_data (void * p_arg, const u8_t * p_data, u16_t len, u8_t flags)
{
    command_t command;

    /* Cast: result deliberately unused. */
    (void)p_arg;
    if (gb_map_topic)
    {
        if (len > (BARCODE_MAP_FRAME_BYTES - g_map_len))
        {
            gb_map_topic = false;
            return;
        }
        for (uint16_t idx = 0U; idx < len; idx++)
        {
            g_map_data[g_map_len++] = p_data[idx];
        }
        if ((flags & MQTT_DATA_FLAG_LAST) != 0U)
        {
            gb_map_topic = false;
            uint8_t letters[BARCODE_MAP_ROLES];

            if ((BARCODE_MAP_FRAME_BYTES == g_map_len) &&
                barcode_map_decode(g_map_data, letters) &&
                (car_net_bridge_set_barcode_map(letters) != 0U))
            {
                publish_barcode_map();
            }
        }
        return;
    }
    if ((!gb_cmd_topic) || (0U == (flags & MQTT_DATA_FLAG_LAST)))
    {
        return;
    }
    gb_cmd_topic = false;
    if (command_decode(p_data, len, &command))
    {
        /* Casts: every remote_cmd_t value fits uint32_t; widening, uint8_t
         * always fits uint32_t. */
        car_net_bridge_command((uint32_t)command.cmd, (uint32_t)command.seq);
    }
}

static void
start_mqtt (void)
{
    static struct mqtt_connect_client_info_t info;
    ip_addr_t                                broker;

    if (NULL == gp_cli)
    {
        gp_cli = mqtt_client_new();
    }
    if ((NULL == gp_cli) || (ipaddr_aton(CAR_MQTT_BROKER_IP, &broker) == 0))
    {
        set_state(COMMS_BACKOFF);
        return;
    }
    info.client_id   = CAR_MQTT_CLIENT_ID;
    info.client_user = NULL;
    info.client_pass = NULL;
    info.keep_alive  = KEEP_ALIVE_S;
    info.will_topic  = NULL;
    g_conn_result    = -1;
    mqtt_set_inpub_callback(gp_cli, on_incoming_publish, on_incoming_data,
                            NULL);
    if (mqtt_client_connect(gp_cli, &broker, CAR_MQTT_BROKER_PORT,
                            on_connection, NULL, &info) != ERR_OK)
    {
        set_state(COMMS_BACKOFF);
        return;
    }
    set_state(COMMS_CONNECTING_MQTT);
}

static void
publish_pending (void)
{
    telem_frame_t frame;
    uint32_t      ticket;
    int32_t       idx;

    /* 2026-11-18: a frame is removed from the queue only once MQTT took
     * it.  When MQTT's send buffer is full (a Wi-Fi stall), stop and try
     * the same frame again next poll instead of throwing it away.      */
    for (idx = 0; (idx < PUBLISH_PER_POLL) && telem_ring_peek(&frame, &ticket);
         idx++)
    {
        /* Cast: constant fits uint8_t. */
        const char * p_topic = ((uint8_t)TOPIC_STATUS == frame.topic)
                                   ? CAR_MQTT_TOPIC_STATUS
                                   : CAR_MQTT_TOPIC_TELEMETRY;

        if (mqtt_publish(gp_cli, p_topic, frame.data, frame.len, 0U, 0U, NULL,
                         NULL) != ERR_OK)
        {
            g_pub_fail++;
            telem_ring_note_send_fail();
            break;
        }
        telem_ring_drop_front(ticket);
    }
}

void
car_net_poll (uint32_t link_up)
{
    bool     b_link;
    uint32_t elapsed;

    if (0U == car_net_bridge_ready())
    {
        return;
    }
    b_link  = (link_up != 0U);
    elapsed = now_ms() - g_t0_ms;

    switch (g_state)
    {
        case COMMS_DISCONNECTED:
            set_state(COMMS_CONNECTING_WIFI);
            break;

        case COMMS_CONNECTING_WIFI:
            if (b_link)
            {
                start_mqtt();
            }
            else if (elapsed > WIFI_WAIT_MS)
            {
                set_state(COMMS_BACKOFF);
            }
            else
            {
                /* waiting for association + DHCP */
            }
            break;

        case COMMS_CONNECTING_MQTT:
            /* Cast: constant fits int. */
            if ((int)MQTT_CONNECT_ACCEPTED == g_conn_result)
            {
                /* Cast: result deliberately unused. */
                (void)mqtt_subscribe(gp_cli, CAR_MQTT_TOPIC_CMD, 0U, NULL,
                                     NULL);
                /* Cast: result deliberately unused. */
                (void)mqtt_subscribe(gp_cli, CAR_MQTT_TOPIC_MAP, 1U, NULL,
                                     NULL);
                publish_barcode_map();
                g_backoff_ms = CAR_BACKOFF_MIN_MS;
                set_state(COMMS_CONNECTED);
                if (!gb_announced)
                {
                    gb_announced = true;
                    car_net_bridge_log(
                        "[net] MQTT connected to broker " CAR_MQTT_BROKER_IP
                        "\n");
                }
            }
            else if ((g_conn_result > 0) || (elapsed > MQTT_WAIT_MS) ||
                     (!b_link))
            {
                mqtt_disconnect(gp_cli);
                set_state(COMMS_BACKOFF);
            }
            else
            {
                /* handshake in progress */
            }
            break;

        case COMMS_CONNECTED:
            if ((!b_link) || (0U == mqtt_client_is_connected(gp_cli)))
            {
                mqtt_disconnect(gp_cli);
                gb_announced = false;
                car_net_bridge_log("[net] connection lost - backing off\n");
                set_state(COMMS_BACKOFF);
            }
            else
            {
                publish_pending();
            }
            break;

        case COMMS_BACKOFF:
        default:
            if (elapsed >= g_backoff_ms)
            {
                g_backoff_ms = ((g_backoff_ms * 2U) > CAR_BACKOFF_MAX_MS)
                                   ? CAR_BACKOFF_MAX_MS
                                   : (g_backoff_ms * 2U);
                if (b_link)
                {
                    start_mqtt();
                }
                else
                {
                    /* Cast: result deliberately unused. */
                    (void)cyw43_utk_join_again();
                    set_state(COMMS_CONNECTING_WIFI);
                }
            }
            break;
    }
}

#endif /* TM_WIFI_MQTT */

/*** end of file ***/
