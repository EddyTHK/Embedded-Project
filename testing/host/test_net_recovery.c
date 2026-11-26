/* Buddy 1 / NFR5, FR13: host test of the production Wi-Fi/MQTT state machine
 * (car_net.c) and the telemetry frame ring (telem_ring.c).  Every lwIP/CYW43
 * call is a host double with a controllable clock, link and broker, so the
 * reconnect timing and publish behaviour can be checked without hardware.
 * Never part of the firmware build. */
#include <assert.h>
#include <stdio.h>
#include <string.h>
#define TM_WIFI_MQTT 1
#include "../../app_program/subsystem1/car_net.c"

static int g_pass, g_fail;
#define CHECK(c) do { if (c) { g_pass++; } else { g_fail++; \
    printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); } } while (0)

/* ---------------------------------------------------------------- doubles */
static uint32_t g_now_us;                 /* fake clock                      */
static uint32_t g_ready = 1U;             /* startup gate                    */
static uint32_t g_bridge_state = 99U;     /* last comms state reported        */
static uint32_t g_bridge_loss;            /* last loss fault bits reported    */
static unsigned g_joins, g_connects, g_disconnects, g_subs, g_map_echo;
static unsigned g_published, g_publish_fail_next;
static u8_t     g_connected = 0U;         /* broker session alive?           */
static mqtt_connection_cb_t g_conn_cb;
static void *   g_conn_arg;
volatile uint32_t g_barcode_map;

uint32_t hal_time_us(void) { return g_now_us; }
uint32_t car_net_bridge_ready(void) { return g_ready; }
void car_net_bridge_state(uint32_t s, uint32_t loss) { g_bridge_state = s; g_bridge_loss = loss; }
void car_net_bridge_command(uint32_t cmd, uint32_t seq) { (void)cmd; (void)seq; }
uint32_t car_net_bridge_set_barcode_map(uint8_t const l[4]) { (void)l; return 1U; }
uint32_t car_net_bridge_get_barcode_map(void) { return g_barcode_map; }
void car_net_bridge_log(char const * s) { (void)s; }
int32_t cyw43_utk_join_again(void) { g_joins++; return 0; }
int ipaddr_aton(char const * s, ip_addr_t * ip) { (void)s; ip->addr = 1U; return 1; }
mqtt_client_t * mqtt_client_new(void) { static mqtt_client_t c; return &c; }
void mqtt_set_inpub_callback(mqtt_client_t * c, mqtt_incoming_publish_cb_t p,
                             mqtt_incoming_data_cb_t d, void * a)
{ (void)c; (void)p; (void)d; (void)a; }
err_t mqtt_client_connect(mqtt_client_t * c, ip_addr_t const * ip, u16_t port,
                          mqtt_connection_cb_t cb, void * arg,
                          struct mqtt_connect_client_info_t const * ci)
{ (void)c; (void)ip; (void)port; (void)ci; g_conn_cb = cb; g_conn_arg = arg; g_connects++; return ERR_OK; }
err_t mqtt_subscribe(mqtt_client_t * c, char const * t, u8_t q, mqtt_request_cb_t cb, void * a)
{ (void)c; (void)t; (void)q; (void)cb; (void)a; g_subs++; return ERR_OK; }
err_t mqtt_publish(mqtt_client_t * c, char const * topic, void const * d, u16_t len,
                   u8_t q, u8_t r, mqtt_request_cb_t cb, void * a)
{
    (void)c; (void)d; (void)q; (void)r; (void)cb; (void)a;
    if (!strcmp(topic, "robot/barcode/map/status")) { g_map_echo++; return ERR_OK; }
    if (g_publish_fail_next > 0U) { g_publish_fail_next--; return -1; }
    CHECK((!strcmp(topic, "robot/telemetry") && len == TELEM_FRAME_BYTES) ||
          (!strcmp(topic, "robot/status") && len == HEARTBEAT_FRAME_BYTES));
    g_published++;
    return ERR_OK;
}
void mqtt_disconnect(mqtt_client_t * c) { (void)c; g_disconnects++; g_connected = 0U; }
u8_t mqtt_client_is_connected(mqtt_client_t * c) { (void)c; return g_connected; }

/* ---------------------------------------------------------------- helpers */
/* Advance the clock in 2 ms radio-loop steps, polling each time.          */
static void run_ms(uint32_t ms, uint32_t link)
{
    for (uint32_t t = 0U; t < ms; t += 2U) { g_now_us += 2000U; car_net_poll(link); }
}

/* Time (ms) the client stays in BACKOFF before trying again.              */
static uint32_t backoff_length(uint32_t link)
{
    uint32_t start = g_now_us, joins = g_joins, connects = g_connects;
    while ((g_joins == joins) && (g_connects == connects) && (g_now_us - start < 60000000U))
    { g_now_us += 1000U; car_net_poll(link); }
    return (g_now_us - start) / 1000U;
}

static void broker_answers(int status)
{
    g_connected = (status == MQTT_CONNECT_ACCEPTED) ? 1U : 0U;
    g_conn_cb(NULL, g_conn_arg, status);
}

/* QA-H11: simulate the producer overwriting a frame already peeked by radio. */
static void test_stale_ring_ticket(void)
{
    telem_frame_t pending;
    uint32_t ticket;
    uint32_t stale_ticket;
    uint8_t marker;
    uint32_t overwritten = telem_ring_overwritten();

    for (marker = 0U;
         marker < TELEM_RING_SLOTS && telem_ring_peek(&pending, &ticket);
         marker++)
    {
        telem_ring_drop_front(ticket);
    }
    CHECK(!telem_ring_peek(&pending, &ticket));

    for (marker = 0U; marker < TELEM_RING_SLOTS; marker++)
    {
        telem_ring_push(TOPIC_TELEMETRY, &marker, 1U);
    }
    if (!telem_ring_peek(&pending, &stale_ticket))
    {
        CHECK(false);
        return;
    }
    CHECK(pending.len == 1U && pending.data[0] == 0U);
    telem_ring_push(TOPIC_STATUS, &marker, 1U);
    CHECK(telem_ring_overwritten() == overwritten + 1U);
    telem_ring_drop_front(stale_ticket);

    for (marker = 1U; marker <= TELEM_RING_SLOTS; marker++)
    {
        if (!telem_ring_peek(&pending, &ticket))
        {
            CHECK(false);
            return;
        }
        CHECK(pending.len == 1U && pending.data[0] == marker &&
              pending.topic == (marker == TELEM_RING_SLOTS ? TOPIC_STATUS : TOPIC_TELEMETRY));
        telem_ring_drop_front(ticket);
    }
    CHECK(!telem_ring_peek(&pending, &ticket));
    printf("  QA-H11: stale ring ticket preserves all 32 surviving frames in order\n");
}

int main(void)
{
    uint8_t frame[TELEM_FRAME_BYTES] = { 0 };
    uint8_t hb[HEARTBEAT_FRAME_BYTES] = { 0 };
    uint32_t b[6];

    /* NFR4: nothing happens before the startup gate opens. */
    g_ready = 0U;
    run_ms(100U, 1U);
    CHECK(g_connects == 0U && g_bridge_state == 99U);
    g_ready = 1U;

    /* Normal connect: Wi-Fi up -> MQTT handshake -> CONNECTED, subscriptions
     * (robot/cmd, robot/barcode/map), applied map echoed, loss bits cleared. */
    run_ms(10U, 1U);
    CHECK(g_connects == 1U && g_bridge_state == (uint32_t)COMMS_CONNECTING_MQTT);
    CHECK(g_bridge_loss == (uint32_t)FAULT_MQTT_LOSS);
    broker_answers(MQTT_CONNECT_ACCEPTED);
    run_ms(4U, 1U);
    CHECK(g_bridge_state == (uint32_t)COMMS_CONNECTED && g_bridge_loss == 0U);
    CHECK(g_subs == 2U && g_map_echo == 1U);

    /* Telemetry path: queued frames are published in order; a failed publish
     * keeps the frame for the next poll instead of losing it. */
    telem_ring_push(TOPIC_TELEMETRY, frame, (uint8_t)TELEM_FRAME_BYTES);
    telem_ring_push(TOPIC_STATUS, hb, (uint8_t)HEARTBEAT_FRAME_BYTES);
    g_publish_fail_next = 1U;
    run_ms(2U, 1U);
    CHECK(g_published == 0U && telem_ring_send_fails() == 1U);
    run_ms(2U, 1U);
    CHECK(g_published == 2U);
    run_ms(2U, 1U);
    CHECK(g_published == 2U);                      /* nothing sent twice */
    printf("  connect, subscribe, map echo, ordered publish, retry after send failure\n");

    /* NFR5: broker lost -> BACKOFF, then 1, 2, 4, 8, 8 s between attempts
     * while the broker keeps refusing (Wi-Fi link stays up). */
    g_connected = 0U;
    run_ms(2U, 1U);
    CHECK(g_bridge_state == (uint32_t)COMMS_BACKOFF &&
          g_bridge_loss == (uint32_t)(FAULT_WIFI_LOSS | FAULT_MQTT_LOSS));
    for (int i = 0; i < 5; i++)
    {
        b[i] = backoff_length(1U);
        CHECK(g_bridge_state == (uint32_t)COMMS_CONNECTING_MQTT);
        broker_answers(5);                             /* refused */
        run_ms(2U, 1U);
        CHECK(g_bridge_state == (uint32_t)COMMS_BACKOFF);
    }
    printf("  backoff while broker refuses: %u %u %u %u %u ms\n",
           (unsigned)b[0], (unsigned)b[1], (unsigned)b[2], (unsigned)b[3], (unsigned)b[4]);
    CHECK(b[0] >= 1000U && b[0] <= 1004U);
    CHECK(b[1] >= 2000U && b[1] <= 2004U);
    CHECK(b[2] >= 4000U && b[2] <= 4004U);
    CHECK(b[3] >= 8000U && b[3] <= 8004U);
    CHECK(b[4] >= 8000U && b[4] <= 8004U);         /* capped at 8 s */

    /* A successful reconnect resets the backoff to 1 s. */
    (void)backoff_length(1U);
    broker_answers(MQTT_CONNECT_ACCEPTED);
    run_ms(2U, 1U);
    CHECK(g_bridge_state == (uint32_t)COMMS_CONNECTED);
    g_connected = 0U;
    run_ms(2U, 1U);
    b[5] = backoff_length(1U);
    CHECK(b[5] >= 1000U && b[5] <= 1004U);
    printf("  backoff reset to %u ms after a successful reconnect\n", (unsigned)b[5]);

    /* Wi-Fi link lost: re-join Wi-Fi after the backoff, not MQTT. */
    broker_answers(MQTT_CONNECT_ACCEPTED);
    run_ms(2U, 1U);
    CHECK(g_bridge_state == (uint32_t)COMMS_CONNECTED);
    run_ms(2U, 0U);
    CHECK(g_bridge_state == (uint32_t)COMMS_BACKOFF);
    {
        unsigned joins = g_joins, connects = g_connects;
        (void)backoff_length(0U);
        CHECK(g_joins == joins + 1U && g_connects == connects &&
              g_bridge_state == (uint32_t)COMMS_CONNECTING_WIFI);
    }
    /* No access point for 20 s -> back to BACKOFF (never blocks). */
    run_ms(20100U, 0U);
    CHECK(g_bridge_state == (uint32_t)COMMS_BACKOFF);
    /* Link returns -> MQTT again -> CONNECTED, frames flow again. */
    (void)backoff_length(1U);
    broker_answers(MQTT_CONNECT_ACCEPTED);
    run_ms(2U, 1U);
    CHECK(g_bridge_state == (uint32_t)COMMS_CONNECTED);
    telem_ring_push(TOPIC_TELEMETRY, frame, (uint8_t)TELEM_FRAME_BYTES);
    run_ms(2U, 1U);
    CHECK(g_published == 3U);
    printf("  Wi-Fi loss -> re-join; 20 s join timeout -> backoff; recovery resumes publishing\n");

    /* MQTT handshake with no answer times out after 10 s. */
    g_connected = 0U;
    run_ms(2U, 1U);
    (void)backoff_length(1U);
    run_ms(10100U, 1U);
    CHECK(g_bridge_state == (uint32_t)COMMS_BACKOFF);

    /* Buffer overflow while offline: oldest frames overwritten and counted. */
    {
        uint32_t before = telem_ring_overwritten();
        for (unsigned i = 0U; i < TELEM_RING_SLOTS + 5U; i++)
        { telem_ring_push(TOPIC_TELEMETRY, frame, (uint8_t)TELEM_FRAME_BYTES); }
        CHECK(telem_ring_overwritten() >= before + 5U);
    }
    printf("  MQTT handshake timeout; offline buffer overwrites oldest and counts it\n");
    test_stale_ring_ticket();

    printf("\nnet recovery: %d passed, %d failed\n", g_pass, g_fail);
    return (g_fail == 0) ? 0 : 1;
}
