/* Test the production MQTT receiver with host-only lwIP/bridge doubles. */
#include <assert.h>
#include <stdio.h>
#include <string.h>
#define TM_WIFI_MQTT 1
#include "../../app_program/subsystem1/car_net.c"
#include "barcode_map.h"

volatile uint32_t g_barcode_map;
static unsigned acknowledgements, commands;
static uint8_t acknowledged[3];
static uint32_t subscriptions;
uint32_t car_net_bridge_ready(void) { return 1U; }
void car_net_bridge_state(uint32_t a, uint32_t b) { (void)a; (void)b; }
void car_net_bridge_log(char const *s) { (void)s; }
void car_net_bridge_command(uint32_t cmd, uint32_t seq)
{ assert(cmd == REMOTE_CMD_PAUSE && seq == 7); commands++; }
uint32_t car_net_bridge_set_barcode_map(uint8_t const letters[4])
{ return barcode_map_apply(letters) ? 1U : 0U; }
uint32_t car_net_bridge_get_barcode_map(void) { return g_barcode_map; }
uint32_t hal_time_us(void) { return 0U; }
int32_t cyw43_utk_join_again(void) { return 0; }
bool telem_ring_pop(telem_frame_t *frame) { (void)frame; return false; }
bool telem_ring_peek(telem_frame_t *frame, uint32_t *ticket) { (void)frame; (void)ticket; return false; }
void telem_ring_drop_front(uint32_t ticket) { (void)ticket; }
void telem_ring_note_send_fail(void) { }
int ipaddr_aton(char const *s, ip_addr_t *ip) { (void)s; (void)ip; return 1; }
mqtt_client_t *mqtt_client_new(void) { static mqtt_client_t c; return &c; }
void mqtt_set_inpub_callback(mqtt_client_t *c, mqtt_incoming_publish_cb_t p,
                            mqtt_incoming_data_cb_t d, void *a)
{ (void)c; (void)p; (void)d; (void)a; }
err_t mqtt_client_connect(mqtt_client_t *c, ip_addr_t const *ip, u16_t port,
    mqtt_connection_cb_t cb, void *arg, struct mqtt_connect_client_info_t const *ci)
{ (void)c; (void)ip; (void)port; (void)cb; (void)arg; (void)ci; return ERR_OK; }
err_t mqtt_subscribe(mqtt_client_t *c, char const *topic, u8_t qos, mqtt_request_cb_t cb, void *a)
{
    (void)c; (void)cb; (void)a;
    if (!strcmp(topic, "robot/cmd")) { subscriptions |= 1; }
    if (!strcmp(topic, "robot/barcode")) { subscriptions |= 2; }
    if (!strcmp(topic, "robot/barcode/map")) { assert(qos == 1); subscriptions |= 4; }
    return ERR_OK;
}
err_t mqtt_publish(mqtt_client_t *c, char const *topic, void const *data, u16_t len,
                    u8_t qos, u8_t retained, mqtt_request_cb_t cb, void *a)
{
    (void)c; (void)cb; (void)a;
    assert(!strcmp(topic, "robot/barcode/map/status") && len == 3 && qos == 1 && retained == 0);
    memcpy(acknowledged, data, 3); acknowledgements++;
    return ERR_OK;
}
void mqtt_disconnect(mqtt_client_t *c) { (void)c; }
u8_t mqtt_client_is_connected(mqtt_client_t *c) { (void)c; return 1; }

/* Test-local reference packer (independent of barcode_frame.h). */
static uint8_t const *F(char const *letters)
{
    static uint8_t frame[3];
    uint32_t bits = 0;
    for (int i = 0; i < 4; i++) { bits = (bits << 5) | (uint32_t)(letters[i] - 'A' + 1); }
    bits <<= 4;
    frame[0] = (uint8_t)(bits >> 16); frame[1] = (uint8_t)(bits >> 8); frame[2] = (uint8_t)bits;
    return frame;
}
static int acked(char const *letters) { return !memcmp(acknowledged, F(letters), 3); }

int main(void)
{
    /* Wire format pinned to a hand-computed value: QHMX -> 8A 1B 80. */
    assert(F("QHMX")[0] == 0x8A && F("QHMX")[1] == 0x1B && F("QHMX")[2] == 0x80);
    /* All possible splits of a three-byte payload, including byte-at-a-time. */
    for (unsigned split = 1; split < 3; split++)
    {
        uint8_t qhmx[3]; memcpy(qhmx, F("QHMX"), 3);
        on_incoming_publish(NULL, "robot/barcode/map", 3);
        on_incoming_data(NULL, qhmx, (u16_t)split, 0);
        assert(acknowledgements == split - 1);
        on_incoming_data(NULL, qhmx + split, (u16_t)(3 - split), MQTT_DATA_FLAG_LAST);
        assert(acknowledgements == split && acked("QHMX"));
    }
    uint8_t abcd[3]; memcpy(abcd, F("ABCD"), 3);
    on_incoming_publish(NULL, "robot/barcode/map", 3);
    for (unsigned i = 0; i < 3; i++)
    { on_incoming_data(NULL, abcd + i, 1, i == 2 ? MQTT_DATA_FLAG_LAST : 0); }
    assert(acked("ABCD") && barcode_map_lookup('D') == NAV_CMD_U_TURN);
    unsigned before = acknowledgements;
    /* duplicate letters, code 0, code 27..31, nonzero padding */
    uint8_t bad[4][3];
    memcpy(bad[0], F("AAAB"), 3);
    memcpy(bad[1], F("ABCD"), 3); bad[1][0] &= 0x07U;            /* left code 0 */
    memcpy(bad[2], F("ABCD"), 3); bad[2][0] |= 0xF8U;            /* left code 31 */
    memcpy(bad[3], F("ABCD"), 3); bad[3][2] |= 0x01U;            /* padding bit */
    for (unsigned i = 0; i < 4; i++)
    {
        on_incoming_publish(NULL, "robot/barcode/map", 3);
        on_incoming_data(NULL, bad[i], 3, MQTT_DATA_FLAG_LAST);
    }
    /* wrong lengths: short, long, and length mismatch */
    on_incoming_publish(NULL, "robot/barcode/map", 2);
    on_incoming_data(NULL, abcd, 2, MQTT_DATA_FLAG_LAST);
    on_incoming_publish(NULL, "robot/barcode/map", 4);
    on_incoming_data(NULL, (u8_t const *)"ABCD", 4, MQTT_DATA_FLAG_LAST);
    on_incoming_publish(NULL, "robot/barcode/map", 3);
    on_incoming_data(NULL, (u8_t const *)"ABCDE", 5, MQTT_DATA_FLAG_LAST);
    assert(acknowledgements == before && barcode_map_lookup('A') == NAV_CMD_TURN_LEFT);
    /* An abandoned partial update cannot leak into the following publish. */
    on_incoming_publish(NULL, "robot/barcode/map", 3);
    on_incoming_data(NULL, (u8_t const *)"XY", 2, 0);
    on_incoming_publish(NULL, "robot/barcode", 1);
    on_incoming_data(NULL, (u8_t const *)"Q", 1, MQTT_DATA_FLAG_LAST);
    assert(commands == 0 && acknowledgements == before);
    command_t command = {.seq = 7, .cmd = REMOTE_CMD_PAUSE};
    uint8_t encoded[COMMAND_FRAME_BYTES];
    assert(command_encode(&command, encoded, sizeof encoded) == sizeof encoded);
    on_incoming_publish(NULL, "robot/cmd", sizeof encoded);
    on_incoming_data(NULL, encoded, sizeof encoded, MQTT_DATA_FLAG_LAST);
    assert(commands == 1);
    g_state = COMMS_CONNECTING_MQTT; g_conn_result = MQTT_CONNECT_ACCEPTED;
    car_net_poll(1);
    assert(subscriptions == 5 && acked("ABCD"));
    puts("PASS: MQTT mapping fragmentation, validation, applied-map acknowledgement, reconnect subscriptions and existing command routing");
    return 0;
}
