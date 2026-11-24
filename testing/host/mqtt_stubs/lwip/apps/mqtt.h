/* Host-only MQTT API double; never used by firmware builds. */
#ifndef TEST_MQTT_H
#define TEST_MQTT_H
#include <stdint.h>
#include <stddef.h>
typedef uint8_t u8_t;
typedef uint16_t u16_t;
typedef uint32_t u32_t;
typedef int err_t;
typedef struct { int unused; } mqtt_client_t;
typedef struct { uint32_t addr; } ip_addr_t;
typedef int mqtt_connection_status_t;
typedef void (*mqtt_request_cb_t)(void *, err_t);
typedef void (*mqtt_connection_cb_t)(mqtt_client_t *, void *, mqtt_connection_status_t);
typedef void (*mqtt_incoming_publish_cb_t)(void *, char const *, u32_t);
typedef void (*mqtt_incoming_data_cb_t)(void *, u8_t const *, u16_t, u8_t);
struct mqtt_connect_client_info_t {
    char const *client_id, *client_user, *client_pass;
    uint16_t keep_alive;
    char const *will_topic;
};
#define ERR_OK 0
#define MQTT_CONNECT_ACCEPTED 0
#define MQTT_DATA_FLAG_LAST 1
mqtt_client_t *mqtt_client_new(void);
void mqtt_set_inpub_callback(mqtt_client_t *, mqtt_incoming_publish_cb_t, mqtt_incoming_data_cb_t, void *);
err_t mqtt_client_connect(mqtt_client_t *, ip_addr_t const *, u16_t, mqtt_connection_cb_t, void *, struct mqtt_connect_client_info_t const *);
err_t mqtt_subscribe(mqtt_client_t *, char const *, u8_t, mqtt_request_cb_t, void *);
err_t mqtt_publish(mqtt_client_t *, char const *, void const *, u16_t, u8_t, u8_t, mqtt_request_cb_t, void *);
void mqtt_disconnect(mqtt_client_t *);
u8_t mqtt_client_is_connected(mqtt_client_t *);
#endif
