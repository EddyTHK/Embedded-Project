/* Host-only test: runtime mapping bridge and physical scanner lookup.
 * Telemetry/hardware doubles fail if accidentally called. */
#include <assert.h>
#include <stdio.h>
#include <tk/tkernel.h>
typedef struct { uint32_t hi, lo; } SYSTIM;
ER tk_get_otm(SYSTIM *time);
#include "../../app_program/subsystem1/telemetry_task.c"
#include "subsystem3/line_task.h"

ID g_mission_q = 1;
volatile uint32_t g_ipc_drops;
static car_evt_t event;
static unsigned posted;
/* Link-only doubles for task functions that this host test never runs. */
ER tk_get_otm(SYSTIM *time) { (void)time; assert(0); return E_OK; }
ER tk_dly_tsk(TMO delay) { (void)delay; assert(0); return E_OK; }
INT tm_printf(UB const *format, ...) { (void)format; assert(0); return 0; }
bool hal_gpio_get(uint32_t pin) { (void)pin; assert(0); return false; }
uint32_t hal_gpio_take_edges(uint32_t pin) { (void)pin; assert(0); return 0; }
void hal_gpio_input(uint32_t pin, hal_pull_t pull) { (void)pin; (void)pull; assert(0); }
uint32_t hal_time_us(void) { assert(0); return 0; }
bool hal_sample_clock_init(uint32_t period, hal_sample_cb_t cb)
{ (void)period; (void)cb; assert(0); return false; }
void hal_sample_clock_start(void) { assert(0); }
void telem_ring_push(telem_topic_t topic, uint8_t const *data, uint8_t len)
{ (void)topic; (void)data; (void)len; assert(0); }
uint32_t telem_ring_overwritten(void) { assert(0); return 0U; }
uint32_t telem_ring_send_fails(void) { assert(0); return 0U; }
ER tk_snd_mbf(ID id, void const *message, INT size, TMO timeout)
{
    assert(id == g_mission_q && size == 4 && timeout == TMO_POL);
    event = *(car_evt_t const *)message;
    posted++;
    return E_OK;
}

int main(void)
{
    char symbols[4];
    nav_cmd_t const commands[] = {NAV_CMD_TURN_LEFT, NAV_CMD_TURN_RIGHT,
                                  NAV_CMD_STRAIGHT, NAV_CMD_U_TURN};
    assert(car_net_bridge_get_barcode_map() == 0U);
    for (char c = 'A'; c <= 'Z'; c++) { assert(line_symbol_to_cmd(c) == NAV_CMD_NONE); }
    for (unsigned rotation = 0; rotation < 26; rotation++)
    {
        for (unsigned j = 0; j < 4; j++) { symbols[j] = (char)('A' + (rotation + j) % 26); }
        assert(car_net_bridge_set_barcode_map((uint8_t const *)symbols) == 1U);
        for (unsigned i = 0; i < 4; i++)
        { assert(line_symbol_to_cmd(symbols[i]) == commands[i]); }
    }
    assert(car_net_bridge_set_barcode_map((uint8_t const *)"AFWZ") == 1U);
    uint32_t saved_map = car_net_bridge_get_barcode_map();
    char const *invalid_maps[] = {"AAAA", "ABBC", "aBCD", "AB1D", "ABC ", "ABC*"};
    for (unsigned j = 0; j < sizeof invalid_maps / sizeof invalid_maps[0]; j++)
    {
        assert(car_net_bridge_set_barcode_map((uint8_t const *)invalid_maps[j]) == 0U);
        assert(car_net_bridge_get_barcode_map() == saved_map);
    }
    for (char c = 'A'; c <= 'Z'; c++)
    {
        if (c != 'A' && c != 'F' && c != 'W' && c != 'Z')
        { assert(line_symbol_to_cmd(c) == NAV_CMD_NONE); }
    }
    assert(posted == 0);
    puts("PASS: runtime mapping bridge, all A-Z letters in all four roles, unconfigured boot and invalid maps");
    return 0;
}
