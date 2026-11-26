/** @file app_runtime.c
 * @brief Shared startup barrier and checked task/message-buffer creation.
 */
#include "app_runtime.h"
#include "app.h"
#include "car_atomic.h"
#include "car_net.h"

app_mode_t               g_app_mode  = APP_MODE_NORMAL;
volatile uint32_t        g_ipc_drops = 0U;
static volatile uint32_t g_app_ready = 0U;

ER
app_create_queue (ID * p_id, uint32_t depth)
{
    T_CMBF cfg = { 0 };
    ID     id_val;

    cfg.mbfatr = TA_TFIFO;
    /* Cast: constant fits uint32_t. */
    cfg.bufsz  = (SZ)(depth * ((uint32_t)CAR_MSG_BYTES + 4U));
    cfg.maxmsz = CAR_MSG_BYTES;
    id_val     = tk_cre_mbf(&cfg);
    if (id_val <= E_OK)
    {
        return ((id_val < E_OK) ? id_val : E_SYS);
    }
    *p_id = id_val;
    return (E_OK);
}

ID
app_start_task (FP p_entry, PRI priority, UW processor, const char * p_name)
{
    T_CTSK cfg = { 0 };
    ID     id_val;
    ER     result;

    /* Cast: result deliberately unused. */
    (void)p_name;
    cfg.task    = p_entry;
    cfg.itskpri = priority;
    cfg.stksz   = TASK_STACK_SIZE;
    cfg.tskatr  = TA_HLNG | TA_RNG3;
#if TK_SUPPORT_SMP
    if (processor != 0U)
    {
        cfg.tskatr |= TA_ASSPRC;
        cfg.assprc = processor;
    }
#else
    /* Cast: result deliberately unused. */
    (void)processor;
#endif
    id_val = tk_cre_tsk(&cfg);
    if (id_val <= E_OK)
    {
        return ((id_val < E_OK) ? id_val : E_SYS);
    }
    result = tk_sta_tsk(id_val, 0);
    if (result < E_OK)
    {
        /* Cast: result deliberately unused. */
        (void)tk_del_tsk(id_val);
        return (result);
    }
    return (id_val);
}

void
app_wait_ready (void)
{
    while (0U == car_atomic_read(&g_app_ready))
    {
        /* Cast: result deliberately unused. */
        (void)tk_dly_tsk(1U);
    }
}

void
app_release_tasks (void)
{
    car_atomic_write(&g_app_ready, 1U);
}

bool
app_is_ready (void)
{
    return (car_atomic_read(&g_app_ready) != 0U);
}

uint32_t
car_net_bridge_ready (void)
{
    return (app_is_ready() && (APP_MODE_NORMAL == g_app_mode)) ? 1U : 0U;
}

/*** end of file ***/
