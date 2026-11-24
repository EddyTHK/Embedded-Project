/* Host test double only. Never placed on the firmware include path. */
#ifndef STARTUP_TEST_KERNEL_H
#define STARTUP_TEST_KERNEL_H
#include <stdint.h>
#include <stddef.h>
typedef int32_t INT;
typedef int32_t ID;
typedef int32_t ER;
typedef int32_t PRI;
typedef int32_t SZ;
typedef uint32_t UW;
typedef uint32_t UINT;
typedef uint32_t TMO;
typedef uint32_t RELTIM;
typedef unsigned char UB;
typedef void (*FP)(INT, void *);
typedef struct {void * exinf; UW mbfatr; SZ bufsz; SZ maxmsz;} T_CMBF;
typedef struct {void * exinf; FP task; PRI itskpri; SZ stksz; UW tskatr; UW assprc;} T_CTSK;
#define IMPORT extern
#define EXPORT
#define E_OK 0
#define E_SYS (-5)
#define E_NOMEM (-10)
#define TA_TFIFO 0U
#define TA_HLNG 0U
#define TA_RNG3 0U
#define TMO_FEVR UINT32_MAX
#define TMO_POL 0U
#define TK_SUPPORT_SMP 0
#define DI(s) ((s)=0U)
#define EI(s) ((void)(s))
ID tk_cre_mbf(T_CMBF const * p_cfg);
ID tk_cre_tsk(T_CTSK const * p_cfg);
ER tk_sta_tsk(ID id, INT code);
ER tk_del_tsk(ID id);
ER tk_snd_mbf(ID id, void const * p_message, INT size, TMO timeout);
ER tk_dly_tsk(TMO delay);
ER tk_slp_tsk(TMO timeout);
#endif
