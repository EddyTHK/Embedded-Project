/** @file lsm303.c
 *
 * @brief LSM303DLHC driver (see lsm303.h).
 */
#include <tk/tkernel.h>
#include "../../device/include/dev_i2c.h"
#include "drv_lsm303.h"

#define ACC_ADDR       (0x19U) /* 0011001b (datasheet 5.1.2)          */
#define MAG_ADDR       (0x1EU) /* 0011110b (datasheet 5.1.3)          */
#define CTRL_REG1_A    (0x20U)
#define CTRL_REG4_A    (0x23U)
#define OUT_X_L_A      (0x28U)
#define CRA_REG_M      (0x00U)
#define CRB_REG_M      (0x01U)
#define MR_REG_M       (0x02U)
#define OUT_X_H_M      (0x03U)
#define IRA_REG_M      (0x0AU)
#define IRA_EXPECTED   (0x48U) /* 'H' (datasheet Table 16 default)    */
#define AUTO_INCREMENT (0x80U) /* SUB(7) = 1                          */

/* 100 Hz, normal mode, X/Y/Z on: ODR=0101, LPen=0, Z/Y/X=1. */
#define ACC_CTRL1_VALUE (0x57U)
/* BDU=1 (no torn samples), FS=01 (+/-4 g: impacts do not clip), HR=1. */
#define ACC_CTRL4_VALUE (0x98U)
/* 30 Hz output (DO=101). */
#define MAG_CRA_VALUE (0x14U)
/* Gain GN=001: +/-1.3 gauss, 1100 LSB/gauss. */
#define MAG_CRB_VALUE     (0x20U)
#define MAG_MR_CONTINUOUS (0x00U)

static ID g_dd = 0;

static bool
read_block (UW sadr, UB reg, UB * p_buf, SZ len)
{
    T_I2C_EXEC exec;
    SZ         asz;

    exec.sadr     = sadr;
    exec.snd_size = 1;
    exec.snd_data = &reg;
    exec.rcv_size = len;
    exec.rcv_data = p_buf;
    return (tk_swri_dev(g_dd, TDN_I2C_EXEC, &exec, sizeof(exec), &asz) >= E_OK);
}

bool
lsm303_init (void)
{
    UB id_val = 0U;

    if (g_dd <= 0)
    {
        /* Cast: string literal passed as the T-Monitor UB pointer type. */
        g_dd = tk_opn_dev((UB *)"iica", TD_UPDATE);
        if (g_dd < E_OK)
        {
            return (false);
        }
    }
    if ((i2c_read_reg(g_dd, MAG_ADDR, IRA_REG_M, &id_val) < E_OK) ||
        (id_val != IRA_EXPECTED))
    {
        return (false);
    }
    return (
        (i2c_write_reg(g_dd, ACC_ADDR, CTRL_REG1_A, ACC_CTRL1_VALUE) >= E_OK) &&
        (i2c_write_reg(g_dd, ACC_ADDR, CTRL_REG4_A, ACC_CTRL4_VALUE) >= E_OK) &&
        (i2c_write_reg(g_dd, MAG_ADDR, CRA_REG_M, MAG_CRA_VALUE) >= E_OK) &&
        (i2c_write_reg(g_dd, MAG_ADDR, CRB_REG_M, MAG_CRB_VALUE) >= E_OK) &&
        (i2c_write_reg(g_dd, MAG_ADDR, MR_REG_M, MAG_MR_CONTINUOUS) >= E_OK));
}

bool
lsm303_read_accel (int16_t * p_x, int16_t * p_y, int16_t * p_z)
{
    UB b_val[6];

    /* Cast: constant fits UB. */
    if (!read_block(ACC_ADDR, (UB)(OUT_X_L_A | AUTO_INCREMENT), b_val, 6))
    {
        return (false);
    }
    /* Little endian, 12-bit left-justified: shift down to counts. */
    /* Cast: widening, UB always fits uint16_t. */
    *p_x =
        (int16_t)((int16_t)((uint16_t)b_val[0] | ((uint16_t)b_val[1] << 8U)) >>
                  4);
    /* Cast: widening, UB always fits uint16_t. */
    *p_y =
        (int16_t)((int16_t)((uint16_t)b_val[2] | ((uint16_t)b_val[3] << 8U)) >>
                  4);
    /* Cast: widening, UB always fits uint16_t. */
    *p_z =
        (int16_t)((int16_t)((uint16_t)b_val[4] | ((uint16_t)b_val[5] << 8U)) >>
                  4);
    return (true);
}

bool
lsm303_read_mag (int16_t * p_x, int16_t * p_y, int16_t * p_z)
{
    UB b_val[6];

    if (!read_block(MAG_ADDR, OUT_X_H_M, b_val, 6))
    {
        return (false);
    }
    /* Order X, Z, Y; big endian (datasheet 7.2.4-7.2.6). */
    /* Cast: widening, UB always fits uint16_t. */
    *p_x = (int16_t)(((uint16_t)b_val[0] << 8U) | b_val[1]);
    /* Cast: widening, UB always fits uint16_t. */
    *p_z = (int16_t)(((uint16_t)b_val[2] << 8U) | b_val[3]);
    /* Cast: widening, UB always fits uint16_t. */
    *p_y = (int16_t)(((uint16_t)b_val[4] << 8U) | b_val[5]);
    return (true);
}

/*** end of file ***/
