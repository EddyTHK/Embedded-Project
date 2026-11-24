/** @file lsm303.h
 *
 * @brief LSM303DLHC accelerometer + magnetometer over the kernel I2C driver
 *        ("iica" = I2C0 on GP16/GP17).  Register values VERIFIED against
 *        the LSM303DLHC datasheet (DocID018771 Rev 2) supplied in the pack.
 */
#ifndef LSM303_H
#define LSM303_H

#include <stdint.h>
#include <stdbool.h>

bool lsm303_init(void);                 /* false if the chip does not answer */
bool lsm303_read_accel(int16_t * p_x, int16_t * p_y, int16_t * p_z);
bool lsm303_read_mag(int16_t * p_x, int16_t * p_y, int16_t * p_z);

#endif /* LSM303_H */

/*** end of file ***/