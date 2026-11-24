/** @file subsystem3_test.h
 * @brief Non-actuating on-target checks of subsystem 3 (subsystem3_test.c).
 * Built only into the test image (make TEST=1).
 */
#ifndef SUBSYSTEM3_TEST_H
#define SUBSYSTEM3_TEST_H

#if APP_TEST
void subsystem3_test(void);
#endif

#endif /* SUBSYSTEM3_TEST_H */

/*** end of file ***/
