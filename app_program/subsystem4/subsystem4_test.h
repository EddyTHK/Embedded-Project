/** @file subsystem4_test.h
 * @brief Non-actuating on-target checks of subsystem 4 (subsystem4_test.c).
 * Built only into the test image (make TEST=1).
 */
#ifndef SUBSYSTEM4_TEST_H
#define SUBSYSTEM4_TEST_H

#if APP_TEST
void subsystem4_test(void);
#endif

#endif /* SUBSYSTEM4_TEST_H */

/*** end of file ***/
