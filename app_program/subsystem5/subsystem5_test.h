/** @file subsystem5_test.h
 * @brief Non-actuating on-target checks of subsystem 5 (subsystem5_test.c).
 * Built only into the test image (make TEST=1).
 */
#ifndef SUBSYSTEM5_TEST_H
#define SUBSYSTEM5_TEST_H

#if APP_TEST
void subsystem5_test(void);
#endif

#endif /* SUBSYSTEM5_TEST_H */

/*** end of file ***/
