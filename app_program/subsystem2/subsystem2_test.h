/** @file subsystem2_test.h
 * @brief Non-actuating on-target checks of subsystem 2 (subsystem2_test.c).
 * Built only into the test image (make TEST=1).
 */
#ifndef SUBSYSTEM2_TEST_H
#define SUBSYSTEM2_TEST_H

#if APP_TEST
void subsystem2_test(void);
#endif

#endif /* SUBSYSTEM2_TEST_H */

/*** end of file ***/
