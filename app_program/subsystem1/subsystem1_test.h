/** @file subsystem1_test.h
 * @brief Non-actuating on-target checks of subsystem 1 (subsystem1_test.c).
 * Built only into the test image (make TEST=1).
 */
#ifndef SUBSYSTEM1_TEST_H
#define SUBSYSTEM1_TEST_H

#if APP_TEST
void subsystem1_test(void);
#endif

#endif /* SUBSYSTEM1_TEST_H */

/*** end of file ***/
