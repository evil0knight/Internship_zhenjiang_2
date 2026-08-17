/******************************************************************************
 * Temporary firmware test switches. Disable all switches for production.
 *****************************************************************************/

#ifndef SERVICE_TEST_CONFIG_H
#define SERVICE_TEST_CONFIG_H

/* Master switch for the current ground-station diagnostic session. */
#define AT_TEST

#ifdef AT_TEST
/* Clamp negative depth to zero during land testing. */
#define SERVICE_CONTROL_LAND_TEST

/* Emit and expose the end-to-end controller path bitmap. */
#define CONTROL_LINK_DIAGNOSTIC_TEST

/* Emit and expose the I2C transaction path bitmap. */
#define I2C_DIAGNOSTIC_TEST
#endif

#endif /* SERVICE_TEST_CONFIG_H */
