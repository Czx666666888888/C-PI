#ifndef ROBOT_CONTROL_CONFIG_H
#define ROBOT_CONTROL_CONFIG_H
/* User-selected wiring: OPS9 -> C-board 4-pin USART1, CRSF unplugged.
 * 0 restores the historical CRSF/colour-action task; never connect both TXs. */
#ifndef CPI_OPS_NAV_ENABLE
#define CPI_OPS_NAV_ENABLE 1
#endif
/* Standalone test: original PA0 KEY gate must be passed before tasks start.
 * 1: wait for ready/fresh OPS and submit one absolute (0,0.10m) goal per boot.
 * 0: restore manual-only trigger. This is a motion test firmware. */
#ifndef CPI_OPS_KEY_Y10CM_TEST
#define CPI_OPS_KEY_Y10CM_TEST 1
#endif
#endif
