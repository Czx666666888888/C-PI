#ifndef ROBOT_CONTROL_CONFIG_H
#define ROBOT_CONTROL_CONFIG_H
/* User-selected wiring: OPS9 -> C-board 4-pin USART1, CRSF unplugged.
 * 0 restores the historical CRSF/colour-action task; never connect both TXs. */
#ifndef CPI_OPS_NAV_ENABLE
#define CPI_OPS_NAV_ENABLE 1
#endif
#endif
