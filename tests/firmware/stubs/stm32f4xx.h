#ifndef TEST_STM32F4XX_H
#define TEST_STM32F4XX_H
/* Host tests are single-threaded; production uses the CMSIS memory barrier. */
#define __DMB() ((void)0)
#endif
