#ifndef ID5_TEACH_H
#define ID5_TEACH_H

/* ID5 motor degrees. Start each test from the same folded mechanical mark.
 * Trial only: dir=1 is down in Lift.c. No automatic write to the match table. */
#define CPI_ID5_TARGET_DEG       (-720.0f)
#define CPI_ID5_TEST_RPM         1000.0f
#define CPI_ID5_TEST_ACC_RPMPS   100U
#define CPI_ID5_MOVE_TIMEOUT_MS  10000U

/* Match: five signed OLED REL values from the same mechanical mark.
 * ARM_HOME captures the actual encoder zero once. Scan and stow use REL 0. */
#define ID5_UNSET                1000000.0f
#define ID5_RAW_REL              ID5_UNSET  /* turntable */
#define ID5_CAR_REL              ID5_UNSET  /* A/B/C */
#define ID5_GROUND_REL           ID5_UNSET  /* C and T bottom */
#define ID5_STACK_REL            ID5_UNSET  /* T top */
#define ID5_SAFE_REL             ID5_UNSET  /* transfer/carry */
#endif
