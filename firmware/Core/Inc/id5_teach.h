#ifndef ID5_TEACH_H
#define ID5_TEACH_H

/* ID5 motor degrees. Start each test from the same folded mechanical mark.
 * Trial only: dir=1 is down in Lift.c. No automatic write to the match table. */
#define CPI_ID5_TARGET_DEG       (-360.0f)
#define CPI_ID5_TEST_RPM         20.0f
#define CPI_ID5_TEST_ACC_RPMPS   100U
#define CPI_ID5_MOVE_TIMEOUT_MS  10000U

/* Match teaching sheet. HOME is the repeatable encoder reading at the mark.
 * Fill the other rows with signed OLED REL from that same mark. */
#define ID5_UNSET                1000000.0f
#define ID5_HOME_DEG             0.0f
#define ID5_SAFE_REL             ID5_UNSET  /* clearance/carry */
#define ID5_RAW_REL              ID5_UNSET  /* turntable */
#define ID5_CAR_REL              ID5_UNSET  /* A/B/C */
#define ID5_GROUND_REL           ID5_UNSET  /* C and T bottom */
#define ID5_STACK_REL            ID5_UNSET  /* T top */
#define ID5_QR_REL               0.0f

/* Keep the unset sentinel invalid even with a negative home reading. */
#define ID5_FROM_HOME(rel) ((rel)==ID5_UNSET ? ID5_UNSET : ID5_HOME_DEG+(rel))
#endif
