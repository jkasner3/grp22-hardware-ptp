#ifndef PTP_SERVO_REGS_H
#define PTP_SERVO_REGS_H
/* Register map of rtl/ptp_servo_axil.sv (VERSION "PTS2"). Byte offsets from the
 * block's AXI-Lite base; all registers are 32-bit. Keep in step with the RTL and
 * with the register table in docs/servo.md.
 */

#define PTP_SERVO_VERSION_PTS2    0x50545332u

#define PTP_SERVO_CTRL            0x00u  /* RW  [0] servo_en  [1] servo_reset (self-clearing) */
#define PTP_SERVO_STATUS          0x04u  /* R/W1C, bits below */
#define PTP_SERVO_KP              0x08u  /* RW  Q16.16 scaled_ppm per ns */
#define PTP_SERVO_KI              0x0Cu  /* RW  Q16.16 scaled_ppm per ns */
#define PTP_SERVO_MAX_FREQ        0x10u  /* RW  scaled_ppm */
#define PTP_SERVO_FIRST_STEP      0x14u  /* RW  ns, 0 = off */
#define PTP_SERVO_STEP_THRESH     0x18u  /* RW  ns, 0 = off */
#define PTP_SERVO_VERSION         0x1Cu  /* RO */
#define PTP_SERVO_T(k)            (0x20u + 0x10u * (unsigned)(k))  /* k = 0..3 for t1..t4 */
#define PTP_SERVO_T_NS            0x0u   /* + PTP_SERVO_T(k): nanoseconds */
#define PTP_SERVO_T_SEC_LO        0x4u   /* seconds[31:0] */
#define PTP_SERVO_T_SEC_HI        0x8u   /* seconds[47:32] */
#define PTP_SERVO_CMD             0x60u  /* WO  write 1: process T1..T4 */
#define PTP_SERVO_SAMPLE_CNT      0x64u  /* RO */
#define PTP_SERVO_FREQ_OUT        0x68u  /* RO  last frequency sent to the clock, scaled_ppm */
#define PTP_SERVO_OFFSET_LO       0x70u  /* RO  signed 64-bit ns, slave - master */
#define PTP_SERVO_OFFSET_HI       0x74u
#define PTP_SERVO_DELAY_LO        0x78u  /* RO  signed 64-bit ns */
#define PTP_SERVO_DELAY_HI        0x7Cu
#define PTP_SERVO_SW_FREQ         0x80u  /* WO  servo_en = 0 only */
#define PTP_SERVO_SW_STEP_LO      0x84u  /* RW */
#define PTP_SERVO_SW_STEP_HI      0x88u  /* WO  servo_en = 0 only: sends step {HI,LO} */
#define PTP_SERVO_CLK_EPOCH       0x8Cu  /* RO  clock generation, +1 per step */
#define PTP_SERVO_CLK_STATUS      0x90u  /* R/W1C, bits below */
#define PTP_SERVO_CLK_ERR_CNT     0x94u  /* RO  rejected clock commands */

/* CTRL */
#define PTP_SERVO_CTRL_EN         (1u << 0)
#define PTP_SERVO_CTRL_RESET      (1u << 1)
/* STATUS */
#define PTP_SERVO_ST_BUSY         (1u << 0)
#define PTP_SERVO_ST_LOCKED       (1u << 1)
#define PTP_SERVO_ST_STEPPED      (1u << 2)
#define PTP_SERVO_ST_NEG_DELAY    (1u << 3)
#define PTP_SERVO_ST_DONE         (1u << 4)  /* W1C */
#define PTP_SERVO_ST_OVERRUN      (1u << 5)  /* W1C */
/* CLK_STATUS */
#define PTP_SERVO_CLK_TX_VALID    (1u << 0)
#define PTP_SERVO_CLK_RX_VALID    (1u << 1)
#define PTP_SERVO_CLK_STEP_BUSY   (1u << 2)
#define PTP_SERVO_CLK_OVERRUN     (1u << 3)  /* sticky until reset */
#define PTP_SERVO_CLK_CMD_ERROR   (1u << 4)  /* W1C */

#endif
