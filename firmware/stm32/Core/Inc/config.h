
/**
 * config.h - STM32F4 Discovery + W5500 UDP.
 * Low-level wheel RPM PID mengikuti referensi GitHub.
 * GPS dan IMU tetap menggunakan konfigurasi Patroll.
 */

#ifndef CONFIG_H
#define CONFIG_H

/* ===================== JARINGAN (W5500, UDP) ===================== */

#define NET_MAC          { 0x02, 0x08, 0xDC, 0x00, 0x00, 0x01 }
#define NET_IP           { 192, 168, 0, 50 }
#define NET_SUBNET       { 255, 255, 255, 0 }
#define NET_GATEWAY      { 192, 168, 0, 1 }
#define NET_DNS          { 8, 8, 8, 8 }

#define PC_IP            { 192, 168, 0, 28 }

#define CMD_PORT         5000U
#define TELEM_PORT       5001U

/* ===================== KEAMANAN ===================== */

#define CMD_TIMEOUT_MS   500U

/* ===================== PWM ===================== */

#define PWM_MAX                 1560
#define DIAG_PWM                960
#define PWM_LINEAR_MAX          1000    /* batas PWM khusus jalan lurus */
#define PWM_TURN_MAX            1350    /* batas PWM khusus belok */

/*
 * Kompatibilitas sementara dengan app.cpp lama.
 * Akan tidak diperlukan setelah migrasi wheel RPM PID.
 */
#define DRIVE_MAX_LINEAR_PWM    900
#define DRIVE_MAX_TURN_PWM      960

/* ===================== TARGET RPM & PID 4 RODA ===================== */

#define RPM_TARGET              100.0f
#define RPM_TARGET_TURN         110.0f  /* target RPM belok */

#define MANUAL_FIXED_SPEED      0 		/*ubah ke 1 kalau mau nyentak */
#define MANUAL_DEADZONE         0.15f

#define AUTO_STOP_ON_IMPACT     1

#define PID_PERIOD_MS           20U
#define RPM_WINDOW_SAMPLES      4U

/* Urutan roda: FL, RL, FR, RR */

#define PID_KP_LIST             { 5.0f, 5.0f, 5.0f, 5.0f }
#define PID_KI_LIST             { 10.0f, 10.0f, 10.0f, 10.0f }
#define PID_FF_LIST             { 12.0f, 12.0f, 12.0f, 12.0f }

#define PID_OUT_MAX             2400
#define PID_I_MAX               1200.0f

#define TUNE_WHEEL_MASK         0x0F

/* ===================== PEMASANGAN MOTOR ===================== */

#define MOTOR_FL_GROUP          0
#define MOTOR_RL_GROUP          1
#define MOTOR_FR_GROUP          2
#define MOTOR_RR_GROUP          3

#define MOTOR_FL_REVERSE        0
#define MOTOR_RL_REVERSE        0
#define MOTOR_FR_REVERSE        1
#define MOTOR_RR_REVERSE        1

/* ===================== ENCODER ===================== */

#define ENC_PPR                 7.0f
#define GEAR_RATIO              19.2f
#define ENC_DECODE_X            4.0f

#define ENC_COUNTS_PER_REV      \
    (ENC_PPR * ENC_DECODE_X * GEAR_RATIO)

/* Set 1 jika count negatif saat motor maju */

#define ENC_FL_INVERT           1
#define ENC_RL_INVERT           1
#define ENC_FR_INVERT           0
#define ENC_RR_INVERT           0

/*
 * FL : PE9, PE11  (TIM1)
 * RL : PE13, PE14 (EXTI)
 * FR : PC6, PC7   (TIM8)
 * RR : PC8, PC9   (EXTI)
 */

/* ===================== SENSOR ARUS ACS758 ===================== */

#define ACS_VREF_MV             3000.0f
#define ACS_VCC_MV              3000.0f

#define ACS_SENS_MV_PER_A       \
    (40.0f * ACS_VCC_MV / 5000.0f)

#define ACS_DIV_RATIO           1.0f

#define ACS_SAMPLES             32U
#define ACS_CAL_SAMPLES         512U
#define ACS_PERIOD_MS           10U

#define ACS_FILTER_ALPHA        0.25f

#define ACS1_INVERT             0
#define ACS2_INVERT             0

/* ===================== IMU BNO08x / TELEMETRI ===================== */

/* Konfigurasi IMU Patroll tetap dipertahankan */

#define IMU_I2C_ADDR_7BIT       0x4A

#define IMU_POLL_MS             5U
#define IMU_REPORT_US           20000UL

/* Telemetri 20 Hz mengikuti referensi GitHub */

#define TELEM_PERIOD_MS         50U

/* ===================== HEADING HOLD (RPM) ===================== */

#define HEADING_HOLD_ENABLE     1

#define HEADING_SIGN            1.0f

/* Satuan mengikuti kontrol RPM GitHub */

#define HEADING_KP              1.0f
#define HEADING_KD              0.10f

#define HEADING_MAX_RPM         25.0f

#define HEADING_W_DEADBAND      0.10f
#define HEADING_MIN_V           0.10f

/*
 * Kompatibilitas sementara dengan app.cpp lama.
 * Hapus setelah heading hold PWM lama diganti.
 */

#define HEADING_MAX_PWM         250

/* ===================== PENGAMAN IMU ===================== */

#define TILT_LIMIT_DEG          35.0f
#define TILT_CLEAR_DEG          25.0f

/* Referensi baru: percepatan dalam m/s^2 */

#define IMPACT_MPS2             8.0f
#define IMPACT_HOLD_MS          1000U

/*
 * Kompatibilitas sementara dengan app.cpp lama.
 */

#define IMPACT_G                0.8f

#endif /* CONFIG_H */
