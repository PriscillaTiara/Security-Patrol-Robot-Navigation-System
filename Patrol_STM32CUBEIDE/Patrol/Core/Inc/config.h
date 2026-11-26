/**
 * config.h - pengaturan firmware (STM32F4 Discovery + W5500 UDP).
 * Kontrol motor HANYA dari joystick / keyboard WASD di PC lewat UDP.
 */
#ifndef CONFIG_H
#define CONFIG_H

/* ===================== JARINGAN (W5500, UDP) =====================
 * Laptop : 192.168.0.28  / 255.255.255.0
 * STM32  : 192.168.0.50  / 255.255.255.0   (pastikan belum dipakai perangkat lain)
 */
#define NET_MAC          { 0x02, 0x08, 0xDC, 0x00, 0x00, 0x01 }
#define NET_IP           { 192, 168, 0, 50 }
#define NET_SUBNET       { 255, 255, 255, 0 }
#define NET_GATEWAY      { 192, 168, 0, 1 }      /* IP router (tidak dipakai jika kabel langsung) */
#define NET_DNS          { 8, 8, 8, 8 }

#define PC_IP            { 192, 168, 0, 28 }     /* IP laptop */
#define CMD_PORT         5000U                   /* STM32 mendengar perintah di port ini */
#define TELEM_PORT       5001U                   /* PC menerima telemetri di port ini    */

/* ===================== KEAMANAN ===================== */
#define CMD_TIMEOUT_MS   500U    /* tidak ada perintah selama ini -> motor STOP otomatis */

/* ===================== KECEPATAN (PWM resolusi asli timer STM32) =====================
 * PC mengirim v,w -1000..+1000 (joystick analog / keyboard). Dipetakan ke PWM:
 *   v = 1000  -> DRIVE_MAX_LINEAR_PWM        w = 1000 -> DRIVE_MAX_TURN_PWM
 * Timer: Period 4079 (ARR+1 = 4080 hitungan) -> PWM 20.59 kHz, resolusi 0..4080 (+-12 bit).
 * Nilai PWM di bawah ini langsung berupa nilai compare timer (bukan 0-255 lagi).
 */
#define PWM_MAX                 4080
#define DRIVE_MAX_LINEAR_PWM    1000   /* sebelumnya 120 (x16) */
#define DRIVE_MAX_TURN_PWM      900   /* sebelumnya 100 (x16) */
#define DIAG_PWM                960     /* PWM (0-4080) untuk mode tes satu kanal (sebelumnya 60) */

/* ===================== PEMASANGAN MOTOR =====================
 * Grup PWM (pasangan RPWM/LPWM):
 *   0 = TIM3 : PA6 / PA7     1 = TIM2 : PA5 / PA3
 *   2 = TIM4 : PD12 / PD13   3 = TIM12: PB14 / PB15
 * Sisi kiri = FL + RL, sisi kanan = FR + RR.
 */
#define MOTOR_FL_GROUP          0
#define MOTOR_RL_GROUP          1
#define MOTOR_FR_GROUP          2
#define MOTOR_RR_GROUP          3

/* Set 1 jika roda berputar mundur saat "maju" (menukar RPWM <-> LPWM) */
#define MOTOR_FL_REVERSE        0
#define MOTOR_RL_REVERSE        0
#define MOTOR_FR_REVERSE        1
#define MOTOR_RR_REVERSE        1

/* ===================== ENCODER ===================== */
#define ENC_PPR                 7.0f
#define GEAR_RATIO              19.2f
#define ENC_DECODE_X            4.0f
#define ENC_COUNTS_PER_REV      (ENC_PPR * ENC_DECODE_X * GEAR_RATIO)   /* 537.6 */

/* Set 1 jika hitungan negatif saat motor maju (atau tukar kabel A/B) */
#define ENC_FL_INVERT           1
#define ENC_RL_INVERT           1
#define ENC_FR_INVERT           0
#define ENC_RR_INVERT           0
/*  FL : PE9 , PE11 (TIM1)       RL : PE13, PE14 (EXTI)
 *  FR : PC6 , PC7  (TIM8)       RR : PC8 , PC9  (EXTI)  */

/* ===================== SENSOR ARUS ACS758LCB-050B =====================
 *  OUT1 -> PC2 (ADC1_IN12)    OUT2 -> PC3 (ADC1_IN13)
 *  Jalur arus motor lewat IP+ / IP- (lubang besar modul), BUKAN lewat pin OU1/OU2.
 */
#define ACS_VREF_MV             3000.0f   /* tegangan referensi ADC (VDDA). Discovery umumnya 3.0 V -> ukur pin 3V */
#define ACS_VCC_MV              3000.0f   /* tegangan catu VCC modul ACS (3.3 V atau 5 V) */
#define ACS_SENS_MV_PER_A       (40.0f * ACS_VCC_MV / 5000.0f)   /* 40 mV/A pada 5 V, ratiometrik */
#define ACS_DIV_RATIO           1.0f      /* rasio pembagi tegangan di OUT (Vsensor/Vadc); 1.0 jika tanpa pembagi */
#define ACS_SAMPLES             32U       /* sampel ADC dirata-rata per pembacaan */
#define ACS_CAL_SAMPLES         512U      /* sampel untuk kalibrasi arus nol saat boot */
#define ACS_PERIOD_MS           10U       /* baca sensor tiap 10 ms */
#define ACS_FILTER_ALPHA        0.25f     /* filter eksponensial 0..1 (kecil = lebih halus) */
#define ACS1_INVERT             0         /* set 1 jika arus maju terbaca negatif */
#define ACS2_INVERT             0

/* ===================== IMU / TELEMETRI ===================== */
#define IMU_I2C_ADDR_7BIT       0x4A     /* BNO08x: 0x4A (DI/SA0 LOW), 0x4B (HIGH) */
#define IMU_POLL_MS             5U       /* kuras paket sensor tiap 5 ms */
#define IMU_REPORT_US           20000UL  /* laporan sensor 50 Hz */
#define TELEM_PERIOD_MS         100U     /* kirim telemetri 10 Hz */

/* ===================== HEADING HOLD (jaga arah lurus pakai yaw + gyro Z) ===================== */
#define HEADING_HOLD_ENABLE     1
#define HEADING_SIGN            1.0f     /* ganti -1.0f jika koreksi malah memperbesar simpangan */
#define HEADING_KP              12.0f    /* PWM per derajat error yaw */
#define HEADING_KD              1.5f     /* PWM per dps kecepatan putar (peredam) */
#define HEADING_MAX_PWM         250      /* batas koreksi */
#define HEADING_W_DEADBAND      30       /* |w| di bawah ini dianggap lurus (satuan PWM) */
#define HEADING_MIN_V           50       /* aktif hanya jika |v| di atas ini (satuan PWM) */

/* ===================== PENGAMAN IMU ===================== */
#define TILT_LIMIT_DEG          35.0f    /* lebih miring dari ini -> motor berhenti */
#define TILT_CLEAR_DEG          25.0f    /* kembali di bawah ini -> boleh jalan lagi (histeresis) */
#define IMPACT_G                0.8f     /* simpangan |a| dari 1 g yang dianggap benturan */
#define IMPACT_HOLD_MS          1000U    /* flag benturan ditahan selama ini */

#endif /* CONFIG_H */
