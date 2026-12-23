/**
 * protocol.h - format paket STM32 <-> PC (SAMA PERSIS di firmware dan program PC).
 * Semua integer little-endian, struct packed.
 *
 *  PC  -> STM32 : CmdPacket   (9 byte),  50 Hz
 *  STM32 -> PC  : TelemPacket (77 byte), 10 Hz   (USB CDC atau UDP, isi paket sama)
 */
#ifndef PROTOCOL_H
#define PROTOCOL_H

#include <stdint.h>

#define CMD_MAGIC0      0xAA
#define CMD_MAGIC1      0x55
#define TELEM_MAGIC0    0xBB
#define TELEM_MAGIC1    0x66

/* flags telemetri */
#define TELEM_FLAG_IMU_OK      0x01
#define TELEM_FLAG_CMD_ACTIVE  0x02    /* perintah dari PC masih segar (belum timeout	) */
#define TELEM_FLAG_LINK_UP     0x04    /* link PC tersambung (USB terenumerasi / kabel Ethernet) */
#define TELEM_FLAG_DIAG        0x08    /* firmware sedang dalam mode tes kanal */
#define TELEM_FLAG_ACS_OK      0x10    /* sensor arus ACS758 (PC2/PC3) siap dibaca */
#define TELEM_FLAG_TILT        0x20    /* robot miring melebihi batas -> motor ditahan berhenti */
#define TELEM_FLAG_IMPACT      0x40    /* lonjakan percepatan (benturan) baru saja terdeteksi */
#define TELEM_FLAG_HOLD        0x80    /* heading hold aktif (robot menjaga arah lurus) */
#define TELEM_FLAG2_HDOP_VALID 0x02
/* flags2 telemetri */
#define TELEM_FLAG2_GPS_OK     0x01    /* fix 3D valid */

#pragma pack(push, 1)

typedef struct {
    uint8_t  magic0;     /* 0xAA */
    uint8_t  magic1;     /* 0x55 */
    uint8_t  seq;
    int16_t  v;          /* maju(+)/mundur(-)      -1000..+1000 */
    int16_t  w;          /* putar kiri(+)/kanan(-) -1000..+1000 */
    uint8_t  diag;       /* 0 = normal. 1..8 = tes SATU kanal PWM saja:
                            1=FL RPWM 2=FL LPWM 3=RL RPWM 4=RL LPWM
                            5=FR RPWM 6=FR LPWM 7=RR RPWM 8=RR LPWM */
    uint8_t  chk;        /* XOR semua byte sebelumnya */
} CmdPacket;             /* 9 byte */

typedef struct {
    uint8_t  magic0;     /* 0xBB */
    uint8_t  magic1;     /* 0x66 */
    uint8_t  seq;
    uint8_t  flags;
    uint32_t tick_ms;
    int16_t  pwmL;       /* PWM sisi kiri  -4080..4080 */
    int16_t  pwmR;       /* PWM sisi kanan -4080..4080 */
    int32_t  enc[4];     /* hitungan encoder  FL, RL, FR, RR */
    int16_t  rpm10[4];   /* RPM roda x10      FL, RL, FR, RR */
    int16_t  imu[7];     /* ax, ay, az, temp, gx, gy, gz (skala MPU6050) */
    int16_t  acs_cA[2];  /* arus ACS758 x100 (centi-ampere): OUT1 = PC2, OUT2 = PC3 */
    int16_t  att[3];     /* orientasi x100 derajat: roll, pitch, yaw (dari BNO08x) */
    int32_t  lat_e7;     /* lintang  derajat x 1e7 */
    int32_t  lon_e7;     /* bujur    derajat x 1e7 */
    uint16_t hdop100;    /* DOP x100 (NAV-PVT hanya punya pDOP) */
    uint16_t hacc_dm;    /* akurasi horizontal, desimeter */
    uint8_t  fix;        /* fixType UBX */
    uint8_t  nsv;        /* jumlah satelit */
    uint8_t  flags2;     /* TELEM_FLAG2_* */
    uint8_t  gps_seq;    /* naik tiap ada NAV-PVT baru */
    uint8_t  chk;
} TelemPacket;           /* 77 byte */

#pragma pack(pop)

typedef char telem_size_check_[(sizeof(TelemPacket) == 77) ? 1 : -1];
typedef char cmd_size_check_[(sizeof(CmdPacket) == 9) ? 1 : -1];

static inline uint8_t proto_xor(const void *p, unsigned len)
{
    const uint8_t *b = (const uint8_t *)p;
    uint8_t x = 0;
    for (unsigned i = 0; i < len; i++) { x ^= b[i]; }
    return x;
}

/* Skala konversi raw IMU */
#define IMU_ACCEL_LSB_PER_G   16384.0f
#define IMU_GYRO_LSB_PER_DPS  65.5f

#endif /* PROTOCOL_H */
