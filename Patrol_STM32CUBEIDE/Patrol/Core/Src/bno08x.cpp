#include "bno08x.h"
#include "config.h"
#include <math.h>
#include <string.h>

extern I2C_HandleTypeDef hi2c2;          /* dibuat CubeMX di main.c */

/* SHTP channel */
#define CH_EXEC             1
#define CH_CTRL             2
#define CH_REPORTS          3

/* SH-2 report ID */
#define RID_ACCEL           0x01
#define RID_GYRO            0x02
#define RID_GAME_RV         0x08
#define RID_SET_FEATURE     0xFD
#define RID_PROD_ID_REQ     0xF9
#define RID_PROD_ID_RESP    0xF8

#define G_MPS2              9.80665f
#define RAD2DEG             57.29578f
#define ACCEL_LSB_PER_G     16384.0f     /* skala paket telemetri (tetap sama seperti MPU6050) */
#define GYRO_LSB_PER_DPS    65.5f

static inline int16_t s16(const uint8_t *p) { return (int16_t)(p[0] | (p[1] << 8)); }

static int16_t toRaw(float v, float lsb)
{
    float x = v * lsb;
    if (x >  32767.0f) { x =  32767.0f; }
    if (x < -32768.0f) { x = -32768.0f; }
    return (int16_t)x;
}

void Bno08x::recoverBus()
{
    HAL_I2C_DeInit(&hi2c2);
    __HAL_RCC_I2C2_FORCE_RESET();
    __HAL_RCC_I2C2_RELEASE_RESET();
    HAL_I2C_Init(&hi2c2);                /* parameter tetap dari MX_I2C2_Init */
}

bool Bno08x::sendPacket(uint8_t ch, const uint8_t *payload, uint8_t n)
{
    uint8_t b[24];
    uint16_t len = (uint16_t)(n + 4U);
    b[0] = (uint8_t)(len & 0xFF);
    b[1] = (uint8_t)(len >> 8);
    b[2] = ch;
    b[3] = txSeq_[ch]++;
    memcpy(&b[4], payload, n);
    HAL_StatusTypeDef s = HAL_I2C_Master_Transmit(&hi2c2, (uint16_t)(addr7_ << 1), b, len, 50);
    if (s != HAL_OK) { halErr_ = HAL_I2C_GetError(&hi2c2); }
    return s == HAL_OK;
}

/* Return: panjang paket (termasuk header 4 byte), 0 = tidak ada data, -1 = error I2C */
int Bno08x::readPacket(uint8_t *buf, uint16_t cap)
{
    uint8_t h[4];
    if (HAL_I2C_Master_Receive(&hi2c2, (uint16_t)(addr7_ << 1), h, 4, 20) != HAL_OK) {
        halErr_ = HAL_I2C_GetError(&hi2c2);
        return -1;
    }
    uint16_t len = (uint16_t)((h[0] | (h[1] << 8)) & 0x7FFF);
    if (len <= 4U || len == 0x7FFFU) { return 0; }
    if (len > cap) { len = cap; }
    if (HAL_I2C_Master_Receive(&hi2c2, (uint16_t)(addr7_ << 1), buf, len, 30) != HAL_OK) {
        halErr_ = HAL_I2C_GetError(&hi2c2);
        return -1;
    }
    return (int)len;
}

bool Bno08x::enableReport(uint8_t id, uint32_t periodUs)
{
    uint8_t p[17] = { RID_SET_FEATURE, id, 0, 0, 0,
                      (uint8_t)(periodUs), (uint8_t)(periodUs >> 8),
                      (uint8_t)(periodUs >> 16), (uint8_t)(periodUs >> 24),
                      0, 0, 0, 0, 0, 0, 0, 0 };
    return sendPacket(CH_CTRL, p, sizeof(p));
}

void Bno08x::parseReports(const uint8_t *d, int n)
{
    int i = 0;
    while (i < n) {
        int sz;
        switch (d[i]) {
        case 0xFB: case 0xFA:   sz = 5;  break;     /* base timestamp / rebase */
        case RID_ACCEL:         sz = 10; break;
        case RID_GYRO:          sz = 10; break;
        case RID_GAME_RV:       sz = 12; break;
        default:                return;
        }
        if (i + sz > n) { return; }
        const uint8_t *r = &d[i];
        if (r[0] == RID_ACCEL) {
            for (int k = 0; k < 3; k++) { acc_[k] = s16(&r[4 + 2 * k]) / 256.0f; }     /* Q8 */
            haveAcc_ = true;
        } else if (r[0] == RID_GYRO) {
            for (int k = 0; k < 3; k++) { gyr_[k] = s16(&r[4 + 2 * k]) / 512.0f; }     /* Q9 */
            haveGyr_ = true;
        } else if (r[0] == RID_GAME_RV) {
            for (int k = 0; k < 4; k++) { q_[k] = s16(&r[4 + 2 * k]) / 16384.0f; }     /* Q14 */
            haveRot_ = true;
        }
        i += sz;
    }
}

void Bno08x::handlePacket(const uint8_t *p, int len)
{
    uint8_t ch = p[2];
    const uint8_t *d = &p[4];
    int n = len - 4;
    if (ch == CH_REPORTS) {
        lastRx_ = HAL_GetTick();
        parseReports(d, n);
    } else if (ch == CH_CTRL && n >= 4 && d[0] == RID_PROD_ID_RESP) {
        who_ = d[2];                     /* SW version major */
    }
}

void Bno08x::poll()
{
    for (int n = 0; n < 4; n++) {
        int len = readPacket(rx_, sizeof(rx_));
        if (len < 0) { err_++; recoverBus(); return; }
        if (len == 0) { return; }
        handlePacket(rx_, len);
    }
}

void Bno08x::drain(uint32_t ms)
{
    uint32_t t0 = HAL_GetTick();
    while ((HAL_GetTick() - t0) < ms) {
        poll();
        HAL_Delay(10);
    }
}

bool Bno08x::begin()
{
    ready_ = false;
    halErr_ = 0;
    who_ = 0;
    haveAcc_ = haveGyr_ = haveRot_ = false;

    /* Coba alamat dari config dulu (0x4A), lalu alternatifnya (0x4B jika DI/SA0 = HIGH) */
    const uint8_t cand[2] = { (uint8_t)IMU_I2C_ADDR_7BIT, (uint8_t)(IMU_I2C_ADDR_7BIT ^ 0x01) };
    bool found = false;
    for (int i = 0; i < 2 && !found; i++) {
        addr7_ = cand[i];
        if (HAL_I2C_IsDeviceReady(&hi2c2, (uint16_t)(addr7_ << 1), 2, 10) == HAL_OK) { found = true; }
        else { halErr_ = HAL_I2C_GetError(&hi2c2); recoverBus(); }
    }
    if (!found) { who_ = 0; addr7_ = 0; return false; }

    for (int i = 0; i < 6; i++) { txSeq_[i] = 0; }

    bool ok = true;
    const uint8_t rst = 0x01;
    ok &= sendPacket(CH_EXEC, &rst, 1);                     /* soft reset */
    HAL_Delay(300);
    drain(200);                                             /* buang advertisement + reset complete */

    const uint8_t pid[2] = { RID_PROD_ID_REQ, 0x00 };
    ok &= sendPacket(CH_CTRL, pid, 2);                      /* minta Product ID -> who_ */

    ok &= enableReport(RID_ACCEL,   IMU_REPORT_US);         /* accel + gravitasi, m/s^2 */
    ok &= enableReport(RID_GYRO,    IMU_REPORT_US);         /* gyro terkalibrasi, rad/s */
    ok &= enableReport(RID_GAME_RV, IMU_REPORT_US);         /* orientasi tanpa magnetometer */
    drain(100);

    ready_ = ok;
    return ok;
}

bool Bno08x::read(ImuData &o)
{
    if (!(haveAcc_ && haveGyr_ && haveRot_)) { return false; }
    if ((HAL_GetTick() - lastRx_) > 500U)    { return false; }   /* data basi: sensor berhenti */

    o.ax = acc_[0] / G_MPS2;  o.ay = acc_[1] / G_MPS2;  o.az = acc_[2] / G_MPS2;
    o.gx = gyr_[0] * RAD2DEG; o.gy = gyr_[1] * RAD2DEG; o.gz = gyr_[2] * RAD2DEG;
    o.tempC = 0.0f;

    /* Raw dalam skala yang sama dengan MPU6050 (+-2 g, 65.5 LSB/dps) -> program PC tidak perlu diubah */
    o.rawAx = toRaw(o.ax, ACCEL_LSB_PER_G);
    o.rawAy = toRaw(o.ay, ACCEL_LSB_PER_G);
    o.rawAz = toRaw(o.az, ACCEL_LSB_PER_G);
    o.rawGx = toRaw(o.gx, GYRO_LSB_PER_DPS);
    o.rawGy = toRaw(o.gy, GYRO_LSB_PER_DPS);
    o.rawGz = toRaw(o.gz, GYRO_LSB_PER_DPS);
    o.rawTemp = 0;

    const float qx = q_[0], qy = q_[1], qz = q_[2], qw = q_[3];
    float s = 2.0f * (qw * qy - qz * qx);
    if (s >  1.0f) { s =  1.0f; }
    if (s < -1.0f) { s = -1.0f; }
    o.rollDeg  = atan2f(2.0f * (qw * qx + qy * qz), 1.0f - 2.0f * (qx * qx + qy * qy)) * RAD2DEG;
    o.pitchDeg = asinf(s) * RAD2DEG;
    o.yawDeg   = atan2f(2.0f * (qw * qz + qx * qy), 1.0f - 2.0f * (qy * qy + qz * qz)) * RAD2DEG;
    return true;
}
