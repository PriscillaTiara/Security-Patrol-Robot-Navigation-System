#include "qmc5883l.h"
#include <math.h>

extern I2C_HandleTypeDef hi2c1;        /* dibuat CubeMX (I2C1: PB8 SCL, PB9 SDA) */

#define REG_DATA      0x00             /* XL XH YL YH ZL ZH */
#define REG_STATUS    0x06             /* bit0 DRDY, bit1 OVL, bit2 DOR */
#define REG_CTRL1     0x09
#define REG_CTRL2     0x0A
#define REG_PERIOD    0x0B             /* SET/RESET period, disarankan 0x01 */
#define REG_CHIPID    0x0D             /* harus 0xFF */

#define LSB_PER_GAUSS 3000.0f          /* range +-8 G */
#define RAD2DEG       57.29578f

bool Qmc5883l::writeReg(uint8_t reg, uint8_t val)
{
    HAL_StatusTypeDef s = HAL_I2C_Mem_Write(&hi2c1, (uint16_t)(MAG_I2C_ADDR_7BIT << 1), reg, I2C_MEMADD_SIZE_8BIT, &val, 1, 20);
    if (s != HAL_OK) { halErr_ = HAL_I2C_GetError(&hi2c1); err_++; }
    return s == HAL_OK;
}

bool Qmc5883l::readRegs(uint8_t reg, uint8_t *buf, uint16_t n)
{
    HAL_StatusTypeDef s = HAL_I2C_Mem_Read(&hi2c1, (uint16_t)(MAG_I2C_ADDR_7BIT << 1), reg, I2C_MEMADD_SIZE_8BIT, buf, n, 20);
    if (s != HAL_OK) { halErr_ = HAL_I2C_GetError(&hi2c1); err_++; }
    return s == HAL_OK;
}

void Qmc5883l::recoverBus()
{
    HAL_I2C_DeInit(&hi2c1);
    __HAL_RCC_I2C1_FORCE_RESET();
    __HAL_RCC_I2C1_RELEASE_RESET();
    HAL_I2C_Init(&hi2c1);
}

bool Qmc5883l::begin()
{
    ready_ = false;
    uint8_t id = 0;
    if (!readRegs(REG_CHIPID, &id, 1)) { recoverBus(); return false; }
    if (id != 0xFF) { return false; }                 /* bukan QMC5883L */

    if (!writeReg(REG_CTRL2, 0x80)) { return false; } /* soft reset */
    HAL_Delay(5);
    if (!writeReg(REG_PERIOD, 0x01)) { return false; }
    /* CTRL1 = OSR 512 (00) | RNG 8G (01) | ODR 200 Hz (11) | MODE continuous (01) = 0x1D */
    if (!writeReg(REG_CTRL1, 0x1D)) { return false; }

    ready_  = true;
    lastOk_ = HAL_GetTick();
    return true;
}

bool Qmc5883l::update()
{
    if (!ready_) { return false; }

    uint8_t st = 0;
    if (!readRegs(REG_STATUS, &st, 1)) {
        if (err_ % 5U == 0U) { recoverBus(); }
        return false;
    }
    if ((st & 0x01U) == 0U) { return false; }          /* belum ada data baru */

    uint8_t b[6];
    if (!readRegs(REG_DATA, b, 6)) { return false; }

    int16_t r[3];
    r[0] = (int16_t)(b[0] | (b[1] << 8));
    r[1] = (int16_t)(b[2] | (b[3] << 8));
    r[2] = (int16_t)(b[4] | (b[5] << 8));
    m_.rawX = r[0]; m_.rawY = r[1]; m_.rawZ = r[2];

    if (calibrating_) {
        for (int i = 0; i < 3; i++) {
            if (r[i] < mn_[i]) { mn_[i] = r[i]; }
            if (r[i] > mx_[i]) { mx_[i] = r[i]; }
        }
    }

    float c[3];
    for (int i = 0; i < 3; i++) {
        c[i] = ((float)r[i] - off_[i]) * scl_[i] / LSB_PER_GAUSS;
    }
    m_.x = c[0]; m_.y = c[1]; m_.z = c[2];

    /* Heading mendatar (anggap robot datar). Sumbu & arah bisa disesuaikan lewat MAG_HEADING_SIGN/OFFSET. */
    float h = MAG_HEADING_SIGN * atan2f(c[1], c[0]) * RAD2DEG + MAG_HEADING_OFFSET + MAG_DECLINATION_DEG;
    while (h <   0.0f) { h += 360.0f; }
    while (h >= 360.0f) { h -= 360.0f; }
    m_.headingDeg = h;

    lastOk_ = HAL_GetTick();
    return true;
}

void Qmc5883l::startCalibration()
{
    for (int i = 0; i < 3; i++) { mn_[i] = 32767; mx_[i] = -32768; }
    off_[0] = off_[1] = off_[2] = 0.0f;
    scl_[0] = scl_[1] = scl_[2] = 1.0f;
    calibrating_ = true;
}

bool Qmc5883l::finishCalibration()
{
    calibrating_ = false;
    float half[3];
    for (int i = 0; i < 3; i++) {
        half[i] = ((float)mx_[i] - (float)mn_[i]) * 0.5f;
        if (half[i] < 200.0f) { return false; }       /* rentang terlalu kecil: putaran kurang lengkap */
    }
    float avg = (half[0] + half[1] + half[2]) / 3.0f;
    for (int i = 0; i < 3; i++) {
        off_[i] = ((float)mx_[i] + (float)mn_[i]) * 0.5f;
        scl_[i] = avg / half[i];
    }
    return true;
}

void Qmc5883l::setCalibration(float ox, float oy, float oz, float sx, float sy, float sz)
{
    off_[0] = ox; off_[1] = oy; off_[2] = oz;
    scl_[0] = sx; scl_[1] = sy; scl_[2] = sz;
}

void Qmc5883l::getCalibration(float off[3], float scl[3]) const
{
    for (int i = 0; i < 3; i++) { off[i] = off_[i]; scl[i] = scl_[i]; }
}
