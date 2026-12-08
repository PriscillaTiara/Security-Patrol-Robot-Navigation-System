/**
 * qmc5883l.h - Compass QMC5883L (di dalam MicoAir M10G-5883) lewat I2C1 (PB8 = SCL, PB9 = SDA).
 * Alamat I2C 7-bit = 0x0D.
 */
#ifndef QMC5883L_H
#define QMC5883L_H

#include "main.h"

#define MAG_I2C_ADDR_7BIT     0x0D
#define MAG_DECLINATION_DEG   0.5f     /* deklinasi magnet lokasi (Batam kira-kira +0.5 deg timur); cek di ngdc.noaa.gov */
#define MAG_HEADING_SIGN      1.0f     /* ganti -1.0f jika putar searah jarum jam malah nilai heading turun */
#define MAG_HEADING_OFFSET    0.0f     /* geser heading (deg) sesuai arah pemasangan modul di robot */

struct MagData {
    int16_t rawX, rawY, rawZ;
    float   x, y, z;          /* gauss, setelah kalibrasi */
    float   headingDeg;       /* 0..360, 0 = utara, searah jarum jam */
};

class Qmc5883l {
public:
    Qmc5883l() : ready_(false), err_(0), halErr_(0), calibrating_(false), lastOk_(0) {
        off_[0] = off_[1] = off_[2] = 0.0f;
        scl_[0] = scl_[1] = scl_[2] = 1.0f;
        mn_[0] = mn_[1] = mn_[2] = 0; mx_[0] = mx_[1] = mx_[2] = 0;
        m_ = MagData();
    }

    bool  begin();                         /* cek chip ID & set mode continuous 200 Hz, +-8 G */
    bool  update();                        /* baca jika data siap; true = ada sampel baru */
    bool  isReady() const { return ready_; }
    bool  isAlive() const { return ready_ && (HAL_GetTick() - lastOk_) < 500U; }
    const MagData &data() const { return m_; }
    uint32_t errors() const { return err_; }
    uint32_t halError() const { return halErr_; }

    /* Kalibrasi hard-iron + scale sederhana: panggil startCalibration(), putar robot/modul ke
     * segala arah (termasuk dimiringkan) ~15-20 detik sambil update() jalan, lalu finishCalibration(). */
    void  startCalibration();
    bool  finishCalibration();
    bool  isCalibrating() const { return calibrating_; }
    void  setCalibration(float ox, float oy, float oz, float sx, float sy, float sz);   /* isi manual dari hasil kalibrasi */
    void  getCalibration(float off[3], float scl[3]) const;

private:
    bool  writeReg(uint8_t reg, uint8_t val);
    bool  readRegs(uint8_t reg, uint8_t *buf, uint16_t n);
    void  recoverBus();

    bool     ready_;
    uint32_t err_, halErr_;
    bool     calibrating_;
    uint32_t lastOk_;
    float    off_[3], scl_[3];
    int16_t  mn_[3], mx_[3];
    MagData  m_;
};

#endif
