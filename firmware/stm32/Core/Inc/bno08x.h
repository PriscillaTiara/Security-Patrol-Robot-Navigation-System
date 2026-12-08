#ifndef BNO08X_H
#define BNO08X_H

#include "main.h"

struct ImuData {
    int16_t rawAx, rawAy, rawAz, rawTemp, rawGx, rawGy, rawGz;
    float ax, ay, az;                    /* g   */
    float gx, gy, gz;                    /* dps */
    float tempC;                         /* C   (BNO08x tidak punya sensor suhu -> 0) */
    float rollDeg, pitchDeg, yawDeg;     /* dari Game Rotation Vector (fusi di dalam sensor) */
};

class Bno08x {
public:
    Bno08x() : ready_(false), who_(0), err_(0), halErr_(0), addr7_(0), lastRx_(0),
               haveAcc_(false), haveGyr_(false), haveRot_(false)
    {
        for (int i = 0; i < 6; i++) { txSeq_[i] = 0; }
        for (int i = 0; i < 3; i++) { acc_[i] = 0; gyr_[i] = 0; }
        q_[0] = 0; q_[1] = 0; q_[2] = 0; q_[3] = 1.0f;
    }

    bool     begin();                  /* pakai hi2c2 dari CubeMX, auto-detect 0x4A/0x4B */
    void     poll();                   /* kuras paket SHTP dari sensor, panggil tiap IMU_POLL_MS */
    bool     read(ImuData &out);       /* ambil sampel terbaru (false jika belum/lama tidak ada data) */
    bool     isReady() const { return ready_; }
    uint8_t  whoAmI()  const { return who_; }       /* versi SW SH-2 dari Product ID (0 = belum menjawab) */
    uint32_t errors()  const { return err_; }
    uint32_t halError() const { return halErr_; }   /* HAL_I2C_ERROR_* terakhir saat gagal */
    uint8_t  addr7()   const { return addr7_; }     /* 0 = tidak ada yang menjawab */

private:
    void recoverBus();
    bool sendPacket(uint8_t ch, const uint8_t *payload, uint8_t n);
    int  readPacket(uint8_t *buf, uint16_t cap);
    bool enableReport(uint8_t id, uint32_t periodUs);
    void drain(uint32_t ms);
    void handlePacket(const uint8_t *p, int len);
    void parseReports(const uint8_t *d, int n);

    bool     ready_;
    uint8_t  who_;
    uint32_t err_;
    uint32_t halErr_;
    uint8_t  addr7_;
    uint32_t lastRx_;                  /* tick paket sensor terakhir */
    bool     haveAcc_, haveGyr_, haveRot_;
    uint8_t  txSeq_[6];
    float    acc_[3];                  /* m/s^2 */
    float    gyr_[3];                  /* rad/s */
    float    q_[4];                    /* i, j, k, real */
    uint8_t  rx_[320];
};

#endif
