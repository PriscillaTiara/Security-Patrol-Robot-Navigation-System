/**
 * gps.h - Driver GPS MicoAir M10G-5883 (u-blox M10) lewat UART4 (PC10 = TX, PC11 = RX).
 * Default modul: 115200 baud, protokol UBX-NAV-PVT, 5 Hz.
 * Penerimaan byte via interrupt + ring buffer, parsing dilakukan di Gps::update() (dipanggil dari loop).
 */
#ifndef GPS_H
#define GPS_H

#include "main.h"

#define GPS_UART_BAUD      115200U
#define GPS_TIMEOUT_MS     1500U     /* tidak ada paket PVT selama ini -> data dianggap mati */

struct GpsData {
    uint8_t  fixType;     /* 0 none, 2 = 2D, 3 = 3D, 4 = GNSS+dead reckoning */
    uint8_t  numSV;       /* jumlah satelit dipakai */
    bool     fixOk;       /* flag gnssFixOK dari modul */
    double   latDeg;      /* derajat (+utara) */
    double   lonDeg;      /* derajat (+timur) */
    float    altM;        /* tinggi elipsoid (m) */
    float    mslM;        /* tinggi di atas permukaan laut (m) */
    float    speedMps;    /* kecepatan di tanah (m/s) */
    float    courseDeg;   /* arah gerak 0..360 (hanya berarti saat bergerak) */
    float    hAccM;       /* perkiraan akurasi horizontal (m) */
    float    pDop;
    float    hDop;
    bool	 hDopValid;
    uint16_t year;
    uint8_t  month, day, hour, minute, second;   /* UTC */
    uint32_t iTOW;
};

class Gps {
public:
	Gps() : rxCount_(0),
	        pktCount_(0),
	        badCsum_(0),
	        lastPvt_(0),
	        lastDop_(0),
	        st_(0),
	        len_(0),
	        idx_(0),
	        ckA_(0),
	        ckB_(0),
	        cls_(0),
	        id_(0),
	        started_(false)
	{
	    d_ = GpsData();
	}

    bool     begin();                         /* mulai penerimaan UART4 (interrupt) */
    void     update();                        /* panggil sesering mungkin dari loop */
    bool     hasData() const { return started_ && pktCount_ > 0 && (HAL_GetTick() - lastPvt_) < GPS_TIMEOUT_MS; }
    bool hasHDOP() const {
        return started_ &&
               d_.hDopValid &&
               (HAL_GetTick() - lastDop_) < GPS_TIMEOUT_MS;
    }
    bool     hasFix()  const { return hasData() && d_.fixOk && d_.fixType >= 3; }
    const GpsData &data() const { return d_; }
    uint32_t bytes()   const { return rxCount_; }    /* diagnosa: total byte diterima */
    uint32_t packets() const { return pktCount_; }   /* diagnosa: jumlah NAV-PVT valid */
    uint32_t badChecksum() const { return badCsum_; }

private:
    void feed(uint8_t b);
    void parsePvt(const uint8_t *p);
    void parseDop(const uint8_t *p);
    uint32_t lastDop_;

    GpsData  d_;
    uint32_t rxCount_, pktCount_, badCsum_, lastPvt_;
    uint8_t  st_;
    uint16_t len_, idx_;
    uint8_t  ckA_, ckB_, cls_, id_;
    bool     started_;
    uint8_t  buf_[100];
};

#endif
