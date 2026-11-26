#include "main.h"
#include "gps.h"
#include <string.h>

extern UART_HandleTypeDef huart4;      /* dibuat CubeMX (UART4: PC10 TX, PC11 RX) */

/* ---------- Ring buffer diisi dari interrupt ---------- */
#define RB_SIZE 512U                   /* pangkat 2 */
static volatile uint8_t  s_rb[RB_SIZE];
static volatile uint16_t s_head = 0, s_tail = 0;
static uint8_t           s_rxByte;

static inline void rbPush(uint8_t b)
{
    uint16_t n = (uint16_t)((s_head + 1U) & (RB_SIZE - 1U));
    if (n != s_tail) { s_rb[s_head] = b; s_head = n; }   /* penuh -> byte dibuang */
}

extern "C" void HAL_UART_RxCpltCallback(UART_HandleTypeDef *h)
{
    if (h->Instance == UART4) {
        rbPush(s_rxByte);
        HAL_UART_Receive_IT(&huart4, &s_rxByte, 1);
    }
}

extern "C" void HAL_UART_ErrorCallback(UART_HandleTypeDef *h)
{
    if (h->Instance == UART4) {
        __HAL_UART_CLEAR_OREFLAG(&huart4);
        __HAL_UART_CLEAR_FEFLAG(&huart4);
        __HAL_UART_CLEAR_NEFLAG(&huart4);
        HAL_UART_Receive_IT(&huart4, &s_rxByte, 1);
    }
}

/* ---------- Driver ---------- */
bool Gps::begin()
{
    s_head = s_tail = 0;
    started_ = (HAL_UART_Receive_IT(&huart4, &s_rxByte, 1) == HAL_OK);
    return started_;
}

void Gps::update()
{
    if (!started_) { return; }
    while (s_tail != s_head) {
        uint8_t b = s_rb[s_tail];
        s_tail = (uint16_t)((s_tail + 1U) & (RB_SIZE - 1U));
        rxCount_++;
        feed(b);
    }
}

/* State machine UBX: B5 62 CLS ID LEN_L LEN_H PAYLOAD CK_A CK_B */
void Gps::feed(uint8_t b)
{
    switch (st_) {
    case 0: if (b == 0xB5) { st_ = 1; } break;
    case 1: st_ = (b == 0x62) ? 2 : (b == 0xB5 ? 1 : 0); break;
    case 2: cls_ = b; ckA_ = b; ckB_ = b; st_ = 3; break;
    case 3: id_  = b; ckA_ += b; ckB_ += ckA_; st_ = 4; break;
    case 4: len_ = b; ckA_ += b; ckB_ += ckA_; st_ = 5; break;
    case 5:
        len_ |= (uint16_t)(b << 8); ckA_ += b; ckB_ += ckA_;
        idx_ = 0;
        if (len_ > sizeof(buf_)) { st_ = 0; }          /* terlalu besar, abaikan */
        else                     { st_ = (len_ == 0) ? 7 : 6; }
        break;
    case 6:
        buf_[idx_++] = b; ckA_ += b; ckB_ += ckA_;
        if (idx_ >= len_) { st_ = 7; }
        break;
    case 7: st_ = (b == ckA_) ? 8 : 0; if (st_ == 0) { badCsum_++; } break;
    case 8:
        if (b == ckB_) {
            if (cls_ == 0x01 && id_ == 0x07 && len_ == 92) { parsePvt(buf_); }   /* NAV-PVT */
        } else {
            badCsum_++;
        }
        st_ = 0;
        break;
    default: st_ = 0; break;
    }
}

static inline uint16_t u16(const uint8_t *p) { return (uint16_t)(p[0] | (p[1] << 8)); }
static inline uint32_t u32(const uint8_t *p) { return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24); }
static inline int32_t  i32(const uint8_t *p) { return (int32_t)u32(p); }

void Gps::parsePvt(const uint8_t *p)
{
    d_.iTOW     = u32(p + 0);
    d_.year     = u16(p + 4);
    d_.month    = p[6];
    d_.day      = p[7];
    d_.hour     = p[8];
    d_.minute   = p[9];
    d_.second   = p[10];
    d_.fixType  = p[20];
    d_.fixOk    = (p[21] & 0x01U) != 0;
    d_.numSV    = p[23];
    d_.lonDeg   = (double)i32(p + 24) * 1e-7;
    d_.latDeg   = (double)i32(p + 28) * 1e-7;
    d_.altM     = (float)i32(p + 32) * 0.001f;
    d_.mslM     = (float)i32(p + 36) * 0.001f;
    d_.hAccM    = (float)u32(p + 40) * 0.001f;
    d_.speedMps = (float)i32(p + 60) * 0.001f;
    float c     = (float)i32(p + 64) * 1e-5f;
    if (c < 0.0f) { c += 360.0f; }
    d_.courseDeg = c;
    d_.pDop     = (float)u16(p + 76) * 0.01f;

    pktCount_++;
    lastPvt_ = HAL_GetTick();
}
