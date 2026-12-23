/**
 * app.cpp - Patroll STM32F4 + W5500 UDP.
 *
 * Low-level drive follows the GitHub wheel-RPM PID architecture:
 *   PC -> STM32 : CmdPacket (v, w, diag) via UDP
 *   STM32 -> PC : TelemPacket (77-byte Patroll format)
 *
 * GPS (M10G via UART4) and BNO08x IMU are deliberately retained from
 * the user's Patroll firmware. This file is MANUAL-only for now:
 * EKF does not send motor commands and no AUTO mode is enabled here.
 */
#include <math.h>
#include <stdint.h>

#include "app.h"
#include "main.h"
#include "config.h"
#include "motor.h"
#include "encoder.h"
#include "acs.h"
#include "bno08x.h"
#include "diffdrive.h"
#include "net.h"
#include "gps.h"
#include "protocol.h"

extern TIM_HandleTypeDef htim1, htim2, htim3, htim4, htim8, htim12;

#define LINK_LOSS_STOP_MS 100U
#define ACCEL_G_TO_MPS2   9.80665f

/* ---------- Wheel order: FL, RL, FR, RR ---------- */
enum { FL = 0, RL, FR, RR, NUM_WHEEL };

struct PwmGroup {
    TIM_HandleTypeDef *htim;
    uint32_t chR;
    uint32_t chL;
};

static const PwmGroup kGroup[NUM_WHEEL] = {
    { &htim3,  TIM_CHANNEL_1, TIM_CHANNEL_2 }, /* FL: PA6 / PA7 */
    { &htim2,  TIM_CHANNEL_1, TIM_CHANNEL_4 }, /* RL: PA5 / PA3 */
    { &htim4,  TIM_CHANNEL_1, TIM_CHANNEL_2 }, /* FR: PD12 / PD13 */
    { &htim12, TIM_CHANNEL_1, TIM_CHANNEL_2 }  /* RR: PB14 / P B15 */
};

static Motor g_motor[NUM_WHEEL] = {
    Motor(kGroup[FL].htim, kGroup[FL].chR, kGroup[FL].chL, MOTOR_FL_REVERSE),
    Motor(kGroup[RL].htim, kGroup[RL].chR, kGroup[RL].chL, MOTOR_RL_REVERSE),
    Motor(kGroup[FR].htim, kGroup[FR].chR, kGroup[FR].chL, MOTOR_FR_REVERSE),
    Motor(kGroup[RR].htim, kGroup[RR].chR, kGroup[RR].chL, MOTOR_RR_REVERSE)
};

/* DiffDrive dipertahankan hanya untuk stopNow() secara serentak.
 * Update direct-PWM DiffDrive TIDAK dipanggil lagi; output normal berasal dari PID tiap roda.
 */
static DiffDrive g_drive(&g_motor[FL], &g_motor[RL], &g_motor[FR], &g_motor[RR]);
static Encoder   g_enc[NUM_WHEEL];
static Bno08x    g_imu;
static Acs       g_acs;
static Gps       g_gps;

/* ---------- Runtime/network state ---------- */
static bool     g_netOk       = false;
static bool     g_cmdSeen     = false;
static bool     g_cmdActive   = false;
static bool     g_linkDown    = false;
static uint32_t g_linkDownAt  = 0U;
static uint32_t g_lastCmd     = 0U;
static uint32_t g_tTelem      = 0U;
static uint32_t g_tNetRetry   = 0U;
static uint32_t g_tImuRetry   = 0U;
static uint32_t g_tImuPoll    = 0U;
static uint32_t g_tPid        = 0U;
static uint8_t  g_txSeq       = 0U;
static uint8_t  g_diag        = 0U;  /* 0 normal; 1..8 single PWM-channel diagnostic */

/* ---------- Sensor/safety state ---------- */
static ImuData  g_im;
static bool     g_imOk        = false;
static bool     g_tilt        = false;
static bool     g_holdActive  = false;
static bool     g_impactActive = false;
static uint32_t g_impactAt    = 0U;

/* ---------- Manual command and RPM-PID state ---------- */
static float    g_cmdV        = 0.0f; /* normalized -1..+1 */
static float    g_cmdW        = 0.0f; /* normalized -1..+1 */
static bool     g_mHold       = false;
static float    g_mTarget     = 0.0f;

static int32_t  g_cnt[NUM_WHEEL]  = {0, 0, 0, 0};
static float    g_rpm[NUM_WHEEL]  = {0.0f, 0.0f, 0.0f, 0.0f};
static float    g_tgt[NUM_WHEEL]  = {0.0f, 0.0f, 0.0f, 0.0f};
static float    g_pidI[NUM_WHEEL] = {0.0f, 0.0f, 0.0f, 0.0f};
static int8_t   g_sgn[NUM_WHEEL]  = {0, 0, 0, 0};
static int16_t  g_pwm[NUM_WHEEL]  = {0, 0, 0, 0};
static int32_t  g_hCnt[NUM_WHEEL][RPM_WINDOW_SAMPLES + 1] = {{0}};
static uint32_t g_hT[RPM_WINDOW_SAMPLES + 1] = {0U};
static uint8_t  g_hIdx = 0U;
static uint8_t  g_hFill = 0U;

static const float kKp[NUM_WHEEL] = PID_KP_LIST;
static const float kKi[NUM_WHEEL] = PID_KI_LIST;
static const float kFf[NUM_WHEEL] = PID_FF_LIST;

/* ---------- Small helpers ---------- */
static int16_t clamp16(int32_t x, int32_t lo, int32_t hi)
{
    if (x < lo) { x = lo; }
    if (x > hi) { x = hi; }
    return (int16_t)x;
}

static uint16_t clampU16(float x, float lo, float hi)
{
    if (x < lo) { x = lo; }
    if (x > hi) { x = hi; }
    return (uint16_t)(x + 0.5f);
}

static float wrap180(float angle)
{
    while (angle > 180.0f)  { angle -= 360.0f; }
    while (angle < -180.0f) { angle += 360.0f; }
    return angle;
}

/* Heading hold menggunakan yaw BNO08x dan gyro Z.
 * Pada driver BNO08x milik Patroll: yawDeg dalam derajat, gz dalam deg/s.
 */
static float holdCorrRpm(float targetYawDeg)
{
    const float err = wrap180(targetYawDeg - g_im.yawDeg);
    float corr = HEADING_SIGN * (HEADING_KP * err - HEADING_KD * g_im.gz);

    if (corr >  HEADING_MAX_RPM) { corr =  HEADING_MAX_RPM; }
    if (corr < -HEADING_MAX_RPM) { corr = -HEADING_MAX_RPM; }
    return corr;
}

/* Ubah perintah v,w (-1..+1) menjadi target RPM kiri dan kanan.
 * Konvensi GitHub: l=v-w, r=v+w. Urutan roda: FL, RL, FR, RR.
 */
static void computeTargets(float &targetLeft, float &targetRight, bool &isTurning)
{
    targetLeft = 0.0f;
    targetRight = 0.0f;
    g_holdActive = false;
    isTurning = false;

    float left = g_cmdV - g_cmdW;
    float right = g_cmdV + g_cmdW;
    const float maxSide = (fabsf(left) > fabsf(right)) ? fabsf(left) : fabsf(right);

    if (maxSide < MANUAL_DEADZONE) {
        g_mHold = false;
        return;
    }

    const bool straight =
        (fabsf(g_cmdW) < HEADING_W_DEADBAND) &&
        (fabsf(g_cmdV) > HEADING_MIN_V);

#if MANUAL_FIXED_SPEED
    if (straight) {
        const float direction = (g_cmdV > 0.0f) ? 1.0f : -1.0f;
        left = direction;
        right = direction;
    } else {
        left /= maxSide;
        right /= maxSide;
    }
#else
    if (maxSide > 1.0f) {
        left /= maxSide;
        right /= maxSide;
    }
#endif

    const float rpmTgt = straight ? RPM_TARGET : RPM_TARGET_TURN;
    targetLeft  = left  * rpmTgt;
    targetRight = right * rpmTgt;
    isTurning   = !straight;

#if HEADING_HOLD_ENABLE
    if (straight && g_imOk) {
        if (!g_mHold) {
            g_mHold = true;
            g_mTarget = g_im.yawDeg;
        }
        const float correction = holdCorrRpm(g_mTarget);
        targetLeft  -= correction;
        targetRight += correction;
        g_holdActive = true;
    } else {
        g_mHold = false;
    }
#endif
}
/* Update count dan RPM setiap PID_PERIOD_MS menggunakan rolling window.
 * Selisih unsigned 32-bit membuat delta tetap benar saat counter int32 wrap.
 */
static void rpmUpdate(uint32_t now)
{
    const uint8_t historySize = (uint8_t)(RPM_WINDOW_SAMPLES + 1U);
    const uint8_t current = g_hIdx;

    for (int i = 0; i < NUM_WHEEL; ++i) {
        g_cnt[i] = g_enc[i].count();
        g_hCnt[i][current] = g_cnt[i];
    }

    g_hT[current] = now;
    if (g_hFill < historySize) {
        ++g_hFill;
    }

    if (g_hFill >= 2U) {
        const uint8_t oldest = (g_hFill < historySize)
            ? 0U
            : (uint8_t)((current + 1U) % historySize);
        const uint32_t spanMs = now - g_hT[oldest];

        if (spanMs > 0U) {
            for (int i = 0; i < NUM_WHEEL; ++i) {
                const int32_t delta = (int32_t)(
                    (uint32_t)g_hCnt[i][current] -
                    (uint32_t)g_hCnt[i][oldest]
                );
                g_rpm[i] = ((float)delta / ENC_COUNTS_PER_REV) *
                           (60000.0f / (float)spanMs);
            }
        }
    }

    g_hIdx = (uint8_t)((current + 1U) % historySize);
}

/* Satu langkah closed-loop PID untuk masing-masing roda. */
static void pidStep(float dtSeconds)
{
    float targetLeft = 0.0f;
    float targetRight = 0.0f;
    bool isTurning = false;
    computeTargets(targetLeft, targetRight, isTurning);

    const int32_t capPwm = isTurning ? PWM_TURN_MAX : PWM_LINEAR_MAX;
    const float   maxOut = (float)((capPwm < PID_OUT_MAX) ? capPwm : PID_OUT_MAX);

    const float target[NUM_WHEEL] = {
        targetLeft, targetLeft, targetRight, targetRight
    };

    for (int i = 0; i < NUM_WHEEL; ++i) {
        const float t = (((TUNE_WHEEL_MASK >> i) & 1U) != 0U)
            ? target[i] : 0.0f;
        g_tgt[i] = t;

        if (t == 0.0f) {
            g_pidI[i] = 0.0f;
            g_sgn[i] = 0;
            g_pwm[i] = 0;
            g_motor[i].stop();
            continue;
        }

        const int8_t direction = (t > 0.0f) ? 1 : -1;
        if (direction != g_sgn[i]) {
            g_pidI[i] = 0.0f;
            g_sgn[i] = direction;
        }

        const float error = t - g_rpm[i];
        float integralNew = g_pidI[i] + kKi[i] * error * dtSeconds;
        if (integralNew >  PID_I_MAX) { integralNew =  PID_I_MAX; }
        if (integralNew < -PID_I_MAX) { integralNew = -PID_I_MAX; }

        const float output = kFf[i] * t + kKp[i] * error + integralNew;
        const float lower = (direction > 0) ? 0.0f : -maxOut;
        const float upper = (direction > 0) ? maxOut : 0.0f;

        float saturated = output;
        if (saturated > upper) { saturated = upper; }
        if (saturated < lower) { saturated = lower; }

        /* Conditional integration anti-windup. */
        if ((saturated == output) ||
            ((output > saturated) && (error < 0.0f)) ||
            ((output < saturated) && (error > 0.0f))) {
            g_pidI[i] = integralNew;
        }

        g_pwm[i] = (int16_t)saturated;
        g_motor[i].drive(g_pwm[i]);
    }
}
/* Bersihkan state PID. Motor dihentikan terpisah oleh stopNow() saat failsafe/tilt. */
static void pidIdle(void)
{
    for (int i = 0; i < NUM_WHEEL; ++i) {
        g_pidI[i] = 0.0f;
        g_sgn[i] = 0;
        g_pwm[i] = 0;
        g_tgt[i] = 0.0f;
    }
    g_mHold = false;
    g_holdActive = false;
}

static void failsafeStop(void)
{
    g_cmdActive = false;
    g_linkDown = false;
    g_diag = 0U;
    g_cmdV = 0.0f;
    g_cmdW = 0.0f;
    g_drive.stopNow();
    pidIdle();
}

/* Pengaman IMU: miring berlebih menghentikan motor.
 * Driver BNO08x Patroll mengeluarkan ax/ay dalam satuan g,
 * sehingga dikonversi ke m/s^2 sebelum dibandingkan dengan IMPACT_MPS2.
 */
static void imuSafety(uint32_t now)
{
    if (!g_imOk) {
        g_tilt = false;
        return;
    }

    const float absRoll = fabsf(g_im.rollDeg);
    const float absPitch = fabsf(g_im.pitchDeg);
    const float tilt = (absRoll > absPitch) ? absRoll : absPitch;

    bool tiltNow = g_tilt;
    if (tilt > TILT_LIMIT_DEG) {
        tiltNow = true;
    } else if (tilt < TILT_CLEAR_DEG) {
        tiltNow = false;
    }

    if (tiltNow && !g_tilt) {
        g_drive.stopNow();
        pidIdle();
    }
    g_tilt = tiltNow;

    const float axMps2 = g_im.ax * ACCEL_G_TO_MPS2;
    const float ayMps2 = g_im.ay * ACCEL_G_TO_MPS2;
    const float planarAccel = sqrtf(axMps2 * axMps2 + ayMps2 * ayMps2);
    if (planarAccel > IMPACT_MPS2) {
        g_impactActive = true;
        g_impactAt = now;
    }
}

/* ====================== API untuk main.c ====================== */
extern "C" void app_init(void)
{
    for (int i = 0; i < NUM_WHEEL; ++i) {
        g_motor[i].init();
    }

    /* FL/FR: hardware timer encoder; RL/RR: software quadrature EXTI. */
    g_enc[FL].initHw(&htim1, ENC_FL_INVERT);
    g_enc[RL].initSw(ENC_RL_A_GPIO_Port, ENC_RL_A_Pin,
                     ENC_RL_B_Pin, ENC_RL_INVERT);
    g_enc[FR].initHw(&htim8, ENC_FR_INVERT);
    g_enc[RR].initSw(ENC_RR_A_GPIO_Port, ENC_RR_A_Pin,
                     ENC_RR_B_Pin, ENC_RR_INVERT);

    /* Sensor GPS dan IMU Patroll dipertahankan. */
    g_imu.begin();
    g_gps.begin();

    g_netOk = Net_Init();
    g_drive.stopNow();

    g_acs.init();
    HAL_Delay(100U);
    g_acs.calibrateZero();

    const uint32_t now = HAL_GetTick();
    g_tTelem = now;
    g_tNetRetry = now;
    g_tImuRetry = now;
    g_tImuPoll = now;
    g_tPid = now;
}

extern "C" void app_loop(void)
{
    const uint32_t now = HAL_GetTick();

    /* GPS M10G: proses byte UART4 yang diterima melalui interrupt. */
    g_gps.update();

    /* Re-inisialisasi W5500 jika init sebelumnya gagal. */
    if (!g_netOk && (now - g_tNetRetry) >= 2000U) {
        g_tNetRetry = now;
        g_netOk = Net_Init();
    }

    const bool linkUp = g_netOk && Net_LinkUp();

    /* Perintah manual v/w dari PC. Format CmdPacket mengikuti protocol.h aktif. */
    CmdPacket cmd;
    if (g_netOk && Net_PollCommand(&cmd)) {
        g_lastCmd = now;
        g_cmdSeen = true;
        g_cmdActive = true;
        g_linkDown = false;

        if (cmd.diag >= 1U && cmd.diag <= 8U) {
            /* Mode tes satu kanal PWM; keluar dari kontrol PID normal. */
            if (g_diag != cmd.diag) {
                g_drive.stopNow();
                pidIdle();
                g_diag = cmd.diag;
                g_motor[(cmd.diag - 1U) / 2U].testChannel(
                    ((cmd.diag - 1U) % 2U) == 0U, DIAG_PWM);
            }
        } else {
            if (g_diag != 0U) {
                g_diag = 0U;
                g_drive.stopNow();
                pidIdle();
            }
            g_cmdV = (float)clamp16(cmd.v, -1000, 1000) / 1000.0f;
            g_cmdW = (float)clamp16(cmd.w, -1000, 1000) / 1000.0f;
        }
    }

    /* Failsafe jika link Ethernet hilang atau command timeout. */
    if (g_cmdActive) {
        if (!linkUp) {
            if (!g_linkDown) {
                g_linkDown = true;
                g_linkDownAt = now;
            } else if ((now - g_linkDownAt) >= LINK_LOSS_STOP_MS) {
                failsafeStop();
            }
        } else {
            g_linkDown = false;
        }
    }

    if (g_cmdActive && ((now - g_lastCmd) > CMD_TIMEOUT_MS)) {
        failsafeStop();
    }

    /* IMU BNO08x: API yang dipakai tetap sesuai driver Patroll (begin/poll/read). */
    if (!g_imu.isReady() && ((now - g_tImuRetry) >= 1000U)) {
        g_tImuRetry = now;
        g_imu.begin();
    }

    if ((now - g_tImuPoll) >= IMU_POLL_MS) {
        g_tImuPoll = now;
        if (g_imu.isReady()) {
            g_imu.poll();
            g_imOk = g_imu.read(g_im);
            imuSafety(now);
        } else {
            g_imOk = false;
            g_tilt = false;
        }
    }

    /* Sampling encoder dan closed-loop PID roda. */
    if ((now - g_tPid) >= PID_PERIOD_MS) {
        float dtPid = (float)(now - g_tPid) * 0.001f;
        if (dtPid > 0.1f) {
            dtPid = 0.1f;
        }
        g_tPid = now;

        rpmUpdate(now);

        if (g_cmdActive && (g_diag == 0U) && !g_tilt && linkUp) {
            pidStep(dtPid);
        } else {
            if (g_diag == 0U) {
                g_drive.stopNow();
            }
            pidIdle();
        }
    }

    /* Sensor arus ACS758. */
    g_acs.update(now);

    /* Telemetri Patroll 77-byte: encoder/RPM + IMU raw/attitude + GPS. */
    if ((now - g_tTelem) >= TELEM_PERIOD_MS) {
        g_tTelem = now;

        TelemPacket t = {};
        t.magic0 = TELEM_MAGIC0;
        t.magic1 = TELEM_MAGIC1;
        t.seq = g_txSeq++;
        t.tick_ms = now;
        t.pwmL = (int16_t)((g_pwm[FL] + g_pwm[RL]) / 2);
        t.pwmR = (int16_t)((g_pwm[FR] + g_pwm[RR]) / 2);

        for (int i = 0; i < NUM_WHEEL; ++i) {
            t.enc[i] = g_cnt[i];
            t.rpm10[i] = clamp16(
                (int32_t)(g_rpm[i] * 10.0f +
                (g_rpm[i] >= 0.0f ? 0.5f : -0.5f)),
                -32000, 32000);
        }

        if (g_acs.isReady()) {
            t.flags |= TELEM_FLAG_ACS_OK;
            t.acs_cA[0] = g_acs.centiAmps(0);
            t.acs_cA[1] = g_acs.centiAmps(1);
        }

        if (g_imOk) {
            t.flags |= TELEM_FLAG_IMU_OK;
            t.imu[0] = g_im.rawAx;
            t.imu[1] = g_im.rawAy;
            t.imu[2] = g_im.rawAz;
            t.imu[3] = g_im.rawTemp;
            t.imu[4] = g_im.rawGx;
            t.imu[5] = g_im.rawGy;
            t.imu[6] = g_im.rawGz;

            t.att[0] = (int16_t)(g_im.rollDeg * 100.0f);
            t.att[1] = (int16_t)(g_im.pitchDeg * 100.0f);
            t.att[2] = (int16_t)(g_im.yawDeg * 100.0f);
        } else {
            /* Field IMU digunakan sebagai diagnostik saat IMU belum siap. */
            t.imu[0] = (int16_t)g_imu.whoAmI();
            t.imu[1] = (int16_t)g_imu.halError();
            t.imu[2] = (int16_t)g_imu.addr7();
            t.imu[3] = (int16_t)g_imu.errors();
        }

        if (g_tilt) {
            t.flags |= TELEM_FLAG_TILT;
        }
        if (g_impactActive) {
            if ((now - g_impactAt) < IMPACT_HOLD_MS) {
                t.flags |= TELEM_FLAG_IMPACT;
            } else {
                g_impactActive = false;
            }
        }
        if (g_holdActive) {
            t.flags |= TELEM_FLAG_HOLD;
        }
        if (linkUp) {
            t.flags |= TELEM_FLAG_LINK_UP;
        }
        if (g_cmdActive) {
            t.flags |= TELEM_FLAG_CMD_ACTIVE;
        }
        if (g_diag != 0U) {
            t.flags |= TELEM_FLAG_DIAG;
        }

        /* GPS M10G tetap berada dalam telemetri Patroll. */
        const GpsData &gps = g_gps.data();
        if (g_gps.hasFix()) {
            t.flags2 |= TELEM_FLAG2_GPS_OK;
        }
        t.lat_e7 = (int32_t)(gps.latDeg * 1e7);
        t.lon_e7 = (int32_t)(gps.lonDeg * 1e7);
        t.hdop100 = clampU16(gps.pDop * 100.0f, 0.0f, 65535.0f);
        t.hacc_dm = clampU16(gps.hAccM * 10.0f, 0.0f, 65535.0f);
        t.fix = gps.fixType;
        t.nsv = gps.numSV;
        t.gps_seq = (uint8_t)g_gps.packets();

        t.chk = proto_xor(&t, sizeof(TelemPacket) - 1U);

        const bool pcAlive = g_cmdSeen && ((now - g_lastCmd) < 2000U);
        if (linkUp && pcAlive) {
            Net_SendTelemetry(&t);
        }
    }
}
