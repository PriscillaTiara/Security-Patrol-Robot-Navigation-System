/**
 * app.cpp - aplikasi test (dipanggil dari main.c buatan CubeMX)
 *
 * Motor HANYA dikontrol dari PC (joystick / keyboard WASD) lewat UDP + W5500.
 *  - PC -> STM32 : CmdPacket (v, w)           port CMD_PORT
 *  - STM32 -> PC : TelemPacket (RPM 4 roda + IMU + arus ACS) port TELEM_PORT, 10 Hz
 * Failsafe: tanpa perintah > CMD_TIMEOUT_MS motor berhenti.
 */
#include <math.h>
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

/* ---------- Objek ---------- */
enum { FL = 0, RL, FR, RR, NUM_WHEEL };

struct PwmGroup { TIM_HandleTypeDef *htim; uint32_t chR; uint32_t chL; };
static const PwmGroup kGroup[4] = {
    { &htim3,  TIM_CHANNEL_1, TIM_CHANNEL_2 },   /* 0: PA6  / PA7  */
    { &htim2,  TIM_CHANNEL_1, TIM_CHANNEL_4 },   /* 1: PA5  / PA3  */
    { &htim4,  TIM_CHANNEL_1, TIM_CHANNEL_2 },   /* 2: PD12 / PD13 */
    { &htim12, TIM_CHANNEL_1, TIM_CHANNEL_2 },   /* 3: PB14 / PB15 */
};

static Motor g_motor[NUM_WHEEL] = {
    Motor(kGroup[MOTOR_FL_GROUP].htim, kGroup[MOTOR_FL_GROUP].chR, kGroup[MOTOR_FL_GROUP].chL, MOTOR_FL_REVERSE),
    Motor(kGroup[MOTOR_RL_GROUP].htim, kGroup[MOTOR_RL_GROUP].chR, kGroup[MOTOR_RL_GROUP].chL, MOTOR_RL_REVERSE),
    Motor(kGroup[MOTOR_FR_GROUP].htim, kGroup[MOTOR_FR_GROUP].chR, kGroup[MOTOR_FR_GROUP].chL, MOTOR_FR_REVERSE),
    Motor(kGroup[MOTOR_RR_GROUP].htim, kGroup[MOTOR_RR_GROUP].chR, kGroup[MOTOR_RR_GROUP].chL, MOTOR_RR_REVERSE),
};
static DiffDrive g_drive(&g_motor[FL], &g_motor[RL], &g_motor[FR], &g_motor[RR]);
static Encoder   g_enc[NUM_WHEEL];
static Bno08x    g_imu;
static Acs       g_acs;
Gps              g_gps;          /* GPS UBX NAV-PVT via UART4 (gps.cpp) */

/* ---------- Status ---------- */
static bool     g_netOk      = false;
static bool     g_cmdActive  = false;
static uint32_t g_lastCmd    = 0;      /* tick perintah terakhir (0 = belum pernah) */
static uint32_t g_tTelem     = 0;
static uint32_t g_tNetRetry  = 0;
static uint32_t g_tImuRetry  = 0;
static uint32_t g_tImuPoll   = 0;
static uint8_t  g_txSeq      = 0;
static uint8_t  g_diag       = 0;      /* 0 = normal, 1..8 = tes satu kanal */
static ImuData  g_im;                  /* sampel IMU terbaru (diperbarui tiap IMU_POLL_MS) */
static bool     g_imOk       = false;
static bool     g_tilt       = false;
static bool     g_holdActive = false;
static uint32_t g_impactUntil = 0;
static int32_t  g_lastCnt[NUM_WHEEL] = {0, 0, 0, 0};

static int16_t clamp16(int32_t x, int32_t lo, int32_t hi)
{
    if (x < lo) { x = lo; }
    if (x > hi) { x = hi; }
    return (int16_t)x;
}

static float wrap180(float a)
{
    while (a >  180.0f) { a -= 360.0f; }
    while (a < -180.0f) { a += 360.0f; }
    return a;
}

/* Heading hold: saat lurus pertahankan yaw; saat belok, target mengikuti yaw sekarang */
static int32_t headingHold(int32_t v, int32_t w)
{
    static bool  holding = false;
    static float target  = 0.0f;
    g_holdActive = false;
#if HEADING_HOLD_ENABLE
    int32_t av = v < 0 ? -v : v;
    int32_t aw = w < 0 ? -w : w;
    if (!g_imOk || aw >= HEADING_W_DEADBAND || av <= HEADING_MIN_V) {
        holding = false;
        return w;
    }
    if (!holding) { holding = true; target = g_im.yawDeg; }
    float err  = wrap180(target - g_im.yawDeg);
    float corr = HEADING_SIGN * (HEADING_KP * err - HEADING_KD * g_im.gz);
    if (corr >  HEADING_MAX_PWM) { corr =  HEADING_MAX_PWM; }
    if (corr < -HEADING_MAX_PWM) { corr = -HEADING_MAX_PWM; }
    g_holdActive = true;
    return w + (int32_t)corr;
#else
    (void)v;
    return w;
#endif
}

/* Pengaman: miring berlebihan -> stop; lonjakan percepatan -> tandai benturan */
static void imuSafety(uint32_t now)
{
    if (!g_imOk) { g_tilt = false; return; }

    float tilt = fabsf(g_im.rollDeg) > fabsf(g_im.pitchDeg) ? fabsf(g_im.rollDeg) : fabsf(g_im.pitchDeg);
    bool tiltNow = g_tilt;
    if (tilt > TILT_LIMIT_DEG)      { tiltNow = true;  }
    else if (tilt < TILT_CLEAR_DEG) { tiltNow = false; }
    if (tiltNow && !g_tilt) { g_drive.stopNow(); }
    g_tilt = tiltNow;

    float mag = sqrtf(g_im.ax * g_im.ax + g_im.ay * g_im.ay + g_im.az * g_im.az);
    if (fabsf(mag - 1.0f) > IMPACT_G) { g_impactUntil = now + IMPACT_HOLD_MS; }
}

/* ====================== API untuk main.c ====================== */
extern "C" void app_init(void)
{
    for (int i = 0; i < NUM_WHEEL; i++) { g_motor[i].init(); }

    g_enc[FL].initHw(&htim1, ENC_FL_INVERT);
    g_enc[RL].initSw(ENC_RL_A_GPIO_Port, ENC_RL_A_Pin, ENC_RL_B_Pin, ENC_RL_INVERT);
    g_enc[FR].initHw(&htim8, ENC_FR_INVERT);
    g_enc[RR].initSw(ENC_RR_A_GPIO_Port, ENC_RR_A_Pin, ENC_RR_B_Pin, ENC_RR_INVERT);

    g_imu.begin();
    g_gps.begin();                       /* mulai terima UART4 (interrupt) */
    g_netOk = Net_Init();

    uint32_t now = HAL_GetTick();
    g_tTelem = now;
    g_tNetRetry = now;
    g_drive.stopNow();

    /* Sensor arus: motor sedang diam, jadi baca offset arus nol sekarang */
    g_acs.init();
    HAL_Delay(100);
    g_acs.calibrateZero();
}

extern "C" void app_loop(void)
{
    uint32_t now = HAL_GetTick();

    g_gps.update();                      /* parse byte GPS yang sudah masuk */

    /* --- Jaringan: coba lagi jika W5500 belum terdeteksi --- */
    if (!g_netOk) {
        if ((now - g_tNetRetry) >= 2000U) {
            g_tNetRetry = now;
            g_netOk = Net_Init();
        }
    }

    /* --- Perintah dari PC (joystick / WASD) --- */
    CmdPacket cmd;
    if (g_netOk && Net_PollCommand(&cmd)) {
        g_lastCmd   = now;
        g_cmdActive = true;
        if (cmd.diag >= 1 && cmd.diag <= 8) {
            /* Mode tes: hanya satu kanal PWM (RPWM/LPWM) satu roda yang aktif */
            if (g_diag != cmd.diag) {
                g_drive.stopNow();
                g_diag = cmd.diag;
                g_motor[(cmd.diag - 1) / 2].testChannel(((cmd.diag - 1) % 2) == 0, DIAG_PWM);
            }
        } else {
            if (g_diag != 0) {
                g_diag = 0;
                g_drive.stopNow();
            }
            int32_t v = ((int32_t)clamp16(cmd.v, -1000, 1000) * DRIVE_MAX_LINEAR_PWM) / 1000;
            int32_t w = ((int32_t)clamp16(cmd.w, -1000, 1000) * DRIVE_MAX_TURN_PWM) / 1000;
            w = headingHold(v, w);
            if (!g_tilt) { g_drive.setVelocity((int16_t)v, (int16_t)w); }
        }
    }

    /* --- Failsafe: perintah hilang -> berhenti --- */
    if (g_cmdActive && (now - g_lastCmd) > CMD_TIMEOUT_MS) {
        g_cmdActive = false;
        g_diag = 0;
        g_drive.stopNow();
    }

    if (g_diag == 0 && !g_tilt) { g_drive.update(now); }

    /* --- Sensor arus ACS758 (PC2, PC3) --- */
    g_acs.update(now);

    /* --- IMU BNO08x: kuras paket sensor, simpan sampel terbaru, jalankan pengaman --- */
    if (g_imu.isReady() && (now - g_tImuPoll) >= IMU_POLL_MS) {
        g_tImuPoll = now;
        g_imu.poll();
        g_imOk = g_imu.read(g_im);
        imuSafety(now);
    } else if (!g_imu.isReady()) {
        g_imOk = false;
        g_tilt = false;
    }

    /* --- Telemetri ke PC (hanya jika PC aktif mengirim perintah) --- */
    uint32_t dt = now - g_tTelem;
    if (dt >= TELEM_PERIOD_MS) {
        g_tTelem = now;

        TelemPacket t = {};
        t.magic0  = TELEM_MAGIC0;
        t.magic1  = TELEM_MAGIC1;
        t.seq     = g_txSeq++;
        t.tick_ms = now;
        t.pwmL    = g_drive.leftOut();
        t.pwmR    = g_drive.rightOut();

        for (int i = 0; i < NUM_WHEEL; i++) {
            int32_t c = g_enc[i].count();
            int32_t d = c - g_lastCnt[i];
            g_lastCnt[i] = c;
            float rpm = ((float)d / ENC_COUNTS_PER_REV) * (60000.0f / (float)dt);
            t.enc[i]   = c;
            t.rpm10[i] = clamp16((int32_t)(rpm * 10.0f + (rpm >= 0.0f ? 0.5f : -0.5f)), -32000, 32000);
        }

        if (g_acs.isReady()) {
            t.flags |= TELEM_FLAG_ACS_OK;
            t.acs_cA[0] = g_acs.centiAmps(0);
            t.acs_cA[1] = g_acs.centiAmps(1);
        }

        if (!g_imu.isReady() && (now - g_tImuRetry) >= 1000U) {
            g_tImuRetry = now;
            g_imu.begin();
        }
        if (g_imOk) {
            const ImuData &im = g_im;
            t.flags |= TELEM_FLAG_IMU_OK;
            t.imu[0] = im.rawAx; t.imu[1] = im.rawAy; t.imu[2] = im.rawAz;
            t.imu[3] = im.rawTemp;
            t.imu[4] = im.rawGx; t.imu[5] = im.rawGy; t.imu[6] = im.rawGz;
            t.att[0] = (int16_t)(im.rollDeg  * 100.0f);
            t.att[1] = (int16_t)(im.pitchDeg * 100.0f);
            t.att[2] = (int16_t)(im.yawDeg   * 100.0f);
        } else {
            /* IMU gagal: kolom imu[] dipakai untuk info diagnosa (flag IMU_OK = 0) */
            t.imu[0] = (int16_t)g_imu.whoAmI();
            t.imu[1] = (int16_t)g_imu.halError();
            t.imu[2] = (int16_t)g_imu.addr7();
            t.imu[3] = (int16_t)g_imu.errors();
        }
        if (g_tilt)                              { t.flags |= TELEM_FLAG_TILT; }
        if ((int32_t)(g_impactUntil - now) > 0)  { t.flags |= TELEM_FLAG_IMPACT; }
        if (g_holdActive)                        { t.flags |= TELEM_FLAG_HOLD; }

        bool link = g_netOk && Net_LinkUp();
        if (link)        { t.flags |= TELEM_FLAG_LINK_UP; }
        if (g_cmdActive) { t.flags |= TELEM_FLAG_CMD_ACTIVE; }
        if (g_diag)      { t.flags |= TELEM_FLAG_DIAG; }
        t.chk = proto_xor(&t, sizeof(TelemPacket) - 1U);

        bool pcAlive = (g_lastCmd != 0U) && ((now - g_lastCmd) < 2000U);
        if (link && pcAlive) {
            Net_SendTelemetry(&t);
        }
    }
}
