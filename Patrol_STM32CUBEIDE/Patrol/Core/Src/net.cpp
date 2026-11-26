/**
 * net.cpp - versi USB CDC (pengganti W5500/UDP). API di net.h TIDAK berubah,
 * jadi app.cpp tidak perlu diubah untuk bagian komunikasi.
 *
 * Terima : byte dari PC masuk lewat CDC_Receive_FS() -> Usb_OnRx() -> ring buffer
 * Kirim  : CDC_Transmit_FS() (butuh buffer statis, karena pengiriman USB jalan asinkron)
 */
#include "net.h"
#include "config.h"
#include <string.h>

extern "C" {
#include "usb_device.h"
#include "usbd_cdc_if.h"
}

extern USBD_HandleTypeDef hUsbDeviceFS;

#define RX_BUF_SZ   256U                       /* harus pangkat 2 */
static volatile uint8_t  s_rx[RX_BUF_SZ];
static volatile uint16_t s_head = 0;           /* ditulis dari interrupt USB */
static volatile uint16_t s_tail = 0;           /* dibaca dari loop utama */
static uint8_t           s_tx[sizeof(TelemPacket)];

/* Dipanggil dari CDC_Receive_FS() di usbd_cdc_if.c */
extern "C" void Usb_OnRx(const uint8_t *buf, uint32_t len)
{
    for (uint32_t i = 0; i < len; i++) {
        uint16_t nx = (uint16_t)((s_head + 1U) & (RX_BUF_SZ - 1U));
        if (nx == s_tail) { break; }           /* penuh: buang sisanya */
        s_rx[s_head] = buf[i];
        s_head = nx;
    }
}

bool Net_Init(void)
{
    return true;                               /* USB sudah dibuat MX_USB_DEVICE_Init() di main.c */
}

bool Net_LinkUp(void)
{
    return hUsbDeviceFS.dev_state == USBD_STATE_CONFIGURED;   /* kabel tercolok & PC sudah enumerasi */
}

bool Net_PollCommand(CmdPacket *out)
{
    static uint8_t pkt[sizeof(CmdPacket)];
    static uint8_t n = 0;
    bool got = false;

    while (s_tail != s_head) {
        uint8_t b = s_rx[s_tail];
        s_tail = (uint16_t)((s_tail + 1U) & (RX_BUF_SZ - 1U));

        if (n == 0) {
            if (b != CMD_MAGIC0) { continue; }
        } else if (n == 1) {
            if (b != CMD_MAGIC1) {
                n = 0;
                if (b == CMD_MAGIC0) { pkt[n++] = b; }
                continue;
            }
        }
        pkt[n++] = b;

        if (n == sizeof(CmdPacket)) {
            n = 0;
            if (pkt[sizeof(CmdPacket) - 1U] == proto_xor(pkt, sizeof(CmdPacket) - 1U)) {
                memcpy(out, pkt, sizeof(CmdPacket));
                got = true;                    /* lanjut kuras; yang terakhir yang dipakai */
            }
        }
    }
    return got;
}

void Net_SendTelemetry(const TelemPacket *pkt)
{
    USBD_CDC_HandleTypeDef *hcdc = (USBD_CDC_HandleTypeDef *)hUsbDeviceFS.pClassData;
    if (hcdc == NULL || hcdc->TxState != 0U) { return; }       /* transfer sebelumnya belum selesai: lewati */
    memcpy(s_tx, pkt, sizeof(TelemPacket));
    CDC_Transmit_FS(s_tx, sizeof(TelemPacket));
}
