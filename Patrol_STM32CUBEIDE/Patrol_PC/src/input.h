// input.h - membaca keyboard WASD dan joystick (Windows & Linux)
#pragma once
#include <string>

struct InputState {
    float v = 0.0f;            // maju(+) / mundur(-)       -1..+1
    float w = 0.0f;            // putar kiri(+) / kanan(-)  -1..+1
    int   diag = 0;            // tes kanal: tekan 1..8 (0 = normal)
    bool  kbActive   = false;  // ada tombol WASD ditekan
    bool  joyActive  = false;  // stick digerakkan melewati deadzone
    bool  joyPresent = false;  // joystick terdeteksi
    bool  kbFocus    = true;   // keyboard diizinkan (Windows: terminal fokus)
    bool  quit       = false;  // ESC / q ditekan
};

class Input {
public:
    void init(bool requireFocus);
    void configureJoystick(const char *dev, int axisX, int axisY);   // dipakai di Linux
    InputState poll();
    void shutdown();                                                  // kembalikan terminal (Linux)

private:
    bool        requireFocus_ = true;
    std::string joyDev_ = "/dev/input/js0";
    int         joyAxisX_ = 0;
    int         joyAxisY_ = 1;
};
