PC CONTROLLER (C++, VSCode) - Joystick + WASD -> UDP -> STM32F4 (W5500)
Berjalan di Ubuntu 24 (native) dan Windows. Tampilan RPM 4 roda + IMU di terminal.

=========================== UBUNTU 24 (NATIVE) ===========================
1. Paket:      sudo apt update && sudo apt install -y build-essential
   (opsional, untuk cek joystick)  sudo apt install -y joystick
2. Build:      cd Patrol_PC && make          (atau ./build_linux.sh)
3. IP laptop 192.168.0.28 / 255.255.255.0 (jika STM32 disambung langsung dengan kabel LAN):
       nmcli con show                                   # catat NAMA koneksi kabel
       sudo nmcli con mod "NAMA" ipv4.method manual ipv4.addresses 192.168.0.28/24
       sudo nmcli con up "NAMA"
   (atau lewat Settings > Network > ikon gear > IPv4 > Manual).
   Jika lewat router dan laptop sudah 192.168.0.28, lewati langkah ini.
4. Tes jaringan:  ping 192.168.0.50     (W5500 membalas ping)
5. Firewall:      sudo ufw status   ->  jika "active":  sudo ufw allow 5001/udp
6. Jalankan:      ./pc_controller
   Di VSCode: buka folder Patrol_PC, Ctrl+Shift+B (build), Terminal > Run Task > Run PC Controller.
   Perintah ./pc_controller harus dijalankan di terminal yang fokus (klik terminal-nya).

JOYSTICK DI LINUX
   Colok joystick, cek:  ls /dev/input/js*     lalu     jstest /dev/input/js0
   Bawaan: sumbu 0 = stick kiri X, sumbu 1 = stick kiri Y. Jika berbeda:
       ./pc_controller --joy-x 0 --joy-y 1 --joy-dev /dev/input/js0
   Jika "Permission denied":  sudo usermod -aG input $USER   lalu logout/login.

KEYBOARD DI LINUX (catatan penting)
   Terminal tidak mengirim "tombol dilepas", jadi tombol dianggap ditahan seperti ini:
   - tekan sebentar (tap)  : robot bergerak ~0,65 detik
   - tahan                 : bergerak terus (auto-repeat OS), berhenti ~0,15 detik setelah dilepas
   - SPASI atau X          : berhenti seketika
   Jika jeda auto-repeat awal OS Anda lebih lama dari 0,65 detik robot sempat berhenti sesaat saat
   tombol baru ditahan: naikkan FIRST_HOLD_MS di src/input.cpp (bagian Linux).
   Keyboard hanya terbaca dari terminal yang sedang fokus (aman dari salah ketik di aplikasi lain).

============================== WINDOWS (VSCode) ==============================
   Perlu g++ MinGW-w64 di PATH. Ctrl+Shift+B -> pc_controller.exe, atau Run Task > Run PC Controller.
   Tombol WASD aktif saat terminal VSCode fokus (tahan = jalan, lepas = berhenti segera).
   Jika WASD NONAKTIF padahal terminal fokus:  .\pc_controller.exe --no-focus-check
   Windows Firewall: izinkan (Allow) jaringan Private saat diminta.

=============================== KONTROL & TAMPILAN ============================
   W maju, S mundur, A belok kiri, D belok kanan (boleh kombinasi). Joystick: stick kiri.
   Keyboard diprioritaskan jika sedang ditekan. ESC / q / Ctrl+C = keluar (motor distop).

TES KANAL MOTOR (untuk mencari penyebab roda tidak bergerak / arah terbalik)
   Tahan tombol angka 1-8: hanya SATU kanal PWM yang aktif (PWM 60 dari 255), yang lain mati.
     1 = FL RPWM   2 = FL LPWM   3 = RL RPWM   4 = RL LPWM
     5 = FR RPWM   6 = FR LPWM   7 = RR RPWM   8 = RR LPWM
   Dengan grup bawaan: FL = PA6/PA7, RL = PA5/PA3, FR = PD12/PD13, RR = PB14/PB15 (RPWM = pin pertama).
   Catat untuk tiap tombol: roda mana yang berputar dan ke arah mana (maju/mundur).
   RPWM adalah kanal yang dipakai saat perintah "maju", LPWM saat "mundur".

OPSI
   --ip 192.168.0.50  --cmd-port 5000  --telem-port 5001  --no-focus-check
   --joy-dev /dev/input/js0  --joy-x 0  --joy-y 1
   --test-v 0.3 --test-w 0   (kirim perintah tetap, untuk uji)

File src/protocol.h SAMA dengan Core/Inc/protocol.h di firmware (jaga identik).
