// Simülatör <-> kontrolcü metin protokolü (seri port veya stdin/stdout).
//
//   Simülatör -> kontrolcü:  "S <x> <y> <vx> <vy> <theta> <omega> <fuel> <dt>\n"
//   Kontrolcü -> simülatör:  "C <throttle> <gimbal> <hesaplama_us>\n"
//   Sıfırlama:               "R\n"  ->  "OK\n"
//
// Metin protokolü seçildi: seri monitörden elle okunabilir ve hata ayıklaması
// kolaydır. 921600 baud'da tek tur ~1 ms sürer, 100 Hz kontrol için yeterli.
#pragma once

#include <stdio.h>
#include <string.h>

#include "landing_ctrl.h"

namespace landing {

// Bir satırı işler, cevabı out'a yazar. Satır tanınmazsa false döner.
// now_us: mikrosaniye cinsinden saat fonksiyonu (ESP32'de micros()).
template <typename NowUs>
bool handle_line(Controller& ctrl, const char* line, char* out, size_t out_size,
                 NowUs now_us) {
    if (line[0] == 'R') {
        ctrl.reset();
        snprintf(out, out_size, "OK\n");
        return true;
    }
    if (line[0] != 'S') return false;
    float v[8];
    if (sscanf(line + 1, "%f %f %f %f %f %f %f %f", &v[0], &v[1], &v[2], &v[3], &v[4],
               &v[5], &v[6], &v[7]) != 8)
        return false;
    State s{v[0], v[1], v[2], v[3], v[4], v[5], v[6]};
    unsigned long t0 = now_us();
    Output o = ctrl.update(s, v[7]);
    unsigned long us = now_us() - t0;
    snprintf(out, out_size, "C %.7g %.7g %lu\n", (double)o.throttle, (double)o.gimbal, us);
    return true;
}

}  // namespace landing
