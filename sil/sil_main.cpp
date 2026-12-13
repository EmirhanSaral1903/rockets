// Döngüde-yazılım (SIL): ESP32 yazılımındaki kontrolcünün AYNISINI bilgisayarda
// çalıştırır, stdin/stdout üzerinden aynı protokolle konuşur.
//
// Derleme (hil.py bunu otomatik yapar):
//   g++ -O2 -I../firmware/lib/landing_ctrl sil_main.cpp
//       ../firmware/lib/landing_ctrl/landing_ctrl.cpp -o sil_ctrl

#include <chrono>
#include <cstdio>
#include <iostream>
#include <string>

#include "landing_ctrl.h"
#include "protocol.h"

int main() {
    std::ios::sync_with_stdio(false);
    landing::Controller ctrl;
    std::string line;
    char reply[64];
    auto now_us = []() {
        using namespace std::chrono;
        return (unsigned long)duration_cast<microseconds>(
                   steady_clock::now().time_since_epoch()).count();
    };
    while (std::getline(std::cin, line)) {
        if (landing::handle_line(ctrl, line.c_str(), reply, sizeof(reply), now_us)) {
            std::fputs(reply, stdout);
            std::fflush(stdout);
        }
    }
    return 0;
}
