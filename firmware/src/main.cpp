// ESP32 döngüde-donanım (HIL) yazılımı.
//
// Simülasyon bilgisayarda çalışır; her kontrol adımında roketin (kestirilmiş)
// durumunu seri porttan gönderir. ESP32 kontrolcüyü çalıştırır ve gaz kolu +
// gimbal komutunu geri yollar. Böylece gerçek mikrodenetleyicideki hesaplama
// süresi, sayısal duyarlılık ve iletişim gecikmesi test edilir.
//
// Yükleme:  cd firmware && pio run -t upload
// Çalıştırma (bilgisayarda):  python hil.py --port COM5

#include <Arduino.h>

#include "landing_ctrl.h"
#include "protocol.h"

static landing::Controller ctrl;
static char line[160];
static size_t len = 0;
static char reply[64];

void setup() {
    Serial.begin(921600);
    pinMode(LED_BUILTIN, OUTPUT);
}

void loop() {
    while (Serial.available()) {
        char c = (char)Serial.read();
        if (c == '\n' || c == '\r') {
            if (len == 0) continue;
            line[len] = '\0';
            len = 0;
            if (landing::handle_line(ctrl, line, reply, sizeof(reply),
                                     []() { return (unsigned long)micros(); })) {
                Serial.print(reply);
                digitalWrite(LED_BUILTIN, !digitalRead(LED_BUILTIN));  // canlılık göstergesi
            }
        } else if (len < sizeof(line) - 1) {
            line[len++] = c;
        }
    }
}
