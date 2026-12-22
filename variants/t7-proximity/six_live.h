#pragma once

namespace sixLive {
static_assert(count == 6);
bool enabled = true;
guided::Detector detectors[count];
// S0 contact measured about 1490 counts above idle. Replace with n0..n5.
constexpr double defaultSpan = 1500;
double span[count];
unsigned long lastScan, lastPrint;

void settings() {
    Serial.println("1000 cycles, speed 7, fast 0.50, slow 0.12. f = hands-off calibration, n0..n5 = near, g = guide");
    for (size_t i = 0; i < count; ++i) {
        const auto &d = detectors[i];
        Serial.printf("S%u GPIO%d idle %.1f fast +%.1f slow +%.1f span %.1f\r\n",
                      unsigned(i), pins[i], d.base, d.fastGate, d.slowGate, span[i]);
    }
}

void learnIdle() {
    Serial.println("Keep all six pads clear until READY. Learning idle noise...");
    delay(1500);
    guided::Stats raw[count], fast[count], slow[count];
    for (int n = 0; n < 4; ++n) scanOnce();
    for (size_t i = 0; i < count; ++i) {
        auto &d = detectors[i];
        d = {};
        d.fast = d.slow = pads[i].raw;
    }
    const unsigned long start = millis();
    unsigned frames = 0;
    do {
        scanOnce();
        for (size_t i = 0; i < count; ++i) {
            auto &d = detectors[i];
            d.filter(pads[i].raw);
            if (frames < 32) continue;
            raw[i].add(pads[i].raw);
            fast[i].add(d.fast);
            slow[i].add(d.slow);
        }
        ++frames;
        delay(1);
    } while (millis() - start < 6000 || frames < 64);
    for (size_t i = 0; i < count; ++i) {
        auto &d = detectors[i];
        d.base = raw[i].mean;
        d.fastGate = guided::threshold(fast[i], 6);
        d.slowGate = guided::threshold(slow[i], 4.5);
    }
    settings();
    Serial.println("READY. Send ? to show settings.");
    lastScan = micros();
}

void start() {
    scans = 1;
    for (auto &s : span) s = defaultSpan;
    learnIdle();
}

void update() {
    scanOnce();
    const unsigned long now = micros();
    const double dt = (now - lastScan) / 1000.;
    lastScan = now;
    for (size_t i = 0; i < count; ++i) {
        auto &d = detectors[i];
        auto &p = pads[i];
        d.update(p.raw, dt);
        p.farCount = d.base;
        p.nearCount = d.base + span[i];
        p.filtered = d.active ? d.fast : d.base;
        p.calibrated = true;
    }
}

void nearPoint(size_t i) {
    Serial.printf("Hold steady over S%u...\r\n", unsigned(i));
    guided::Stats delta;
    const unsigned long start = millis();
    do {
        update();
        if (millis() - start >= 500) delta.add(detectors[i].fast - detectors[i].base);
        delay(1);
    } while (millis() - start < 1200 || delta.n < 10);
    if (!detectors[i].active || delta.mean <= detectors[i].slowGate) {
        Serial.println("Too weak. Span unchanged. Move closer and retry.");
        return;
    }
    span[i] = delta.mean;
    Serial.printf("S%u near set at +%.1f. Release.\r\n", unsigned(i), span[i]);
}

void poll() {
    static bool awaitingPad;
    while (Serial.available()) {
        int cmd = Serial.read();
        if (cmd == '\r' || cmd == '\n') continue;
        if (awaitingPad) {
            awaitingPad = false;
            if (cmd >= '0' && cmd <= '5') nearPoint(cmd - '0');
            else Serial.println("Use n0 through n5.");
        } else if (cmd == 'n') awaitingPad = true;
        else if (cmd == 'f' || cmd == 'c') learnIdle();
        else if (cmd == '?') settings();
        else if (cmd == 'g' || cmd == 'm') {
            enabled = false;
            scans = maxScans;
            if (cmd == 'm') guided::command("m");
            else guided::prompt();
            return;
        }
    }
    update();
    const unsigned long now = millis();
    if (now - lastPrint >= displayMs) {
        lastPrint = now - lastPrint >= 2 * displayMs ? now : lastPrint + displayMs;
        display();
    }
    delay(1);
}
} // namespace sixLive
