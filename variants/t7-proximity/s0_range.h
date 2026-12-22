#pragma once
// Included inside namespace guided. Keep the S0 hardware at 1000 cycles, speed 7.
static_assert(count == 1 && pins[0] == 3);
bool enabled = true;
enum Phase { START, DISTANCE, WAVES, QUIET, REPORT, LIVE };
Phase phase = START;

Detector detector;
unsigned long lastScan;

struct Window {
    Stats raw, fast, slow, interval, delta;
    unsigned active = 0, starts = 0;
    bool good() const { return active * 10 >= raw.n * 9 && raw.n >= 10; }
    void print() const {
        Serial.printf(" n=%u raw=", raw.n); raw.print();
        Serial.print(" fast="); fast.print();
        Serial.print(" slow="); slow.print();
        Serial.print(" slow-base="); delta.print();
        Serial.print(" ms="); interval.print();
        Serial.printf(" on=%u%% starts=%u\r\n", 100 * active / raw.n, starts);
    }
};
constexpr unsigned limit = 12;
Window training, check, holds[limit], waves, quiet;
double distances[limit], fullScale;
unsigned steps;

uint32_t sampleS0(Window *w = nullptr, bool train = false) {
    ESP_ERROR_CHECK(touch_sensor_trigger_oneshot_scanning(sensor, 2000));
    uint32_t raw;
    ESP_ERROR_CHECK(touch_channel_read_data(pads[0].channel, TOUCH_CHAN_DATA_TYPE_RAW, &raw));
    const unsigned long now = micros();
    double ms = (now - lastScan) / 1000.;
    lastScan = now;
    auto &d = detector;
    if (train) d.filter(raw);
    else d.update(raw, ms);
    if (w) {
        // Exclude the gap between serial commands from timing statistics.
        if (w->raw.n) w->interval.add(ms);
        w->raw.add(raw);
        w->fast.add(d.fast);
        w->slow.add(d.slow);
        w->delta.add(d.slow - d.base);
        if (d.active) ++w->active;
    }
    return raw;
}

void capture(Window &w, unsigned duration, bool train = false) {
    w = {};
    bool previous = false;
    unsigned long start = millis();
    do {
        sampleS0(&w, train);
        if (detector.active && !previous) ++w.starts;
        previous = detector.active;
        delay(1);
    } while (millis() - start < duration || w.raw.n < 10);
}

void trainIdle() {
    detector = {};
    uint32_t initial = 0;
    for (int i = 0; i < 4; ++i) initial = sampleS0(nullptr, true);
    detector.base = detector.slow = detector.fast = initial;
    for (int i = 0; i < 32; ++i) sampleS0(nullptr, true);
    detector.base = detector.slow;
    capture(training, 6000, true);
    detector.base = training.raw.mean;
    detector.fastGate = threshold(training.fast, 6);
    detector.slowGate = threshold(training.slow, 4.5);
    capture(check, 5000);
}

void prompt() {
    switch (phase) {
    case START:
        Serial.println("S0 GPIO3 | 6 cm test. Hands away. Send go and stay clear for ~14 s.");
        break;
    case DISTANCE:
        if (!steps) Serial.println("Hold at 5 cm. Send 5 and wait for RELEASE.");
        else if (steps < limit) {
            unsigned attempts = 0;
            for (unsigned i = 0; i < steps; ++i) if (distances[i] == 6) ++attempts;
            if (attempts < 3)
                Serial.printf("Wait 2 s away. Hold at 6 cm and send 6 (trial %u/3), or send done.\r\n", attempts + 1);
            else Serial.println("Send done for quick passes, or enter another distance.");
        }
        else Serial.println("Send done for quick passes.");
        break;
    case WAVES:
        Serial.println("Hands away. Send go. At NOW make 5 quick passes in 10 s, withdrawing fully each time.");
        break;
    case QUIET:
        Serial.println("Hands away. Send go for 30 s of silence testing.");
        break;
    case REPORT:
        Serial.println("Send report to repeat, live to play if idle passed, or reset.");
        break;
    case LIVE: break;
    }
}

void report() {
    Serial.println("BEGIN T7 REPORT | S0 GPIO3 1000 cycles speed 7 | min/avg/max");
    Serial.printf("Fast alpha=.50 gate=+%.1f slow alpha=.12 gate=+%.1f\r\n",
                  detector.fastGate, detector.slowGate);
    Serial.print("train"); training.print();
    Serial.print("idle check"); check.print();
    unsigned six = 0, passed = 0;
    for (unsigned i = 0; i < steps; ++i) {
        Serial.printf("%.2fcm", distances[i]);
        holds[i].print();
        if (distances[i] == 6) {
            ++six;
            if (holds[i].good()) ++passed;
        }
    }
    Serial.printf("6cm holds >=90%% on: %u/%u\r\n", passed, six);
    if (phase == QUIET || phase == REPORT || phase == LIVE) {
        Serial.print("5 passes 10s"); waves.print();
    }
    if (phase == REPORT || phase == LIVE) {
        Serial.print("idle 30s"); quiet.print();
        Serial.printf("Idle starts=%u. Pass starts=%u/5.\r\n", check.starts + quiet.starts, waves.starts);
        if (quiet.active) Serial.println("FAIL: false activation at idle.");
    }
    Serial.println("END T7 REPORT");
}

void liveScan() {
    uint32_t raw = sampleS0();
    auto &d = detector;
    static unsigned long last;
    static bool previous;
    if (millis() - last >= displayMs || previous != d.active) {
        const double level = d.active ? fmin(1., fmax(0., d.fast - d.base) / fullScale) : 0.;
        Serial.printf("S0 raw=%u level=%.3f\r\n", unsigned(raw), level);
        previous = d.active;
        last = millis();
    }
}

void command(String line) {
    line.trim();
    line.toLowerCase();
    if (!line.length()) return;
    if (line == "reset") {
        phase = START;
    } else if (line == "m") {
        enabled = false;
        calibrate();
        return;
    } else if (line == "report" && phase != START) {
        report();
    } else if (phase == START && line == "go") {
        steps = 0;
        fullScale = 1;
        Serial.println("Keep clear. Learning noise and checking idle...");
        delay(1500);
        trainIdle();
        if (check.active) {
            report();
            Serial.println("Idle failed. Keep hands away and retry.");
        } else phase = DISTANCE;
    } else if (phase == DISTANCE && steps && line == "done") {
        phase = WAVES;
    } else if (phase == DISTANCE && steps < limit) {
        line.replace(',', '.');
        char *end;
        double cm = strtod(line.c_str(), &end);
        if (end == line.c_str() || *end || !isfinite(cm) || cm < 0 || cm > 500) {
            Serial.println("Enter cm as a number.");
        } else {
            Serial.println("Hold still...");
            capture(holds[steps], 2000);
            distances[steps] = cm;
            fullScale = fmax(fullScale, holds[steps].delta.mean);
            Serial.print("RELEASE. Move fully away."); holds[steps].print();
            ++steps;
        }
    } else if (phase == WAVES && line == "go") {
        Serial.println("Get ready...");
        delay(2000);
        Serial.println("NOW - 5 quick passes");
        capture(waves, 10000);
        Serial.printf("Stop. Counted %u starts.\r\n", waves.starts);
        phase = QUIET;
    } else if (phase == QUIET && line == "go") {
        Serial.println("Stay clear...");
        delay(2000);
        capture(quiet, 30000);
        phase = REPORT;
        report();
    } else if (phase == REPORT && line == "live") {
        if (quiet.active) Serial.println("Idle failed. Send reset.");
        else {
            phase = LIVE;
            Serial.println("Send stop to finish.");
        }
    } else if (phase == LIVE && line == "stop") phase = REPORT;
    prompt();
}
