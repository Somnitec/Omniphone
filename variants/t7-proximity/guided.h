#pragma once

// Included after the shared touch controller and pad definitions.
namespace guided {
struct Stats {
    unsigned n = 0;
    double lo = 0, hi = 0, mean = 0, m2 = 0;
    void add(double x) {
        if (!n || x < lo) lo = x;
        if (!n || x > hi) hi = x;
        double d = x - mean;
        mean += d / ++n;
        m2 += d * (x - mean);
    }
    void print() const { Serial.printf("%.1f/%.1f/%.1f", lo, mean, hi); }
};

#include "proximity_detector.h"

#if !defined(T7_SIX_PADS) && !defined(T7_DAC_DISCONNECTED)
#include "s0_range.h"
#else
struct Profile {
    unsigned cycles;
    touch_charge_speed_t speed;
    double smoothing;
};
constexpr Profile profiles[] = {
    {500, TOUCH_CHARGE_SPEED_7, 1.0},
    {1000, TOUCH_CHARGE_SPEED_7, 1.0},
    {2000, TOUCH_CHARGE_SPEED_7, 1.0},
    {1000, TOUCH_CHARGE_SPEED_3, 1.0},
    {1000, TOUCH_CHARGE_SPEED_7, 0.5},
};
constexpr unsigned total = sizeof(profiles) / sizeof(*profiles);
constexpr unsigned limit = 12;
struct Trial {
    Stats raw, filtered, interval;
    unsigned active = 0, events = 0, neighbors = 0;
    bool reliable() const {
        return raw.n >= 10 && active * 10 >= raw.n * 9;
    }
};
struct Result {
    Trial idle, check, holds[limit];
    double gate[count];
    unsigned failures = 0;
};
Result results[total];
double cm[limit];
unsigned target, steps, chosen;
Trial quick, finalCheck;
enum Phase { START, DISTANCE, WAVES, QUIET, REPORT, LIVE };
Phase phase = START;
bool enabled = true;

void configure(const Profile &p) {
    ESP_ERROR_CHECK(touch_sensor_disable(sensor));
    sample.charge_times = p.cycles;
    channel.charge_speed = p.speed;
    ESP_ERROR_CHECK(touch_sensor_reconfig_controller(sensor, &config));
    for (auto &pad : pads)
        ESP_ERROR_CHECK(touch_sensor_reconfig_channel(pad.channel, &channel));
    ESP_ERROR_CHECK(touch_sensor_enable(sensor));
}

void capture(unsigned id, Trial &out, unsigned duration, bool train = false) {
    const auto &profile = profiles[id];
    configure(profile);
    out = {};
    auto &result = results[id];
    Stats idle[count];
    double value[count] = {};
    bool previous[count] = {};
    bool on[count] = {};
    // Discard initial conversions after switching profiles.
    for (int i = 0; i < 2; ++i)
        ESP_ERROR_CHECK(touch_sensor_trigger_oneshot_scanning(sensor, 2000));
    unsigned long start = millis(), last = micros();
    do {
        ESP_ERROR_CHECK(touch_sensor_trigger_oneshot_scanning(sensor, 2000));
        const unsigned long now = micros();
        out.interval.add((now - last) / 1000.0);
        last = now;
        for (size_t i = 0; i < count; ++i) {
            uint32_t raw;
            ESP_ERROR_CHECK(touch_channel_read_data(pads[i].channel, TOUCH_CHAN_DATA_TYPE_RAW, &raw));
            if (!idle[i].n) value[i] = raw;
            else value[i] += profile.smoothing * (raw - value[i]);
            idle[i].add(value[i]);
            if (i == target) {
                out.raw.add(raw);
                out.filtered.add(value[i]);
            }
            if (train) continue;
            // Require two consecutive crossings. Release on the first low scan.
            bool above = value[i] > result.gate[i];
            bool next = above && previous[i];
            if (next && !on[i]) {
                if (i == target) ++out.events;
                else ++out.neighbors;
            }
            if (next && i == target) ++out.active;
            previous[i] = above;
            on[i] = next;
        }
        delay(1);
    } while (millis() - start < duration || out.raw.n < 10);

    if (train) {
        for (size_t i = 0; i < count; ++i) {
            const Stats &s = idle[i];
            const double noise = fmax(1., sqrt(s.m2 / (s.n - 1)));
            result.gate[i] = fmax(s.hi + noise, s.mean + 6 * noise);
        }
    }
}

void summary(const Trial &t, bool training = false) {
    Serial.printf(" n=%u raw=", t.raw.n);
    t.raw.print();
    Serial.print(" filtered=");
    t.filtered.print();
    Serial.print(" ms=");
    t.interval.print();
    if (training) { Serial.println(); return; }
    Serial.printf(" on=%u%% starts=%u", 100 * t.active / t.raw.n, t.events);
    if (count > 1) Serial.printf(" others=%u", t.neighbors);
    Serial.println();
}

void prompt() {
    switch (phase) {
    case START:
        Serial.printf("S%u GPIO%d. Move hands away. Send go to start (~25 s).\r\n", target, pins[target]);
        if (count > 1) Serial.println("Optional: send p1 to test S1 instead, or m for manual mode.");
        break;
    case DISTANCE:
        if (steps == limit) {
            Serial.println("Send done to continue or reset to repeat.");
            break;
        }
        if (steps) {
            bool detected = false;
            for (auto &r : results)
                if (!r.failures && r.holds[steps-1].reliable()) detected = true;
            if (detected)
                Serial.printf("Try %.2f cm next, or send done for quick passes.\r\n", cm[steps-1]+2);
            else
                Serial.println("Try 1 cm closer. If you already had an OK reading, send done.");
        } else Serial.println("Start at 2 cm.");
        Serial.printf("Hold above S%u. Send actual cm (e.g. 2.5). Stay still until RELEASE.\r\n", target);
        break;
    case WAVES:
        Serial.printf("Send go. At NOW make 5 quick passes over S%u in 10 s. Return fully away each time.\r\n", target);
        break;
    case QUIET:
        Serial.println("Move hands away. Send go for the final 30 s idle test.");
        break;
    case REPORT:
        Serial.println("Send live to watch the tested pad, report to repeat, or reset.");
        break;
    case LIVE: break;
    }
}

double range(unsigned id) {
    double best = -1;
    for (unsigned j = 0; j < steps; ++j)
        if (results[id].holds[j].reliable()) best = fmax(best, cm[j]);
    return best;
}

void selectProfile() {
    chosen = total;
    for (unsigned i = 0; i < total; ++i) {
        if (results[i].failures || range(i) < 0) continue;
        if (chosen == total || range(i) > range(chosen) ||
            (range(i) == range(chosen) &&
             results[i].idle.interval.mean < results[chosen].idle.interval.mean))
            chosen = i;
    }
    if (chosen == total) {
        Serial.println("No clean detection yet. Try closer or send reset to repeat with hands clear.");
        return;
    }
    Serial.printf("Testing profile %u at up to %.2f measured cm.\r\n", chosen, range(chosen));
    phase = WAVES;
}

void report() {
    Serial.println("BEGIN T7 REPORT - triples are min/avg/max, ms per scan");
    Serial.printf("S%u GPIO%d, pads=%u. Idle training 3 s, check 2 s, holds 1.2 s.\r\n",
                  target, pins[target], unsigned(count));
    for (unsigned i = 0; i < total; ++i) {
        const auto &p = profiles[i];
        const auto &r = results[i];
        Serial.printf("P%u cycles=%u speed=%d alpha=%.2f gate=%.1f\r\n",
                      i, p.cycles, int(p.speed), p.smoothing, r.gate[target]);
        Serial.print("idle"); summary(r.idle, true);
        Serial.print("check"); summary(r.check);
        for (unsigned j = 0; j < steps; ++j) {
            Serial.printf("%.2fcm", cm[j]);
            summary(r.holds[j]);
        }
    }
    if (phase == REPORT || phase == LIVE) {
        Serial.printf("P%u farthest qualifying hold=%.2fcm\r\n", chosen, range(chosen));
        Serial.print("5 passes 10s"); summary(quick);
        Serial.print("final idle 30s"); summary(finalCheck);
        Serial.printf("Idle starts=%u. Detected starts=%u/5.\r\n",
                      finalCheck.events + finalCheck.neighbors, quick.events);
        if (finalCheck.events || finalCheck.neighbors)
            Serial.println("FAIL: false activation. Do not use this setting yet.");
        else if (quick.events != 5 || quick.neighbors)
            Serial.println("Review quick passes before using.");
        else Serial.println("Passed this run. Repeat to check stability.");
    }
    Serial.println("END T7 REPORT");
}

// Use the same gate in validation and live operation.
double top, liveValue;
bool liveAbove;
void liveScan() {
    ESP_ERROR_CHECK(touch_sensor_trigger_oneshot_scanning(sensor, 2000));
    uint32_t raw;
    ESP_ERROR_CHECK(touch_channel_read_data(pads[target].channel, TOUCH_CHAN_DATA_TYPE_RAW, &raw));
    liveValue += profiles[chosen].smoothing * (raw - liveValue);
    const double gate = results[chosen].gate[target];
    const bool above = liveValue > gate;
    const double level = above && liveAbove ? fmin(1., (liveValue - gate) / (top - gate)) : 0.;
    liveAbove = above;
    static unsigned long last;
    static bool wasOn;
    if (millis() - last >= displayMs || (level > 0) != wasOn) {
        Serial.printf("S%u raw=%u level=%.3f\r\n", target, unsigned(raw), level);
        last = millis();
        wasOn = level > 0;
    }
}

void command(String line) {
    line.trim();
    line.toLowerCase();
    if (!line.length()) return;
    if (line == "reset") {
        phase = START;
        steps = 0;
    } else if (phase == REPORT && line == "live") {
        auto &r = results[chosen];
        if (finalCheck.events || finalCheck.neighbors) {
            Serial.println("Idle failed. Send reset to recalibrate.");
        } else {
            top = r.gate[target] + 1;
            for (unsigned j = 0; j < steps; ++j)
                top = fmax(top, r.holds[j].filtered.mean);
            liveValue = r.idle.filtered.mean;
            liveAbove = false;
            phase = LIVE;
            Serial.println("Send stop to finish.");
        }
    } else if (phase == LIVE && line == "stop") {
        phase = REPORT;
    } else if (line == "m") {
        enabled = false;
        configure({1000, TOUCH_CHARGE_SPEED_7, 0.5});
        calibrate();
        return;
    } else if (line == "report" && phase != START) {
        report();
    } else if (phase == START && line[0] == 'p' && line.length() == 2 &&
               line[1] >= '0' && line[1] <= '9' && unsigned(line[1] - '0') < count) {
        target = line[1] - '0';
    } else if (phase == START && line == "go") {
        Serial.println("Hands clear. Starting in 2 seconds.");
        delay(2000);
        for (unsigned i = 0; i < total; ++i) {
            auto &r = results[i];
            Serial.printf("Idle %u/%u...\r\n", i+1, total);
            capture(i, r.idle, 3000, true);
            capture(i, r.check, 2000);
            r.failures = r.check.events + r.check.neighbors;
            Serial.print("Check"); summary(r.check);
        }
        bool clean = false;
        for (auto &r : results) if (!r.failures) clean = true;
        phase = DISTANCE;
        if (!clean) {
            report();
            Serial.println("All settings triggered at idle. Check wiring and repeat hands away.");
            phase = START;
        }
    } else if (phase == DISTANCE && steps && line == "done") {
        selectProfile();
    } else if (phase == DISTANCE) {
        line.replace(',', '.');
        char *end;
        double distance = strtod(line.c_str(), &end);
        if (end == line.c_str() || *end || !isfinite(distance) || distance < 0 || distance > 500) {
            Serial.println("Enter a number in cm, without units.");
        } else if (steps == limit) {
            Serial.println("Full. Send done or reset.");
        } else {
            Serial.println("Hold still for about 7 seconds...");
            delay(700);
            cm[steps] = distance;
            for (unsigned i = 0; i < total; ++i)
                capture(i, results[i].holds[steps], 1200);
            Serial.println("RELEASE. Signal detected during each hold:");
            for (unsigned i = 0; i < total; ++i) {
                const auto &t = results[i].holds[steps];
                Serial.printf("P%u %u%% %s\r\n", i, 100*t.active/t.raw.n,
                              results[i].failures ? "idle failed" : t.reliable() ? "OK" : "weak");
            }
            if (++steps == limit) selectProfile();
        }
    } else if (phase == WAVES && line == "go") {
        Serial.println("Get ready. Starting in 2 seconds.");
        delay(2000);
        Serial.println("NOW - 5 quick passes");
        capture(chosen, quick, 10000);
        Serial.printf("Stop. Counted %u starts.\r\n", quick.events);
        phase = QUIET;
    } else if (phase == QUIET && line == "go") {
        Serial.println("Keep hands away for 30 seconds.");
        delay(2000);
        capture(chosen, finalCheck, 30000);
        phase = REPORT;
        report();
    }
    prompt();
}

#endif

void poll() {
    static String line;
    static unsigned long last;
    static bool connected;
    if (Serial && !connected) prompt();
    connected = bool(Serial);
    bool complete = false;
    while (Serial.available()) {
        char c = Serial.read();
        if (c == '\r' || c == '\n') { complete = true; break; }
        if (line.length() < 32) line += c;
        last = millis();
    }
    // Arduino Serial Monitor sends the whole message even with no line ending.
    if (line.length() && (complete || millis() - last >= 100)) {
        command(line);
        line = "";
    }
    if (phase == LIVE) liveScan();
#if !defined(T7_SIX_PADS) && !defined(T7_DAC_DISCONNECTED)
    else if (phase == DISTANCE || phase == WAVES || phase == QUIET) sampleS0();
#endif
    delay(1);
}
} // namespace guided
