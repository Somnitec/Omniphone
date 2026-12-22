#include <Arduino.h>
#include "driver/touch_sens.h"

namespace {
constexpr int pins[] = {
    3,
#if defined(T7_SIX_PADS) || defined(T7_DAC_DISCONNECTED)
    5, 8, 14, 13, 7,
#endif
#ifdef T7_DAC_DISCONNECTED
    1, 4, 6, 9, 10, 11, 12,
#endif
};
constexpr size_t count = sizeof(pins) / sizeof(*pins);
constexpr bool validPins() {
    for (size_t i = 0; i < count; ++i) {
        if (pins[i] < 1 || pins[i] > 14 || pins[i] == 2) return false;
#ifndef T7_DAC_DISCONNECTED
        if (pins[i] >= 9 && pins[i] <= 11) return false;
#endif
        for (size_t j = 0; j < i; ++j)
            if (pins[i] == pins[j]) return false;
    }
    return true;
}
static_assert(validPins());

touch_sensor_handle_t sensor;
touch_sensor_sample_config_t sample = TOUCH_SENSOR_V2_DEFAULT_SAMPLE_CONFIG(
    1000, TOUCH_VOLT_LIM_L_0V5, TOUCH_VOLT_LIM_H_2V7);
touch_sensor_config_t config = TOUCH_SENSOR_DEFAULT_BASIC_CONFIG(1, &sample);

constexpr unsigned maxScans = 8;
constexpr unsigned displayMs = 100;

struct Pad {
    uint32_t history[maxScans];
    touch_channel_handle_t channel;
    double raw, average, filtered;
    double farCount, nearCount, noise;
    bool calibrated;
};
Pad pads[count];
unsigned scans = maxScans;
touch_channel_config_t channel{};

// Update the rolling average after every scan so printing never waits for a batch.
void scanOnce() {
    static unsigned slot = 0;
    slot = (slot + 1) % scans;
    ESP_ERROR_CHECK(touch_sensor_trigger_oneshot_scanning(sensor, 2000));
    for (auto &p : pads) {
        ESP_ERROR_CHECK(touch_channel_read_data(p.channel, TOUCH_CHAN_DATA_TYPE_RAW,
                                               &p.history[slot]));
        p.raw = p.history[slot];
        double sum = 0;
        for (unsigned i = 0; i < scans; ++i) sum += p.history[i];
        p.average = sum / scans;
    }
}

// Calibration still uses independent, complete windows.
void measure() {
    for (unsigned n = 0; n < scans; ++n) scanOnce();
}

double alpha = 0.5;

double position(const Pad &p, double reading) {
    return fmin(1.0, fmax(0.0, (reading - p.farCount) / (p.nearCount - p.farCount)));
}

void calibrate() {
    Serial.printf("Hands away until ready. Cycles %u, scans %u, speed %d\r\n",
                  unsigned(sample.charge_times), scans, int(channel.charge_speed));
    delay(1000);
    measure();
    for (auto &p : pads) {
        p.farCount = p.noise = 0;
        p.calibrated = false;
    }
    constexpr int frames = 16;
    for (int n = 1; n <= frames; ++n) {
        measure();
        for (auto &p : pads) {
            double d = p.average - p.farCount;
            p.farCount += d / n;
            p.noise += d * (p.average - p.farCount);
        }
        delay(10);
    }
    for (auto &p : pads) {
        p.noise = fmax(1., sqrt(p.noise / (frames - 1)));
        p.filtered = p.farCount;
    }
    Serial.println(count == 1 ? "Far set. Hold over S0 at closest distance and send n0."
                              : "Far set. Hold each pad at closest distance and send n0, n1, etc.");
}

void captureNear(size_t i) {
    auto &p = pads[i];
    Serial.printf("Hold steady over S%u...\r\n", unsigned(i));
    delay(500);
    double sum = 0;
    constexpr int frames = 6;
    for (int n = 0; n < frames; ++n) {
        measure();
        sum += p.average;
    }
    const double candidate = sum / frames;
    if (candidate - p.farCount < 5 * p.noise) {
        Serial.println("Too close to idle noise. Near unchanged. Move closer and retry.");
        return;
    }
    p.nearCount = p.filtered = candidate;
    p.calibrated = true;
    Serial.printf("S%u near set.\r\n", unsigned(i));
}

void printLevel(const Pad &p, double value) {
    if (!p.calibrated) {
        Serial.print("  --- [          ]");
        return;
    }
    const double level = position(p, value);
    const int bars = int(level * 10 + 0.5);
    Serial.printf("%.3f [%-10.*s]", level, bars, "##########");
}

void display() {
    Serial.println("Pad GPIO  Raw count   Raw level          Filtered level");
    for (size_t i = 0; i < count; ++i) {
        const auto &p = pads[i];
        Serial.printf("S%-2u %4d  %9.0f   ", unsigned(i), pins[i], p.raw);
        printLevel(p, p.raw);
        Serial.print("  ");
        printLevel(p, p.filtered);
        Serial.println();
    }
    Serial.println();
}
} // namespace

#include "guided.h"
#ifdef T7_SIX_PADS
#include "six_live.h"
#endif

void setup() {
    Serial.begin(115200);
    delay(1500);
    Serial.printf("# Arduino %s IDF %s\n", ESP_ARDUINO_VERSION_STR, esp_get_idf_version());
    ESP_ERROR_CHECK(touch_sensor_new_controller(&config, &sensor));
    channel.active_thresh[0] = 1000;
    channel.charge_speed = TOUCH_CHARGE_SPEED_7;
    channel.init_charge_volt = TOUCH_INIT_CHARGE_VOLT_LOW;
    for (size_t i = 0; i < count; ++i)
        ESP_ERROR_CHECK(touch_sensor_new_channel(sensor, pins[i], &channel, &pads[i].channel));
    ESP_ERROR_CHECK(touch_sensor_enable(sensor));
#ifdef T7_SIX_PADS
    sixLive::start();
#elif defined(T7_DAC_DISCONNECTED)
    guided::enabled = false;
    calibrate();
#endif
}

void loop() {
#ifdef T7_SIX_PADS
    if (sixLive::enabled) {
        sixLive::poll();
        return;
    }
#endif
    if (guided::enabled) {
        guided::poll();
        return;
    }
    int cmd = Serial.read();
    static bool awaitingPad = false;
    if (cmd == 'n') {
        awaitingPad = true;
    } else if (awaitingPad && cmd >= 0) {
        awaitingPad = false;
        int i = cmd >= '0' && cmd <= '9' ? cmd - '0' :
                cmd >= 'A' && cmd <= 'C' ? cmd - 'A' + 10 : -1;
        if (i >= 0 && size_t(i) < count) captureNear(i);
        else Serial.println("Send n followed by a pad number, e.g. n0.");
    } else if (cmd == 't') {
        alpha = alpha == 0.5 ? 0.25 : alpha == 0.25 ? 0.8 : 0.5;
        Serial.printf("Filter alpha %.2f\r\n", alpha);
    } else if (cmd == 's') {
        ESP_ERROR_CHECK(touch_sensor_disable(sensor));
        channel.charge_speed = channel.charge_speed == TOUCH_CHARGE_SPEED_7
                                   ? TOUCH_CHARGE_SPEED_3 : TOUCH_CHARGE_SPEED_7;
        for (auto &p : pads)
            ESP_ERROR_CHECK(touch_sensor_reconfig_channel(p.channel, &channel));
        ESP_ERROR_CHECK(touch_sensor_enable(sensor));
        calibrate();
    } else if (cmd >= '1' && cmd <= '3') {
        ESP_ERROR_CHECK(touch_sensor_disable(sensor));
        sample.charge_times = 500u << (cmd - '1');
        ESP_ERROR_CHECK(touch_sensor_reconfig_controller(sensor, &config));
        ESP_ERROR_CHECK(touch_sensor_enable(sensor));
        calibrate();
    } else if (cmd == 'a' || cmd == 'c' || cmd == 'f') {
        if (cmd == 'a') scans = scans == 1 ? maxScans : 1;
        calibrate();
    }

    scanOnce();
    static unsigned long lastPrint = 0;
    const unsigned long now = millis();
    const unsigned long elapsed = now - lastPrint;
    if (elapsed >= displayMs) {
        // Keep the cadence across scan jitter, skipping missed frames after calibration.
        lastPrint = elapsed >= 2 * displayMs ? now : lastPrint + displayMs;
        for (auto &p : pads)
            p.filtered += alpha * (p.average - p.filtered);
        display();
    }
    delay(1);
}
