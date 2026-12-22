#pragma once

struct Detector {
    double base, fast, slow, fastGate, slowGate;
    unsigned strong, faint, low;
    bool active;

    void filter(double raw) {
        fast += 0.5 * (raw - fast);
        slow += 0.12 * (raw - slow);
    }

    void update(double raw, double dtMs) {
        filter(raw);
        const double f = fast - base, s = slow - base;
        // Two strong scans open quickly. Weak hovers need sustained evidence.
        strong = f > fastGate ? (strong < 2 ? strong + 1 : 2) : 0;
        faint = s > slowGate ? (faint < 3 ? faint + 1 : 3) : 0;
        if (active) {
            // Clear the slow tail after a quick withdrawal so it cannot retrigger.
            low = f < slowGate * 0.45 ? low + 1 : 0;
            if (low >= 2) {
                active = false;
                slow = fast;
                faint = low = 0;
            }
        } else if (strong == 2 || faint == 3) {
            active = true;
        }
        // Follow slow drift only below the approach region. Never absorb a hold.
        if (!active && !strong && s < slowGate * 0.65)
            base += fmin(dtMs, 50.) / 2500. * s;
    }
};

double threshold(const Stats &s, double sigma) {
    const double noise = fmax(1., sqrt(s.m2 / (s.n - 1)));
    return fmax(s.hi - s.mean + noise, sigma * noise);
}
