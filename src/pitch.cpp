#include "pitch.h"

#include <cmath>

Pitch detectPitch(const float (&samples)[blockSamples]) {
    constexpr int minLag = sampleRate / 430;
    constexpr int maxLag = sampleRate / 50;
    constexpr size_t window = blockSamples - maxLag - 1;
    constexpr float threshold = 0.15f;

    float sum = 0;
    float energy = 0;
    for (float sample : samples) {
        sum += sample;
        energy += sample * sample;
    }
    const float mean = sum / blockSamples;
    const float rms = std::sqrt(std::fmax(0.0f, energy / blockSamples - mean * mean));
    if (rms < 0.00010f) return {0, rms, 0};

    // YIN cumulative mean normalized difference. Each lag uses the same window.
    float difference[maxLag + 2];
    difference[0] = 1;
    float runningSum = 0;
    for (int lag = 1; lag <= maxLag + 1; ++lag) {
        float squaredError = 0;
        for (size_t i = 0; i < window; ++i) {
            const float delta = samples[i] - samples[i + lag];
            squaredError += delta * delta;
        }
        runningSum += squaredError;
        difference[lag] = runningSum > 0 ? squaredError * lag / runningSum : 1;
        const int candidate = lag - 1;
        if (candidate < minLag || difference[candidate] >= threshold ||
            difference[candidate] >= difference[candidate - 1] ||
            difference[candidate] > difference[lag]) continue;

        const float left = difference[candidate - 1];
        const float center = difference[candidate];
        const float right = difference[lag];
        const float offset = 0.5f * (left - right) / (left - 2 * center + right);
        return {sampleRate / (candidate + offset), rms, 1 - center};
    }
    return {0, rms, 0};
}
