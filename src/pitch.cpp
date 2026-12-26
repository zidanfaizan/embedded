#include "pitch.h"

#include <cmath>

Pitch detectPitch(const float *samples, size_t count, int fs, float minRms) {
    const int minLag = fs / 430;
    const int maxLag = fs / 50;
    constexpr int maxSupportedLag = sampleRate / 50;
    if (count <= static_cast<size_t>(maxLag + 2) || maxLag > maxSupportedLag) {
        return {0, 0, 0};
    }
    const size_t window = count - static_cast<size_t>(maxLag) - 1;
    constexpr float threshold = 0.15f;

    float sum = 0;
    float energy = 0;
    for (size_t i = 0; i < count; ++i) {
        const float sample = samples[i];
        sum += sample;
        energy += sample * sample;
    }
    const float mean = sum / static_cast<float>(count);
    const float rms = std::sqrt(std::fmax(0.0f, energy / static_cast<float>(count) - mean * mean));
    if (rms < minRms) return {0, rms, 0};

    // YIN cumulative mean normalized difference. Each lag uses the same window.
    float difference[maxSupportedLag + 2];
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
        const float denom = left - 2.0f * center + right;
        const float offset = std::fabs(denom) > 1e-6f ? 0.5f * (left - right) / denom : 0.0f;
        return {static_cast<float>(fs) / (candidate + offset), rms, 1.0f - center};
    }
    return {0, rms, 0};
}

Pitch detectPitch(const float (&samples)[blockSamples]) {
    return detectPitch(samples, blockSamples, sampleRate, 0.00010f);
}
