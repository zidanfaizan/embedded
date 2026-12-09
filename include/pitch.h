#pragma once

#include <cstddef>

constexpr int sampleRate = 16000;
constexpr size_t blockSamples = 4096;

struct Pitch {
    float hz;
    float rms;
    float confidence;
};

Pitch detectPitch(const float (&samples)[blockSamples]);
