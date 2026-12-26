#pragma once

#include <cstddef>

constexpr int sampleRate = 16000;
constexpr size_t blockSamples = 4096;
constexpr int piezoSampleRate = 4000;
constexpr size_t piezoBlockSamples = 1024;

struct Pitch {
    float hz;
    float rms;
    float confidence;
};

Pitch detectPitch(const float *samples, size_t count, int fs, float minRms);
Pitch detectPitch(const float (&samples)[blockSamples]);
