#include <Arduino.h>
#include <Adafruit_SSD1306.h>
#include <Wire.h>
#include <driver/i2s.h>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include <freertos/task.h>
#include <cmath>

#include "pins.h"
#include "pitch.h"

namespace {
struct Note {
    const char *name;
    float hz;
};

constexpr Note C2{"C2", 65.4064f}, D2{"D2", 73.4162f}, E2{"E2", 82.4069f};
constexpr Note G2{"G2", 97.9989f}, A2{"A2", 110.0f};
constexpr Note C3{"C3", 130.8128f}, D3{"D3", 146.8324f}, F3{"F3", 174.6141f};
constexpr Note G3{"G3", 195.9977f}, A3{"A3", 220.0f}, B3{"B3", 246.9417f};
constexpr Note D4{"D4", 293.6648f}, E4{"E4", 329.6276f};

struct Preset {
    const char *name;
    Note strings[6];  // Dari senar 6 (tebal) ke senar 1 (tipis).
};

constexpr Preset presets[] = {
    {"Standard", {E2, A2, D3, G3, B3, E4}},
    {"Drop D",   {D2, A2, D3, G3, B3, E4}},
    {"Drop C",   {C2, G2, C3, F3, A3, D4}},
    {"DADGAD",   {D2, A2, D3, G3, A3, D4}},
};
constexpr int presetCount = sizeof(presets) / sizeof(presets[0]);
constexpr float tolerance = 5.0f;
constexpr auto micPort = I2S_NUM_0;
constexpr uint8_t bufferCount = 2;

struct AudioBlock {
    float samples[blockSamples];
    uint32_t sequence;
    uint32_t capturedAt;
};

struct Measurement {
    Pitch pitch;
    uint32_t capturedAt;
};

AudioBlock blocks[bufferCount];
QueueHandle_t freeBlocks, readyBlocks, measurements;
Adafruit_SSD1306 display(128, 64, &Wire, -1);
bool oledReady = false;
bool micReady = false;
bool workersReady = false;

class Button {
public:
    explicit Button(int pin) : pin_(pin) {}

    void begin() {
        pinMode(pin_, INPUT_PULLUP);
    }

    bool pressed(uint32_t now) {
        const bool reading = digitalRead(pin_) == LOW;
        if (reading != raw_) {
            raw_ = reading;
            changedAt_ = now;
        }
        if (stable_ == raw_ || now - changedAt_ < 30) return false;
        stable_ = raw_;
        return stable_;
    }

private:
    int pin_;
    bool raw_ = false;
    bool stable_ = false;
    uint32_t changedAt_ = 0;
};

bool initMicrophone() {
    i2s_config_t config{};
    config.mode = static_cast<i2s_mode_t>(I2S_MODE_MASTER | I2S_MODE_RX);
    config.sample_rate = sampleRate;
    config.bits_per_sample = I2S_BITS_PER_SAMPLE_32BIT;
    config.channel_format = I2S_CHANNEL_FMT_RIGHT_LEFT;
    config.communication_format = I2S_COMM_FORMAT_STAND_I2S;
    config.dma_buf_count = 8;
    config.dma_buf_len = 256;
    i2s_pin_config_t pins{};
    pins.mck_io_num = I2S_PIN_NO_CHANGE;
    pins.bck_io_num = Pins::micSck;
    pins.ws_io_num = Pins::micWs;
    pins.data_out_num = I2S_PIN_NO_CHANGE;
    pins.data_in_num = Pins::micSd;

    esp_err_t result = i2s_driver_install(micPort, &config, 0, nullptr);
    if (result == ESP_OK) {
        result = i2s_set_pin(micPort, &pins);
        if (result != ESP_OK) i2s_driver_uninstall(micPort);
    }
    Serial.printf("[Audio] I2S: %s\n", esp_err_to_name(result));
    return result == ESP_OK;
}

void audioTask(void *) {
    // Two 32-bit slots provide the 64 BCLK cycles/frame required by INMP441.
    // With L/R grounded, the microphone drives the left slot (WS low).
    int32_t frames[256 * 2];
    size_t filled = 0;
    uint8_t index = 0;
    bool hasBuffer = false;
    uint32_t sequence = 0;
    uint32_t dropped = 0;
    uint32_t lastLog = millis();
    uint32_t blockStarted = millis();
    for (;;) {
        size_t bytes = 0;
        const esp_err_t result = i2s_read(micPort, frames, sizeof(frames), &bytes,
                                          pdMS_TO_TICKS(100));
        if (result != ESP_OK || bytes == 0 || bytes % (2 * sizeof(int32_t)) != 0) {
            ++sequence;
            filled = 0;
            blockStarted = millis();
            if (millis() - lastLog >= 1000) {
                Serial.printf("[Audio] Gagal baca I2S: %s, bytes=%u\n",
                              esp_err_to_name(result), static_cast<unsigned>(bytes));
                lastLog = millis();
            }
            vTaskDelay(pdMS_TO_TICKS(10));
            continue;
        }
        for (size_t slot = 0; slot < bytes / sizeof(int32_t); slot += 2) {
            if (filled == 0 && !hasBuffer) {
                hasBuffer = xQueueReceive(freeBlocks, &index, 0) == pdTRUE;
            }
            if (hasBuffer) {
                blocks[index].samples[filled] = (frames[slot] >> 8) / 8388608.0f;
            }
            if (++filled < blockSamples) continue;

            const uint32_t now = millis();
            ++sequence;
            if (hasBuffer) {
                blocks[index].sequence = sequence;
                blocks[index].capturedAt = now;
                xQueueSend(readyBlocks, &index, 0);
                hasBuffer = false;
            } else {
                ++dropped;
            }
            if (now - lastLog >= 1000) {
                Serial.printf("[Audio] blok=%lu durasi=%lu ms terlewat=%lu\n",
                              static_cast<unsigned long>(sequence),
                              static_cast<unsigned long>(now - blockStarted),
                              static_cast<unsigned long>(dropped));
                lastLog = now;
            }
            blockStarted = now;
            filled = 0;
        }
    }
}

void pitchTask(void *) {
    uint8_t index;
    uint32_t lastLog = millis();
    uint32_t previousSequence = 0;
    Pitch previous{};
    for (;;) {
        xQueueReceive(readyBlocks, &index, portMAX_DELAY);
        const uint32_t started = micros();
        const uint32_t sequence = blocks[index].sequence;
        const uint32_t capturedAt = blocks[index].capturedAt;
        const Pitch current = detectPitch(blocks[index].samples);
        xQueueSend(freeBlocks, &index, 0);

        Pitch stable = current;
        if (current.hz > 0 && previous.hz > 0 && sequence - previousSequence == 1 &&
            std::fabs(1200.0f * std::log2(current.hz / previous.hz)) <= 35.0f) {
            stable.hz = (current.hz + previous.hz) * 0.5f;
        } else {
            stable.hz = 0;
        }
        previous = current;
        previousSequence = sequence;
        const Measurement measurement{stable, capturedAt};
        xQueueOverwrite(measurements, &measurement);

        if (millis() - lastLog >= 1000) {
            Serial.printf("[Pitch] %lu us RMS=%.6f kandidat=%.2f Hz kualitas=%.2f stabil=%.2f Hz\n",
                          static_cast<unsigned long>(micros() - started), current.rms,
                          current.hz, current.confidence, stable.hz);
            lastLog = millis();
        }
    }
}

const char *tuningStatus(float cents) {
    if (cents < -tolerance) return "FLAT";
    if (cents > tolerance) return "SHARP";
    return "IN TUNE";
}

void draw(const Preset &preset, int stringIndex, bool choosingPreset, float hz,
          float cents, const char *status) {
    const Note &target = preset.strings[stringIndex];
    display.clearDisplay();
    display.setTextSize(1);
    display.setCursor(0, 0);
    display.printf("%s %s", choosingPreset ? "Preset>" : "Preset:", preset.name);
    display.setCursor(0, 12);
    display.printf("S%d %s  %.2f Hz", 6 - stringIndex, target.name, target.hz);
    display.setCursor(0, 25);
    if (hz > 0) {
        display.setTextSize(2);
        display.printf("%.2f Hz", hz);
        display.setTextSize(1);
        display.setCursor(0, 45);
        display.printf("%s  %+.1f c", status, cents);
    } else {
        display.print(status);
    }
    display.setCursor(0, 56);
    display.print(choosingPreset ? "< > preset  OK:senar" : "< > senar  OK:preset");
    display.display();
}

void uiTask(void *) {
    Button previous(Pins::previous), next(Pins::next), select(Pins::select);
    previous.begin();
    next.begin();
    select.begin();
    int presetIndex = 0;
    int stringIndex = 0;
    bool choosingPreset = true;
    Measurement latest{};
    uint32_t changedAt = millis();
    uint32_t lastDraw = changedAt - 125;
    uint32_t lastLog = changedAt - 1000;
    for (;;) {
        const uint32_t now = millis();
        const bool back = previous.pressed(now);
        const bool forward = next.pressed(now);
        const bool confirm = select.pressed(now);
        const int step = static_cast<int>(forward) - static_cast<int>(back);
        if (confirm) {
            choosingPreset = !choosingPreset;
            changedAt = now;
        } else if (step != 0) {
            if (choosingPreset) presetIndex = (presetIndex + step + presetCount) % presetCount;
            else stringIndex = (stringIndex + step + 6) % 6;
            changedAt = now;
        }
        const bool changed = confirm || step != 0;
        if (workersReady) xQueueReceive(measurements, &latest, 0);
        const Preset &preset = presets[presetIndex];
        const Note &target = preset.strings[stringIndex];
        // Wait for a full new block after a selection change and expire stale readings.
        const bool fresh = static_cast<int32_t>(latest.capturedAt - changedAt) >= 256 &&
                           now - latest.capturedAt < 650;
        const float hz = workersReady && fresh && !choosingPreset ? latest.pitch.hz : 0;
        const float cents = hz > 0 ? 1200.0f * std::log2(hz / target.hz) : 0;
        const char *status = !micReady ? "Cek I2S / Serial"
                             : !workersReady ? "Task gagal / Serial"
                             : choosingPreset ? "OK untuk pilih senar"
                             : hz > 0 ? tuningStatus(cents) : "Petik satu senar";

        if (oledReady && (changed || now - lastDraw >= 125)) {
            draw(preset, stringIndex, choosingPreset, hz, cents, status);
            lastDraw = now;
        }
        if (changed || now - lastLog >= 1000) {
            Serial.printf("[UI] OLED=%s mode=%s preset=%s senar=%d target=%s %.2f Hz ukur=%.2f Hz cents=%+.1f %s\n",
                          oledReady ? "aktif" : "gagal", choosingPreset ? "preset" : "senar",
                          preset.name, 6 - stringIndex, target.name, target.hz, hz, cents, status);
            lastLog = now;
        }
        vTaskDelay(pdMS_TO_TICKS(10));
    }
}

void initDisplay() {
    if (!Wire.begin(Pins::oledSda, Pins::oledScl)) {
        Serial.println("[UI] Gagal memulai I2C");
        return;
    }
    delay(150);
    Serial.printf("[I2C] SDA=%d SCL=%d sebelum scan\n", digitalRead(Pins::oledSda), digitalRead(Pins::oledScl));
    unsigned found = 0;
    for (uint8_t address = 0x08; address <= 0x77; ++address) {
        Wire.beginTransmission(address);
        if (Wire.endTransmission() != 0) continue;
        ++found;
        Serial.printf("[I2C] ACK 0x%02X\n", address);
        if (address != 0x3C && address != 0x3D) continue;
        oledReady = display.begin(SSD1306_SWITCHCAPVCC, address, false, false);
        if (oledReady) {
            display.setTextColor(SSD1306_WHITE);
            Serial.printf("[UI] OLED SSD1306 di 0x%02X\n", address);
            return;
        }
    }
    Serial.printf("[I2C] %u alamat merespons\n", found);
    Serial.println("[UI] OLED gagal: cek SSD1306, daya, SDA/SCL dan alamat I2C");
}
}

void setup() {
    Serial.begin(115200);
    initDisplay();
    micReady = initMicrophone();
    if (micReady) {
        freeBlocks = xQueueCreate(bufferCount, sizeof(uint8_t));
        readyBlocks = xQueueCreate(bufferCount, sizeof(uint8_t));
        measurements = xQueueCreate(1, sizeof(Measurement));
        if (freeBlocks && readyBlocks && measurements) {
            for (uint8_t index = 0; index < bufferCount; ++index) {
                xQueueSend(freeBlocks, &index, 0);
            }
            TaskHandle_t pitchHandle = nullptr;
            if (xTaskCreatePinnedToCore(pitchTask, "Pitch", 6144, nullptr, 1, &pitchHandle, 1) == pdPASS) {
                workersReady = xTaskCreatePinnedToCore(audioTask, "Audio", 6144, nullptr, 3, nullptr, 0) == pdPASS;
                if (!workersReady) vTaskDelete(pitchHandle);
            }
        }
        if (!workersReady) {
            i2s_driver_uninstall(micPort);
            Serial.println("[Setup] Gagal membuat queue atau task audio");
        }
    }
    if (xTaskCreatePinnedToCore(uiTask, "UI", 4096, nullptr, 2, nullptr, 1) != pdPASS) {
        Serial.println("[Setup] Task UI gagal dibuat");
    }
}

void loop() {
    vTaskDelay(pdMS_TO_TICKS(1000));
}
