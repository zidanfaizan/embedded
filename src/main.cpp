#include <Arduino.h>
#include <Adafruit_SSD1306.h>
#include <Wire.h>
#include <driver/adc.h>
#include <driver/i2s.h>
#include <esp_timer.h>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include <freertos/task.h>
#include <atomic>
#include <cmath>
#include <cstring>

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
constexpr float inTuneResetCents = 10.0f;
constexpr uint32_t inTuneHoldMs = 500;
constexpr uint32_t inTuneRearmMs = 600;
constexpr uint32_t buzzerDurationMs = 120;
constexpr uint32_t buzzerMuteExtraMs = 380;
constexpr float piezoMinRms = 0.008f;
constexpr float piezoMinConfidence = 0.85f;
constexpr adc1_channel_t piezoAdcChannel = ADC1_CHANNEL_6;  // GPIO 34
constexpr auto micPort = I2S_NUM_0;
constexpr uint8_t bufferCount = 2;

enum class PitchSource : uint8_t { None, Mic, Piezo, Hybrid };

const char *sourceTag(PitchSource source) {
    switch (source) {
        case PitchSource::Mic:    return "MIC";
        case PitchSource::Piezo:  return "PZO";
        case PitchSource::Hybrid: return "HYB";
        default:                  return "---";
    }
}

struct AudioBlock {
    float samples[blockSamples];
    int16_t piezoRaw[piezoBlockSamples];
    uint32_t sequence;
    uint32_t piezoSequence;
    uint32_t capturedAt;
    bool hasPiezo;
};

struct Measurement {
    Pitch pitch;
    PitchSource source;
    float micRms;
    float piezoRms;
    bool micValid;
    bool piezoValid;
    bool piezoDigital;
    uint32_t capturedAt;
};

AudioBlock blocks[bufferCount];
int16_t piezoBuffers[2][piezoBlockSamples];
volatile uint8_t piezoWriteIndex = 0;
volatile size_t piezoWritePos = 0;
volatile uint8_t piezoReadyIndex = 0;
volatile uint32_t piezoReadySequence = 0;
portMUX_TYPE piezoMux = portMUX_INITIALIZER_UNLOCKED;
esp_timer_handle_t piezoTimer = nullptr;

QueueHandle_t freeBlocks, readyBlocks, measurements;
Adafruit_SSD1306 display(128, 64, &Wire, -1);
bool oledReady = false;
bool micReady = false;
bool piezoReady = false;
bool workersReady = false;
std::atomic<uint32_t> audioMuteUntilMs{0};

class Buzzer {
public:
    explicit Buzzer(int pin) : pin_(pin) {}

    void beginAndSelfTest() {
        pinMode(pin_, OUTPUT);
        digitalWrite(pin_, LOW);
        Serial.println("[Buzzer] Mode AKTIF (digitalWrite HIGH/LOW) - uji 120 ms");
        digitalWrite(pin_, HIGH);
        delay(120);
        digitalWrite(pin_, LOW);
        Serial.println("[Buzzer] Siap notifikasi IN TUNE (1x beep 120 ms)");
    }

    void beep(uint32_t now, uint32_t durationMs) {
        digitalWrite(pin_, HIGH);
        active_ = true;
        offAt_ = now + durationMs;
        audioMuteUntilMs.store(now + durationMs + buzzerMuteExtraMs, std::memory_order_relaxed);
        Serial.printf("[Buzzer] BEEP IN TUNE! t=%lu ms durasi=%lu ms (mute mic %lu ms)\n",
                      static_cast<unsigned long>(now),
                      static_cast<unsigned long>(durationMs),
                      static_cast<unsigned long>(durationMs + buzzerMuteExtraMs));
    }

    void update(uint32_t now) {
        if (active_ && static_cast<int32_t>(now - offAt_) >= 0) {
            stop();
        }
    }

    void stop() {
        digitalWrite(pin_, LOW);
        active_ = false;
    }

private:
    int pin_;
    bool active_ = false;
    uint32_t offAt_ = 0;
};

Buzzer buzzer(Pins::buzzer);

class Button {
public:
    struct State {
        bool rawChanged;
        bool debouncedChanged;
        bool pressed;
        bool released;
    };

    explicit Button(int pin) : pin_(pin) {}

    void begin(uint32_t now) {
        pinMode(pin_, INPUT_PULLUP);
        raw_ = digitalRead(pin_) == LOW;
        stable_ = raw_;
        changedAt_ = now;
    }

    int rawLevel() const {
        return raw_ ? LOW : HIGH;
    }

    int stableLevel() const {
        return stable_ ? LOW : HIGH;
    }

    State update(uint32_t now) {
        State state{false, false, false, false};
        const bool reading = digitalRead(pin_) == LOW;
        if (reading != raw_) {
            raw_ = reading;
            changedAt_ = now;
            state.rawChanged = true;
        }
        if (stable_ != raw_ && now - changedAt_ >= 30) {
            stable_ = raw_;
            state.debouncedChanged = true;
            state.pressed = stable_;
            state.released = !stable_;
        }
        return state;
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

void piezoTimerCallback(void *) {
    const int raw = adc1_get_raw(piezoAdcChannel);
    const uint8_t w = piezoWriteIndex;
    size_t pos = piezoWritePos;
    piezoBuffers[w][pos++] = static_cast<int16_t>(raw);
    if (pos >= piezoBlockSamples) {
        portENTER_CRITICAL(&piezoMux);
        piezoReadyIndex = w;
        piezoReadySequence = piezoReadySequence + 1;
        piezoWriteIndex = static_cast<uint8_t>(w ^ 1);
        piezoWritePos = 0;
        portEXIT_CRITICAL(&piezoMux);
    } else {
        piezoWritePos = pos;
    }
}

bool initPiezo() {
    pinMode(Pins::piezo, INPUT);
    if (adc1_config_width(ADC_WIDTH_BIT_12) != ESP_OK ||
        adc1_config_channel_atten(piezoAdcChannel, ADC_ATTEN_DB_12) != ESP_OK) {
        Serial.println("[Piezo] Gagal konfigurasi ADC1 GPIO34");
        return false;
    }
    esp_timer_create_args_t args{};
    args.callback = &piezoTimerCallback;
    args.arg = nullptr;
    args.dispatch_method = ESP_TIMER_TASK;
    args.name = "piezo_adc";
    esp_err_t err = esp_timer_create(&args, &piezoTimer);
    if (err == ESP_OK) {
        err = esp_timer_start_periodic(piezoTimer, 1000000ULL / piezoSampleRate);
    }
    Serial.printf("[Piezo] ADC1 GPIO%d @ %d Hz: %s\n",
                  Pins::piezo, piezoSampleRate, esp_err_to_name(err));
    return err == ESP_OK;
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
                if (piezoReady) {
                    uint8_t rIdx = 0;
                    uint32_t rSeq = 0;
                    portENTER_CRITICAL(&piezoMux);
                    rIdx = piezoReadyIndex;
                    rSeq = piezoReadySequence;
                    portEXIT_CRITICAL(&piezoMux);
                    blocks[index].hasPiezo = (rSeq > 0);
                    blocks[index].piezoSequence = rSeq;
                    if (blocks[index].hasPiezo) {
                        std::memcpy(blocks[index].piezoRaw, piezoBuffers[rIdx],
                                    sizeof(blocks[index].piezoRaw));
                    }
                } else {
                    blocks[index].hasPiezo = false;
                    blocks[index].piezoSequence = 0;
                }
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
    static float piezoSamples[piezoBlockSamples];
    uint8_t index;
    uint32_t lastLog = millis();
    uint32_t previousMicSeq = 0;
    uint32_t previousPiezoSeq = 0;
    Pitch previousMic{};
    Pitch previousPiezo{};
    for (;;) {
        xQueueReceive(readyBlocks, &index, portMAX_DELAY);
        const uint32_t started = micros();
        const uint32_t sequence = blocks[index].sequence;
        const uint32_t piezoSeq = blocks[index].piezoSequence;
        const bool hasPiezo = blocks[index].hasPiezo;
        const uint32_t capturedAt = blocks[index].capturedAt;
        const uint32_t muteUntil = audioMuteUntilMs.load(std::memory_order_relaxed);
        const bool mutedByBuzzer = muteUntil != 0 && static_cast<int32_t>(capturedAt - muteUntil) < 0;

        Pitch micCurrent{};
        Pitch micStable{};
        Pitch piezoCurrent{};
        Pitch piezoStable{};
        Pitch selected{};
        PitchSource source = PitchSource::None;
        int16_t rawMin = 4095, rawMax = 0;
        bool piezoDigitalLike = false;
        bool micOk = false;
        bool piezoOk = false;

        if (mutedByBuzzer) {
            xQueueSend(freeBlocks, &index, 0);
            previousMic = {};
            previousPiezo = {};
            previousMicSeq = sequence;
            previousPiezoSeq = piezoSeq;
        } else {
            // 1. Proses INMP441
            micCurrent = detectPitch(blocks[index].samples);

            // 2. Salin & normalisasi blok Piezo sebelum melepas buffer
            int32_t rawSum = 0;
            size_t midCount = 0;
            if (hasPiezo) {
                for (size_t i = 0; i < piezoBlockSamples; ++i) {
                    const int16_t v = blocks[index].piezoRaw[i];
                    if (v < rawMin) rawMin = v;
                    if (v > rawMax) rawMax = v;
                    if (v > 200 && v < 3895) ++midCount;
                    rawSum += v;
                }
                const float rawMean = static_cast<float>(rawSum) / piezoBlockSamples;
                for (size_t i = 0; i < piezoBlockSamples; ++i) {
                    piezoSamples[i] = (static_cast<float>(blocks[index].piezoRaw[i]) - rawMean) / 2048.0f;
                }
                // Deteksi apakah sinyal meloncat hanya di rail 0/4095 (modul digital-only)
                piezoDigitalLike = (rawMax - rawMin > 1500) && (midCount < piezoBlockSamples / 10);
            }
            xQueueSend(freeBlocks, &index, 0);

            if (hasPiezo && !piezoDigitalLike) {
                piezoCurrent = detectPitch(piezoSamples, piezoBlockSamples, piezoSampleRate, piezoMinRms);
            }

            // 3. Evaluasi kestabilan masing-masing sensor (2 blok berurutan <= 35 cents)
            micStable = micCurrent;
            if (micCurrent.hz > 0 && previousMic.hz > 0 && sequence - previousMicSeq == 1 &&
                std::fabs(1200.0f * std::log2(micCurrent.hz / previousMic.hz)) <= 35.0f) {
                micStable.hz = (micCurrent.hz + previousMic.hz) * 0.5f;
            } else {
                micStable.hz = 0;
            }
            previousMic = micCurrent;
            previousMicSeq = sequence;

            piezoStable = piezoCurrent;
            if (hasPiezo && !piezoDigitalLike && piezoCurrent.hz > 0 && previousPiezo.hz > 0 &&
                piezoSeq - previousPiezoSeq <= 2 &&
                std::fabs(1200.0f * std::log2(piezoCurrent.hz / previousPiezo.hz)) <= 35.0f) {
                piezoStable.hz = (piezoCurrent.hz + previousPiezo.hz) * 0.5f;
            } else {
                piezoStable.hz = 0;
            }
            if (hasPiezo) {
                previousPiezo = piezoCurrent;
                previousPiezoSeq = piezoSeq;
            }

            // 4. Pemilihan hybrid berbasis kepercayaan sinyal (tanpa merata-ratakan buta)
            micOk = micStable.hz > 0;
            piezoOk = piezoStable.hz > 0 &&
                      piezoStable.confidence >= piezoMinConfidence &&
                      !piezoDigitalLike;
            if (micOk && piezoOk) {
                const float diffCents = std::fabs(1200.0f * std::log2(micStable.hz / piezoStable.hz));
                if (diffCents <= 25.0f) {
                    const float wSum = micStable.confidence + piezoStable.confidence;
                    selected.hz = (micStable.hz * micStable.confidence +
                                   piezoStable.hz * piezoStable.confidence) / wSum;
                    selected.rms = std::fmax(micStable.rms, piezoStable.rms);
                    selected.confidence = std::fmax(micStable.confidence, piezoStable.confidence);
                    source = PitchSource::Hybrid;
                } else if (piezoStable.confidence > micStable.confidence + 0.03f) {
                    selected = piezoStable;
                    source = PitchSource::Piezo;
                } else {
                    selected = micStable;
                    source = PitchSource::Mic;
                }
            } else if (micOk) {
                selected = micStable;
                source = PitchSource::Mic;
            } else if (piezoOk) {
                selected = piezoStable;
                source = PitchSource::Piezo;
            } else {
                selected = {0, micCurrent.rms, 0};
                source = PitchSource::None;
            }
        }

        const Measurement measurement{selected, source, micCurrent.rms, piezoCurrent.rms,
                                      micOk, piezoOk, piezoDigitalLike, capturedAt};
        xQueueOverwrite(measurements, &measurement);

        if (millis() - lastLog >= 1000) {
            Serial.printf("[Pitch] %lu us MIC(rms=%.4f k=%.2f q=%.2f s=%.2f) PZO(raw=%d..%d%s rms=%.4f k=%.2f q=%.2f s=%.2f) => %s %.2f Hz\n",
                          static_cast<unsigned long>(micros() - started),
                          micCurrent.rms, micCurrent.hz, micCurrent.confidence, micStable.hz,
                          hasPiezo ? static_cast<int>(rawMin) : -1,
                          hasPiezo ? static_cast<int>(rawMax) : -1,
                          piezoDigitalLike ? " DIG!" : "",
                          piezoCurrent.rms, piezoCurrent.hz, piezoCurrent.confidence, piezoStable.hz,
                          sourceTag(source), selected.hz);
            lastLog = millis();
        }
    }
}

const char *tuningStatus(float cents) {
    if (cents < -tolerance) return "FLAT";
    if (cents > tolerance) return "SHARP";
    return "IN TUNE";
}

float toMeterLevel(float rms, float floorRms, float fullRms) {
    if (rms <= floorRms) return 0.0f;
    const float norm = (rms - floorRms) / (fullRms - floorRms);
    if (norm >= 1.0f) return 1.0f;
    return std::sqrt(norm);
}

void drawSensorMeter(int x, int y, char tag, bool locked, float level, int barWidth) {
    // Kotak huruf sensor (M atau P): menyala putih penuh saat sensor berhasil mengunci nada
    if (locked) {
        display.fillRoundRect(x, y, 9, 9, 2, SSD1306_WHITE);
        display.setTextColor(SSD1306_BLACK);
    } else {
        display.drawRoundRect(x, y, 9, 9, 2, SSD1306_WHITE);
        display.setTextColor(SSD1306_WHITE);
    }
    display.setTextSize(1);
    display.setCursor(x + 2, y + 1);
    display.write(tag);

    // Bar level sinyal real-time (langsung bergerak saat ada suara/getaran)
    display.setTextColor(SSD1306_WHITE);
    display.drawRect(x + 10, y + 1, barWidth, 7, SSD1306_WHITE);
    const int maxFill = barWidth - 2;
    const int fill = static_cast<int>(level * maxFill + 0.5f);
    if (fill > 0) {
        display.fillRect(x + 11, y + 2, fill > maxFill ? maxFill : fill, 5, SSD1306_WHITE);
    }
}

void draw(const Preset &preset, int stringIndex, bool choosingPreset, float hz,
          float cents, const char *status, PitchSource source,
          float micLevel, float piezoLevel, bool micLocked, bool piezoLocked,
          bool piezoDigital) {
    const Note &target = preset.strings[stringIndex];
    const bool inTune = hz > 0 && std::fabs(cents) <= tolerance;
    display.clearDisplay();
    display.setTextWrap(false);

    if (choosingPreset) {
        // Header bar terbalik
        display.fillRect(0, 0, 128, 12, SSD1306_WHITE);
        display.setTextColor(SSD1306_BLACK);
        display.setTextSize(1);
        display.setCursor(3, 2);
        display.print("HYBRID PRESET");
        int presetIdx = 0;
        for (int i = 0; i < presetCount; ++i) {
            if (&presets[i] == &preset) {
                presetIdx = i;
                break;
            }
        }
        display.setCursor(107, 2);
        display.printf("%d/%d", presetIdx + 1, presetCount);

        // Nama preset besar + panah navigasi kiri/kanan
        display.setTextColor(SSD1306_WHITE);
        display.fillTriangle(3, 28, 9, 22, 9, 34, SSD1306_WHITE);
        display.fillTriangle(124, 28, 118, 22, 118, 34, SSD1306_WHITE);
        display.setTextSize(2);
        const int nameLen = static_cast<int>(strlen(preset.name));
        const int nameX = (128 - nameLen * 12) / 2;
        display.setCursor(nameX < 12 ? 12 : nameX, 21);
        display.print(preset.name);

        // Daftar 6 nada senar dari preset terpilih
        char notesLine[24];
        snprintf(notesLine, sizeof(notesLine), "%s %s %s %s %s %s",
                 preset.strings[0].name, preset.strings[1].name, preset.strings[2].name,
                 preset.strings[3].name, preset.strings[4].name, preset.strings[5].name);
        display.setTextSize(1);
        const int notesX = (128 - static_cast<int>(strlen(notesLine)) * 6) / 2;
        display.setCursor(notesX < 0 ? 0 : notesX, 41);
        display.print(notesLine);

        // Footer petunjuk tombol
        display.drawFastHLine(0, 52, 128, SSD1306_WHITE);
        display.setCursor(7, 55);
        display.print("< > Ganti  OK:Mulai");
        display.display();
        return;
    }

    // === MODE TUNER SENAR AKTIF ===
    // 1. Header bar terbalik: nama preset & target Hz
    display.fillRect(0, 0, 128, 11, SSD1306_WHITE);
    display.setTextColor(SSD1306_BLACK);
    display.setTextSize(1);
    display.setCursor(2, 2);
    display.print(preset.name);
    char targetTag[16];
    snprintf(targetTag, sizeof(targetTag), "S%d %.1fHz", 6 - stringIndex, target.hz);
    display.setCursor(126 - static_cast<int>(strlen(targetTag)) * 6, 2);
    display.print(targetTag);

    // 2. Kartu nada target besar di kiri (terbalik putih penuh saat IN TUNE!)
    if (inTune) {
        display.fillRoundRect(0, 13, 39, 25, 4, SSD1306_WHITE);
        display.setTextColor(SSD1306_BLACK);
    } else {
        display.drawRoundRect(0, 13, 39, 25, 4, SSD1306_WHITE);
        display.setTextColor(SSD1306_WHITE);
    }
    display.setTextSize(2);
    const int noteX = (39 - static_cast<int>(strlen(target.name)) * 12) / 2;
    display.setCursor(noteX < 2 ? 2 : noteX, 18);
    display.print(target.name);

    // 3. Pembacaan frekuensi, badge sumber aktif (MIC/PZO/HYB) & status
    display.setTextColor(SSD1306_WHITE);
    if (hz > 0) {
        char hzText[12];
        snprintf(hzText, sizeof(hzText), "%.1f", hz);
        display.setTextSize(2);
        display.setCursor(42, 13);
        display.print(hzText);

        // Badge sumber aktif yang tegas di pojok kanan atas
        display.fillRoundRect(105, 13, 23, 9, 2, SSD1306_WHITE);
        display.setTextColor(SSD1306_BLACK);
        display.setTextSize(1);
        display.setCursor(108, 14);
        display.print(sourceTag(source));

        display.setTextColor(SSD1306_WHITE);
        display.setCursor(111, 23);
        display.print("Hz");

        if (inTune) {
            display.fillRoundRect(42, 30, 86, 9, 2, SSD1306_WHITE);
            display.setTextColor(SSD1306_BLACK);
            display.setCursor(52, 31);
            display.print("* IN TUNE *");
            display.setTextColor(SSD1306_WHITE);
        } else {
            display.setCursor(42, 31);
            if (cents < 0) {
                if (cents <= -100.0f) display.printf("< FLAT %.0fc", cents);
                else display.printf("< FLAT %.1fc", cents);
            } else {
                if (cents >= 100.0f) display.printf("+%.0fc SHARP>", cents);
                else display.printf("+%.1fc SHARP>", cents);
            }
        }
    } else {
        display.setTextSize(1);
        display.setCursor(43, 13);
        display.print(status);
        display.setCursor(43, 22);
        display.printf("Tgt: %.2fHz", target.hz);
        display.setCursor(43, 31);
        if (piezoDigital) display.print("PZO: Digital!");
        else if (micReady && piezoReady) display.print("Siap: MIC+PZO");
        else if (micReady) display.print("Siap: MIC");
        else display.print("Cek Sensor!");
    }

    // 4. Meteran jarum tuner lebar penuh (x=10..118, tengah=64, rentang ±50 cents)
    display.setTextSize(1);
    display.setCursor(1, 43);
    display.print("b");
    display.setCursor(122, 43);
    display.print("#");
    display.fillTriangle(64, 42, 61, 40, 67, 40, SSD1306_WHITE);
    display.drawRect(10, 43, 109, 8, SSD1306_WHITE);
    display.drawFastVLine(37, 44, 2, SSD1306_WHITE);
    display.drawFastVLine(64, 44, 6, SSD1306_WHITE);
    display.drawFastVLine(91, 44, 2, SSD1306_WHITE);

    if (hz > 0) {
        if (inTune) {
            display.fillRect(58, 45, 13, 4, SSD1306_WHITE);
        } else {
            const float clamped = cents < -50.0f ? -50.0f : (cents > 50.0f ? 50.0f : cents);
            const int markerX = 64 + static_cast<int>(clamped * 50.0f / 50.0f);
            if (markerX < 64) {
                display.fillRect(markerX, 46, 64 - markerX, 2, SSD1306_WHITE);
            } else {
                display.fillRect(64, 46, markerX - 64, 2, SSD1306_WHITE);
            }
            display.fillRect(markerX - 2, 44, 5, 6, SSD1306_WHITE);
        }
    }

    // 5. Footer: 6 kotak senar (6..1) di kiri + meteran live sensor M (Mic) & P (Piezo) di kanan
    for (int i = 0; i < 6; ++i) {
        const int bx = i * 12;
        const bool active = (i == stringIndex);
        if (active) {
            display.fillRoundRect(bx, 54, 11, 9, 2, SSD1306_WHITE);
            display.setTextColor(SSD1306_BLACK);
        } else {
            display.drawRoundRect(bx, 54, 11, 9, 2, SSD1306_WHITE);
            display.setTextColor(SSD1306_WHITE);
        }
        display.setCursor(bx + 3, 55);
        display.printf("%d", 6 - i);
    }
    drawSensorMeter(75, 54, 'M', micLocked, micLevel, 15);
    drawSensorMeter(102, 54, 'P', piezoLocked, piezoLevel, 16);
    display.display();
}

void uiTask(void *) {
    Button previous(Pins::previous), next(Pins::next), select(Pins::select);
    const uint32_t startedAt = millis();
    previous.begin(startedAt);
    next.begin(startedAt);
    select.begin(startedAt);
    Serial.printf("[BTN] t=%lu ms INIT raw(14=%d 27=%d 32=%d) stable(14=%d 27=%d 32=%d) (1=HIGH/lepas 0=LOW/tekan)\n",
                  static_cast<unsigned long>(startedAt),
                  previous.rawLevel(), next.rawLevel(), select.rawLevel(),
                  previous.stableLevel(), next.stableLevel(), select.stableLevel());

    int presetIndex = 0;
    int stringIndex = 0;
    bool choosingPreset = true;
    Measurement latest{};
    uint32_t changedAt = startedAt;
    uint32_t lastDraw = changedAt - 125;
    uint32_t lastLog = changedAt - 1000;
    bool inTuneHolding = false;
    uint32_t inTuneSince = startedAt;
    bool inTuneNotified = false;
    uint32_t notInTuneSince = startedAt;
    float micMeterDisplay = 0.0f;
    float piezoMeterDisplay = 0.0f;
    for (;;) {
        const uint32_t now = millis();
        buzzer.update(now);
        const Button::State prevState = previous.update(now);
        const Button::State nextState = next.update(now);
        const Button::State selState = select.update(now);
        const bool back = prevState.pressed;
        const bool forward = nextState.pressed;
        const bool confirm = selState.pressed;
        const int step = static_cast<int>(forward) - static_cast<int>(back);
        const char *action = "DIAM";
        if (confirm) {
            choosingPreset = !choosingPreset;
            changedAt = now;
            action = (back || forward)
                         ? (choosingPreset ? "OK->preset(nav_diabaikan)" : "OK->senar(nav_diabaikan)")
                         : (choosingPreset ? "OK->preset" : "OK->senar");
        } else if (back && forward) {
            action = "BENTROK(14&27_bersamaan,step=0)";
        } else if (step != 0) {
            if (choosingPreset) presetIndex = (presetIndex + step + presetCount) % presetCount;
            else stringIndex = (stringIndex + step + 6) % 6;
            changedAt = now;
            action = step < 0 ? "PREV" : "NEXT";
        } else if (prevState.released || nextState.released || selState.released) {
            action = "LEPAS";
        } else if (prevState.rawChanged || nextState.rawChanged || selState.rawChanged) {
            action = "RAW";
        }

        if (prevState.rawChanged || nextState.rawChanged || selState.rawChanged ||
            prevState.debouncedChanged || nextState.debouncedChanged || selState.debouncedChanged) {
            const char *debounceTag =
                (prevState.debouncedChanged || nextState.debouncedChanged || selState.debouncedChanged)
                    ? "DEBOUNCE"
                    : "RAW";
            Serial.printf("[BTN] t=%lu ms %s raw(14=%d 27=%d 32=%d) stable(14=%d 27=%d 32=%d) aksi=%s\n",
                          static_cast<unsigned long>(now), debounceTag,
                          previous.rawLevel(), next.rawLevel(), select.rawLevel(),
                          previous.stableLevel(), next.stableLevel(), select.stableLevel(),
                          action);
        }

        const bool changed = confirm || step != 0;
        if (workersReady) xQueueReceive(measurements, &latest, 0);
        const Preset &preset = presets[presetIndex];
        const Note &target = preset.strings[stringIndex];
        // Wait for a full new block after a selection change and expire stale readings.
        const bool fresh = static_cast<int32_t>(latest.capturedAt - changedAt) >= 256 &&
                           now - latest.capturedAt < 650;
        const float hz = workersReady && fresh && !choosingPreset ? latest.pitch.hz : 0;
        const PitchSource activeSource = hz > 0 ? latest.source : PitchSource::None;
        const float cents = hz > 0 ? 1200.0f * std::log2(hz / target.hz) : 0;
        const char *status = !micReady ? "Cek I2S"
                             : !workersReady ? "Task gagal"
                             : choosingPreset ? "OK: pilih senar"
                             : hz > 0 ? tuningStatus(cents) : "Petik senar..";

        // Notifikasi buzzer SATU KALI saat IN TUNE (±5 cents) stabil >= 500 ms
        if (changed || choosingPreset) {
            inTuneHolding = false;
            inTuneNotified = false;
            notInTuneSince = now;
        } else {
            const bool isInTuneNow = hz > 0 && std::fabs(cents) <= tolerance;
            const bool clearlyAway = hz == 0 || std::fabs(cents) > inTuneResetCents;
            if (isInTuneNow) {
                notInTuneSince = now;
                if (!inTuneHolding) {
                    inTuneHolding = true;
                    inTuneSince = now;
                }
                if (!inTuneNotified && (now - inTuneSince >= inTuneHoldMs)) {
                    buzzer.beep(now, buzzerDurationMs);
                    inTuneNotified = true;
                }
            } else {
                inTuneHolding = false;
                if (clearlyAway && inTuneNotified && (now - notInTuneSince >= inTuneRearmMs)) {
                    inTuneNotified = false;
                }
            }
        }

        if (oledReady && (changed || now - lastDraw >= 125)) {
            const bool sensorAlive = workersReady && (now - latest.capturedAt < 650);
            const float micTarget = sensorAlive ? toMeterLevel(latest.micRms, 0.005f, 0.16f) : 0.0f;
            const float piezoTarget = sensorAlive ? toMeterLevel(latest.piezoRms, 0.007f, 0.12f) : 0.0f;
            micMeterDisplay = micTarget > micMeterDisplay
                                  ? micTarget
                                  : micMeterDisplay * 0.72f + micTarget * 0.28f;
            piezoMeterDisplay = piezoTarget > piezoMeterDisplay
                                    ? piezoTarget
                                    : piezoMeterDisplay * 0.72f + piezoTarget * 0.28f;
            const bool micLocked = hz > 0 && latest.micValid;
            const bool piezoLocked = hz > 0 && latest.piezoValid;
            draw(preset, stringIndex, choosingPreset, hz, cents, status, activeSource,
                 micMeterDisplay, piezoMeterDisplay, micLocked, piezoLocked,
                 sensorAlive && latest.piezoDigital);
            lastDraw = now;
        }
        if (changed || now - lastLog >= 1000) {
            Serial.printf("[UI] OLED=%s mode=%s preset=%s senar=%d target=%s %.2f Hz src=%s ukur=%.2f Hz cents=%+.1f %s\n",
                          oledReady ? "aktif" : "gagal", choosingPreset ? "preset" : "senar",
                          preset.name, 6 - stringIndex, target.name, target.hz,
                          sourceTag(activeSource), hz, cents, status);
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
    Wire.setClock(100000);
    delay(150);
    Serial.printf("[I2C] SDA=%d SCL=%d sebelum scan\n", digitalRead(Pins::oledSda), digitalRead(Pins::oledScl));
    unsigned found = 0;
    uint8_t err3C = 255;
    uint8_t err3D = 255;
    for (uint8_t address = 0x08; address <= 0x77; ++address) {
        Wire.beginTransmission(address);
        const uint8_t err = Wire.endTransmission();
        if (address == 0x3C) err3C = err;
        if (address == 0x3D) err3D = err;
        if (err != 0) continue;
        ++found;
        Serial.printf("[I2C] ACK 0x%02X\n", address);
        if (address != 0x3C && address != 0x3D) continue;
        oledReady = display.begin(SSD1306_SWITCHCAPVCC, address, false, false);
        if (oledReady) {
            display.setTextColor(SSD1306_WHITE);
            display.clearDisplay();
            display.drawRoundRect(0, 0, 128, 64, 6, SSD1306_WHITE);
            display.drawFastHLine(8, 12, 112, SSD1306_WHITE);
            display.setTextSize(2);
            display.setCursor(28, 16);
            display.print("GUITAR");
            display.setCursor(34, 34);
            display.print("TUNER");
            display.fillRoundRect(10, 51, 108, 10, 3, SSD1306_WHITE);
            display.setTextColor(SSD1306_BLACK);
            display.setTextSize(1);
            display.setCursor(16, 52);
            display.print("MIC + PIEZO RTOS");
            display.setTextColor(SSD1306_WHITE);
            display.display();
            delay(1000);
            Serial.printf("[UI] OLED SSD1306 di 0x%02X\n", address);
            return;
        }
        Serial.printf("[UI] SSD1306 begin() gagal pada 0x%02X\n", address);
    }
    Serial.printf("[I2C] %u alamat merespons (err 0x3C=%u, 0x3D=%u)\n",
                  found, static_cast<unsigned>(err3C), static_cast<unsigned>(err3D));
    Serial.println("[UI] OLED gagal: cek SSD1306, daya, SDA/SCL dan alamat I2C");
}
}

void setup() {
    Serial.begin(115200);
    initDisplay();
    buzzer.beginAndSelfTest();
    micReady = initMicrophone();
    piezoReady = initPiezo();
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
