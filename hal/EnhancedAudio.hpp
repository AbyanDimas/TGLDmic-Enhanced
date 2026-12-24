#pragma once
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>

// User-space audio conversion & DSP; no allocations, locks or floating point in the kext.
namespace EnhancedAudio {
constexpr bool validGeometry(uint64_t channels, uint64_t bytes, uint64_t frameBytes) {
    return (channels == 1 || channels == 2 || channels == 4) &&
           bytes == 65536 && frameBytes == channels * 4 && bytes % frameBytes == 0;
}
constexpr bool readableWindow(uint64_t start, uint64_t count, uint64_t produced, uint64_t capacity, uint64_t guard) {
    return count <= capacity && guard < capacity && start <= produced && count <= produced-start &&
           produced-start <= capacity-guard;
}
inline float clip(float v) { return v > 1.f ? 1.f : v < -1.f ? -1.f : v; }

// Smooth C1-continuous soft-knee peak limiter: linear below -2.5 dBFS (0.75),
// smoothly saturating toward -0.35 dBFS (0.96) without harsh digital clipping.
inline float softLimit(float v) {
    constexpr float kThresh = 0.75f;
    constexpr float kHead   = 0.21f; // kThresh + kHead = 0.96f ceiling
    float a = std::fabs(v);
    if (a <= kThresh) return v;
    float s = kThresh + kHead * std::tanh((a - kThresh) / kHead);
    return v < 0.f ? -s : s;
}

// Direct Form II Transposed stereo biquad filter for real-time CoreAudio DSP.
struct StereoBiquad {
    float b0{1.f}, b1{0.f}, b2{0.f}, a1{0.f}, a2{0.f};
    float z1[2]{0.f, 0.f}, z2[2]{0.f, 0.f};

    void reset() {
        z1[0] = z1[1] = 0.f;
        z2[0] = z2[1] = 0.f;
    }

    inline float step(int ch, float x) {
        float y = b0 * x + z1[ch];
        z1[ch] = b1 * x - a1 * y + z2[ch];
        z2[ch] = b2 * x - a2 * y;
        return y;
    }

    static StereoBiquad highPass(double fc) {
        constexpr double fs = 48000.0;
        const double w0 = 2.0 * 3.14159265358979323846 * fc / fs;
        const double c = std::cos(w0), s = std::sin(w0);
        const double alpha = s / std::sqrt(2.0);
        const double a0 = 1.0 + alpha;
        StereoBiquad q;
        q.b0 = float(((1.0 + c) * 0.5) / a0);
        q.b1 = float((-(1.0 + c)) / a0);
        q.b2 = q.b0;
        q.a1 = float((-2.0 * c) / a0);
        q.a2 = float((1.0 - alpha) / a0);
        return q;
    }

    // 2nd-order Butterworth high-pass @ 85 Hz (fs = 48000 Hz): removes DC, rumble & plosives.
    static StereoBiquad highPass85Hz() { return highPass(85.0); }

    // 2nd-order Butterworth high-pass @ 110 Hz for stronger fan-rumble rejection when NR is on.
    static StereoBiquad highPass110Hz() { return highPass(110.0); }

    // Subtle +1.8 dB presence high-shelf @ 2.8 kHz (Q=0.707, fs=48 kHz) for bezel DMIC clarity.
    static StereoBiquad presenceShelf() {
        constexpr double fs = 48000.0, fc = 2800.0, gainDB = 1.8;
        const double A = std::pow(10.0, gainDB / 40.0);
        const double w0 = 2.0 * 3.14159265358979323846 * fc / fs;
        const double c = std::cos(w0), s = std::sin(w0);
        const double alpha = s / std::sqrt(2.0);
        const double twoSqrtAAlpha = 2.0 * std::sqrt(A) * alpha;
        const double a0 = (A + 1.0) - (A - 1.0) * c + twoSqrtAAlpha;
        StereoBiquad q;
        q.b0 = float((A * ((A + 1.0) + (A - 1.0) * c + twoSqrtAAlpha)) / a0);
        q.b1 = float((-2.0 * A * ((A - 1.0) + (A + 1.0) * c)) / a0);
        q.b2 = float((A * ((A + 1.0) + (A - 1.0) * c - twoSqrtAAlpha)) / a0);
        q.a1 = float((2.0 * ((A - 1.0) - (A + 1.0) * c)) / a0);
        q.a2 = float(((A + 1.0) - (A - 1.0) * c - twoSqrtAAlpha) / a0);
        return q;
    }
};

// Real-time zero-allocation 256-point STFT (128-sample hop = 2.67 ms @ 48 kHz)
// Adaptive Fan / Ambient Noise Suppressor using WOLA sqrt(Hann) windows,
// frequency-smoothed PSD, biased minimum/stationary noise floor tracking,
// and decision-directed Wiener attenuation (gMin = 0.045 -> ~ -27 dB steady fan suppression).
struct FanNoiseSuppressor {
    static constexpr int kN = 256;
    static constexpr int kHop = 128;
    static constexpr int kBins = kN / 2 + 1;

    float win[kN]{};
    float cosTbl[kN / 2]{};
    float sinTbl[kN / 2]{};
    uint8_t bitrev[kN]{};

    float inBuf[2][kN]{};
    float olaBuf[2][kN]{};
    int hopPos{0};

    float noisePsd[kBins]{};
    float blockMin[kBins]{};
    float prevBlockMin[kBins]{};
    float prevSnr[kBins]{};
    float gainSmooth[kBins]{};
    uint32_t framesSeen{0};
    uint32_t subFrames{0};

    FanNoiseSuppressor() {
        constexpr double kPi = 3.14159265358979323846;
        for (int i = 0; i < kN; i++) {
            double h = 0.5 * (1.0 - std::cos((2.0 * kPi * i) / kN));
            win[i] = float(std::sqrt(h));
        }
        for (int k = 0; k < kN / 2; k++) {
            double ang = -2.0 * kPi * k / kN;
            cosTbl[k] = float(std::cos(ang));
            sinTbl[k] = float(std::sin(ang));
        }
        for (int i = 0; i < kN; i++) {
            int r = 0;
            for (int b = 0; b < 8; b++) if (i & (1 << b)) r |= (1 << (7 - b));
            bitrev[i] = uint8_t(r);
        }
        reset();
    }

    void reset() {
        std::memset(inBuf, 0, sizeof(inBuf));
        std::memset(olaBuf, 0, sizeof(olaBuf));
        hopPos = 0;
        framesSeen = 0;
        subFrames = 0;
        for (int k = 0; k < kBins; k++) {
            noisePsd[k] = 1e-10f;
            blockMin[k] = 1e10f;
            prevBlockMin[k] = 1e-10f;
            prevSnr[k] = 1.0f;
            gainSmooth[k] = 1.0f;
        }
    }

    inline void fft256(float *re, float *im, bool inverse) const {
        for (int i = 0; i < kN; i++) {
            int j = bitrev[i];
            if (i < j) { std::swap(re[i], re[j]); std::swap(im[i], im[j]); }
        }
        const float dir = inverse ? -1.0f : 1.0f;
        for (int len = 2; len <= kN; len <<= 1) {
            int half = len >> 1;
            int step = kN / len;
            for (int base = 0; base < kN; base += len) {
                for (int k = 0; k < half; k++) {
                    int tw = k * step;
                    float wr = cosTbl[tw];
                    float wi = dir * sinTbl[tw];
                    int i0 = base + k;
                    int i1 = i0 + half;
                    float tr = wr * re[i1] - wi * im[i1];
                    float ti = wr * im[i1] + wi * re[i1];
                    re[i1] = re[i0] - tr;
                    im[i1] = im[i0] - ti;
                    re[i0] += tr;
                    im[i0] += ti;
                }
            }
        }
        if (inverse) {
            constexpr float invN = 1.0f / float(kN);
            for (int i = 0; i < kN; i++) { re[i] *= invN; im[i] *= invN; }
        }
    }

    inline void processHop() {
        float re[2][kN], im[2][kN];
        for (int ch = 0; ch < 2; ch++) {
            for (int i = 0; i < kN; i++) {
                re[ch][i] = inBuf[ch][i] * win[i];
                im[ch][i] = 0.0f;
            }
            fft256(re[ch], im[ch], false);
        }

        // Combined power across both bezel mics + neighbor-bin smoothing (stops musical noise)
        float rawPsd[kBins];
        for (int k = 0; k < kBins; k++) {
            float p0 = re[0][k] * re[0][k] + im[0][k] * im[0][k];
            float p1 = re[1][k] * re[1][k] + im[1][k] * im[1][k];
            rawPsd[k] = 0.5f * (p0 + p1);
        }

        float smPsd[kBins];
        for (int k = 0; k < kBins; k++) {
            float c = rawPsd[k];
            float l = k > 0 ? rawPsd[k - 1] : c;
            float r = k + 1 < kBins ? rawPsd[k + 1] : c;
            smPsd[k] = 0.20f * l + 0.60f * c + 0.20f * r;
        }

        framesSeen++;
        if (framesSeen <= 8) {
            // Fast ~20 ms initial ambient/fan floor lock-on
            float blend = 1.0f / float(framesSeen);
            for (int k = 0; k < kBins; k++) {
                noisePsd[k] = (1.0f - blend) * noisePsd[k] + blend * smPsd[k];
                prevBlockMin[k] = noisePsd[k];
            }
        } else {
            // Martin-style Minimum Statistics (0.35s sub-blocks = 132 hops) + bias factor:
            // tracks stationary fan ramping UP ("ngegas") while NEVER leaking voice peaks into noisePsd!
            static constexpr uint32_t kSubBlockHops = 100; // ~0.27 s @ 375 hops/s
            static constexpr float kMinBias = 2.05f;       // compensates minimum-of-N broadband estimator bias

            // Detect speech-band burst above tracked floor
            float speechPow = 0.0f, floorPow = 1e-12f;
            for (int k = 2; k <= 24; k++) { // ~375 Hz .. 4.5 kHz
                speechPow += smPsd[k];
                floorPow += noisePsd[k];
            }
            const bool speechPresent = (speechPow > floorPow * 2.5f);

            for (int k = 0; k < kBins; k++) {
                float p = smPsd[k];
                float n = noisePsd[k];
                // Track rolling sub-block minimum (biased back to mean via kMinBias)
                if (p < blockMin[k]) blockMin[k] = p;
                // Track downward quickly if fan slows or stops
                if (p < n) {
                    noisePsd[k] = 0.85f * n + 0.15f * p;
                } else if (!speechPresent && p < n * 2.4f) {
                    // During quiet fan-only frames, refine stationary floor smoothly
                    noisePsd[k] = 0.95f * n + 0.05f * p;
                }
            }

            if (++subFrames >= kSubBlockHops) {
                for (int k = 0; k < kBins; k++) {
                    // Minimum across the last ~0.53s window captures even a ramping loud fan
                    // while ignoring dynamic speech transients
                    float minEst = std::min(blockMin[k], prevBlockMin[k]) * kMinBias;
                    if (minEst > noisePsd[k])
                        noisePsd[k] = 0.15f * noisePsd[k] + 0.85f * minEst;
                    prevBlockMin[k] = blockMin[k];
                    blockMin[k] = 1e10f;
                }
                subFrames = 0;
            }
        }

        // Gentle Anti-Robotic Decision-Directed Wiener Gain:
        // - Core voice (250 Hz .. 4.1 kHz): mild beta=1.05 & 0.10 (-20 dB) floor -> warm, non-robotic voice
        // - Low rumble (<250 Hz) & bright hiss (>4.1 kHz): beta=1.65 & 0.06 (-24 dB) floor -> cleans fan air whoosh
        float gRaw[kBins];
        for (int k = 0; k < kBins; k++) {
            float n = noisePsd[k] + 1e-12f;
            float postSnr = std::max(smPsd[k] / n - 1.0f, 0.0f);
            float ddSnr = 0.90f * prevSnr[k] + 0.10f * postSnr;
            const bool coreVoice = (k >= 2 && k <= 22);
            const float beta = coreVoice ? 1.05f : 1.65f;
            const float floor = coreVoice ? 0.10f : 0.06f;
            float g = std::max(ddSnr / (ddSnr + beta), floor);
            prevSnr[k] = (g * g) * (smPsd[k] / n);
            gRaw[k] = g;
        }

        // 5-tap frequency-axis gain smoothing prevents comb-filtering / robotic "musical noise"
        // paired with fast speech-onset attack (0.78) and smooth natural release (0.24).
        for (int k = 0; k < kBins; k++) {
            float gm2 = gRaw[k >= 2 ? k - 2 : 0];
            float gm1 = gRaw[k >= 1 ? k - 1 : 0];
            float gp1 = gRaw[k + 1 < kBins ? k + 1 : kBins - 1];
            float gp2 = gRaw[k + 2 < kBins ? k + 2 : kBins - 1];
            float target = 0.12f * gm2 + 0.20f * gm1 + 0.36f * gRaw[k] + 0.20f * gp1 + 0.12f * gp2;
            float prev = gainSmooth[k];
            float coef = (target > prev) ? 0.78f : 0.24f;
            gainSmooth[k] = prev + coef * (target - prev);
        }

        // Apply symmetric mask and inverse FFT + OLA
        for (int ch = 0; ch < 2; ch++) {
            re[ch][0] *= gainSmooth[0];
            im[ch][0] = 0.0f;
            re[ch][kN / 2] *= gainSmooth[kN / 2];
            im[ch][kN / 2] = 0.0f;
            for (int k = 1; k < kN / 2; k++) {
                float g = gainSmooth[k];
                re[ch][k] *= g;
                im[ch][k] *= g;
                re[ch][kN - k] = re[ch][k];
                im[ch][kN - k] = -im[ch][k];
            }
            fft256(re[ch], im[ch], true);
            for (int i = 0; i < kN; i++)
                olaBuf[ch][i] += re[ch][i] * win[i];
        }
    }

    inline void stepStereo(float l, float r, float &outL, float &outR) {
        inBuf[0][kHop + hopPos] = l;
        inBuf[1][kHop + hopPos] = r;
        outL = olaBuf[0][hopPos];
        outR = olaBuf[1][hopPos];
        hopPos++;
        if (hopPos == kHop) {
            for (int ch = 0; ch < 2; ch++) {
                std::memmove(olaBuf[ch], olaBuf[ch] + kHop, kHop * sizeof(float));
                std::memset(olaBuf[ch] + kHop, 0, kHop * sizeof(float));
            }
            processHop();
            for (int ch = 0; ch < 2; ch++)
                std::memmove(inBuf[ch], inBuf[ch] + kHop, kHop * sizeof(float));
            hopPos = 0;
        }
    }
};

struct VoiceProcessor {
    StereoBiquad hpf85 = StereoBiquad::highPass85Hz();
    StereoBiquad hpf110 = StereoBiquad::highPass110Hz();
    StereoBiquad presence = StereoBiquad::presenceShelf();
    FanNoiseSuppressor nr;

    void reset() {
        hpf85.reset();
        hpf110.reset();
        presence.reset();
        nr.reset();
    }

    inline void process(const int32_t *f, uint32_t channels, int mode, float gain,
                        bool enableDsp, bool enableNoiseReduction, float *out) {
        float l = float(f[0]) / 2147483648.f;
        float r = float(f[channels == 1 ? 0 : 1]) / 2147483648.f;
        if (channels == 4 && mode == 1) {
            l = float(f[2]) / 2147483648.f; r = float(f[3]) / 2147483648.f;
        } else if (channels == 4 && mode == 2) {
            l = (l + float(f[2]) / 2147483648.f) * .5f;
            r = (r + float(f[3]) / 2147483648.f) * .5f;
        }
        if (!enableDsp) {
            out[0] = clip(l * gain);
            out[1] = clip(r * gain);
            return;
        }
        if (enableNoiseReduction) {
            l = hpf110.step(0, l);
            r = hpf110.step(1, r);
            float cleanL = 0.0f, cleanR = 0.0f;
            nr.stepStereo(l, r, cleanL, cleanR);
            l = presence.step(0, cleanL);
            r = presence.step(1, cleanR);
        } else {
            l = presence.step(0, hpf85.step(0, l));
            r = presence.step(1, hpf85.step(1, r));
        }
        out[0] = softLimit(l * gain);
        out[1] = softLimit(r * gain);
    }
};

inline void stereo(const int32_t *f, uint32_t channels, int mode, float gain, float *out) {
    const float scale = gain / 2147483648.f;
    float l = float(f[0]), r = float(f[channels == 1 ? 0 : 1]);
    if (channels == 4 && mode == 1) { l = float(f[2]); r = float(f[3]); }
    else if (channels == 4 && mode == 2) {
        l = (l + float(f[2])) * .5f; r = (r + float(f[3])) * .5f;
    }
    out[0] = clip(l * scale); out[1] = clip(r * scale);
}
}
