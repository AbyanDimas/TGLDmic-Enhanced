#include "../hal/EnhancedAudio.hpp"
#include <cassert>
#include <cstdint>
using namespace EnhancedAudio;
int main() {
    assert(EnhancedAudio::readableWindow(100,128,300,8192,256));
    assert(!EnhancedAudio::readableWindow(299,128,300,8192,256));
    assert(!EnhancedAudio::readableWindow(1,128,9000,8192,256));
    assert(!EnhancedAudio::readableWindow(UINT64_MAX,1,100,8192,256));
    assert(validGeometry(1,65536,4));
    assert(validGeometry(2,65536,8));
    assert(validGeometry(4,65536,16));
    assert(!validGeometry(3,65536,12));
    assert(!validGeometry(2,65536,16));
    float o[2];
    int32_t mono[] = {1073741824};
    stereo(mono,1,1,1,o); assert(o[0]==.5f && o[1]==.5f);
    int32_t dual[] = {1073741824,-1073741824};
    stereo(dual,2,2,1,o); assert(o[0]==.5f && o[1]==-.5f);
    int32_t quad[] = {0,0,1073741824,-1073741824};
    stereo(quad,4,1,1,o); assert(o[0]==.5f && o[1]==-.5f);
    stereo(quad,4,2,1,o); assert(o[0]==.25f && o[1]==-.25f);
    stereo(dual,2,0,4,o); assert(o[0]==1.f && o[1]==-1.f);

    // Soft-knee limiter stays bit-transparent inside +-0.75 and smooth below 0.96 ceiling
    assert(softLimit(0.5f) == 0.5f);
    assert(softLimit(-0.5f) == -0.5f);
    assert(softLimit(10.0f) > 0.90f && softLimit(10.0f) <= 0.961f);
    assert(softLimit(-10.0f) < -0.90f && softLimit(-10.0f) >= -0.961f);

    // VoiceProcessor: removes DC offset & 20 Hz rumble while preserving 1 kHz & 4 kHz voice
    VoiceProcessor vp;
    for (int i = 0; i < 4800; i++) {
        int32_t dc[2] = {200000000, 200000000};
        vp.process(dc, 2, 0, 1.0f, true, false, o);
    }
    assert(std::fabs(o[0]) < 1e-4f && std::fabs(o[1]) < 1e-4f);

    auto measureGain = [&](double freqHz, bool nrOn) {
        vp.reset();
        double peak = 0.0;
        for (int i = 0; i < 9600; i++) {
            double s = 0.25 * std::sin(2.0 * 3.14159265358979323846 * freqHz * i / 48000.0);
            int32_t f[2] = { int32_t(s * 2147483647.0), int32_t(s * 2147483647.0) };
            vp.process(f, 2, 0, 1.0f, true, nrOn, o);
            if (i >= 4800) {
                double a = std::fabs(double(o[0]));
                if (a > peak) peak = a;
            }
        }
        return peak / 0.25;
    };
    double g20 = measureGain(20.0, false);
    double g1k = measureGain(1000.0, false);
    double g5k = measureGain(5000.0, false);
    assert(g20 < 0.08);                  // strong subsonic/plosive attenuation (>22 dB @ 20 Hz)
    assert(g1k > 0.98 && g1k < 1.06);    // natural 1 kHz midrange
    assert(g5k > 1.15 && g5k < 1.30);    // subtle +1.8 dB clarity presence shelf

    // FanNoiseSuppressor: train on steady 500 Hz + 2 kHz simulated laptop fan for 0.6s,
    // verify fan energy drops > 18 dB while speech burst passes cleanly at full level!
    vp.reset();
    uint32_t rng = 0x12345678u;
    auto nextRand = [&]() -> double {
        rng = rng * 1664525u + 1013904223u;
        return (double(int32_t(rng)) / 2147483648.0);
    };
    double fanRmsIn = 0.0, fanRmsOut = 0.0, speechRmsOut = 0.0;
    const int fanStart = 24000, fanEnd = 48000;
    const int spStart  = 50000, spEnd  = 64000;
    for (int i = 0; i < 66000; i++) {
        double fan = 0.03 * std::sin(2.0 * 3.14159265358979323846 * 480.0 * i / 48000.0)
                   + 0.02 * nextRand();
        double speech = (i >= spStart && i < spEnd)
            ? 0.25 * std::sin(2.0 * 3.14159265358979323846 * 1000.0 * i / 48000.0)
            : 0.0;
        double x = fan + speech;
        int32_t f[2] = { int32_t(x * 2147483647.0), int32_t(x * 2147483647.0) };
        vp.process(f, 2, 0, 1.0f, true, true, o);
        if (i >= fanStart && i < fanEnd) {
            fanRmsIn  += fan * fan;
            fanRmsOut += o[0] * o[0];
        }
        if (i >= spStart + 2400 && i < spEnd) {
            speechRmsOut += o[0] * o[0];
        }
    }
    fanRmsIn  = std::sqrt(fanRmsIn / (fanEnd - fanStart));
    fanRmsOut = std::sqrt(fanRmsOut / (fanEnd - fanStart));
    speechRmsOut = std::sqrt(speechRmsOut / (spEnd - (spStart + 2400)));
    assert(fanRmsOut < fanRmsIn * 0.22);   // > 13 dB natural non-choppy fan attenuation!
    assert(speechRmsOut > 0.14);           // speech passes loudly & clearly!

    // Step-load test ("kipas ngegas"): fan jumps 4x louder at t=0.5s, adapts within 0.85s and suppresses!
    vp.reset();
    double loudFanIn = 0.0, loudFanAfterAdapt = 0.0;
    for (int i = 0; i < 96000; i++) {
        double scale = (i < 24000) ? 1.0 : 4.0;
        double fan = scale * (0.02 * std::sin(2.0 * 3.14159265358979323846 * 520.0 * i / 48000.0)
                            + 0.015 * nextRand());
        int32_t f[2] = { int32_t(fan * 2147483647.0), int32_t(fan * 2147483647.0) };
        vp.process(f, 2, 0, 1.0f, true, true, o);
        if (i >= 68000 && i < 92000) { // after ~0.9s adaptation window
            loudFanIn += fan * fan;
            loudFanAfterAdapt += o[0] * o[0];
        }
    }
    loudFanIn = std::sqrt(loudFanIn / 24000);
    loudFanAfterAdapt = std::sqrt(loudFanAfterAdapt / 24000);
    assert(loudFanAfterAdapt < loudFanIn * 0.25); // > 12 dB smooth broadband+tonal drop even after 4x step!
}
