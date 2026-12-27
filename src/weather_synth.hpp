#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>

namespace relay {

// Dry stereo detail underneath the ambient recordings. The controls are
// smoothed linear amplitudes from the vehicle mix, including cockpit gain.
class WeatherSynth {
    struct Channel {
        float slow{},fast{},drop{},previous{},tone{};
    };
    Channel side_[2]{};
    std::uint32_t seed_=0xe17b4939u;
    unsigned rate_{};
    float slow_{},fast_{},decay_{},impact_[2]{},perFrame_{},muffle_{};
    float noise() noexcept {
        seed_^=seed_<<13;
        seed_^=seed_>>17;
        seed_^=seed_<<5;
        return float(seed_>>8)*(1.f/8388608.f)-1.f;
    }
public:
    void prepare(unsigned sampleRate) noexcept {
        const auto rate=std::max(8000u,sampleRate);
        if (rate_==rate) return;
        rate_=rate;
        const float k=6.283185307f/float(rate);
        slow_=1.f-std::exp(-k*95.f);
        fast_=1.f-std::exp(-k*890.f);
        muffle_=1.f-std::exp(-k*1200.f);
        const float radius=std::exp(-1.f/(.0028f*float(rate)));
        decay_=radius*radius;
        impact_[0]=2.f*radius*std::cos(k*2110.f);
        impact_[1]=2.f*radius*std::cos(k*2730.f);
        perFrame_=1.f/float(rate);
        side_[0]=side_[1]={};
    }

    std::array<float,2> next(float wind,float rain,bool cabin) noexcept {
        std::array<float,2> out{};
        if (wind+rain<1.e-6f) return out;
        const float gust=noise();
        const float rate=std::clamp(rain*18.f,0.f,1.f);
        for (unsigned i=0;i<2;++i) {
            auto& ch=side_[i];
            // Shared gust and decorrelated boundary-layer turbulence.
            const float air=.67f*gust+.33f*noise();
            ch.fast+=fast_*(air-ch.fast);
            ch.slow+=slow_*(air-ch.slow);
            // Random impulse train exciting two different, damped panels.
            const float impulse=rain>0.f && noise()+1.f<(56.f+910.f*rate)*perFrame_?noise():0.f;
            const float tap=impulse+impact_[i]*ch.drop-decay_*ch.previous;
            ch.previous=ch.drop;
            ch.drop=tap;
            if (std::abs(tap)+std::abs(ch.previous)<1.e-12f) ch.drop=ch.previous=0.f;
            const float raw=wind*1.15f*(ch.fast-ch.slow)+rain*(.19f*noise()+.14f*tap);
            ch.tone+=muffle_*(raw-ch.tone);
            out[i]=cabin?ch.tone:raw;
        }
        return out;
    }
};
}
