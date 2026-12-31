#include "vehicle_audio.hpp"
#include "vehicle.hpp"

#include <algorithm>
#include <bit>
#include <cmath>
#include <iostream>
#include <jsd/asset_package.hpp>
#include <limits>
#include <locale>
#include <sstream>
#include <stdexcept>
#include <string>
#include <utility>

namespace relay {
namespace {
constexpr float audible=0.0001f;
constexpr std::array roadEffects{VehicleEffect::Rolling,VehicleEffect::Gravel,VehicleEffect::Spray};
static_assert(roadEffects.size()==roadLayerCount);

float ease(float low,float high,float value) {
    const float t=rf::clamp((value-low)/(high-low));
    return t*t*(3.f-2.f*t);
}
float finite(float value) { return std::isfinite(value)?value:0.f; }
float unit(float value) { return rf::clamp(finite(value)); }
float level(StereoGain gain) { return std::max(gain.left,gain.right); }
StereoGain scale(StereoGain gain,float amount) { return {gain.left*amount,gain.right*amount}; }
void smooth(float& value,float target,float weight) { value+=weight*(target-value); }
void smooth(StereoGain& gain,StereoGain target,float weight) {
    smooth(gain.left,target.left,weight);
    smooth(gain.right,target.right,weight);
}
void add(StereoGain& mix,float sample,StereoGain gain) {
    mix.left+=sample*gain.left;
    mix.right+=sample*gain.right;
}
StereoGain spatial(rf::V3 relative,rf::V3 right,float referenceDistance,float gain) {
    const float distance=rf::length(relative);
    const float pan=rf::clamp(rf::dot(relative,right)/std::max(1.f,distance),-1.f,1.f);
    const float ratio=std::max(0.f,distance-2.f)/referenceDistance;
    const float attenuation=gain/(1.f+ratio*ratio);
    return {attenuation*std::sqrt(.5f-.5f*pan),attenuation*std::sqrt(.5f+.5f*pan)};
}
float noiseSample(std::uint32_t& random) noexcept {
    random^=random<<13;
    random^=random>>17;
    random^=random<<5;
    return float(random>>8)*(2.f/16777216.f)-1.f;
}

constexpr unsigned engineWaveSize=1024u;
using EngineWave=std::array<float,engineWaveSize>;
struct EngineHarmonic { unsigned order; float gain,phase; };
template<std::size_t N>
EngineWave engineWave(const std::array<EngineHarmonic,N>& harmonics) {
    EngineWave wave{};
    for (unsigned i=0;i<wave.size();++i) {
        const float phase=2.f*rf::pi*float(i)/float(wave.size());
        for (const auto& h:harmonics)
            wave[i]+=h.gain*std::sin(float(h.order)*phase+h.phase);
    }
    return wave;
}

struct EngineWaves {
    // One period is 720 crank degrees. Sixteen firings give the dominant order;
    // the exhaust bank balance supplies the lower orders.
    EngineWave body=engineWave(std::array<EngineHarmonic,4>{{
        {4,.065f,.28f},{8,.17f,1.34f},{12,.040f,2.41f},{16,.16f,.16f}}});
    EngineWave exhaust=engineWave(std::array<EngineHarmonic,5>{{
        {16,.29f,1.51f},{24,.058f,.09f},{32,.132f,.73f},{40,.038f,2.13f},{48,.060f,1.81f}}});
    EngineWave edge=engineWave(std::array<EngineHarmonic,4>{{
        {64,.070f,2.48f},{72,.037f,1.02f},{80,.032f,.52f},{96,.023f,3.54f}}});
    EngineWave sine=engineWave(std::array{EngineHarmonic{1,1.f,0.f}});
    // Pressure rises steeply at blowdown and decays through the rest of the firing interval.
    EngineWave combustion=engineWave(std::array<EngineHarmonic,4>{{
        {1,.63f,.41f},{2,.25f,-.21f},{3,.125f,-.73f},{4,.068f,-1.12f}}});
    // A soft 720-degree envelope gives the recorded Boss idle its uneven cadence.
    // Keep the firing harmonics in the recording and only shape their level.
    EngineWave idleCadence=engineWave(std::array<EngineHarmonic,3>{{
        {1,.65f,.34f},{2,.20f,1.61f},{3,.15f,2.50f}}});
};
const EngineWaves& engineWaves() {
    static const EngineWaves waves;
    return waves;
}
constexpr auto engineVoicings=std::to_array<EngineVoicing>({
    // Displacement in litres, mix gain, exhaust warmth, brightness and near-field intake.
    {5.0f,1.06f,1.35f,.86f,.095f,0u,.43f,ExhaustLayout::CrossPlane}, // Boss 302. Cross-plane V8, carburetor intake.
    {3.8f,1.03f,1.10f,.94f,.065f,0u,.06f,ExhaustLayout::SplitBank}, // GT-R R35. Turbo V6 with a fuller exhaust.
    {6.2f,1.14f,1.48f,.80f,.072f,0u,.19f,ExhaustLayout::CrossPlane}, // Hellcat. Deep HEMI exhaust.
    {3.5f,.98f,.85f,1.22f,.105f,0u,.045f,ExhaustLayout::SplitBank}, // NSX. Higher-revving mid-engine turbo V6.
    {8.0f,1.13f,1.43f,.90f,.060f,0u,.065f,ExhaustLayout::SplitBank,.31f,.68f}, // Chiron. Low W16 exhaust and fast dual-clutch shifts.
    {2.5f,.99f,.87f,1.17f,.105f}, // TT RS. Five-cylinder intake and exhaust.
    {6.2f,1.13f,1.43f,1.04f,.085f,0u,.21f,ExhaustLayout::CrossPlane}, // C7 Stingray. Performance exhaust V8.
    {3.0f,1.01f,1.01f,.93f,.100f}, // Supra A90. B58 with a quieter low-speed exhaust.
    {3.5f,1.01f,.91f,1.19f,.104f,0u,.07f,ExhaustLayout::SplitBank}, // 350Z. Naturally aspirated VQ.
    {1.6f,.83f,.77f,.99f,.115f}, // Classic Hatchback. Light 1.6-litre four.
    {4.0f,1.06f,1.40f,.79f,.060f,0u,.095f,ExhaustLayout::CrossPlane}, // RS 7. Lower, insulated twin-turbo V8.
    {2.0f,.88f,.72f,1.31f,.155f}, // Prelude. Prominent DOHC intake at higher RPM.
    {1.8f,.64f,.95f,.71f,.047f}, // Corolla. Stock, restrained sedan exhaust.
    {2.0f,.93f,.86f,1.13f,.106f}, // Civic Type R. Turbo four under load.
    {3.6f,1.00f,1.05f,1.02f,.087f,0u,.075f,ExhaustLayout::Flat}, // 911 Carrera. Rear-mounted flat six.
    {2.6f,1.09f,.95f,1.20f,.130f}, // Skyline. RB26 intake and HKS exhaust take.
    {0.0f,.91f,1.00f,.79f,.000f}, // Model S. Motoring and regenerative whine.
    {3.0f,.93f,1.11f,.86f,.069f,0u,.09f,ExhaustLayout::SplitBank}, // 300ZX. Rounded, lower-pitched VG30.
    {4.0f,1.07f,.81f,1.39f,.160f,0u,.055f,ExhaustLayout::Flat}, // Cayman GT4. High-register flat-six intake.
    {4.0f,1.13f,1.30f,.98f,.091f,0u,.13f,ExhaustLayout::CrossPlane}, // AMG GT R. Loaded, bass-forward M178.
    {3.0f,1.05f,1.12f,1.10f,.125f}, // Supra A80. 2JZ with prominent turbo air.
    {2.3f,.93f,1.06f,1.08f,.110f}, // Quarry RS inline-four
    {5.7f,1.13f,1.48f,.86f,.055f,0u,.39f,ExhaustLayout::CrossPlane},
    {3.8f,1.01f,1.07f,1.19f,.095f,0u,.09f,ExhaustLayout::Flat},
    {4.0f,1.07f,1.24f,1.25f,.082f,0u,.10f,ExhaustLayout::SplitBank},
    {3.5f,1.01f,1.13f,1.10f,.092f,0u,.08f,ExhaustLayout::SplitBank},
    {5.2f,1.13f,1.29f,1.33f,.068f,0u,.14f,ExhaustLayout::SplitBank},
    {3.0f,.97f,.99f,1.10f,.103f}, // Vesper R inline-six
    {2.0f,.96f,.90f,1.20f,.104f}, // Caldera R turbo inline-four
    {3.2f,1.03f,1.12f,1.06f,.087f}, // Aster GTS turbo inline-six
    {2.0f,.97f,.92f,1.11f,.104f}, // Lumen S4
    {6.2f,1.09f,1.42f,.96f,.074f,0u,.34f,ExhaustLayout::CrossPlane}, // Camaro V8
    {6.2f,1.05f,1.27f,1.09f,.089f,0u,.21f,ExhaustLayout::CrossPlane}, // Solstice GT
    {5.5f,1.12f,1.18f,1.37f,.087f,0u,.16f,ExhaustLayout::SplitBank,.31f,.68f}, // Solstice R
});
static_assert(engineVoicings.size()==builtinFactoryCount);

float neutralExhaustCutoff(const EngineVoicing& engine) {
    const float cylinderVolume=engine.displacementLitres/float(std::max(1u,engine.firingOrder));
    // At idle, the exhaust chamber and muffler dominate its upper response.
    constexpr std::array layoutScale{1.04f,.93f,1.09f,.89f};
    return rf::mix(1810.f,1150.f,ease(.34f,.88f,cylinderVolume))*layoutScale[unsigned(engine.layout)]*
        std::clamp(engine.brightness,.82f,1.17f);
}

EngineLoop recordedNeutral(const jsd::audio::PcmBuffer& source,float baseRpm) {
    const auto& samples=source.samples;
    const auto rate=source.sampleRate;
    const std::size_t step=rate/20u;
    if (!step || samples.size()<8u*step) return {};

    // Choose a continuous take. Prefer a long, even section away from the original edit,
    // and penalize brief transients rather than gating or compressing the recording.
    const auto blocks=samples.size()/step;
    std::vector<float> rms(blocks),crest(blocks);
    for (std::size_t block=0;block<blocks;++block) {
        float peak=0.f;
        double energy=0.;
        for (auto sample:std::span(samples).subspan(block*step,step)) {
            peak=std::max(peak,std::abs(float(sample)));
            energy+=double(sample)*sample;
        }
        rms[block]=float(std::sqrt(energy/double(step)));
        crest[block]=peak/std::max(1.f,rms[block]);
    }
    auto levels=rms;
    auto middle=levels.begin()+blocks/2u;
    std::nth_element(levels.begin(),middle,levels.end());
    const float typical=*middle;
    if (typical<100.f) return {};

    const auto window=std::min<std::size_t>(blocks-2u,100u);
    const auto sampleCost=[&](std::size_t block) {
        const float local=std::abs(std::log(std::max(1.f,rms[block])/typical));
        return local+1.6f*std::max(0.f,local-.35f)+.52f*std::max(0.f,crest[block]-3.4f);
    };
    std::vector<double> total(blocks+1u);
    for (std::size_t block=0;block<blocks;++block) total[block+1u]=total[block]+sampleCost(block);
    std::size_t first=1u;
    double best=std::numeric_limits<double>::infinity();
    for (std::size_t block=1u;block+window<blocks;++block) {
        const double cost=total[block+window]-total[block];
        if (cost<best) {
            first=block;
            best=cost;
        }
    }
    const std::size_t begin=first*step,nominalEnd=(first+window)*step,overlap=rate*3u/50u;

    // Match the head to the tail using the actual waveform for the wrap. A single
    // raised-cosine splice with enclosed endpoints keeps both the level and slope smooth.
    const auto search=std::size_t(rate)/12u;
    const auto lower=nominalEnd-search,upper=std::min(nominalEnd+search,samples.size()-step/2u);
    const auto difference=[&](std::size_t end) {
        double value=0.,power=0.;
        for (std::size_t i=0;i<overlap;i+=4u) {
            const double a=samples[begin+i],b=samples[end-overlap+i];
            value+=(a-b)*(a-b);
            power+=a*a+b*b;
        }
        return value/std::max(1.,power);
    };
    std::size_t end=nominalEnd;
    best=difference(end);
    const std::size_t stride=std::max<std::size_t>(1u,rate/2400u);
    const auto tryEnd=[&](std::size_t candidate) {
        const double cost=difference(candidate);
        if (cost<best) {
            best=cost;
            end=candidate;
        }
    };
    for (std::size_t candidate=lower;candidate<=upper;candidate+=stride) tryEnd(candidate);
    const auto coarse=end;
    for (auto candidate=std::max(lower,coarse-stride);candidate<=std::min(upper,coarse+stride);++candidate)
        tryEnd(candidate);
    EngineLoop result;
    result.baseRpm=baseRpm;
    result.pcm.sampleRate=rate;
    const auto body=std::span(samples).subspan(begin+overlap,end-begin-2u*overlap);
    result.pcm.samples.reserve(body.size()+overlap);
    result.pcm.samples.assign(body.begin(),body.end());
    for (std::size_t i=0;i<overlap;++i) {
        const float t=float(i+1u)/float(overlap+1u);
        const float weight=.5f-.5f*std::cos(rf::pi*t);
        result.pcm.samples.push_back(std::int16_t(std::lround(rf::mix(float(samples[end-overlap+i]),
            float(samples[begin+i]),weight))));
    }
    result.rms=jsd::audio::pcmRms(result.pcm);
    result.trim=rf::clamp(.146f/std::max(.03f,result.rms),.86f,1.7f);
    return result;
}

float waveSample(const EngineWave& wave,double phase) noexcept {
    const float position=float(phase-std::floor(phase))*float(wave.size());
    const auto index=unsigned(position);
    constexpr unsigned mask=engineWaveSize-1u;
    return rf::mix(wave[index&mask],wave[(index+1u)&mask],position-float(index));
}

// A motor has electrical and reduction-gear orders but no combustion or idle.
float motorSound(const EngineWaves& waves,const EngineSynthesis& synth,double cycle,
                 double step,float power,float air) noexcept {
    const auto tone=[&](unsigned order,double phase) {
        const float width=float(step)*float(order);
        return (1.f-ease(.33f,.46f,width))*waveSample(waves.sine,cycle*order+phase);
    };
    const float rotor=.19f*tone(4,.05)+.37f*tone(8,.0)+.105f*tone(16,.13);
    const float gear=(.07f+.05f*synth.specificOutput)*tone(26,.29);
    return (.65f+.35f*power)*rotor+gear+.043f*air;
}

float combustionSound(const EngineWaves& waves,const EngineVoicing& voicing,double cycle,double step,
                      float idle,float drift) noexcept {
    const auto phase=cycle+double(drift)*.021;
    const double firing=phase*voicing.firingOrder;
    const float bandwidth=float(step)*float(voicing.firingOrder);
    const float detail=1.f-ease(.085f,.115f,bandwidth);
    const float fundamental=waveSample(waves.sine,firing+.062);
    const float pressure=rf::mix(.63f*fundamental,waveSample(waves.combustion,firing),detail);
    const auto halfOrder=std::max(1u,voicing.firingOrder/2u);
    const double bank=phase*halfOrder;
    // A cross-plane V8 sends uneven groups down separate headers even though
    // the combined firing intervals are regular at the crank.
    switch (voicing.layout) {
    case ExhaustLayout::CrossPlane:
        return pressure*(1.f+.29f*idle*waveSample(waves.idleCadence,phase))+
            .27f*waveSample(waves.sine,bank+.065)+.13f*waveSample(waves.sine,phase*2.+.27);
    case ExhaustLayout::SplitBank:
        if (voicing.firingOrder==16u)
            return pressure*.64f+.24f*waveSample(waves.sine,bank+.23)+
                .18f*waveSample(waves.sine,phase*4.+.39);
        return pressure+.16f*waveSample(waves.sine,bank+.23);
    case ExhaustLayout::Flat:
        return .92f*pressure+.19f*waveSample(waves.sine,bank+.41);
    case ExhaustLayout::Inline:
        return pressure+.060f*waveSample(waves.sine,bank+.11);
    }
    return pressure;
}

void stabilizeRecording(jsd::audio::PcmBuffer& pcm) {
    const auto size=pcm.samples.size();
    const auto block=std::max(1u,pcm.sampleRate/50u);
    const auto blocks=size/block;
    if (blocks<4u) return;
    std::vector<float> power(blocks), gains(blocks);
    for (std::size_t i=0;i<blocks;++i) {
        const auto first=i*size/blocks,last=(i+1u)*size/blocks;
        double sum=0.;
        for (auto sample:std::span(pcm.samples).subspan(first,last-first))
            sum+=double(sample)*sample;
        power[i]=float(sum/double(last-first));
    }
    double average=0.;
    for (const float value:power) average+=value;
    const float floor=.64f*float(std::sqrt(average/double(blocks)));
    if (floor<1.f) return;
    for (std::size_t i=0;i<blocks;++i) {
        const float local=std::sqrt(.25f*(power[(i+blocks-1u)%blocks]+2.f*power[i]+power[(i+1u)%blocks]));
        gains[i]=rf::clamp(floor/std::max(local,1.f),1.f,3.8f);
    }
    // Wrap the gain envelope with the source loop. A 60 ms energy window
    // leaves real combustion pulses intact while lifting quiet parts of takes.
    for (std::size_t i=0;i<blocks;++i) {
        const auto first=i*size/blocks,last=(i+1u)*size/blocks;
        const auto previous=gains[(i+blocks-1u)%blocks],gain=gains[i];
        const float next=gains[(i+1u)%blocks];
        for (std::size_t sample=first;sample<last;++sample) {
            const float fraction=float(sample-first)/float(last-first);
            const float boost=fraction<.5f?rf::mix(previous,gain,.5f+fraction):
                rf::mix(gain,next,fraction-.5f);
            pcm.samples[sample]=std::int16_t(std::clamp(std::lround(float(pcm.samples[sample])*boost),-32768l,32767l));
        }
    }
}

void tameRecordingClicks(jsd::audio::PcmBuffer& pcm,bool idle) {
    const auto size=pcm.samples.size();
    const auto blocks=size/std::max(1u,pcm.sampleRate/400u);
    if (blocks<8u) return;

    // Separate brief camera/mechanical clicks from the low exhaust orders.
    // Filter in both directions so the body and residual have matching phase.
    std::vector<float> body(size);
    // Mechanical clacks and mic rattle are more exposed in the unloaded recordings.
    const float cutoff=jsd::audio::OnePole::coefficient(idle?1850.f:3000.f,pcm.sampleRate);
    const auto warmup=std::min(size,std::size_t(pcm.sampleRate/1000u+1u));
    jsd::audio::OnePole filter;
    for (auto sample:std::span(pcm.samples).last(warmup)) filter.process(float(sample),cutoff);
    for (std::size_t i=0;i<size;++i) body[i]=filter.process(float(pcm.samples[i]),cutoff);
    filter={};
    for (std::size_t i=warmup;i>0;--i) filter.process(body[i-1u],cutoff);
    for (std::size_t i=size;i>0;--i) body[i-1u]=filter.process(body[i-1u],cutoff);

    std::vector<float> energy(blocks),gains(blocks,1.f);
    for (std::size_t i=0;i<blocks;++i) {
        const auto first=i*size/blocks,last=(i+1u)*size/blocks;
        double sum=0.;
        for (auto n=first;n<last;++n) {
            const float edge=float(pcm.samples[n])-body[n];
            sum+=double(edge)*edge;
        }
        energy[i]=float(std::sqrt(sum/double(last-first)));
    }
    auto sorted=energy;
    const auto middle=sorted.begin()+blocks/2u;
    std::nth_element(sorted.begin(),middle,sorted.end());
    const float typical=*middle;
    const float noiseFloor=std::max(idle?80.f:105.f,(idle?1.28f:1.6f)*typical);
    constexpr std::size_t radius=30u;
    for (std::size_t i=0;i<blocks;++i) {
        if (energy[i]<=noiseFloor) continue;
        std::array<float,2u*radius+1u> neighbors{};
        const auto start=(i+blocks-radius%blocks)%blocks;
        for (std::size_t j=0;j<neighbors.size();++j) neighbors[j]=energy[(start+j)%blocks];
        std::nth_element(neighbors.begin(),neighbors.begin()+radius,neighbors.end());
        const float limit=std::max(noiseFloor,(idle?1.65f:2.45f)*std::min(neighbors[radius],1.28f*typical));
        gains[i]=rf::clamp(limit/energy[i],.14f,1.f);
    }

    for (std::size_t i=0;i<blocks;++i) {
        const float gain=gains[i];
        const float before=std::min(gain,gains[(i+blocks-1u)%blocks]);
        const float after=std::min(gain,gains[(i+1u)%blocks]);
        if (before==1.f && after==1.f) continue;
        const auto first=i*size/blocks,last=(i+1u)*size/blocks;
        for (auto n=first;n<last;++n) {
            const float t=float(n-first)/float(last-first);
            const float trim=t<.5f?rf::mix(before,gain,ease(0.f,.5f,t)):
                rf::mix(gain,after,ease(.5f,1.f,t));
            pcm.samples[n]=std::int16_t(std::clamp(std::lround(rf::mix(body[n],float(pcm.samples[n]),trim)),
                -32768l,32767l));
        }
    }
}

void engineBands(std::span<const EngineLoop> recordings,EngineTone tone,float rpm,float power,
                 std::span<float> weights) noexcept {
    if (power<=0.f) return;
    unsigned below=unsigned(recordings.size()),above=below;
    for (unsigned i=0;i<recordings.size();++i) {
        const auto& layer=recordings[i];
        if (!(unsigned(layer.tone)&unsigned(tone)) || layer.pcm.samples.empty()) continue;
        if (layer.baseRpm<=rpm) below=i;
        else { above=i; break; }
    }
    if (below==recordings.size()) below=above;
    if (above==recordings.size()) above=below;
    if (below==recordings.size()) return;
    if (below==above) { weights[below]+=power; return; }
    const float lo=recordings[below].baseRpm,hi=recordings[above].baseRpm;
    const float crossfade=ease(0.f,std::log(hi/lo),std::log(rpm/lo));
    weights[below]+=power*(1.f-crossfade);
    weights[above]+=power*crossfade;
}

jsd::audio::PcmBuffer roadLoop(unsigned layer) {
    // Generate stationary textures once. Contact speed and load give them motion in the mixer.
    constexpr unsigned rate=32000,frames=rate*3u;
    std::array<jsd::audio::OnePole,4> bands{};
    const std::array cutoff{
        jsd::audio::OnePole::coefficient(105.f,rate),
        jsd::audio::OnePole::coefficient(780.f,rate),
        jsd::audio::OnePole::coefficient(2750.f,rate),
        jsd::audio::OnePole::coefficient(9300.f,rate)
    };
    std::uint32_t random=0xf8377721u+layer*0x38fda743u;
    float grain=0.f;
    std::vector<float> output(frames);
    double power=0.;
    for (auto& sample:output) {
        const float noise=noiseSample(random);
        const float low=bands[0].process(noise,cutoff[0]),mid=bands[1].process(noise,cutoff[1]);
        const float high=bands[2].process(noise,cutoff[2]),air=bands[3].process(noise,cutoff[3]);
        grain*=.965f;
        if ((random&0x7fu)==0u) grain=.45f-.50f*noise;
        switch (layer) {
        case 0: sample=(mid-low)*.86f+(high-mid)*.16f; break;
        case 1: sample=(mid-low)*.35f+(high-low)*(.18f+grain*1.35f); break;
        default: sample=(air-mid)*(.64f+.9f*std::abs(low)); break;
        }
        power+=double(sample)*sample;
    }
    const auto scale=float(.18/std::sqrt(power/double(output.size())));
    jsd::audio::PcmBuffer pcm{rate,std::vector<std::int16_t>(frames)};
    for (std::size_t n=0;n<output.size();++n)
        pcm.samples[n]=std::int16_t(std::lround(32760.f*std::clamp(output[n]*scale,-1.f,1.f)));
    jsd::audio::repairLoopSeam(pcm,.012f);
    return pcm;
}

jsd::audio::PcmBuffer hornSound(bool longBlast) {
    constexpr unsigned rate=24000;
    const unsigned frames=longBlast?10080u:4560u;
    const float duration=float(frames)/rate;
    jsd::audio::PcmBuffer pcm{rate,std::vector<std::int16_t>(frames)};
    for (unsigned i=0;i<frames;++i) {
        const float t=float(i)/rate;
        const float envelope=ease(0.f,.021f,t)*(1.f-ease(duration-.049f,duration,t));
        const float onset=t-.0009f*(1.f-std::exp(-t/.031f));
        const float low=2.f*rf::pi*410.f*onset,high=2.f*rf::pi*497.f*onset+.83f;
        const float tone=.31f*std::sin(low)+.26f*std::sin(high)+.19f*std::sin(2.f*low+.3f)+
            .10f*std::sin(2.f*high)+.09f*std::sin(3.f*low)+.045f*std::sin(4.f*high);
        pcm.samples[i]=std::int16_t(std::lround(32000.f*envelope*tone));
    }
    return pcm;
}

jsd::audio::PcmBuffer playerHornSound(CarClass model) {
    struct Horn { unsigned low, high; float grit; };
    // Authored dual-tone sets in roster order. The even-frequency tones close
    // precisely at the half-second loop boundary, including their harmonics.
    constexpr Horn horns[]{
        {368,448,.78f}, {432,524,.65f}, {342,424,.92f}, {416,510,.62f},
        {386,490,.38f}, {446,548,.44f}, {362,462,.76f}, {404,492,.72f},
        {378,496,.77f}, {484,616,.83f}, {412,508,.38f}, {456,566,.72f},
        {492,582,.61f}, {464,574,.57f}, {396,464,.80f}, {424,512,.83f},
        {472,600,.28f}, {406,518,.76f}, {438,534,.49f}, {374,466,.53f},
        {444,526,.80f}, {432,560,.66f}, {332,412,.87f}, {424,532,.71f},
        {462,576,.50f}, {402,520,.61f}, {448,568,.53f}, {392,506,.72f},
        {458,588,.63f}, {398,506,.56f}, {471,586,.58f},
        {363,462,.72f}, {411,516,.63f}, {367,486,.69f}
    };
    static_assert(std::size(horns)==builtinFactoryCount);
    const auto& horn=horns[factoryCarIndex(vehicleCalibrationFamily(model))];
    constexpr unsigned rate=24000;
    jsd::audio::PcmBuffer pcm{rate,std::vector<std::int16_t>(rate/2u)};
    for (unsigned i=0;i<pcm.samples.size();++i) {
        const float phase=2.f*rf::pi*float(i)/rate;
        const float low=float(horn.low)*phase,high=float(horn.high)*phase+.41f;
        const float reeds=.34f*std::sin(low)+.30f*std::sin(high);
        const float harmonics=.15f*std::sin(2.f*low+.36f)+.10f*std::sin(2.f*high-.25f)+
            .075f*std::sin(3.f*low)+.045f*std::sin(4.f*high);
        const float buzz=1.f+.06f*horn.grit*std::sin(16.f*phase);
        pcm.samples[i]=std::int16_t(std::lround(29000.f*buzz*(reeds+horn.grit*harmonics)));
    }
    return pcm;
}
}

static EngineAudioProfile readEngineProfile(const std::filesystem::path& directory,bool keepAvailableRecordings,
                                           float idleRpm=0.f) {
    const auto source=jsd::readAssetFile(directory/"profile.txt",16u*1024u);
    std::istringstream in(std::string(source.begin(),source.end()));
    in.imbue(std::locale::classic());
    std::string magic;
    unsigned version{};
    if (!(in>>magic>>version) || magic!="APEX_ENGINE_AUDIO" || version!=1u)
        throw std::runtime_error("Missing or invalid engine audio profile");
    EngineAudioProfile profile;
    unsigned conditions{};
    std::string line;
    while (std::getline(in,line)) {
        std::istringstream row(line);
        row.imbue(std::locale::classic());
        std::string mode,filename,tail;
        if (!(row>>mode) || mode.starts_with("#")) continue;
        float anchor{};
        if (!(row>>anchor>>filename) || (row>>tail) || !std::isfinite(anchor) || anchor<300.f || anchor>24000.f)
            throw std::runtime_error("Invalid engine audio recording entry");
        const auto file=std::filesystem::path(filename);
        if (file!=file.filename() || file.has_root_path() || file.extension()!=".wav")
            throw std::runtime_error("Engine audio entries require a local WAV filename");
        if (mode=="lift") {
            if (!profile.lift.pcm.samples.empty()) throw std::runtime_error("Duplicate engine lift recording");
            try {
                profile.lift={jsd::audio::loadMonoPcm(directory/file),anchor};
            } catch (const std::runtime_error& error) {
                if (!keepAvailableRecordings) throw;
                std::clog<<"Apex Relay audio "<<directory.filename()<<'/'<<filename
                         <<" unavailable ("<<error.what()<<")\n";
            }
            continue;
        }
        if (mode!="both" && mode!="coast" && mode!="pull")
            throw std::runtime_error("Unknown engine audio recording type");
        if (profile.layers.size()==engineLayerLimit) throw std::runtime_error("Too many engine audio recordings");
        const auto tone=mode=="both"?EngineTone::Both:mode=="coast"?EngineTone::Coast:EngineTone::Pull;
        const auto duplicate=std::find_if(profile.layers.begin(),profile.layers.end(),[&](const EngineLoop& layer) {
            return anchor==layer.baseRpm && (unsigned(tone)&unsigned(layer.tone));
        });
        if (duplicate!=profile.layers.end()) throw std::runtime_error("Duplicate engine audio reference RPM");
        try {
            auto pcm=jsd::audio::loadMonoPcm(directory/file);
            if (filename=="idle.wav" && tone!=EngineTone::Pull && profile.neutral.pcm.samples.empty())
                profile.neutral=recordedNeutral(pcm,anchor);
            stabilizeRecording(pcm);
            tameRecordingClicks(pcm,tone!=EngineTone::Pull && anchor<idleRpm*1.34f);
            jsd::audio::repairLoopSeam(pcm,.011f);
            profile.layers.push_back({std::move(pcm),anchor,tone});
            conditions|=unsigned(tone);
        } catch (const std::runtime_error& error) {
            if (!keepAvailableRecordings) throw;
            std::clog<<"Apex Relay audio "<<directory.filename()<<'/'<<filename
                     <<" unavailable ("<<error.what()<<")\n";
        }
    }
    if (conditions!=unsigned(EngineTone::Both)) {
        if (!keepAvailableRecordings)
            throw std::runtime_error("Engine audio profile requires recordings for coast and load");
        for (auto& layer:profile.layers) layer.tone=EngineTone::Both;
    }
    // Match neighboring takes within each bank while retaining the idle and driven dynamics.
    for (auto& layer:profile.layers) layer.rms=jsd::audio::pcmRms(layer.pcm);
    for (auto& layer:profile.layers) {
        std::array<float,engineLayerLimit> levels{};
        std::size_t count=0;
        // Keep the bounded set of peer levels sorted as it is collected.
        for (const auto& peer:profile.layers) {
            if (peer.tone!=layer.tone || !(peer.rms>.01f)) continue;
            if (count>=levels.size()) throw std::runtime_error("Too many engine audio recordings");
            std::size_t slot=count++;
            while (slot && levels[slot-1]>peer.rms) {
                levels[slot]=levels[slot-1];
                --slot;
            }
            levels[slot]=peer.rms;
        }
        if (count<2 || layer.rms<=.01f) continue;
        const float median=(levels[(count-1)/2]+levels[count/2])*.5f;
        layer.trim=rf::clamp(std::sqrt(median/layer.rms),.78f,1.24f);
    }
    return profile;
}

EngineAudioProfile loadEngineAudioProfile(const std::filesystem::path& directory) {
    return readEngineProfile(directory,false);
}

EngineAudioProfile loadCarEngineAudioProfile(const std::filesystem::path&,CarClass car) {
    const auto& spec=carSpec(car);
    const auto* stats=spec.stats;
    EngineAudioProfile profile;
    auto& engine=profile.voicing;
    auto& synth=profile.synth;
    synth.active=true;
    synth.electric=spec.electric;
    synth.rotary=stats && stats->layout=="Wankel";
    synth.idle=spec.idle;
    synth.redline=spec.redline;
    if (synth.electric) {
        engine.gain=.80f+.21f*ease(85.f,650.f,spec.powerKw);
        engine.brightness=.88f;
        synth.specificOutput=ease(85.f,650.f,spec.powerKw);
        return profile;
    }
    if (stats) {
        // Four-strokes fire once per cylinder per two crank revolutions.
        // Each rotary rotor delivers one pulse per eccentric shaft revolution.
        engine.firingOrder=unsigned(synth.rotary?2*stats->rotors:stats->cylinders);
        engine.displacementLitres=float(stats->displacementCc)*.001f;
        synth.valveFlow=synth.rotary?1.f:ease(1.5f,4.5f,float(stats->valves)/float(std::max(1,stats->cylinders)));
        synth.turboBar=stats->turboBoostBar;
        synth.twinTurbo=stats->induction=="twin-turbo";
        synth.fourBanks=stats->layout=="W";
        if (stats->layout=="boxer") engine.layout=ExhaustLayout::Flat;
        else if (stats->layout=="V" || stats->layout=="W")
            engine.layout=stats->cylinders==8 && stats->redline<7800.f?
                ExhaustLayout::CrossPlane:ExhaustLayout::SplitBank;
        if (stats->superchargerLevel>0) {
            // The smaller a positive-displacement compressor is relative to the
            // engine, the faster its rotors have to turn to supply the charge.
            const float swept=float(stats->displacementCc)*.5f/std::max(1.f,stats->superchargerCc);
            synth.compressorRatio=std::clamp(.115f*swept*(1.f+stats->superchargerBoostBar),.095f,.46f);
            synth.chargerGain=.78f+.10f*float(stats->superchargerLevel);
        }
    } else {
        // Traffic and older body calibrations have no player sidecar.
        const auto family=vehicleCalibrationFamily(engineCalibration(car));
        const auto& legacy=engineVoicings.at(factoryCarIndex(family));
        engine.firingOrder=unsigned(std::max(1,spec.cylinders));
        engine.displacementLitres=truckSize(car)?4.8f:legacy.displacementLitres;
        engine.layout=truckSize(car)?ExhaustLayout::Inline:legacy.layout;
        synth.valveFlow=.58f;
        synth.turboBar=spec.turbo?.78f:0.f;
    }
    const float litres=std::max(.25f,engine.displacementLitres);
    const float displacement=ease(.9f,6.6f,litres);
    const float torque=ease(90.f,850.f,spec.torque);
    const float cylinderSize=ease(.27f,.85f,litres/float(std::max(1u,engine.firingOrder)));
    synth.specificOutput=ease(30.f,155.f,spec.powerKw/litres);
    if (stats && !stats->exhaustLayout.empty()) {
        synth.pipes=stats->exhaustLayout=="dual"?PipeLayout::Dual:
            stats->exhaustLayout=="h-pipe"?PipeLayout::H:
            stats->exhaustLayout=="x-pipe"?PipeLayout::X:PipeLayout::Single;
        synth.pipeLengthMm=stats->pipeLengthMm;
        synth.pipeDiameterMm=stats->pipeDiameterMm;
        synth.headerSpreadMm=stats->headerSpreadMm;
        synth.muffling=stats->muffling;
        synth.overrun=stats->overrun;
    } else {
        // Old sidecars and traffic have no measured pipework.
        const bool pair=engine.layout!=ExhaustLayout::Inline;
        synth.pipes=engine.layout==ExhaustLayout::CrossPlane?PipeLayout::H:
            pair?PipeLayout::Dual:PipeLayout::Single;
        synth.pipeLengthMm=stats && stats->position!="front"?1570.f:2690.f;
        synth.pipeDiameterMm=42.f+32.f*displacement+7.f*synth.specificOutput;
        synth.headerSpreadMm=engine.layout==ExhaustLayout::Flat?460.f:pair?235.f:125.f;
        synth.muffling=.76f-.38f*synth.specificOutput-.13f*displacement;
        synth.overrun=.06f+.40f*synth.specificOutput;
    }
    engine.gain=.83f+.16f*torque+.09f*synth.specificOutput;
    engine.body=.80f+.46f*displacement+.13f*cylinderSize;
    engine.brightness=.80f+.22f*synth.valveFlow+.20f*synth.specificOutput-.12f*cylinderSize;
    engine.intake=.041f+.032f*synth.valveFlow+.018f*synth.specificOutput;
    engine.idlePulse=.055f+.083f*cylinderSize+(engine.layout==ExhaustLayout::CrossPlane?.12f:0.f);
    engine.shiftCut=.38f+.33f*ease(.06f,.23f,spec.shiftSeconds);
    return profile;
}

VehicleAudio::VehicleAudio(VehicleAudioAssets assets,VehicleAudioMode mode):assets_(std::move(assets)) {
    (void)engineWaves();
    const auto check=[](const jsd::audio::PcmBuffer& pcm) {
        if (!pcm.samples.empty() && (pcm.sampleRate<8000 || pcm.sampleRate>192000))
            throw std::invalid_argument("Invalid PCM sample rate");
    };
    for (const auto& effect:assets_.effects) check(effect);
    for (auto& profile:assets_.engines) {
        if (profile.layers.size()>engineLayerLimit) throw std::invalid_argument("Too many engine audio layers");
        for (auto& layer:profile.layers) {
            check(layer.pcm);
            if (!(layer.baseRpm>0.f) || !std::isfinite(layer.baseRpm))
                throw std::invalid_argument("Invalid engine audio reference RPM");
            if (layer.rms<=0.f) layer.rms=jsd::audio::pcmRms(layer.pcm);
        }
        std::sort(profile.layers.begin(),profile.layers.end(),[](const EngineLoop& a,const EngineLoop& b) {
            return a.baseRpm<b.baseRpm;
        });
        std::array<float,2> previous{};
        for (const auto& layer:profile.layers) {
            for (unsigned i=0;i<previous.size();++i) {
                if (!(unsigned(layer.tone)&(1u<<i))) continue;
                if (!(layer.baseRpm>previous[i]))
                    throw std::invalid_argument("Engine audio RPM points must be unique within each condition");
                previous[i]=layer.baseRpm;
            }
        }
        if (!profile.layers.empty() && (previous[0]==0.f || previous[1]==0.f))
            throw std::invalid_argument("Engine audio requires recordings for coast and load");
        check(profile.lift.pcm);
        if (!profile.lift.pcm.samples.empty() && (!(profile.lift.baseRpm>0.f) || !std::isfinite(profile.lift.baseRpm)))
            throw std::invalid_argument("Invalid lift recording reference RPM");
        check(profile.neutral.pcm);
        if (!profile.neutral.pcm.samples.empty() &&
            (!(profile.neutral.baseRpm>0.f) || !std::isfinite(profile.neutral.baseRpm)))
            throw std::invalid_argument("Invalid neutral recording reference RPM");
    }
    for (unsigned i=0;i<roadEffects.size();++i) {
        auto& pcm=assets_.effects[unsigned(roadEffects[i])];
        if (pcm.samples.empty()) pcm=roadLoop(i);
    }
    if (mode==VehicleAudioMode::Gameplay) {
        for (const auto id:{VehicleEffect::HornShort,VehicleEffect::HornLong}) {
            auto& pcm=assets_.effects[unsigned(id)];
            if (pcm.samples.empty()) pcm=hornSound(id==VehicleEffect::HornLong);
        }
        playerHorns_.resize(carCount);
        for (unsigned index=0;index<factoryCarCount;++index) {
            const auto model=factoryCarAt(index);
            playerHorns_[unsigned(model)]=playerHornSound(model);
        }
    }
    setSampleRate(rate_);
}

void VehicleAudio::setSampleRate(unsigned rate) {
    if (rate<8000 || rate>192000) throw std::invalid_argument("Unsupported audio output rate");
    rate_=rate;
    // Fixed exhaust and intake formants ring as the engine orders sweep
    // through them. Coefficients and topology stay out of the callback.
    const auto bandpass=[rate](float hz,float quality) {
        const float angle=2.f*rf::pi*hz/float(rate);
        const float alpha=std::sin(angle)/(2.f*quality);
        const float inv=1.f/(1.f+alpha);
        return ExhaustResonance{2.f*std::cos(angle)*inv,(alpha-1.f)*inv,alpha*inv};
    };
    for (auto& profile:assets_.engines) {
        auto& synth=profile.synth;
        if (!synth.active || synth.electric) continue;
        const float chamber=profile.voicing.displacementLitres/float(std::max(1u,profile.voicing.firingOrder));
        const float volume=ease(.20f,.90f,chamber);
        const float bore=ease(35.f,90.f,synth.pipeDiameterMm);
        const float open=1.f-synth.muffling;
        const float hotGas=430.f+52.f*synth.specificOutput;
        const float quarter=250.f*hotGas/(synth.pipeLengthMm+.3f*synth.pipeDiameterMm);
        const float rateF=float(rate);
        synth.spreadFrames=rateF*.001f*synth.headerSpreadMm/hotGas;
        synth.scatterFrames=rateF*.00033f;
        // A crossover mixes banks. Separate pipes retain more of their
        // individual timing, especially with a cross-plane crank.
        switch (synth.pipes) {
        case PipeLayout::Single: synth.bankOffset=0.f; synth.bankBias=.14f+.065f*open; break;
        case PipeLayout::Dual:   synth.bankOffset=.83f; synth.bankBias=.32f; break;
        case PipeLayout::H:      synth.bankOffset=.62f; synth.bankBias=.42f; break;
        case PipeLayout::X:      synth.bankOffset=.24f; synth.bankBias=.17f; break;
        }
        // Each firing launches a steep pressure front with a slower tail.
        // Bore and chamber volume lengthen the pulse. Turbines soften the front.
        const float tail=.00125f+.00095f*volume+.00061f*bore+(synth.rotary?.00032f:0.f);
        synth.edge=std::clamp(.17f+.62f*open+.17f*synth.valveFlow-.13f*synth.turboBar+
                             (synth.rotary?.18f:0.f),.13f,1.f);
        synth.decay=std::exp(-1.f/(tail*rateF));
        synth.rise=std::exp(-1.f/((.00039f-.00031f*synth.edge)*rateF));
        synth.dc=jsd::audio::OnePole::coefficient(28.f,rate);
        synth.airScale=std::sqrt(rateF/48000.f);
        // Tuned tailpipe, collector, port and intake resonances stay fixed in
        // Hz. The changing engine orders excite each of them in turn.
        synth.modes[0]=bandpass(quarter,1.34f+open*.93f);
        synth.modes[1]=bandpass(quarter*(synth.pipes==PipeLayout::H?2.45f:3.f),1.25f+open);
        synth.modes[2]=bandpass(315.f+208.f*(1.f-bore)+141.f*synth.valveFlow,1.55f);
        synth.modes[3]=bandpass((synth.rotary?1580.f:1010.f)+340.f*synth.valveFlow-235.f*volume,2.1f);
        // Diffuse low-frequency flow in the silencer. Normalize the filter
        // for broadband noise so the rumble survives sample-rate changes.
        synth.modes[4]=bandpass(48.f+1.42f*quarter+21.f*volume,.81f);
        synth.modes[4].drive=std::sqrt(synth.modes[4].drive);
        // An impact excites a short metallic ring, lower for larger chambers.
        // Match the impulse peak across output rates rather than its DC gain.
        synth.knock=bandpass(synth.rotary?2470.f:rf::mix(2210.f,1380.f,volume),12.f);
        synth.knock.drive=.36f;
    }
    for (auto& voice:voices_) {
        if (voice.pulse.primed) voice.pulse={};
        voice.tract={};
        voice.knock={};
        voice.nitrous.rush=voice.nitrous.spray={};
    }
    bodyCutoff_=jsd::audio::OnePole::coefficient(295.f,rate);
    bassLowCutoff_=jsd::audio::OnePole::coefficient(195.f,rate);
    bassSubCutoff_=jsd::audio::OnePole::coefficient(27.f,rate);
    limiter_.configure(rate);
    inverseRate_=1.f/float(rate);
    // The clips are immutable. Recompute the fixed part of playback speed
    // only on device changes, keeping road resampling in double precision.
    for (unsigned i=0;i<roadEffects.size();++i)
        roadRate_[i]=double(effect(roadEffects[i]).sampleRate)*inverseRate_;
    skidRate_=float(effect(VehicleEffect::Skid).sampleRate)*inverseRate_;
    brakeRate_=float(effect(VehicleEffect::Brake).sampleRate)*inverseRate_;
    scrapeRate_=float(effect(VehicleEffect::Scrape).sampleRate)*inverseRate_;
    smoothGain_=jsd::audio::smoothing(.016f,rate);
    smoothPitch_=jsd::audio::smoothing(.024f,rate);
    smoothLoad_=jsd::audio::smoothing(.044f,rate);
    smoothPower_=jsd::audio::smoothing(.034f,rate);
    // Broad body and fender resonances followed by narrower sheet-metal
    // modes. Unit noise gain keeps the contact energy stable at other rates.
    constexpr std::array hz{108.f,284.f,573.f,963.f,1727.f,3219.f};
    constexpr std::array quality{2.1f,3.8f,5.3f,19.f,86.f,7.f};
    static_assert(hz.size()==quality.size());
    for (unsigned i=0;i<wallModes_.size();++i) {
        const float angle=2.f*rf::pi*hz[i]*inverseRate_;
        const float alpha=std::sin(angle)/(2.f*quality[i]);
        const float inv=1.f/(1.f+alpha);
        wallModes_[i]={2.f*std::cos(angle)*inv,(alpha-1.f)*inv,std::sqrt(alpha*inv)};
    }
    wall_={};
    wallAttack_=jsd::audio::smoothing(.005f,rate);
    wallRelease_=jsd::audio::smoothing(.014f,rate);
    wallImpactDecay_=1.f-jsd::audio::smoothing(.035f,rate);
    wallRidgeDecay_=1.f-jsd::audio::smoothing(.011f,rate);
    wallScratchDecay_=1.f-jsd::audio::smoothing(.0016f,rate);
    wallBend_=2.f*(1.f-std::cos(2.f*rf::pi*hz[4]*inverseRate_));
    airSlow_=jsd::audio::OnePole::coefficient(360.f,rate);
    airFast_=jsd::audio::OnePole::coefficient(3900.f,rate);
    // Broad, noise-normalized intake and nozzle bands keep the gas rush
    // independent of the output rate, without introducing another pitch.
    nitrousRush_=bandpass(345.f,.74f);
    nitrousSpray_=bandpass(2620.f,.83f);
    nitrousRush_.drive=std::sqrt(nitrousRush_.drive);
    nitrousSpray_.drive=std::sqrt(nitrousSpray_.drive);
    nitrousValve_=jsd::audio::smoothing(.005f,rate);
    nitrousLine_=jsd::audio::smoothing(.085f,rate);
    combustionDrift_=jsd::audio::OnePole::coefficient(8.f,rate);
    bandInterval_=std::max(1u,rate/2000u);
    releaseFrames_=unsigned(std::lround(double(rate)*.050));
    startFrames_=std::max(1u,unsigned(std::lround(double(rate)*.006)));
    ambienceCutoff_=jsd::audio::OnePole::coefficient(11200.f,rate);
    constexpr std::array reflections{.019f,.031f,.050f,.074f};
    for (unsigned i=0;i<reflections.size();++i)
        acousticDelays_[i]=unsigned(std::lround(reflections[i]*float(rate)));
    acousticHistory_.resize(std::bit_ceil(acousticDelays_.back()+1u));
    acousticCursor_=acousticHistoryCount_=0u;
    acousticLow_={};
    acousticWet_=0.f;
    acousticPole_=jsd::audio::OnePole::coefficient(3000.f,rate);
    acousticBlend_=jsd::audio::smoothing(.080f,rate);
    tunnel_.configure(rate);
    for (unsigned i=0;i<ambient_.size();++i) ambient_[i].cursor=0.0;
}

void VehicleAudio::updateVehicleAudio(float dt,const VehicleAudioFrame& physics) noexcept {
    if (!(dt>0.f) || !std::isfinite(dt)) return;
    if (physics.generation!=controlGeneration_) {
        controls_={};
        controlGeneration_=physics.generation;
    }
    VehicleAudioSnapshot frame;
    frame.generation=physics.generation;
    frame.running=true;
    frame.cabin=physics.cabin;
    frame.enclosure=unit(physics.enclosure)*(physics.cabin?.40f:1.f);
    frame.rain=unit(physics.rain)*(physics.cabin?.032f:.054f);
    frame.wind=unit(physics.wind)*(physics.cabin?.039f:.088f);
    frame.volume=unit(physics.volume);
    const rf::V3 right=rf::normalized(physics.right);
    const auto count=std::min(frame.cars.size(),physics.vehicles.size());
    if (count && physics.playerHorn && physics.vehicles.front().profile<playerHorns_.size()) {
        frame.playerHornProfile=physics.vehicles.front().profile;
        frame.playerHorn=spatial(*physics.playerHorn-physics.listener,right,35.f,physics.cabin?.40f:.56f);
    }
    std::array<Event,vehicleAudioCars> lifts{};
    unsigned liftCount=0;
    const float pedalMemory=std::exp(-dt/.145f);
    for (std::size_t i=0;i<count;++i) {
        const auto& car=physics.vehicles[i];
        auto& control=controls_[i];
        if (control.identity!=car.identity || control.profile!=car.profile) {
            control={};
            control.identity=car.identity;
            control.profile=car.profile;
        }
        const float throttle=unit(car.throttle);
        const float shift=unit(car.shift);
        control.peakThrottle=std::max(throttle,control.peakThrottle*pedalMemory);
        if (throttle>.56f) control.liftArmed=true;
        const float lift=ease(.19f,.60f,control.peakThrottle-throttle);
        control.liftCooldown=std::max(0.f,control.liftCooldown-dt);
        const auto relative=car.position-physics.listener;
        const float distance=rf::length(relative);
        const float audibleRange=i?1.f-ease(112.f,150.f,distance):1.f;
        const float detail=i?1.f-ease(30.f,55.f,distance):1.f;
        auto& target=frame.cars[i];
        target.profile=car.profile;
        target.identity=car.identity;
        const auto* profile=car.profile<assets_.engines.size()?&assets_.engines[car.profile]:nullptr;
        const auto voicing=profile?profile->voicing:EngineVoicing{};
        const float idleRpm=std::max(400.f,finite(car.idleRpm));
        target.rpm=rf::clamp(finite(car.rpm),0.f,car.electric?31000.f:24000.f);
        if (!car.electric && voicing.firingOrder && car.engineGain>0.f)
            target.rpm=std::max(target.rpm,idleRpm*.72f);
        const float torque=unit(car.load),overrun=unit(-car.load),boost=unit(car.boost);
        const float demand=car.gear==0 && !car.electric?.57f*throttle:.67f*std::sqrt(torque)+.51f*throttle;
        const float cut=ease(.02f,.92f,shift);
        // The drivetrain has already cut shaft torque. Use the pedal to keep
        // the exhaust moving through a brief shift, then restore the torque blend.
        const float flowing=ease(.04f,1.06f,std::max(demand,.92f*throttle)+.12f*boost);
        const float power=rf::mix(ease(.04f,1.06f,demand+.12f*boost),flowing*(1.f-voicing.shiftCut),cut);
        target.power=power;
        const float idle=1.f-ease(idleRpm*1.14f,idleRpm*1.85f,target.rpm);
        const float closedThrottle=1.f-ease(.04f,.25f,throttle);
        const float idlePresence=idle*closedThrottle;
        const float roadSpeedSquared=finite(car.velocity.x*car.velocity.x+car.velocity.z*car.velocity.z);
        const float neutralIdle=!car.electric && car.gear==0 && profile &&
            (voicing.firingOrder || !profile->neutral.pcm.samples.empty())?
            idlePresence*(1.f-ease(.16f,2.25f,roadSpeedSquared)):0.f;
        // Shaft drag is reported as a fraction of peak drive torque, so normal
        // engine braking occupies a small range at the low end of negative load.
        const float engineBraking=car.gear!=0?
            ease(.006f,.13f,overrun)*closedThrottle*(1.f-idle):0.f;
        const bool cabin=physics.cabin && i==0;
        if (i==0 && physics.tunnel>0.f) {
            // Hold some resonance on overrun, but let tyre speed and engine
            // demand bring the long concrete reflections forward under load.
            const float speed=ease(4.f,47.f,std::sqrt(roadSpeedSquared));
            const float drive=.48f+.25f*speed+.27f*std::max(power,.55f*engineBraking);
            frame.tunnelSend=unit(physics.tunnel)*drive*(cabin?.55f:1.f);
        }
        const float offThrottleGain=.38f+.13f*idle+.17f*overrun+.27f*idlePresence+.30f*engineBraking;
        const float drivingGain=rf::mix(offThrottleGain,1.08f,power)*(1.f-.12f*cut);
        const float gain=car.electric?ease(90.f,1000.f,target.rpm)*rf::mix(.14f+.31f*overrun,.66f,power):drivingGain;
        const float blocked=unit(car.occlusion);
        const float transmission=1.f-.54f*blocked;
        // Apply the same mechanical losses to gameplay and offline audition.
        // Never leak induction noise from a disabled car or affect tyre sounds.
        target.damage=unit(car.damage);
        const float engineGain=unit(car.engineGain)*(1.f-.30f*target.damage);
        const float intakeGain=engineGain*(1.f-.47f*target.damage);
        const float amount=audibleRange*engineGain*(i?.51f:1.f)*gain*(cabin?.84f:1.f)*voicing.gain*transmission;
        target.engine=spatial(cabin?rf::V3{}:relative,right,i?20.f:29.f,amount);
        const float exhaustSpeed=ease(idleRpm*1.35f,idleRpm+4300.f,target.rpm);
        const float closedExhaust=1550.f+930.f*exhaustSpeed+2400.f*overrun+650.f*engineBraking;
        const float openExhaust=rf::mix(7550.f,12000.f,exhaustSpeed);
        const float drivingCutoff=rf::mix(closedExhaust,openExhaust,.09f+.91f*power)*voicing.brightness;
        const float exhaustCutoff=neutralIdle>0.f?rf::mix(drivingCutoff,neutralExhaustCutoff(voicing),neutralIdle):
            drivingCutoff;
        const float cutoff=exhaustCutoff*(cabin?(car.electric?.73f:.55f):1.f)*(1.f-.24f*target.damage);
        const float distanceFilter=(i?1.f-ease(21.f,145.f,distance)*.73f:1.f)*(1.f-.66f*blocked);
        target.filter=jsd::audio::OnePole::coefficient(cutoff*distanceFilter,rate_);
        if (profile && !profile->neutral.pcm.samples.empty()) {
            target.neutral=neutralIdle;
            target.neutralFilter=jsd::audio::OnePole::coefficient(
                (cabin?3700.f:10500.f)*distanceFilter*(1.f-.24f*target.damage),rate_);
        }
        target.warmth=car.electric?.015f:rf::mix(.14f,.22f,power)*(cabin?1.24f:1.f)*voicing.body;
        if (!car.electric) {
            const float displacement=rf::clamp(finite(voicing.displacementLitres),0.f,12.f);
            const float revs=ease(idleRpm,5100.f,target.rpm);
            // Exhaust weight builds under load and gives the upper harmonics room near redline.
            const float unloadedBody=.34f+.12f*idlePresence+.16f*engineBraking+.09f*neutralIdle;
            target.bass=displacement*.188f*rf::mix(unloadedBody,1.f,power)*
                (.82f+.18f*ease(idleRpm,idleRpm*2.7f,target.rpm))*(1.f-.27f*revs);
            target.idlePulse=voicing.idlePulse*idlePresence*(1.f-power)*(1.f-shift);
            target.idleBody=1.f-ease(idleRpm*1.33f,idleRpm*2.85f,target.rpm);
        }
        const float radial=rf::dot(car.velocity-physics.listenerVelocity,relative)/std::max(3.f,distance);
        target.doppler=i || !cabin?rf::clamp(343.f/(343.f+rf::clamp(finite(radial),-110.f,110.f)),.76f,1.30f):1.f;
        const auto inductionRelative=cabin?rf::V3{}:relative+car.inductionOffset;
        if (!car.electric && engineGain>0.f && detail>audible) {
            // Keep the spatial gain live after cutoff while the line vents.
            target.injection=car.gear>0 && throttle>0.f?unit(car.injection):0.f;
            target.nitrous=spatial(inductionRelative,right,18.f,detail*audibleRange*intakeGain*
                transmission*(cabin?.77f:1.f)*(i?.51f:1.f));
            target.nitrousFilter=jsd::audio::OnePole::coefficient((cabin?2000.f:7100.f)*distanceFilter,rate_);
        }
        if (!car.electric && voicing.intake>0.f && detail>audible) {
            const float breath=ease(.10f,.92f,throttle)*ease(idleRpm*1.14f,idleRpm*3.25f,target.rpm);
            target.intakeAir=profile && profile->synth.active?rf::mix(.76f,.93f,boost):
                rf::mix(.17f,.80f,boost);
            target.induction=spatial(inductionRelative,right,14.f,detail*audibleRange*intakeGain*
                breath*(.35f+.65f*power)*(1.f-.65f*shift)*voicing.intake*(cabin?1.10f:1.f)*transmission);
        }
        static constexpr EngineSynthesis fallbackSynth{};
        const auto& synth=profile?profile->synth:fallbackSynth;
        const float capacity=rf::clamp(finite(car.superchargerCapacityBar),0.f,3.f);
        target.chargerInstalled=!car.electric && capacity>0.f;
        if (target.chargerInstalled) {
            const float pressure=rf::clamp(finite(car.superchargerPressureBar),0.f,capacity);
            const float charge=pressure/capacity;
            const float previousCharge=unit(control.pressureBar/capacity);
            const float falling=unit((previousCharge-charge)/std::max(.018f,dt*5.2f));
            control.bypass=std::max(control.bypass*pedalMemory,falling*ease(.20f,.85f,previousCharge));
            control.pressureBar=pressure;
            const float chargerGain=detail*audibleRange*intakeGain*transmission;
            const float drive=ease(idleRpm*1.04f,idleRpm+1700.f,target.rpm);
            const float whine=std::sqrt(charge)*ease(.035f,.25f,charge)*(.40f+.60f*drive)*(1.f-.48f*shift);
            // Keep the compressor behind the exhaust while preserving pressure changes and shift vents.
            target.charger=spatial(inductionRelative,right,18.f,chargerGain*(cabin?.18f:.15f)*whine*synth.chargerGain);
            target.bypass=spatial(inductionRelative,right,20.f,chargerGain*(cabin?.085f:.115f)*control.bypass);
            target.chargerHz=rf::clamp(target.rpm*synth.compressorRatio*target.doppler,120.f,float(rate_)*.14f);
        } else if (synth.turboBar>0.f && !car.electric) {
            // Turbine speed follows exhaust energy with inertia. The diverter
            // opens on a pedal lift and between gears while the shaft spins down.
            const float requested=boost*(1.f-cut)*(1.f-.37f*target.damage);
            const float time=requested>control.spool?(synth.twinTurbo?.115f:.155f):.29f;
            smooth(control.spool,requested,1.f-std::exp(-dt/time));
            const float bleed=std::max(0.f,control.spool-requested);
            const float amountAir=detail*audibleRange*intakeGain*transmission*
                (cabin?.64f:1.f)*std::min(1.8f,synth.turboBar);
            target.chargerInstalled=true;
            target.charger=spatial(inductionRelative,right,16.f,amountAir*.032f*control.spool);
            target.bypass=spatial(inductionRelative,right,17.f,amountAir*.24f*bleed);
            const float shaftHz=520.f+(synth.twinTurbo?2580.f:2250.f)*control.spool;
            target.chargerHz=std::min(shaftHz*target.doppler,float(rate_)*.14f);
        } else {
            control.pressureBar=control.bypass=control.spool=0.f;
        }
        if (synth.active && !car.electric)
            target.release=lift*detail*ease(idleRpm*1.6f,idleRpm*3.2f,target.rpm);
        if (!car.electric && detail>audible && profile && control.liftArmed) {
            const auto& release=profile->lift;
            const float burst=lift*detail*engineGain*transmission;
            if (!release.pcm.samples.empty() && burst>.20f && target.rpm>idleRpm*1.75f &&
                control.liftCooldown<=0.f) {
                const float pitch=rf::clamp(target.rpm/release.baseRpm,.78f,1.32f);
                const auto pan=spatial(cabin?rf::V3{}:relative,right,18.f,burst*voicing.liftGain*(cabin?.24f:.40f));
                lifts[liftCount++]={&release.pcm,pan,pitch,physics.generation};
                control.liftCooldown=.39f;
                control.liftArmed=false;
            }
        }
        const float roadDetail=car.ambientTraffic?1.f-ease(46.f,trafficRoadAudioRange,distance):detail;
        if (roadDetail<audible && detail<audible) continue;

        const bool exteriorThroughGlass=car.ambientTraffic && physics.cabin;
        const float glassGain=(exteriorThroughGlass?.64f:1.f)*transmission;
        if (car.ambientTraffic) {
            const float cutoffHz=rf::mix(14500.f,3600.f,ease(8.f,trafficRoadAudioRange,distance));
            target.roadCutoff=jsd::audio::OnePole::coefficient(
                cutoffHz*(exteriorThroughGlass?.38f:1.f)*(1.f-.55f*blocked),rate_);
        }

        float roadSpeed=0.f;
        for (unsigned wheel=0;wheel<car.tires.size();++wheel) {
            const auto& tire=car.tires[wheel];
            const float slip=unit(tire.slip);
            const float rolling=std::max(0.f,finite(tire.rollingSpeed));
            const float waterDepth=finite(tire.waterDepth);
            const float wet=car.ambientTraffic?ease(.00004f,.00034f,waterDepth):ease(.00010f,.0042f,waterDepth);
            const float loose=unit(tire.loose),rough=unit(tire.roughness);
            const float absorption=(1.f-.44f*wet)*(1.f-.65f*loose)*(cabin?.60f:1.f);
            const auto tireRelative=tire.position-physics.listener;
            const auto spatialGain=spatial(tireRelative,right,15.f,audibleRange*detail*glassGain);
            const float absRelease=unit(tire.absRelease);
            target.tires[wheel]={scale(spatialGain,.18f*ease(.15f,.85f,slip)*absorption),
                scale(spatialGain,.115f*unit(tire.brakingForce)*(1.f-.21f*absRelease)*(cabin?.65f:1.f)),
                .83f+.29f*slip+.18f*ease(3.f,36.f,rolling),.89f+.27f*ease(1.f,39.f,rolling)-.07f*absRelease};
            if (car.ambientTraffic) {
                const auto roadGain=spatial(tireRelative,right,17.f,roadDetail*glassGain);
                const float contact=unit(tire.contactLoad)*ease(.55f,26.f,rolling)*.25f;
                const float standingWater=ease(.00020f,.0032f,waterDepth);
                // A thin film remains audible as the street dries. Deeper water adds spray at road speed.
                const float displaced=(.64f*wet+.36f*standingWater)*ease(2.2f,22.f,rolling)*(1.f-.76f*loose);
                add(target.road[0],contact*.32f*(.55f+.60f*rough)*(1.f-.64f*loose)*(1.f-.28f*wet),roadGain);
                add(target.road[1],contact*.48f*loose*(.48f+.52f*rough)*(1.f-.45f*wet),roadGain);
                add(target.road[2],contact*.80f*displaced,roadGain);
            } else {
                const float contact=unit(tire.contactLoad)*ease(.8f,43.f,rolling)*.25f*(cabin?.52f:1.f);
                add(target.road[0],contact*.31f*(.67f+.44f*rough)*(1.f-.55f*loose)*(1.f-.51f*wet),spatialGain);
                add(target.road[1],contact*.41f*loose*(.45f+.55f*rough),spatialGain);
                add(target.road[2],contact*.43f*wet*(.51f+.49f*ease(5.f,34.f,rolling)),spatialGain);
            }
            roadSpeed=std::max(roadSpeed,rolling);
        }
        target.roadPitch=.74f+.74f*ease(1.f,53.f,roadSpeed);
        if (car.ambientTraffic) target.roadPitch*=target.doppler;
        target.scrape=spatial(car.scrapePosition-physics.listener,right,16.f,
            audibleRange*detail*.51f*ease(.55f,18.f,car.scrapeSpeed)*transmission);
    }
    // Frictional work per second scales with normal load and slip speed.
    // Soft compression keeps hard scrapes audible alongside the engine.
    const auto& wall=physics.wall;
    frame.wall.brightness=(1.f-.35f*unit(wall.wetness))*(physics.cabin?.40f:1.f);
    if (wall.slipMps>.65f && wall.load>0.f) {
        const auto relative=wall.point-physics.listener;
        const float speed=std::clamp(finite(wall.slipMps),0.f,140.f);
        const float work=speed*unit(wall.load);
        const float amount=std::sqrt(work/(work+12.f))*ease(.65f,3.f,speed)*
            (1.f-ease(28.f,60.f,rf::length(relative)));
        frame.wall.gain=spatial(relative,right,16.f,amount*(physics.cabin?.82f:1.f));
        frame.wall.slipMps=speed;
        frame.wall.load=unit(wall.load);
        frame.wall.metal=unit(wall.metal);
    }
    mailbox_.publish(frame);
    for (unsigned i=0;i<liftCount;++i) push(lifts[i]);

    for (const auto& hit:physics.impacts) {
        if (!(hit.impulseNs>=150.f)) continue;
        const auto id=hit.impulseNs>=5000.f?VehicleEffect::Heavy:hit.impulseNs>=1500.f?VehicleEffect::Medium:VehicleEffect::Light;
        const float gain=rf::mix(.1f,1.f,std::sqrt(rf::clamp((hit.impulseNs-150.f)/7350.f)));
        const auto relative=hit.position-physics.listener;
        const auto pan=spatial(relative,right,22.f,gain*(1.f-ease(30.f,55.f,rf::length(relative))));
        if (level(pan)<.003f) continue;
        const float pitch=1.f+.05f*noiseSample(impactNoise_);
        push({&effect(id),pan,pitch,physics.generation,hit.wallMetal});
    }
    for (const auto& hit:physics.roadside) {
        if (!(hit.energy>0.f) || !std::isfinite(hit.energy)) continue;
        const auto kind=unsigned(hit.kind);
        if (kind>=assets_.roadside.size()) continue;
        const auto relative=hit.position-physics.listener;
        const float distance=rf::length(relative);
        const float weight=std::sqrt(unit(hit.energy/5200.f));
        const float gain=rf::mix(.13f,.64f,weight)*(hit.broke?1.f:.74f)*(physics.cabin?.64f:1.f);
        const auto pan=spatial(relative,right,18.f,gain*(1.f-ease(26.f,69.f,distance)));
        if (level(pan)<.003f) continue;
        const float radial=rf::dot(hit.velocity-physics.listenerVelocity,relative)/std::max(1.f,distance);
        const float approach=std::clamp(343.f/(343.f+std::clamp(radial,-48.f,48.f)),.89f,1.12f);
        const float pitch=approach*(.98f+.045f*noiseSample(impactNoise_));
        push({&assets_.roadside[kind][hit.broke?0u:1u],pan,pitch,physics.generation});
    }
    for (const auto& horn:physics.horns) {
        const auto relative=horn.position-physics.listener;
        const float distance=rf::length(relative);
        const float cabin=physics.cabin?.57f:1.f;
        const float gain=(horn.impact?.28f:.23f)*(1.f-ease(40.f,88.f,distance))*cabin;
        if (gain<audible) continue;
        const float variety=float((horn.driverId*49277u)%97u)/96.f;
        const auto pan=spatial(relative,right,23.f,gain);
        push({&effect(horn.impact?VehicleEffect::HornLong:VehicleEffect::HornShort),
            pan,.91f+.19f*variety,physics.generation});
    }
}

void VehicleAudio::silence(std::uint32_t generation,float volume) noexcept {
    VehicleAudioSnapshot frame;
    frame.generation=generation;
    frame.volume=rf::clamp(volume);
    mailbox_.publish(frame);
}

void VehicleAudio::cue(bool start,std::uint32_t generation) noexcept {
    push({&effect(start?VehicleEffect::Start:VehicleEffect::Countdown),{.30f,.30f},1.f,generation});
}

void VehicleAudio::push(Event event) noexcept {
    const auto write=eventWrite_.load(std::memory_order_relaxed);
    if (write-eventRead_.load(std::memory_order_acquire)>=eventCapacity) return;
    events_[write%eventCapacity]=event;
    eventWrite_.store(write+1,std::memory_order_release);
}

bool VehicleAudio::pop(Event& event) noexcept {
    const auto read=eventRead_.load(std::memory_order_relaxed);
    if (read==eventWrite_.load(std::memory_order_acquire)) return false;
    event=events_[read%eventCapacity];
    eventRead_.store(read+1,std::memory_order_release);
    return true;
}

void VehicleAudio::play(Event event) noexcept {
    if (event.wallMetal>=0.f && level(event.gain)>level(wall_.strike)) {
        wall_.strike=event.gain;
        wall_.struckMetal=unit(event.wallMetal);
    }
    if (!event.pcm || event.pcm->samples.empty()) return;
    const auto& pcm=*event.pcm;
    for (auto& voice:hits_) if (!voice.pcm || voice.voice.finished(*voice.pcm)) {
        voice={{},&pcm,event.gain,double(pcm.sampleRate)*inverseRate_*event.pitch,0,event.generation};
        return;
    }
}

void VehicleAudio::resetVoice(VehicleVoice& voice,const VehicleMixState& target,unsigned index) noexcept {
    const auto tail=voice.last;
    voice={};
    voice.profile=target.profile;
    voice.identity=target.identity;
    voice.tail=tail;
    voice.tailFrames=startFrames_;
    voice.cycles=double(index)*2.381;
    voice.noise=0x9c5e3b4du+index*0x38fda743u;
    voice.nitrous.noise=0xdb4f0b91u+index*0x7537bc2au;
    if (target.profile<assets_.engines.size()) {
        const auto& profile=assets_.engines[target.profile];
        const auto& samples=profile.layers;
        for (unsigned i=0;i<samples.size();++i)
            voice.engine[i].framesPerCycle=120.*double(samples[i].pcm.sampleRate)/samples[i].baseRpm;
        voice.neutralPlayback.reset(profile.neutral.pcm,float((index*41u)%89u)/89.f);
    }
    for (unsigned i=0;i<voice.tires.size();++i) {
        const float phase=float((index*23+i*17)%71)/71.f;
        voice.tires[i].skid.reset(effect(VehicleEffect::Skid),phase);
        voice.tires[i].brake.reset(effect(VehicleEffect::Brake),phase);
    }
    for (unsigned i=0;i<roadEffects.size();++i)
        voice.road[i].playback.reset(effect(roadEffects[i]),float((index*29+i*19)%89)/89.f);
}

void VehicleAudio::updateEngineBands(VehicleVoice& voice,std::span<const EngineLoop> samples) const noexcept {
    std::array<float,engineLayerLimit> weights{};
    const float rpm=std::max(1.f,voice.rpm);
    engineBands(samples,EngineTone::Coast,rpm,1.f-voice.power,weights);
    engineBands(samples,EngineTone::Pull,rpm,voice.power,weights);
    float expectedPower=0.f,largest=0.f;
    voice.bandCount=0;
    for (unsigned i=0;i<samples.size();++i) {
        const auto& sample=samples[i];
        auto& band=voice.engine[i];
        const float level=sample.rms*sample.trim;
        expectedPower+=weights[i]*level*level;
        largest=std::max(largest,weights[i]);
        band.target=std::sqrt(weights[i])*sample.trim;
        if (band.target+band.gain<=audible || sample.pcm.samples.empty()) {
            band.gain=0.f;
            continue;
        }
        // All recordings advance with this car even while their contribution is muted.
        band.playback.seekLoop(sample.pcm,voice.cycles*band.framesPerCycle);
        voice.audibleBands[voice.bandCount++]=i;
    }
    // Correct overlapping takes gently in either direction. A single take
    // keeps its dynamics; the overlapping takes can add or cancel harmonics.
    voice.blendTarget=1.f;
    if (largest<.985f && expectedPower>.000001f && voice.blendPower>.000001f) {
        const float corrected=std::clamp(voice.blendPower,expectedPower*.78f,expectedPower*1.08f);
        voice.blendTarget=std::clamp(std::sqrt(corrected/voice.blendPower),.70f,1.24f);
    }
    voice.bandFrames=bandInterval_;
}

float VehicleAudio::exhaustSound(VehicleVoice& voice,const EngineAudioProfile& profile,
                                 double step,float air) const noexcept {
    const auto& spec=profile.synth;
    const auto& engine=profile.voicing;
    auto& p=voice.pulse;
    const float power=voice.power;
    const float speed=ease(spec.idle,spec.redline,voice.rpm);
    const double turns=voice.cycles*engine.firingOrder;
    const double event=std::floor(turns);
    const float phase=float(turns-event);
    float impact=0.f;
    if (!p.primed || phase<p.previous) {
        // Advance the same noise sequence even when damaged. A repair can
        // restore a firing without changing the engine clock or other voices.
        const float scatter=noiseSample(voice.noise);
        const float timing=noiseSample(voice.noise);
        const float residual=noiseSample(voice.noise);
        const unsigned firing=unsigned(event);
        const bool cross=engine.layout==ExhaustLayout::CrossPlane;
        const bool flat=engine.layout==ExhaustLayout::Flat;
        // L R L L R L R R. Bank gaps on the V8 alternate 90/180/270 degrees.
        const bool right=cross?((0xd2u>>(firing&7u))&1u)!=0:(firing&1u)!=0;
        const float bank=right?1.f:-1.f;
        const float runner=float((firing*5u+3u)%7u)/6.f;
        const float unequal=flat?.95f:spec.bankOffset;
        const float path=(1.f-unequal)*runner+unequal*float(right);
        const float idle=voice.idleBody;
        p.flutter+=.24f*(timing-p.flutter);
        const float wander=(1.f+timing)*(.42f+idle*1.16f+.28f*power);
        const float remainder=p.primed?phase/std::max(.000001f,float(step)*engine.firingOrder):0.f;
        const float arrival=1.f-std::min(1.f,remainder)+spec.spreadFrames*path+
                            spec.scatterFrames*wander;
        float energy=(1.f+bank*spec.bankBias)*(.82f+.36f*runner);
        energy*=1.f+scatter*(.14f+idle*.17f+.065f*power)+.15f*p.flutter;
        energy*=1.f+voice.idlePulse*waveSample(engineWaves().idleCadence,voice.cycles);
        if (spec.fourBanks) energy*=(firing&2u)?1.18f:.82f;
        if (voice.damage>0.f) {
            const bool weak=firing==0u || (spec.rotary && firing==engine.firingOrder/2u);
            const float chance=ease(.10f,.95f,voice.damage)*(weak?.84f:.18f+.15f*power);
            const float leak=voice.damage*(weak?.74f:.09f)*(.88f+.12f*scatter);
            const float loss=.5f+.5f*scatter<chance?
                std::max(leak,.98f*ease(.08f,.65f,voice.damage)):leak;
            energy*=1.f-loss;
            impact=voice.damage*(.14f+.26f*power)*(weak?1.f:.46f*loss);
        }
        // A rotary port stays open longer, with a second pressure shoulder.
        if (spec.rotary) p.emit(arrival+3.1f*spec.scatterFrames,.33f*energy);
        p.emit(arrival,energy);
        // Intermittent afterfire on throttle lift. Gate it by energy in the
        // exhaust and slow the burst rate as cylinder count and RPM rise.
        const float pop=voice.release*spec.overrun;
        if (.5f+.5f*residual<pop*14.f/std::max(40.f,voice.rpm*engine.firingOrder/120.f)) {
            p.emit(arrival+spec.scatterFrames*3.4f,1.15f+1.55f*pop);
            p.overrun=pop;
        }
        p.primed=true;
    }
    p.previous=phase;
    const float fire=p.arrivals[p.cursor];
    p.arrivals[p.cursor]=0.f;
    p.cursor=(p.cursor+1u)&1023u;
    p.slow=p.slow*spec.decay+fire;
    p.fast=p.fast*spec.rise+fire;
    p.overrun=p.overrun>1e-6f?p.overrun*spec.decay:0.f;
    const float pressure=p.slow-p.fast;
    smooth(p.dc,pressure,spec.dc);
    const float ac=pressure-p.dc;
    const float open=1.f-spec.muffling;
    // Gate turbulent flow with individual port openings. The broad noisy
    // component grows with the throttle, avoiding a continuous whistle.
    const float rush=air*spec.airScale*(.28f+.24f*pressure+.5f*p.overrun);
    const float gas=ac+rush*(.32f+.68f*power);
    const float bass=voice.tract[0].process(gas,spec.modes[0]);
    const float collector=voice.tract[1].process(gas,spec.modes[1]);
    const float throat=voice.tract[2].process(gas+.42f*rush,spec.modes[2]);
    const float ports=voice.tract[3].process(ac+1.7f*rush,spec.modes[3]);
    const float flow=voice.tract[4].process(voice.airSlow,spec.modes[4]);
    const float load=.66f+.34f*power;
    float output=(.43f+.17f*open)*ac+(.72f+.25f*open)*bass+.52f*collector;
    output+=spec.edge*((.12f+.21f*power)*throat+(.055f+.17f*power*speed)*ports);
    output+=rush*(.07f+.12f*power*spec.edge);
    const float rumble=spec.pipes==PipeLayout::Single?.225f:.126f;
    output+=flow*(.12f+.88f*power)*rumble*(.78f+.52f*pressure);
    output*=load*(.84f+.23f*open)*(spec.rotary?.84f:1.f);
    if (voice.damage>0.f) {
        // Missing pulses can increase AC energy in the resonators. Reduce
        // gas pressure with compression loss while leaving the knock audible.
        output=output*(1.f-.35f*voice.damage)+voice.knock.process(impact,spec.knock);
    }
    return output;
}

void VehicleAudio::mixVehicle(VehicleVoice& voice,const VehicleMixState& target,std::span<float> stereo) noexcept {
    const auto* profile=voice.profile<assets_.engines.size()?&assets_.engines[voice.profile]:nullptr;
    const auto samples=profile?std::span<const EngineLoop>(profile->layers):std::span<const EngineLoop>{};
    const auto* neutral=profile && !profile->neutral.pcm.samples.empty()?&profile->neutral:nullptr;
    const bool w16=profile && profile->w16 && samples.empty();
    const bool combustion=profile && profile->voicing.firingOrder;
    const bool synthetic=profile && profile->synth.active;
    const bool layered=profile && samples.size()>=8 && !profile->lift.pcm.samples.empty();
    const auto& waves=engineWaves();
    const auto& skid=effect(VehicleEffect::Skid);
    const auto& brake=effect(VehicleEffect::Brake);
    const auto& scrape=effect(VehicleEffect::Scrape);

    const bool engineActive=(synthetic || w16 || combustion || neutral || !samples.empty()) &&
        level(target.engine)+level(voice.engineGain)>audible;
    const bool chargerActive=target.chargerInstalled &&
        level(target.charger)+level(target.bypass)+level(voice.chargerGain)+level(voice.bypassGain)>audible;
    if (!chargerActive) voice.chargerGain=voice.bypassGain={};
    auto& jet=voice.nitrous;
    const bool injecting=engineActive && target.injection+jet.valve+jet.pressure>audible;
    if (!injecting && jet.pressure>0.f) {
        const auto seed=jet.noise;
        jet={};
        jet.noise=seed;
    }
    const bool live=target.profile==voice.profile;
    const float rpmTarget=live?target.rpm:voice.rpm;
    const float powerTarget=live?target.power:voice.power;
    const float damageTarget=live?target.damage:voice.damage;
    const float filterTarget=live?target.filter:voice.alpha;
    const float warmthTarget=live?target.warmth:voice.warmth;
    const float bassTarget=live?target.bass:voice.bass;
    const float idlePulseTarget=live?target.idlePulse:0.f;
    const float idleBodyTarget=live?target.idleBody:voice.idleBody;
    const float neutralTarget=live?target.neutral:voice.neutral;
    const float neutralFilterTarget=live?target.neutralFilter:voice.neutralAlpha;
    const bool bassActive=engineActive && bassTarget>0.f;
    const bool pulseActive=engineActive && idlePulseTarget+voice.idlePulse>audible;
    const float dopplerTarget=live?target.doppler:voice.doppler;
    if (!engineActive) {
        voice.cycles+=double(target.rpm)*target.doppler*inverseRate_/120.*double(stereo.size()/2);
        voice.rpm=0.f;
        voice.power=target.power;
        voice.bandFrames=voice.bandCount=0;
        for (auto& band:voice.engine) band.gain=0.f;
        voice.engineGain={};
        voice.filter={};
        if (voice.pulse.primed) voice.pulse={};
        voice.tract={};
        voice.knock={};
        voice.damage=0.f;
        voice.release=0.f;
        voice.bassLow=voice.bassSub={};
        voice.bass=0.f;
        voice.idlePulse=0.f;
        voice.idleBody=0.f;
        voice.neutral=0.f;
        voice.neutralTone={};
        voice.blendGain=voice.blendTarget=1.f;
        voice.blendPower=0.f;
    }

    struct ActiveRoad { unsigned layer; const jsd::audio::PcmBuffer* clip; double step; };
    std::array<ActiveRoad,roadLayerCount> activeRoad{};
    unsigned roadCount=0;
    for (unsigned i=0;i<roadEffects.size();++i) {
        if (level(target.road[i])+level(voice.road[i].gain)>audible)
            activeRoad[roadCount++]={i,&effect(roadEffects[i]),roadRate_[i]};
        else voice.road[i].gain={};
    }
    const bool roadFiltered=target.roadCutoff<1.f || voice.roadCutoff<1.f;
    const bool intakeActive=engineActive && profile->voicing.firingOrder &&
        level(target.induction)+level(voice.intakeGain)>audible;
    if (!intakeActive) voice.intakeGain={};
    struct ActiveTire { unsigned index; bool skid,brake; };
    std::array<ActiveTire,vehicleAudioWheels> tires{};
    unsigned tireCount=0;
    for (unsigned i=0;i<voice.tires.size();++i) {
        auto& wheel=voice.tires[i];
        const auto& aim=target.tires[i];
        const bool skidding=!skid.samples.empty() && level(aim.skid)+level(wheel.skidGain)>audible;
        const bool braking=!brake.samples.empty() && level(aim.brake)+level(wheel.brakeGain)>audible;
        if (!skidding) wheel.skidGain={};
        if (!braking) wheel.brakeGain={};
        if (skidding || braking) tires[tireCount++]={i,skidding,braking};
    }

    const bool scraping=level(target.scrape)>audible;
    if (scraping) voice.scrapeRelease=0;
    else if (!voice.scrapeRelease && level(voice.scrapeGain)>0.f) {
        voice.scrapeRelease=releaseFrames_;
        voice.scrapeStep=scale(voice.scrapeGain,1.f/float(releaseFrames_));
    }
    const bool scrapeActive=!scrape.samples.empty() && (scraping || voice.scrapeRelease);
    if (!engineActive && !chargerActive && !tireCount && !roadCount && !scrapeActive && !intakeActive && !voice.tailFrames) {
        voice.last={};
        return;
    }
    if (engineActive && voice.rpm<1.f) {
        voice.rpm=target.rpm;
        voice.power=target.power;
        voice.alpha=target.filter;
        voice.warmth=target.warmth;
        voice.bass=bassTarget;
        voice.idleBody=idleBodyTarget;
        voice.neutral=neutralTarget;
        voice.neutralAlpha=neutralFilterTarget;
        voice.doppler=target.doppler;
    }

    for (std::size_t i=0;i+1<stereo.size();i+=2) {
        StereoGain output{};
        if (neutral) {
            smooth(voice.neutral,neutralTarget,smoothLoad_);
            if (std::abs(voice.neutral-neutralTarget)<2.f*audible) voice.neutral=neutralTarget;
        }
        const bool runningEngine=engineActive && voice.neutral<1.f;
        if (((synthetic || w16 || combustion) && runningEngine) || chargerActive || intakeActive) {
            const float noise=noiseSample(voice.noise);
            smooth(voice.airSlow,noise,airSlow_);
            smooth(voice.airFast,noise,airFast_);
            smooth(voice.combustionDrift,noise,combustionDrift_);
        }
        if (engineActive) {
            smooth(voice.rpm,rpmTarget,smoothPitch_);
            smooth(voice.power,powerTarget,smoothLoad_);
            smooth(voice.alpha,filterTarget,smoothPitch_);
            smooth(voice.warmth,warmthTarget,smoothPitch_);
            smooth(voice.doppler,dopplerTarget,smoothPitch_);
            smooth(voice.idleBody,idleBodyTarget,smoothLoad_);
            smooth(voice.engineGain,target.engine,smoothGain_);
            const double cycleStep=double(voice.rpm)*voice.doppler*inverseRate_/120.;
            float sample=0.f;
            if (runningEngine && synthetic) {
                const float air=voice.airFast-voice.airSlow;
                smooth(voice.damage,damageTarget,smoothLoad_);
                if (damageTarget==0.f && voice.damage>0.f && voice.damage<audible) {
                    voice.damage=0.f;
                    voice.knock={};
                }
                if (profile->synth.electric) {
                    sample=motorSound(waves,profile->synth,voice.cycles,cycleStep,voice.power,air);
                    if (voice.damage>0.f) {
                        // A rough bearing adds shaft-order sidebands and scuffing
                        // under load. A stopped motor remains silent.
                        const float rub=.5f+.5f*waveSample(waves.sine,voice.cycles*2.);
                        sample+=voice.damage*rub*((.17f+.13f*voice.power)*air-.48f*sample);
                    }
                } else {
                    smooth(voice.idlePulse,idlePulseTarget,smoothLoad_);
                    smooth(voice.release,target.release,smoothGain_);
                    sample=exhaustSound(voice,*profile,cycleStep,air);
                }
            } else if (runningEngine && w16) {
                const double phase=voice.cycles+double(voice.combustionDrift)*.038;
                const float speed=ease(950.f,6800.f,voice.rpm);
                const float exhaust=waveSample(waves.exhaust,phase);
                const float air=(voice.airFast-voice.airSlow)*rf::mix(.105f,.36f,voice.power)*(.46f+.54f*speed);
                const float headroom=1.f-ease(.33f,.46f,float(cycleStep)*96.f);
                sample=waveSample(waves.body,phase)*rf::mix(1.05f,.68f,speed)+
                    exhaust*(.44f+.57f*voice.power+.18f*speed)+air*(1.f+.42f*exhaust)+
                    waveSample(waves.edge,phase)*headroom*speed*(.27f+.73f*voice.power);
            } else if (runningEngine) {
                if (voice.bandFrames==0) updateEngineBands(voice,samples);
                --voice.bandFrames;
                for (unsigned j=0;j<voice.bandCount;++j) {
                    const auto layer=voice.audibleBands[j];
                    auto& band=voice.engine[layer];
                    smooth(band.gain,band.target,smoothGain_);
                    sample+=band.gain*band.playback.nextLoopFiltered(samples[layer].pcm,band.framesPerCycle*cycleStep);
                }
                smooth(voice.blendPower,sample*sample,smoothPower_);
                smooth(voice.blendGain,voice.blendTarget,smoothLoad_);
                sample*=voice.blendGain;
                if (pulseActive) {
                    smooth(voice.idlePulse,idlePulseTarget,smoothLoad_);
                    sample*=1.f+voice.idlePulse*waveSample(waves.idleCadence,voice.cycles);
                }
                // Complete multi-load banks already carry the engine order.
                // Sparse or missing legacy recordings need gap support.
                if (combustion && !layered) {
                    const float support=samples.empty()?rf::mix(.24f,.46f,voice.power):
                        .046f*voice.idleBody+.128f*(1.f-ease(.00115f,.0081f,voice.blendPower));
                    sample+=support*combustionSound(waves,profile->voicing,voice.cycles,cycleStep,
                        voice.idleBody,voice.combustionDrift);
                }
            } else voice.bandFrames=0;
            voice.cycles+=cycleStep;
            if ((synthetic || w16) && voice.cycles>=1.) voice.cycles-=std::floor(voice.cycles);
            float exhaust=runningEngine?voice.filter.process(sample,voice.alpha,bodyCutoff_,voice.warmth):0.f;
            if (runningEngine && bassActive) {
                smooth(voice.bass,bassTarget,smoothLoad_);
                const float lows=voice.bassLow.process(exhaust,bassLowCutoff_);
                const float sub=voice.bassSub.process(lows,bassSubCutoff_);
                // Keep some peak headroom before the shared limiter mixes in traffic and effects.
                exhaust=(exhaust+voice.bass*(lows-sub))*(1.f-.14f*voice.bass);
            }
            if (neutral && voice.neutral>0.f) {
                smooth(voice.neutralAlpha,neutralFilterTarget,smoothPitch_);
                const double pitch=std::clamp(double(voice.rpm)/neutral->baseRpm,.78,1.30)*voice.doppler;
                const float playback=voice.neutralPlayback.nextLoopFiltered(neutral->pcm,
                    pitch*double(neutral->pcm.sampleRate)*inverseRate_);
                const float recorded=voice.neutralTone.process(playback,voice.neutralAlpha)*neutral->trim;
                exhaust=rf::mix(exhaust,recorded,voice.neutral);
            }
            if (injecting) {
                smooth(jet.valve,target.injection,nitrousValve_);
                smooth(jet.pressure,jet.valve,nitrousLine_);
                // Reinforce the actual car's exhaust pulses under extra load.
                const float body=jet.body.process(exhaust,bodyCutoff_);
                exhaust+=jet.valve*(.08f*exhaust+.16f*body);
            }
            // Round strong individual exhaust peaks before they can duck the whole mix.
            constexpr float knee=.86f,headroom=.30f;
            const float excess=std::abs(exhaust)-knee;
            if (excess>0.f) exhaust=std::copysign(knee+headroom*excess/(headroom+excess),exhaust);
            add(output,exhaust,voice.engineGain);
        }
        if (chargerActive) {
            smooth(voice.chargerGain,target.charger,smoothPitch_);
            smooth(voice.bypassGain,target.bypass,smoothGain_);
            smooth(voice.chargerHz,target.chargerHz,smoothPitch_);
            voice.chargerPhase+=voice.chargerHz*inverseRate_;
            if (voice.chargerPhase>=1.f) voice.chargerPhase-=1.f;
            const float air=voice.airFast-voice.airSlow;
            const float phase=voice.chargerPhase+.014f*voice.combustionDrift;
            const float whine=.62f*waveSample(waves.sine,phase)+
                .135f*waveSample(waves.sine,2.f*phase+.17f)+.034f*waveSample(waves.sine,3.f*phase+.34f);
            const float blower=synthetic?.36f*whine+.68f*air:
                layered?.32f*whine+.24f*air:whine+.30f*air;
            add(output,blower,voice.chargerGain);
            add(output,air,voice.bypassGain);
        }
        if (injecting) {
            // Fast valve vs. slower line pressure gives a bright attack, a
            // deeper sustained rush and a short vent without retriggering.
            const float opening=std::max(0.f,jet.valve-jet.pressure);
            const float vent=std::max(0.f,jet.pressure-jet.valve);
            const float noise=noiseSample(jet.noise);
            const float rush=jet.rush.process(noise,nitrousRush_)*(.105f*jet.valve+.082f*vent);
            const float spray=jet.spray.process(noise,nitrousSpray_)*
                (.065f*jet.valve+.155f*opening+.105f*vent);
            smooth(jet.gain,target.nitrous,nitrousValve_);
            add(output,jet.tone.process(rush+spray,target.nitrousFilter),jet.gain);
        }
        for (unsigned j=0;j<tireCount;++j) {
            const auto active=tires[j];
            auto& wheel=voice.tires[active.index];
            const auto& aim=target.tires[active.index];
            if (active.skid) {
                smooth(wheel.pitch,aim.pitch,smoothPitch_);
                smooth(wheel.skidGain,aim.skid,smoothGain_);
                add(output,wheel.skid.next(skid,double(skidRate_)*wheel.pitch,true),wheel.skidGain);
            }
            if (active.brake) {
                smooth(wheel.brakePitch,aim.brakePitch,smoothPitch_);
                smooth(wheel.brakeGain,aim.brake,smoothGain_);
                add(output,wheel.brake.next(brake,double(brakeRate_)*wheel.brakePitch,true),wheel.brakeGain);
            }
        }
        if (roadCount) {
            smooth(voice.roadPitch,target.roadPitch,smoothPitch_);
            StereoGain filteredRoad{};
            auto& roadOutput=roadFiltered?filteredRoad:output;
            for (unsigned j=0;j<roadCount;++j) {
                const auto& [layer,clip,step]=activeRoad[j];
                auto& road=voice.road[layer];
                smooth(road.gain,target.road[layer],smoothLoad_);
                add(roadOutput,road.playback.next(*clip,step*voice.roadPitch,true),road.gain);
            }
            if (roadFiltered) {
                smooth(voice.roadCutoff,target.roadCutoff,smoothPitch_);
                output.left+=voice.roadTone[0].process(filteredRoad.left,voice.roadCutoff);
                output.right+=voice.roadTone[1].process(filteredRoad.right,voice.roadCutoff);
            }
        }
        if (intakeActive) {
            smooth(voice.intakeGain,target.induction,smoothLoad_);
            smooth(voice.intakeAir,target.intakeAir,smoothLoad_);
            const double phase=voice.cycles*profile->voicing.firingOrder+.015*voice.combustionDrift;
            const float width=voice.rpm*voice.doppler*inverseRate_*float(profile->voicing.firingOrder)/120.f;
            const float pulses=.71f*(1.f-ease(.32f,.45f,width))*waveSample(waves.sine,phase)+
                .29f*(1.f-ease(.32f,.45f,2.f*width))*waveSample(waves.sine,2.*phase+.18);
            const float air=(voice.airFast-voice.airSlow)*1.45f;
            add(output,rf::mix(pulses,air,voice.intakeAir),voice.intakeGain);
        }
        if (scraping && scrapeActive) {
            smooth(voice.scrapeGain,target.scrape,smoothGain_);
            add(output,voice.scrape.next(scrape,scrapeRate_,true),voice.scrapeGain);
        } else if (scrapeActive && voice.scrapeRelease) {
            add(output,voice.scrape.next(scrape,scrapeRate_,true),voice.scrapeGain);
            voice.scrapeGain.left-=voice.scrapeStep.left;
            voice.scrapeGain.right-=voice.scrapeStep.right;
            if (--voice.scrapeRelease==0) voice.scrapeGain={};
        }
        if (voice.tailFrames) {
            const float old=float(voice.tailFrames--)/float(startFrames_);
            output.left=rf::mix(output.left,voice.tail.left,old);
            output.right=rf::mix(output.right,voice.tail.right,old);
        }
        voice.last=output;
        stereo[i]+=output.left;
        stereo[i+1]+=output.right;
    }
}

void VehicleAudio::mixHits(std::span<float> stereo) noexcept {
    for (auto& hit:hits_) {
        if (!hit.pcm) continue;
        const bool keep=targets_.running && hit.generation==targets_.generation;
        const float fadeOutScale=1.f/(float(hit.step)*float(startFrames_));
        for (std::size_t i=0;i+1<stereo.size() && !hit.voice.finished(*hit.pcm);i+=2) {
            if (!keep) smooth(hit.gain,{},smoothGain_);
            const float start=rf::clamp(float(++hit.age)/float(startFrames_));
            const float remaining=float(double(hit.pcm->samples.size())-hit.voice.cursor);
            const float end=rf::clamp(remaining*fadeOutScale);
            const float sample=hit.voice.next(*hit.pcm,hit.step,false)*start*end;
            stereo[i]+=sample*hit.gain.left;
            stereo[i+1]+=sample*hit.gain.right;
        }
        if (hit.voice.finished(*hit.pcm) || level(hit.gain)<audible) hit.pcm=nullptr;
    }
}

void VehicleAudio::mixWall(std::span<float> stereo) noexcept {
    auto& w=wall_;
    auto& slide=w.slide;
    const auto& aim=targets_.wall;
    const bool touching=level(aim.gain)>audible;
    if (!touching && level(slide.gain)<audible && level(w.strike)<audible) return;
    if (level(slide.gain)<audible && touching) {
        slide.slipMps=aim.slipMps;
        slide.metal=aim.metal;
        slide.load=aim.load;
    }
    if (level(slide.gain)<audible) slide.brightness=aim.brightness;
    for (std::size_t i=0;i+1<stereo.size();i+=2) {
        smooth(slide.gain,aim.gain,touching?wallAttack_:wallRelease_);
        smooth(slide.brightness,aim.brightness,smoothPitch_);
        if (touching) {
            smooth(slide.slipMps,aim.slipMps,smoothGain_);
            smooth(slide.load,aim.load,smoothGain_);
            smooth(slide.metal,aim.metal,smoothPitch_);
            // Sample surface features by distance, not time. A long scrape
            // traverses irregular seams and much finer asperities between them.
            const float dx=slide.slipMps*inverseRate_;
            w.ridgeLeft-=dx;
            w.scratchLeft-=dx;
            if (w.ridgeLeft<=0.f) {
                w.ridgeLeft+=3.14f+2.67f*noiseSample(w.random);
                w.ridge=.76f+.62f*noiseSample(w.random);
                w.flexTarget=.24f*noiseSample(w.random);
            }
            if (w.scratchLeft<=0.f) {
                w.scratchLeft+=.156f+.134f*noiseSample(w.random);
                const float bite=noiseSample(w.random);
                w.scratch=bite*bite;
            }
        }
        w.ridge*=wallRidgeDecay_;
        w.scratch*=wallScratchDecay_;
        smooth(w.flex,w.flexTarget+.19f*slide.load-.08f,smoothPitch_);

        // All six modes share one excitation. The two zeros of each
        // band-pass remove DC and suppress the top octave of digital hiss.
        const float noise=noiseSample(w.random);
        const float delta=noise-w.older;
        w.older=w.previous;
        w.previous=noise;
        for (unsigned k=0;k<wallModes_.size();++k) {
            const auto& m=wallModes_[k];
            // A resonant steel edge bends slightly as the contact moves.
            const float resonance=k==4?m.a-wallBend_*w.flex:m.a;
            const float next=resonance*w.y1[k]+m.b*w.y2[k]+m.drive*delta;
            w.y2[k]=w.y1[k];
            w.y1[k]=next;
        }
        const auto& y=w.y1;
        const float speed=rf::clamp(slide.slipMps*.023f);
        const float body=.112f*y[0]+.107f*y[1];
        const float grit=.092f*y[2]+.051f*y[5];
        const float ring=.096f*y[3]+.078f*y[4];
        const float rasp=(.28f+.50f*speed+1.25f*w.scratch+.46f*w.ridge)*grit;
        const float steel=slide.metal*(.23f+1.27f*slide.load+2.15f*w.ridge)*ring;
        const float grind=(.59f+1.42f*w.ridge)*(1.f-.28f*slide.metal)*body+
            slide.brightness*(rasp+steel);
        // The impact sample carries the low thump. Add a shorter crack
        // and a decaying panel rattle at the actual impact position.
        const float crack=.63f*body+slide.brightness*
            ((.65f+1.31f*level(w.strike))*grit+(.43f+w.struckMetal)*ring);
        stereo[i]+=grind*slide.gain.left+crack*w.strike.left;
        stereo[i+1]+=grind*slide.gain.right+crack*w.strike.right;
        w.strike=scale(w.strike,wallImpactDecay_);
        if (!touching && level(slide.gain)<audible && level(w.strike)<audible) {
            const auto seed=w.random;
            w={};
            w.random=seed;
            break;
        }
    }
}

void VehicleAudio::mixPlayerHorn(std::span<float> stereo) noexcept {
    if (level(playerHornGain_)<audible) {
        if (targets_.playerHornProfile>=playerHorns_.size()) {
            playerHornProfile_=~0u;
            playerHornGain_={};
            return;
        }
        if (playerHornProfile_!=targets_.playerHornProfile) {
            playerHornProfile_=targets_.playerHornProfile;
            playerHornVoice_={};
        }
    }
    const auto& horn=playerHorns_[playerHornProfile_];
    const auto gain=playerHornProfile_==targets_.playerHornProfile?targets_.playerHorn:StereoGain{};
    const double step=double(horn.sampleRate)*inverseRate_;
    for (std::size_t i=0;i+1u<stereo.size();i+=2u) {
        smooth(playerHornGain_,gain,smoothGain_);
        const float sample=playerHornVoice_.next(horn,step,true);
        stereo[i]+=sample*playerHornGain_.left;
        stereo[i+1u]+=sample*playerHornGain_.right;
    }
}

void VehicleAudio::mixAmbient(std::span<float> stereo) noexcept {
    const auto& wind=effect(VehicleEffect::Wind);
    const auto& rain=effect(VehicleEffect::Rain);
    weatherSynth_.prepare(rate_);
    const bool windActive=wind_+targets_.wind>audible;
    const bool rainActive=rain_+targets_.rain>audible;
    const float windRate=float(wind.sampleRate)*inverseRate_,rainRate=float(rain.sampleRate)*inverseRate_;
    const float cutoff=jsd::audio::OnePole::coefficient(targets_.cabin?1650.f:11200.f,rate_);
    for (std::size_t i=0;i+1<stereo.size();i+=2) {
        float air=0.f;
        if (windActive) {
            smooth(wind_,targets_.wind,smoothPitch_);
            if (!wind.samples.empty()) air+=ambient_[0].next(wind,windRate,true)*wind_;
        }
        if (rainActive) {
            smooth(rain_,targets_.rain,smoothPitch_);
            if (!rain.samples.empty()) air+=ambient_[1].next(rain,rainRate,true)*rain_;
        }
        smooth(ambienceCutoff_,cutoff,smoothLoad_);
        air=ambientTone_.process(air,ambienceCutoff_);
        smooth(volume_,targets_.volume,smoothGain_);
        const auto detail=weatherSynth_.next(windActive?wind_:0.f,rainActive?rain_:0.f,targets_.cabin);
        stereo[i]=(stereo[i]+air+detail[0])*volume_;
        stereo[i+1]=(stereo[i+1]+air*.93f+detail[1])*volume_;
        limiter_.process(stereo[i],stereo[i+1]);
    }
}

void VehicleAudio::TunnelReverb::configure(unsigned rate) {
    constexpr std::array seconds{.0263f,.0347f,.0479f,.0613f};
    for (unsigned i=0;i<delay.size();++i)
        delay[i]=unsigned(std::lround(seconds[i]*float(rate)));
    history.resize(std::bit_ceil(delay.back()+1u));
    damping=jsd::audio::OnePole::coefficient(2250.f,rate);
    rumbleCutoff=jsd::audio::OnePole::coefficient(38.f,rate);
    attack=jsd::audio::smoothing(.045f,rate);
    release=jsd::audio::smoothing(.115f,rate);
    reset();
}

void VehicleAudio::TunnelReverb::reset() noexcept {
    cursor=valid=0;
    wet=0.f;
    sub={};
    damped={};
}

void VehicleAudio::TunnelReverb::mix(std::span<float> stereo,float send) noexcept {
    if (send<audible && wet<audible) {
        if (valid) reset();
        return;
    }
    const auto mask=history.size()-1u;
    for (std::size_t i=0;i+1u<stereo.size();i+=2u) {
        smooth(wet,send,wet<send?attack:release);
        const StereoGain input{stereo[i],stereo[i+1u]};
        smooth(sub,input,rumbleCutoff);
        const float left=input.left-sub.left,right=input.right-sub.right;
        for (unsigned j=0;j<delay.size();++j) {
            const float path=valid<delay[j]?0.f:history[(cursor-delay[j])&mask][j];
            smooth(damped[j],path,damping);
            if (std::abs(damped[j])<1.e-15f) damped[j]=0.f;
        }
        // Orthogonal feedback scatters the return across both channels.
        // Each bounce loses energy and treble, leaving a short, darker tail.
        const float halfSum=.5f*(damped[0]+damped[1]+damped[2]+damped[3]);
        for (unsigned j=0;j<delay.size();++j)
            history[cursor][j]=(j%2u?right:left)+.64f*(damped[j]-halfSum);
        stereo[i]+=.22f*wet*(damped[0]+damped[2]);
        stereo[i+1u]+=.22f*wet*(damped[1]+damped[3]);
        cursor=(cursor+1u)&mask;
        valid=std::min(valid+1u,mask);
    }
}

void VehicleAudio::mixEnclosure(std::span<float> stereo) noexcept {
    if (targets_.enclosure<audible && acousticWet_<audible) {
        acousticHistoryCount_=0u;
        acousticLow_={};
        return;
    }
    constexpr std::array strength{.24f,.17f,.11f,.065f};
    const auto mask=acousticHistory_.size()-1u;
    for (std::size_t i=0;i+1u<stereo.size();i+=2u) {
        smooth(acousticWet_,targets_.enclosure,acousticBlend_);
        smooth(acousticLow_.left,stereo[i],acousticPole_);
        smooth(acousticLow_.right,stereo[i+1u],acousticPole_);
        acousticHistory_[acousticCursor_]=acousticLow_;
        StereoGain echo;
        for (unsigned tap=0;tap<acousticDelays_.size();++tap) {
            const unsigned lag=acousticDelays_[tap];
            if (acousticHistoryCount_<lag) continue;
            auto reflected=acousticHistory_[(acousticCursor_-lag)&mask];
            if (tap&1u) std::swap(reflected.left,reflected.right);
            add(echo,strength[tap],reflected);
        }
        stereo[i]+=echo.left*acousticWet_;
        stereo[i+1u]+=echo.right*acousticWet_;
        acousticCursor_=(acousticCursor_+1u)&mask;
        acousticHistoryCount_=std::min(acousticHistoryCount_+1u,mask);
    }
}

void VehicleAudio::mix(std::span<float> stereo) noexcept {
    std::fill(stereo.begin(),stereo.end(),0.f);
    if (stereo.size()<2) return;
    std::array<Event,eventCapacity> pending;
    std::size_t count=0;
    while (count<pending.size() && pop(pending[count])) ++count;
    mailbox_.consume(targets_);
    if (voiceGeneration_!=targets_.generation) {
        voiceGeneration_=targets_.generation;
        wall_={};
        acousticHistoryCount_=0u;
        acousticLow_={};
        acousticWet_=0.f;
        tunnel_.reset();
        for (unsigned i=0;i<voices_.size();++i) resetVoice(voices_[i],targets_.cars[i],i);
    }
    for (std::size_t i=0;i<count;++i)
        if (targets_.running && pending[i].generation==targets_.generation) play(pending[i]);
    for (unsigned i=0;i<voices_.size();++i) {
        auto& voice=voices_[i];
        const auto& target=targets_.cars[i];
        if ((voice.profile!=target.profile || voice.identity!=target.identity) &&
            (level(target.engine)>audible || target.identity)) resetVoice(voice,target,i);
        mixVehicle(voice,target,stereo);
    }
    // Only the vehicle bus feeds the tunnel. Keep cues, weather and radio dry.
    tunnel_.mix(stereo,targets_.tunnelSend);
    mixHits(stereo);
    mixWall(stereo);
    mixPlayerHorn(stereo);
    mixEnclosure(stereo);
    mixAmbient(stereo);
}
}
