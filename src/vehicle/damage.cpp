#include "vehicle.hpp"
#include "vehicle/calibration.hpp"

#include <algorithm>
#include <cmath>

namespace relay {

using namespace vehicle_detail;

float PanelScar::visualCrush() const {
    return smoothStep(.045f,.22f,rf::length(offset));
}

unsigned Damage::addScar(PanelScar scar) {
    // Spend the fixed GPU/save budget on the deepest impacts and the
    // longest witnessed tracks. Never merge by radius across separate slides.
    const auto weight=[](const PanelScar& mark) {
        return mark.stroke()?(.09f+.41f*mark.abrasion)*(.42f+1.6f*mark.radius):
            3.9f*rf::length(mark.offset)+.14f*mark.abrasion;
    };
    const float hitDepth=rf::length(scar.offset);
    unsigned weakest=0;
    for (unsigned i=0;i<scarCount;++i) {
        auto& mark=scars[i];
        if (weight(mark)<weight(scars[weakest])) weakest=i;
        if (mark.stroke() || scar.stroke()) continue;
        const auto d=mark.center-scar.center;
        const float reach=.36f*std::min(mark.radius,scar.radius);
        const float oldDepth=rf::length(mark.offset);
        if (rf::dot(d,d)>=reach*reach || rf::dot(mark.offset,scar.offset)<=.83f*oldDepth*hitDepth) continue;
        // Repeat compression adds plastic work but is limited by the
        // remaining crush space. A nearby fold cannot relocate the hit.
        const float r=std::max(mark.radius,scar.radius);
        const float peak=std::max(oldDepth,hitDepth);
        const float extra=.63f*std::min(oldDepth,hitDepth)*rf::clamp(hitDepth/.09f);
        const float depth=peak+extra*rf::clamp(1.f-peak/(r*.46f));
        const float paint=std::max(mark.abrasion,scar.abrasion);
        if (hitDepth>oldDepth) mark=scar;
        mark.offset=rf::normalized(mark.offset)*std::min(depth,r*.47f);
        mark.radius=r;
        mark.abrasion=paint;
        return i;
    }
    if (scarCount<scars.size()) weakest=scarCount++;
    else if (weight(scar)<weight(scars[weakest]) &&
             !(scar.stroke() && scars[weakest].stroke())) return ~0u;
    scars[weakest]=scar;
    return weakest;
}

V3 Damage::dentAt(V3 point,float reach) const {
    V3 bend{};
    float best=0.f;
    for (unsigned i=0;i<scarCount;++i) {
        const auto& scar=scars[i];
        if (scar.stroke()) continue;
        const V3 d=point-scar.center;
        const float span=reach+scar.radius*.66f;
        const float weight=rf::clamp(1.f-rf::dot(d,d)/(span*span));
        const auto offset=scar.offset*weight;
        const float strength=rf::dot(offset,offset);
        if (strength>best) {
            bend=offset;
            best=strength;
        }
    }
    return bend;
}

namespace {
// Some models bake these surfaces into the body mesh at all three LODs.
// Only separately authored panels may leave a visible rigid fragment.
constexpr uint32_t skirts=crashPart(CrashPart::LeftSkirt)|crashPart(CrashPart::RightSkirt);
constexpr uint32_t mirrors=crashPart(CrashPart::LeftMirror)|crashPart(CrashPart::RightMirror);
constexpr uint32_t bumpers=crashPart(CrashPart::FrontBumper)|crashPart(CrashPart::RearBumper);
constexpr uint32_t deck=crashPart(CrashPart::RearDeck);
constexpr std::array integratedPanels{
    deck|skirts,          // Mustang Boss 302
    deck|skirts,          // GT-R R35
    skirts,               // Challenger Hellcat
    uint32_t{0},           // Acura NSX
    bumpers|skirts,       // Chiron 300+
    skirts,               // TT RS
    uint32_t{0},           // Corvette C7
    skirts,               // GR Supra
    uint32_t{0},           // 350Z
    skirts,               // Gritline 16
    deck|skirts,          // RS7 Sportback
    skirts,               // Prelude
    skirts,               // Corolla
    mirrors|skirts,       // Civic Type R
    skirts,               // 911 Carrera 2
    deck|skirts,          // Skyline GT-R R34
    skirts,               // Model S
    uint32_t{0},           // 300ZX
    deck|skirts,          // Cayman GT4
    deck|skirts,          // AMG GT R
    skirts,               // Supra Mk IV
    deck|skirts,          // Quarry RS
    skirts,               // Ironwood 57
    skirts,               // Meridian R6
    uint32_t{0},           // Velora GT
    skirts,               // Cipher GT
    uint32_t{0},           // Argent X10
    skirts,               // Vesper R
    uint32_t{0},           // Caldera R
    skirts,               // Aster GTS
    uint32_t{0},          // Lumen S4
    uint32_t{0},          // Camaro V8
    skirts,               // Solstice GT
    skirts                // Solstice R
};
static_assert(integratedPanels.size()==builtinFactoryCount);

V3 panelAxis(V3 normal,V3 velocity) {
    const auto shear=velocity-normal*rf::dot(velocity,normal);
    if (rf::dot(shear,shear)>.55f*.55f) return rf::normalized(shear)*-1.f;
    // In a square impact the crease follows the cross-member. This axis
    // drives structural buckling only. No slide is inferred from it.
    const V3 grain=std::abs(normal.x)>.7f?V3{0,0,1}:V3{1,0,0};
    return rf::normalized(grain-normal*rf::dot(grain,normal));
}
}

void Vehicle::traceScrape(V3 point,V3 inward,V3 relative,float strength,
                          std::optional<V3> localContact,uint32_t other,float dt) {
    const auto inv=rf::inverse(rf::compose(previous.position,previous.rotation));
    const auto n=rf::transformVector(inv,inward);
    if (!(strength>0.f && dt>0.f && rf::dot(n,n)>.5f)) return endScrape();
    const auto normal=rf::normalized(n);
    const auto self=rf::transformVector(inv,relative);
    // Material travels across this body in the opposite direction to
    // its motion relative to the obstacle, including rotation at the hit.
    const auto shear=normal*rf::dot(self,normal)-self;
    const float speed=rf::length(shear);
    if (!(speed>=.55f)) return endScrape();
    const V3 dir=shear/speed;
    const auto& car=spec();
    const auto at=localContact.value_or(rf::transformPoint(inv,point))+V3{0,0,car.massCenter()};
    if (std::abs(at.x)>car.width*.58f || std::abs(at.z)>car.length*.60f ||
        at.y < -car.ride-.09f || at.y>car.height-car.ride+.09f) return endScrape();
    // Sliding work removes the finish even if the same corner stays in
    // contact. Integrate the remaining coat by slip distance, never by
    // frame count. Only the measured path below can extend the stroke.
    const float pressure=rf::clamp(strength);
    const float firstCut=.32f+.55f*pressure+.07f*rf::clamp(speed/18.f);
    const float slipMetres=speed*std::min(dt,.05f);
    const float coatLeft=std::exp(-slipMetres*(.13f+.72f*pressure));
    const auto wear=[&](float prior) {
        return 1.f-(1.f-std::max(prior,firstCut))*coatLeft;
    };
    constexpr float tip=PanelScar::tip;
    auto& line=stroke_;
    V3 start=at;
    if (line.index<damage.scarCount && line.other==other &&
        rf::dot(line.inward,normal)>.975f && rf::dot(line.axis,dir)>.94f) {
        auto& mark=damage.scars[line.index];
        const V3 step=at-line.last;
        const float advance=rf::dot(step,line.axis);
        const float limit=std::min(.23f,.012f+1.35f*speed*dt);
        // Reject manifold jumps, backwards strokes and corner changes.
        // A stationary rub on the panel never grows just from speed.
        if (mark.stroke() && rf::distance(mark.center,(line.start+line.last)*.5f)<.002f &&
            advance>=-.002f && rf::length(step)<=limit &&
            rf::length(step-line.axis*advance)<.012f) {
            const V3 path=at-line.start;
            const float length=rf::dot(path,line.axis);
            if (length>=-.002f && length<=.56f &&
                rf::length(path-line.axis*length)<.014f) {
                mark.center=(line.start+at)*.5f;
                mark.radius=tip+.5f*std::max(0.f,length);
                mark.abrasion=wear(mark.abrasion);
                line.last=at;
                return;
            }
            start=line.last;
        }
    }
    const float length=rf::clamp(rf::dot(at-start,dir),0.f,.23f);
    const auto index=damage.addScar({(at+start)*.5f,normal*PanelScar::paintDepth,dir,tip+.5f*length,wear(0.f)});
    line={start,at,dir,normal,other,index};
}

Impact Vehicle::scrape(V3 point,V3 inwardNormal,V3 tangent,float strength,std::optional<V3> localContact) {
    // One-shot contact for callers outside the continuous solver.
    endScrape();
    traceScrape(point,inwardNormal,tangent,strength,localContact,~0u,1.f/120.f);
    endScrape();
    return {.point=point,.normal=inwardNormal,.scrape=rf::clamp(strength),.tangent=tangent};
}
Impact Vehicle::collide(const jsd::BodyState& before,V3 point,V3 inwardNormal,float normalSpeed,V3 tangentialVelocity,
                        std::optional<V3> localContact) {
    const auto basis=rf::inverse(rf::compose(before.position,before.rotation));
    const V3 local=localContact.value_or(rf::transformPoint(basis,point));
    const V3 localNormal=rf::normalized(rf::transformVector(basis,inwardNormal));
    const V3 relative=rf::transformVector(basis,tangentialVelocity);
    const V3 slip=relative-localNormal*rf::dot(relative,localNormal);
    // Separate normal work from slip. Race::collisions already apportions
    // the solver impulse between the bodies, including glancing strikes.
    constexpr float yieldSpeed=2.1f;
    if (!(normalSpeed>yieldSpeed)) return {.point=point,.normal=inwardNormal,.tangent=tangentialVelocity};
    const float speed=std::min(normalSpeed,80.f);
    const float severity=rf::clamp((speed-yieldSpeed)/24.f,0.f,1.36f);
    const float work=(speed*speed-yieldSpeed*yieldSpeed)/(24.f*24.f);
    const float loss=work/(1.f+.18f*work);
    const auto& car=spec();
    const float station=local.z+car.massCenter();
    const bool front=station>car.length*.24f;
    const bool rear=station<-car.length*.24f;
    const bool right=local.x>=0.f, outer=std::abs(local.x)>car.width*.24f;
    const float height=local.y+car.ride;
    const bool frontAxle=std::abs(station-car.axlePosition(true))<std::abs(station-car.axlePosition(false));
    const unsigned corner=(frontAxle?0u:2u)+unsigned(right);
    const float fromHub=std::abs(station-car.axlePosition(frontAxle));
    const float dentStrength=rf::clamp(severity*1.10f);
    const float sliding=std::min(1.f,rf::length(slip)*.042f);
    const float axial=std::abs(localNormal.z);
    const bool vertical=std::abs(localNormal.y)>.67f;
    // Progressively stiffer crush zones. Side beams and the roof have
    // less travel than the nose. Keep even the largest truck inside
    // the renderer and save format's depth and radius bounds.
    const float clearance=vertical?rf::clamp(car.height*.29f,.30f,.42f):
        rf::mix(rf::clamp(car.width*.21f,.31f,.42f),
                rf::clamp(car.length*(rear?.111f:.121f),.39f,.52f),axial);
    const float depth=.003f+clearance*(1.f-std::exp(-1.06f*work));
    const float radius=std::max(depth/.425f,.14f+.88f*std::sqrt(depth/.52f)+.05f*axial);
    // Pressure can dull the finish at a dent, but only traceScrape
    // adds a directional cut. Anchor both to pre-solve body space.
    const PanelScar scar{{local.x,local.y,station},localNormal*depth,panelAxis(localNormal,slip),
                         radius,rf::clamp(dentStrength*.95f)};
    const float fatigue=std::max(0.f,rf::dot(damage.dentAt(scar.center,.13f),localNormal)-.024f);
    const float overload=.15f*smoothStep(.52f,.87f,severity);
    const float failure=severity+overload+std::min(.34f,fatigue*2.7f)*rf::clamp(severity*4.f);
    damage.body=rf::clamp(damage.body+loss*.87f);
    damage.aero=rf::clamp(damage.aero+loss*(front||rear?1.36f:.55f));
    // Keep the original nose exposure for unconfigured cars. A rear-mounted
    // motor takes the direct hit at the tail. A mid-mounted one is especially
    // vulnerable to side impacts just behind the cabin.
    const auto location=car.stats?car.stats->position:std::string_view{"front"};
    const bool engineEnd=location=="dual"?(front || rear):location=="rear"?rear:location=="front" && front;
    float engineExposure=vertical?.14f:engineEnd?rf::mix(.55f,1.42f,axial):front||rear?.44f:.32f;
    if (!vertical && location=="mid") {
        const float distance=std::abs(station/car.length+.17f);
        const float direct=1.f-smoothStep(.10f,.44f,distance);
        engineExposure=rf::mix(engineExposure,1.25f,direct);
    }
    damage.engine=rf::clamp(damage.engine+loss*engineExposure);
    const bool wheelStrike=std::abs(local.x)>car.width*.31f && height<car.radius(frontAxle)*1.67f &&
        fromHub<car.radius(frontAxle)*1.37f;
    const float asymmetry=rf::clamp(local.x/(car.width*.40f),-1.f,1.f);
    if (wheelStrike || (!rear && !vertical))
        damage.alignment=rf::clamp(damage.alignment+loss*(wheelStrike?(right?1.12f:-1.12f):asymmetry*.75f),-.96f,.96f);
    if (wheelStrike || (outer && height<car.height*.48f)) {
        auto& tire=damage.tires[corner];
        tire=rf::clamp(tire+loss*(wheelStrike?1.55f:.24f));
    }
    const bool hood=!damage.hoodLost && front && !vertical && (axial>.42f || height>car.height*.50f) &&
        (failure>.76f || damage.engine>.55f);
    const bool wing=car.aero.surfaces[AeroRearWing].area>0.f && !damage.wingLost && rear && !vertical &&
        (failure>.63f || damage.aero>.55f);
    const auto beforeParts=damage.missingParts();
    damage.hoodLost|=hood;
    damage.wingLost|=wing;
    const uint32_t integrated=integratedPanels[factoryCarIndex(vehicleCalibrationFamily(model))];
    const auto breakPart=[&](CrashPart panel) { damage.detached|=crashPart(panel)&~integrated; };
    if (front && !vertical && failure>.56f) {
        breakPart(CrashPart::FrontBumper);
        if (outer && failure>.67f && height>car.height*.16f) breakPart(right?CrashPart::RightHeadlight:CrashPart::LeftHeadlight);
        else if (severity>1.10f) damage.detached|=crashPart(CrashPart::LeftHeadlight)|crashPart(CrashPart::RightHeadlight);
    }
    if (rear && !vertical && failure>.53f) {
        breakPart(CrashPart::RearBumper);
        if (outer && failure>.65f && height>car.height*.16f) breakPart(right?CrashPart::RightTaillight:CrashPart::LeftTaillight);
        else if (severity>1.11f) damage.detached|=crashPart(CrashPart::LeftTaillight)|crashPart(CrashPart::RightTaillight);
        if (failure>.85f) breakPart(CrashPart::RearDeck);
        if (severity>1.05f || (height>car.height*.55f && failure>.73f)) breakPart(CrashPart::RearWindow);
    }
    if (std::abs(localNormal.x)>.48f && outer) {
        if (failure>.48f && station>-car.length*.20f && height>car.height*.39f)
            breakPart(right?CrashPart::RightMirror:CrashPart::LeftMirror);
        if (failure>.64f && height<car.height*.53f && !front && !rear)
            breakPart(right?CrashPart::RightSkirt:CrashPart::LeftSkirt);
        if (failure>.72f && height>car.height*.47f && !front && !rear)
            breakPart(right?CrashPart::RightWindow:CrashPart::LeftWindow);
        if (failure>.96f && wheelStrike)
            breakPart(static_cast<CrashPart>(unsigned(CrashPart::LeftFrontWheel)+corner));
    }
    if (front && (severity>1.17f || (height>car.height*.56f && failure>.68f)))
        breakPart(CrashPart::Windshield);
    if (localNormal.y<-.55f && severity>.83f)
        breakPart(local.z>0.f?CrashPart::Windshield:CrashPart::RearWindow);
    if (severity>0.f) {
        damage.addScar(scar);
        // The metal folds up just beyond the crushed area of a strong oblique hit.
        const bool oblique=dentStrength>.39f && sliding>.14f;
        const bool buckle=dentStrength>.68f && (front || rear) && axial>.65f;
        if (oblique || buckle) {
            auto fold=scar;
            const auto across=oblique?scar.travel:rf::normalized(V3{-localNormal.x*.20f,1.f,-localNormal.z*.17f});
            fold.center+=across*(scar.radius*.51f);
            fold.center.x=rf::clamp(fold.center.x,-car.width*.56f,car.width*.56f);
            fold.center.y=rf::clamp(fold.center.y,-car.ride-.06f,car.height-car.ride+.06f);
            fold.center.z=rf::clamp(fold.center.z,-car.length*.51f,car.length*.51f);
            if (rf::distance(scar.center,fold.center)>.15f) {
                fold.offset=scar.offset*(-(.14f+.10f*sliding));
                fold.radius=scar.radius*.47f;
                fold.abrasion=0.f;
                damage.addScar(fold);
            }
        }
    }
    impactFlash=std::max(impactFlash,rf::clamp(severity*1.5f));
    return {point,inwardNormal,severity,hood,wing,damage.missingParts()&~beforeParts,0.f,tangentialVelocity};
}

} // namespace relay
