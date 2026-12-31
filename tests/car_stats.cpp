#include "vehicle.hpp"
#include "workshop.hpp"

#include <cmath>
#include <iostream>
#include <sstream>
#include <stdexcept>
#include <string>

namespace {
using namespace relay;

void checkModel(CarClass model) {
    const auto& spec=carSpec(model);
    const auto require=[&](bool ok,const char* what) {
        if (!ok) throw std::runtime_error(std::string(spec.name)+" / "+what);
    };
    const auto* data=glb::statsFor(unsigned(model));
    require(data==spec.stats,"wrong generated slot");
    require(model==engineCalibration(model),"shared player engine voice");
    if (!data) return; // Imports without a stats sidecar use the existing calibration.
    require(spec.drivetrain==data->label && spec.cylinders==data->cylinders &&
            spec.electric==(data->layout=="electric") && spec.turbo==(data->turboBoostBar>0.f),
            "engine configuration");
    require(spec.torque==data->torqueNm && spec.torqueRpm==data->torqueRpm &&
            spec.powerKw==data->powerKw && spec.powerRpm==data->powerRpm &&
            spec.idle==data->idle && spec.redline==data->redline,"power curve");
    require(spec.gearCount==data->gearCount && spec.gears==data->gears &&
            spec.finalDrive==data->finalDrive && spec.reverseRatio==data->reverseRatio &&
            spec.shiftSeconds==data->shiftSeconds && spec.frontDrive==data->frontDrive,
            "drivetrain");
    require(spec.mass==data->massKg && spec.frontWeight==data->frontWeight &&
            spec.tank==data->tank && spec.spring==data->spring,"chassis");
    Tune tune;
    const auto stock=setupFor(spec,tune);
    require(stock.rideOffset==0.f && stock.spring==spec.spring && stock.finalDrive==spec.finalDrive,
            "factory setup");
    require(stock.superchargerBoostBar==data->superchargerBoostBar &&
            std::abs(tunedPowerKw(spec,stock)-spec.powerKw)<.002f,"double-counted stock boost");
    WorkshopProgress garage;
    for (unsigned stage=1;stage<upgradeTiers.size();++stage) {
        const auto tier=UpgradeTier(stage);
        require(garage.apply(model,tune,UpgradePart::Suspension,tier),"unavailable suspension");
        std::stringstream save;
        writeTune(save,tune);
        Tune restored;
        require(readTune(save,restored) && restored==tune,"tune save round trip");
        const auto setup=setupFor(spec,restored);
        const float requested=data->loweringMm[stage]*.001f;
        const float drop=-setup.rideOffset;
        const float floor=spec.aero.floorClearance-drop;
        const float length=spec.ride+wheelMountHeight-std::max(spec.radius(true),spec.radius(false))-drop;
        require(setup.spring>stock.spring && drop>=0.f && drop<=requested &&
                (drop==requested || floor<.04001f || length<.03901f) &&
                floor>=.03999f && length>=.03899f,"lowering or suspension travel");
    }
    require(garage.apply(model,tune,UpgradePart::Engine,UpgradeTier::Street) &&
            tunedPowerKw(spec,setupFor(spec,tune))>spec.powerKw,"power upgrade");
    if (spec.electric || data->superchargerBoostBar>0.f)
        require(!garage.canApply(model,UpgradePart::Supercharger,UpgradeTier::Street),
                "incompatible compressor");
}
}

int main() {
    for (auto model:relay::playableCars) checkModel(model);
    for (unsigned i=unsigned(relay::CarClass::GritlineCompact);i<relay::carModelCount;++i)
        if (relay::carSpec(relay::CarClass(i)).stats)
            throw std::runtime_error("NPC inherited player stats");
    std::cout<<"Checked "<<relay::playableCars.size()<<" player calibrations\n";
}
