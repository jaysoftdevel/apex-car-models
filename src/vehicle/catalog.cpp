#include "vehicle.hpp"
#include "vehicle/aero_geometry.hpp"
#include "vehicle/calibration.hpp"
#include "vehicle/imported_catalog.hpp"

#include <algorithm>
#include <charconv>
#include <cmath>
#include <istream>
#include <ostream>
#include <stdexcept>
#include <string>

namespace relay {

using namespace vehicle_detail;

namespace {
constexpr CarSpec mustang{
    "Rook Classic", "RETRO COUPÉ", "RWD / 5.0L V8 / 4MT",
    "Naturally aspirated V8, four-speed manual and a limited-slip rear axle.", "Rook Classic vehicle calibration",
    {.72f,.255f,.027f,1}, 1475.f,393.2f,4300.f,216.25f,5800.f,750.f,6500.f,
    3.50f,2.78f,0.f,.562f,
    4.75996f,1.82372f,1.28016f,2.7432f,.98806f,.304f,.540f,
    {1.5113f,1.5113f},{.333f,.333f},{.218f,.218f},
    35100.f,.968f,2080.f,.91f,75.7f,
    {2.78f,1.93f,1.36f,1.f},4,8,.235f,false,36.f,
    {{{{1.83f,-.046f,.04f,.65f},{.36f,.25f,.40f,.25f},{1.61f,.038f,-.026f,.22f},
       {},{.30f,.19f,-.40f,.98f}}},.175f,false},
    {{1.f,1.065f,1.14f,1.24f},.80f,{.381f,.381f},{.286f,.254f}}, "rook-classic", "ROOK CLASSIC"
};
constexpr CarSpec gtr{
    "Nightshift Coil", "SPORT COUPÉ", "AWD / 3.8L TWIN-TURBO V6 / 6DCT",
    "Twin-turbo V6, rear-biased all-wheel drive and six-speed dual clutch.",
    "Nightshift Coil vehicle calibration",
    {.105f,.122f,.154f,1}, 1729.5f,652.1f,3600.f,447.4f,6800.f,800.f,7000.f,
    3.70f,3.383f,.32f,.55f,
    4.681f,1.895f,1.3767f,2.780f,.960f,.317f,.500f,
    {1.6002f,1.6002f},{.356f,.354f},{.255f,.285f},
    46400.f,1.15f,3190.f,.572f,73.8f,
    {4.056f,2.301f,1.595f,1.248f,1.001f,.796f},6,6,.086f,true,34.f,
    {{{{2.01f,-.020f,.00f,.62f},{.52f,.35f,.415f,.16f},{1.90f,.075f,-.030f,.135f},
       {.38f,.34f,-.408f,.195f},{.328f,.42f,-.455f,1.213f}}},.105f,false},
    {{1.f,1.055f,1.14f,1.24f},.86f,{.508f,.508f},{.390f,.381f}}, "nightshift-coil", "NIGHTSHIFT COIL"
};
constexpr CarSpec hellcat{
    "Ironwake 62", "MUSCLE COUPÉ", "RWD / 6.2L SUPERCHARGED V8 / 8AT",
    "Supercharged V8 and an eight-speed automatic.", "Ironwake 62 vehicle calibration",
    {.255f,.610f,.032f,1}, 2013.5f,881.f,4000.f,527.f,6000.f,735.f,6200.f,
    2.62f,3.30f,0.f,.57f,
    5.018f,1.923f,1.416f,2.951f,.970f,.322f,.546f,
    {1.625f,1.618f},{.364f,.364f},{.275f,.275f},
    48600.f,1.11f,3440.f,.912f,70.f,
    {4.71f,3.14f,2.10f,1.67f,1.29f,1.f,.84f,.67f},8,8,.112f,true,35.f,
    {{{{2.40f,-.015f,.025f,.64f},{.42f,.27f,.43f,.15f},{1.93f,.049f,-.02f,.14f},
       {.31f,.16f,-.418f,.177f},{.18f,.18f,-.451f,.999f}}},.115f,false},
    {{1.f,1.053f,1.132f,1.216f},.83f,{.508f,.508f},{.390f,.350f}}, "ironwake-62", "IRONWAKE 62"
};
constexpr CarSpec nsx{
    "Rivet H6", "HYBRID SUPERSPORT", "AWD / 3.5L TWIN-TURBO V6 / 9DCT",
    "A mid-mounted twin-turbo V6 and rear-biased hybrid all-wheel drive.",
    "Rivet H6 vehicle calibration",
    {.53f,.020f,.030f,1}, 1725.f,645.4f,2000.f,427.3f,6500.f,830.f,7500.f,
    3.583f,2.395f,.24f,.42f,
    4.470f,1.939f,1.215f,2.630f,.957f,.285f,.465f,
    {1.655f,1.618f},{.327f,.3455f},{.245f,.305f},
    47000.f,1.17f,3250.f,.622f,59.f,
    {3.838f,2.433f,1.778f,1.428f,1.211f,1.038f,.881f,.747f,.634f},9,6,.081f,true,34.f,
    {{{{2.00f,-.018f,.01f,.43f},{.50f,.285f,.39f,.115f},{1.86f,.12f,-.06f,.095f},
       {.43f,.34f,-.43f,.135f},{.225f,.21f,-.44f,.88f}}},.094f,false},
    {{1.f,1.050f,1.121f,1.195f},.91f,{.4826f,.508f},{.3683f,.3607f},85.4f}, "rivet-h6", "RIVET H6"
};
constexpr CarSpec chiron{
    "Blackcap W", "HYPERSPORT", "AWD / 8.0L QUAD-TURBO W16 / 7DCT",
    "Four turbos feed a 16-cylinder engine with permanent all-wheel drive.",
    "Blackcap W vehicle calibration",
    {.865f,.078f,.012f,1}, 1995.f,1600.f,2250.f,1177.f,7100.f,850.f,7100.f,
    3.52f,2.38f,.39f,.44f,
    4.773f,2.038f,1.212f,2.711f,.956f,.291f,.500f,
    {1.749f,1.662f},{.3395f,.35545f},{.285f,.355f},
    51500.f,1.29f,3970.f,.716f,100.f,
    {2.657f,1.660f,1.265f,.949f,.781f,.641f,.604f},7,16,.077f,true,33.f,
    {{{{2.05f,-.020f,.010f,.54f},{.54f,.31f,.412f,.135f},{1.96f,.11f,-.036f,.12f},
       {.45f,.34f,-.437f,.155f},{.43f,.42f,-.455f,.875f}}},.115f,true},
    {{1.f,1.042f,1.095f,1.150f},.91f,{.508f,.5334f},{.420f,.400f},440.f/3.6f},
    "blackcap-w", "BLACKCAP W"
};
constexpr float audiFinalDrive=4.058f;
constexpr float audiSecondOutput=3.450f/audiFinalDrive;
constexpr CarSpec audi{
    "Switchyard Five", "COMPACT COUPÉ", "AWD / 2.5L TURBO I5 / 7DCT",
    "Turbocharged inline-five and all-wheel drive.",
    "Switchyard Five vehicle calibration",
    {.016f,.145f,.390f,1}, 1496.f,480.f,1950.f,294.f,5850.f,850.f,7000.f,
    audiFinalDrive,2.789f,.59f,.612f,
    4.201f,1.832f,1.344f,2.505f,.894f,.322f,.540f,
    {1.564f,1.543f},{.3305f,.3305f},{.255f,.255f},
    41700.f,1.116f,2810.f,.637f,55.f,
    {3.563f,2.526f*audiSecondOutput,1.679f*audiSecondOutput,1.022f,.788f,
       .761f*audiSecondOutput,.635f*audiSecondOutput},7,5,.090f,true,35.f,
    {{{{2.00f,-.020f,.025f,.58f},{.42f,.26f,.39f,.128f},{1.67f,.075f,-.06f,.12f},
       {.38f,.19f,-.40f,.13f},{.22f,.28f,-.44f,.98f}}},.118f,false},
    {{1.f,1.052f,1.125f,1.215f},.91f,{.508f,.508f},{.370f,.310f},250.f/3.6f},
    "switchyard-five", "SWITCHYARD FIVE"
};
constexpr CarSpec corvette{
    "Cinderwake V8", "TRACK COUPÉ", "RWD / 6.2L V8 / 7MT",
    "Naturally aspirated V8 and a seven-speed manual transaxle.",
    "Cinderwake V8 vehicle calibration",
    {.028f,.112f,.060f,1}, 1496.f,630.45f,4600.f,343.02f,6000.f,690.f,6600.f,
    3.42f,2.90f,0.f,.49f,
    4.492f,1.877f,1.239f,2.710f,.897f,.299f,.520f,
    {1.600f,1.568f},{.32705f,.33950f},{.245f,.285f},
    41400.f,1.123f,2960.f,.579f,70.f,
    {2.966f,2.066f,1.426f,1.f,.709f,.567f,.478f},7,8,.190f,false,33.f,
    {{{{1.93f,-.020f,.010f,.54f},{.48f,.245f,.40f,.135f},{1.82f,.092f,-.036f,.105f},
       {.440f,.23f,-.430f,.145f},{.185f,.24f,-.456f,.969f}}},.116f,false},
    {{1.f,1.047f,1.126f,1.208f},.91f,{.4826f,.508f},{.345f,.338f}},
    "cinderwake-v8", "CINDERWAKE V8"
};
constexpr CarSpec supra{
    "Breakwater Six", "SPORT COUPÉ", "RWD / 3.0L TURBO I6 / 8AT",
    "Twin-scroll turbo inline-six and eight-speed automatic.",
    "Breakwater Six vehicle calibration",
    {.78f,.81f,.84f,1}, 1541.f,494.88f,1600.f,249.81f,5000.f,705.f,6500.f,
    3.154f,3.712f,0.f,.505f,
    4.379f,1.854f,1.292f,2.470f,.958f,.316f,.520f,
    {1.595f,1.590f},{.33055f,.33755f},{.255f,.275f},
    42900.f,1.132f,2880.f,.661f,52.f,
    {5.250f,3.360f,2.172f,1.720f,1.316f,1.f,.822f,.640f},8,6,.107f,true,35.f,
    {{{{1.94f,-.020f,.010f,.56f},{.48f,.265f,.423f,.129f},{1.75f,.088f,-.026f,.117f},
       {.380f,.24f,-.420f,.139f},{.235f,.285f,-.443f,1.140f}}},.111f,false},
    {{1.f,1.052f,1.138f,1.226f},.91f,{.4826f,.4826f},{.348f,.345f},250.f/3.6f},
    "breakwater-six", "BREAKWATER SIX"
};
constexpr CarSpec nissan350z{
    "Flint 35", "ROAD COUPÉ", "RWD / 3.5L V6 / 6MT",
    "Naturally aspirated V6 and a close-ratio six-speed manual.",
    "Flint 35 vehicle calibration",
    {.61f,.171f,.041f,1}, 1473.f,371.5f,4800.f,214.02f,6200.f,725.f,6600.f,
    3.538f,3.446f,0.f,.530f,
    4.310f,1.815f,1.318f,2.650f,.830f,.302f,.534f,
    {1.535f,1.545f},{.32985f,.33885f},{.225f,.245f},
    34700.f,1.085f,2600.f,.642f,76.f,
    {3.794f,2.324f,1.624f,1.271f,1.f,.794f},6,6,.180f,false,33.f,
    {{{{1.87f,-.020f,.010f,.547f},{.41f,.169f,.425f,.146f},{1.67f,.053f,-.024f,.132f},
       {.310f,.17f,-.436f,.153f},{}}},.123f,false},
    {{1.f,1.050f,1.133f,1.204f},.91f,{.4572f,.4572f},{.324f,.318f},250.f/3.6f},
    "flint-35", "FLINT 35"
};
constexpr CarSpec classicHatchback{
    "Gritline 16", "USED CITY HATCH", "FWD / 1.6L I4 / 5MT",
    "A high-mileage three-door with faded maroon paint, rounded fenders and a modest four-cylinder.",
    "Gritline 16 used vehicle calibration",
    {0.335f,0.045f,0.062f,1.f}, 985.f,128.f,3450.f,66.2f,5550.f,790.f,6300.f,
    4.06f,3.18f,1.f,0.616f,
    4.f,1.69f,1.323f,2.49f,0.755f,0.345f,0.563f,
    {1.418f,1.418f},{0.287f,0.287f},{0.185f,0.185f},
    25100.f,.902f,1525.f,0.670f,49.f,
    {3.455f,1.94f,1.286f,0.912f,0.745f},5,4,0.2f,
    false,35.f,
    {{{{1.88f,-0.017f,0.009f,0.61f},{0.37f,0.13f,0.43f,0.16f},{1.57f,0.051f,-0.02f,0.13f},{0.29f,0.13f,-0.41f,0.18f},{0.f,0.f,0.f,0.f}}},0.134f,false},
    {{1.f,1.055f,1.137f,1.22f},0.94f,{0.381f,0.381f},
      {0.252f,0.232f},169.f / 3.6f},
    "gritline-16", "GRITLINE 16"
};

struct TrafficBody {
    std::string_view name, category, asset;
    float length, height, wheelbase;
    float mass, frontWeight, drag;
};

constexpr std::array trafficBodies{
    TrafficBody{"Gritline Compact","CITY COMPACT","gritline-compact",3.699f,1.323f,2.248f,957.f,.616f,.65f},
    TrafficBody{"Gritline Sedan","SEDAN","gritline-sedan",4.461f,1.323f,2.633f,1130.f,.600f,.66f},
    TrafficBody{"Gritline Wagon","WAGON","gritline-wagon",4.502f,1.355f,2.653f,1200.f,.587f,.72f},
    TrafficBody{"Gritline Roadster","ROADSTER","gritline-roadster",4.049f,1.258f,2.427f,1005.f,.592f,.75f},
    TrafficBody{"Gritline Van","CARGO VAN","gritline-van",4.488f,1.581f,2.682f,1325.f,.573f,.91f},
    TrafficBody{"Gritline Pickup","PICKUP","gritline-pickup",4.370f,1.323f,2.663f,1278.f,.587f,.80f},
    TrafficBody{"Gritline Freight 65","BOX LORRY","gritline-lorry",6.65f,2.95f,3.78f,3690.f,.46f,3.31f},
    TrafficBody{"Gritline Portliner 90","CONTAINER CARRIER","gritline-portliner",8.94f,3.70f,5.66f,8200.f,.44f,4.91f},
};
constexpr auto firstTrafficVariant=unsigned(CarClass::GritlineCompact);
static_assert(firstTrafficVariant+trafficBodies.size()==firstNpc);

constexpr auto trafficSpecs=[] {
    std::array<CarSpec,trafficBodies.size()> result{};
    for (std::size_t i=0;i<trafficBodies.size();++i) {
        const auto& body=trafficBodies[i];
        auto spec=classicHatchback;
        spec.name=body.name;
        spec.category=body.category;
        spec.selectorName=body.name;
        spec.description="A Gritline road vehicle configured for city traffic.";
        spec.mass=body.mass;
        spec.frontWeight=body.frontWeight;
        spec.length=body.length;
        spec.width=1.731f;
        spec.height=body.height;
        spec.wheelbase=body.wheelbase;
        // The GLBs share a front hub at +1.245 m in chassis coordinates.
        spec.frontOverhang=spec.length*.5f-1.245f;
        spec.halfHeight=body.category=="CARGO VAN"?.396f:classicHatchback.halfHeight;
        spec.dragArea=body.drag;
        spec.spring*=spec.mass/classicHatchback.mass;
        spec.brakeTorque*=spec.mass/classicHatchback.mass;
        if (body.category=="BOX LORRY" || body.category=="CONTAINER CARRIER") {
            spec.drivetrain="RWD / 4.8L TURBODIESEL / 6AT";
            spec.description="A two-axle box lorry used for urban deliveries and airport freight.";
            spec.width=2.24f;
            spec.frontOverhang=spec.length*.5f-1.94f;
            spec.ride=.90f;
            spec.halfHeight=.66f;
            spec.axleTrack={1.84f,1.77f};
            spec.wheelRadii={.405f,.415f};
            spec.treadWidths={.255f,.412f};
            spec.frontDrive=0.f;
            spec.torque=610.f;
            spec.torqueRpm=1530.f;
            spec.powerKw=151.f;
            spec.powerRpm=2700.f;
            spec.idle=680.f;
            spec.redline=3250.f;
            spec.turbo=true;
            spec.finalDrive=4.88f;
            spec.reverseRatio=5.91f;
            spec.gears={5.91f,3.34f,1.96f,1.39f,1.f,.72f};
            spec.gearCount=6;
            spec.tank=115.f;
            spec.grip=.89f;
            spec.upgrades.rimDiameter={.445f,.445f};
            spec.upgrades.brakeDiameter={.336f,.320f};
            spec.upgrades.speedLimit=98.f/3.6f;
            spec.aero.floorClearance=.36f;
            spec.aero.surfaces[AeroBody].coefficient=-.026f;
            spec.aero.surfaces[AeroFront].coefficient=.091f;
            spec.aero.surfaces[AeroFloor].coefficient=.064f;
            spec.aero.surfaces[AeroDiffuser].coefficient=.063f;
        }
        if (body.category=="CONTAINER CARRIER") {
            spec.drivetrain="RWD / 8.9L TURBODIESEL / 6AT";
            spec.description="Southhaven rigid carrier with a loaded 20 ft shipping container.";
            spec.width=2.46f;
            spec.frontOverhang=spec.length*.5f-3.17f;
            spec.halfHeight=.70f;
            spec.torque=1080.f;
            spec.powerKw=245.f;
            spec.tank=210.f;
            spec.upgrades.speedLimit=88.f/3.6f;
        }
        result[i]=spec;
    }
    return result;
}();

constexpr CarSpec audiRs7{
    "Overpass Eight", "SPORT FASTBACK", "AWD / 4.0L TWIN-TURBO V8 / 8AT", "Twin-turbo V8, eight-speed automatic and rear-biased all-wheel drive.", "Overpass Eight vehicle calibration",
    {0.061f,0.193f,0.341f,1.f}, 2075.f,800.f,2050.f,441.f,6000.f,690.f,6800.f,
    3.204f,3.317f,0.4f,0.556f,
    5.008f,1.951f,1.427f,2.93f,1.039f,0.338f,0.581f,
    {1.668f,1.65f},{0.36295f,0.36295f},{0.275f,0.275f},
    56900.f,1.126f,3780.f,0.752f,73.f,
    {4.714f,3.143f,2.106f,1.667f,1.285f,1.f,0.839f,0.667f},8,8,0.112f,
    true,33.f,
    {{{{1.88f,-0.017f,0.009f,0.61f},{0.37f,0.13f,0.43f,0.16f},{1.57f,0.051f,-0.02f,0.13f},{0.29f,0.13f,-0.41f,0.18f},{0.f,0.f,0.f,0.f}}},0.129f,false},
    {{1.f,1.055f,1.137f,1.22f},0.94f,{0.5334f,0.5334f},
      {0.42f,0.37f},250.f / 3.6f},
    "overpass-eight", "OVERPASS EIGHT"
};
constexpr CarSpec hondaPrelude{
    "Daybreak 20", "TOURING COUPÉ", "FWD / 2.0L I4 / 5MT", "Naturally aspirated dual-cam four-cylinder and a five-speed manual.", "Daybreak 20 vehicle calibration",
    {0.149f,0.222f,0.326f,1.f}, 1220.f,172.f,4300.f,100.67f,6200.f,760.f,6800.f,
    4.266f,3.f,1.f,0.599f,
    4.46f,1.709f,1.295f,2.565f,0.9475f,0.301f,0.512f,
    {1.48f,1.47f},{0.2932f,0.2932f},{0.195f,0.195f},
    31400.f,1.004f,1930.f,0.627f,60.f,
    {3.307f,1.95f,1.364f,1.045f,0.812f},5,4,0.19f,
    false,35.f,
    {{{{1.88f,-0.017f,0.009f,0.61f},{0.37f,0.13f,0.43f,0.16f},{1.57f,0.051f,-0.02f,0.13f},{0.29f,0.13f,-0.41f,0.18f},{0.f,0.f,0.f,0.f}}},0.129f,false},
    {{1.f,1.055f,1.137f,1.22f},0.94f,{0.3556f,0.3556f},
      {0.26f,0.24f},208.f / 3.6f},
    "gritline-16", "DAYBREAK 20"
};
constexpr CarSpec toyotaCorolla{
    "Ashline 18", "CITY SEDAN", "FWD / 1.8L I4 / 5MT", "Compact front-drive sedan with variable valve timing.", "Ashline 18 vehicle calibration",
    {0.338f,0.386f,0.421f,1.f}, 1150.f,170.f,4200.f,96.9f,6000.f,740.f,6500.f,
    3.941f,3.25f,1.f,0.61f,
    4.53f,1.7f,1.465f,2.6f,0.965f,0.322f,0.549f,
    {1.48f,1.46f},{0.306f,0.306f},{0.195f,0.195f},
    27700.f,0.965f,1820.f,0.618f,50.f,
    {3.166f,1.904f,1.31f,0.969f,0.815f},5,4,0.19f,
    false,35.f,
    {{{{1.88f,-0.017f,0.009f,0.61f},{0.37f,0.13f,0.43f,0.16f},{1.57f,0.051f,-0.02f,0.13f},{0.29f,0.13f,-0.41f,0.18f},{0.f,0.f,0.f,0.f}}},0.143f,false},
    {{1.f,1.055f,1.137f,1.22f},0.94f,{0.381f,0.381f},
      {0.255f,0.238f},195.f / 3.6f},
    "gritline-16", "ASHLINE 18"
};
constexpr CarSpec hondaCivicFk8{
    "Spurline T", "SPORT HATCH", "FWD / 2.0L TURBO I4 / 6MT", "Turbocharged four-cylinder with a front limited-slip differential.", "Spurline T vehicle calibration",
    {0.829f,0.817f,0.774f,1.f}, 1416.f,400.f,2500.f,228.18f,6500.f,755.f,7000.f,
    4.111f,3.758f,1.f,0.619f,
    4.557f,1.877f,1.435f,2.7f,0.9285f,0.321f,0.527f,
    {1.6f,1.593f},{0.3275f,0.3275f},{0.245f,0.245f},
    43500.f,1.151f,2800.f,0.671f,46.9f,
    {3.625f,2.115f,1.529f,1.125f,0.911f,0.735f},6,4,0.146f,
    true,32.f,
    {{{{1.87f,-0.015f,0.01f,0.565f},{0.46f,0.226f,0.42f,0.14f},{1.68f,0.099f,-0.022f,0.126f},{0.31f,0.22f,-0.42f,0.16f},{0.235f,0.43f,-0.425f,1.295f}}},0.118f,false},
    {{1.f,1.055f,1.137f,1.22f},0.94f,{0.508f,0.508f},
      {0.3505f,0.3048f},272.f / 3.6f},
    "spurline-t", "SPURLINE T"
};
constexpr CarSpec porscheCarrera2{
    "Aftline Six", "REAR-ENGINE COUPÉ", "RWD / 3.6L FLAT-SIX / 6MT", "Rear-mounted water-cooled flat-six and a six-speed manual.", "Aftline Six vehicle calibration",
    {0.156f,0.098f,0.048f,1.f}, 1370.f,370.f,4250.f,235.f,6800.f,790.f,7200.f,
    3.444f,3.55f,0.f,0.395f,
    4.43f,1.77f,1.305f,2.35f,1.04f,0.299f,0.512f,
    {1.465f,1.5f},{0.3184f,0.3179f},{0.205f,0.255f},
    35500.f,1.064f,2420.f,0.598f,77.f,
    {3.82f,2.2f,1.52f,1.22f,1.02f,0.84f},6,6,0.19f,
    false,32.f,
    {{{{1.88f,-0.017f,0.009f,0.61f},{0.37f,0.13f,0.43f,0.16f},{1.57f,0.051f,-0.02f,0.13f},{0.29f,0.13f,-0.41f,0.18f},{0.f,0.f,0.f,0.f}}},0.12f,false},
    {{1.f,1.055f,1.137f,1.22f},0.94f,{0.4318f,0.4318f},
      {0.298f,0.299f},285.f / 3.6f},
    "aftline-six", "AFTLINE SIX"
};
constexpr CarSpec nissanSkylineR34{
    "Weir S6", "AWD SPORT COUPÉ", "AWD / 2.6L TWIN-TURBO I6 / 6MT", "Twin-turbo inline-six with rear-biased all-wheel drive.", "Weir S6 vehicle calibration",
    {0.063f,0.241f,0.598f,1.f}, 1560.f,392.f,4400.f,206.f,6800.f,850.f,8000.f,
    3.545f,3.28f,0.286f,0.564f,
    4.6f,1.902f,1.36f,2.665f,0.9675f,0.305f,0.503f,
    {1.57f,1.565f},{0.327f,0.327f},{0.255f,0.255f},
    44300.f,1.096f,3080.f,0.651f,65.f,
    {3.827f,2.36f,1.685f,1.312f,1.f,0.793f},6,6,0.152f,
    true,34.f,
    {{{{1.89f,-0.019f,0.015f,0.58f},{0.44f,0.19f,0.432f,0.126f},{1.68f,0.071f,-0.036f,0.126f},{0.36f,0.228f,-0.421f,0.171f},{0.27f,0.394f,-0.415f,1.195f}}},0.119f,false},
    {{1.f,1.055f,1.137f,1.22f},0.94f,{0.4572f,0.4572f},
      {0.324f,0.3f},250.f / 3.6f},
    "weir-s6", "WEIR S6"
};
constexpr CarSpec teslaP100d{
    "Glassline E", "ELECTRIC FASTBACK", "AWD / DUAL MOTOR / SINGLE SPEED", "Dual-motor all-wheel drive, regenerative braking and a 98.4 kWh battery.", "Glassline E vehicle calibration",
    {0.719f,0.748f,0.782f,1.f}, 2241.f,950.f,5100.f,515.f,6420.f,0.f,19000.f,
    9.73f,1.f,0.38f,0.48f,
    4.97f,1.964f,1.445f,2.96f,0.929f,0.306f,0.505f,
    {1.662f,1.7f},{0.35155f,0.35155f},{0.245f,0.245f},
    53500.f,1.112f,3580.f,0.548f,98.4f,
    {1.f},1,0,0.09f,
    false,34.f,
    {{{{2.26f,-0.016f,0.035f,0.557f},{0.46f,0.081f,0.421f,0.139f},{1.91f,0.069f,-0.016f,0.137f},{0.37f,0.105f,-0.41f,0.149f},{0.f,0.f,0.f,0.f}}},0.135f,false},
    {{1.f,1.055f,1.137f,1.22f},0.94f,{0.4826f,0.4826f},
      {0.355f,0.365f},250.f / 3.6f},
    "glassline-e", "GLASSLINE E", true
};
constexpr CarSpec nissan300zx{
    "Lockgate V6", "TOURING COUPÉ", "RWD / 3.0L TWIN-TURBO V6 / 5MT", "A twin-turbo V6 drives the rear wheels through a five-speed manual.", "Lockgate V6 vehicle calibration",
    {0.361f,0.034f,0.058f,1.f}, 1570.f,388.f,3600.f,206.f,6400.f,820.f,7000.f,
    3.692f,3.369f,0.f,0.545f,
    4.525f,1.8f,1.255f,2.57f,0.973f,0.283f,0.471f,
    {1.495f,1.535f},{0.3157f,0.3157f},{0.225f,0.225f},
    42700.f,1.058f,2895.f,0.627f,72.f,
    {3.214f,1.925f,1.302f,1.f,0.752f},5,6,0.16f,
    true,34.f,
    {{{{1.83f,-0.017f,0.025f,0.545f},{0.39f,0.115f,0.414f,0.139f},{1.52f,0.052f,-0.022f,0.116f},{0.32f,0.187f,-0.414f,0.155f},{0.23f,0.343f,-0.429f,1.062f}}},0.119f,false},
    {{1.f,1.055f,1.137f,1.22f},0.94f,{0.4064f,0.4064f},
      {0.28f,0.297f},250.f / 3.6f},
    "lockgate-v6", "LOCKGATE V6"
};
constexpr CarSpec porscheCaymanGt4{
    "Moraine F6", "MID-ENGINE COUPÉ", "RWD / 4.0L FLAT-SIX / 6MT", "Mid-mounted naturally aspirated flat-six with a six-speed manual.", "Moraine F6 vehicle calibration",
    {0.805f,0.51f,0.02f,1.f}, 1420.f,420.f,5000.f,309.f,7600.f,810.f,8000.f,
    3.89f,3.f,0.f,0.44f,
    4.456f,1.801f,1.269f,2.484f,0.974f,0.283f,0.489f,
    {1.538f,1.534f},{0.33975f,0.3425f},{0.245f,0.295f},
    46700.f,1.161f,3210.f,0.608f,64.f,
    {3.31f,1.95f,1.41f,1.13f,0.95f,0.81f},6,6,0.142f,
    false,33.f,
    {{{{1.98f,-0.016f,0.014f,0.53f},{0.56f,0.221f,0.404f,0.124f},{1.65f,0.101f,-0.018f,0.122f},{0.41f,0.291f,-0.424f,0.149f},{0.27f,0.475f,-0.409f,1.152f}}},0.107f,false},
    {{1.f,1.055f,1.137f,1.22f},0.94f,{0.508f,0.508f},
      {0.38f,0.38f},304.f / 3.6f},
    "aftline-six", "MORAINE F6"
};
constexpr CarSpec mercedesAmgGtR{
    "Forgecrest 40", "GRAND TOURER", "RWD / 4.0L TWIN-TURBO V8 / 7DCT", "Front-mid-mounted twin-turbo V8 and rear seven-speed transaxle.", "Forgecrest 40 vehicle calibration",
    {0.142f,0.356f,0.056f,1.f}, 1555.f,700.f,1900.f,430.f,6250.f,810.f,7000.f,
    3.67f,2.79f,0.f,0.471f,
    4.551f,2.007f,1.284f,2.63f,0.905f,0.277f,0.483f,
    {1.693f,1.683f},{0.33755f,0.3515f},{0.275f,0.325f},
    48800.f,1.166f,3370.f,0.781f,65.f,
    {3.08f,2.19f,1.63f,1.29f,1.03f,0.84f,0.69f},7,8,0.081f,
    true,33.f,
    {{{{2.11f,-0.017f,0.012f,0.522f},{0.57f,0.311f,0.432f,0.105f},{1.88f,0.095f,-0.02f,0.103f},{0.42f,0.312f,-0.409f,0.152f},{0.295f,0.489f,-0.423f,1.152f}}},0.095f,false},
    {{1.f,1.055f,1.137f,1.22f},0.94f,{0.4826f,0.508f},
      {0.39f,0.36f},318.f / 3.6f},
    "forgecrest-40", "FORGECREST 40"
};
constexpr CarSpec toyotaSupraA80{
    "Slipwater Six", "TOURING COUPÉ", "RWD / 3.0L TWIN-TURBO I6 / 6MT", "Sequential twin-turbo inline-six with a six-speed manual.", "Slipwater Six vehicle calibration",
    {0.068f,0.117f,0.174f,1.f}, 1565.f,427.1f,4000.f,238.6f,5600.f,770.f,6800.f,
    3.133f,3.28f,0.f,0.53f,
    4.515f,1.81f,1.275f,2.55f,0.95f,0.284f,0.477f,
    {1.52f,1.525f},{0.32165f,0.3179f},{0.235f,0.255f},
    43100.f,1.087f,3010.f,0.593f,70.f,
    {3.827f,2.36f,1.685f,1.312f,1.f,0.793f},6,6,0.155f,
    true,34.f,
    {{{{1.86f,-0.019f,0.014f,0.548f},{0.42f,0.142f,0.416f,0.126f},{1.67f,0.066f,-0.022f,0.131f},{0.32f,0.171f,-0.417f,0.166f},{0.2f,0.377f,-0.414f,1.12f}}},0.13f,false},
    {{1.f,1.055f,1.137f,1.22f},0.94f,{0.4318f,0.4318f},
      {0.3226f,0.3251f},257.5f / 3.6f},
    "slipwater-six", "SLIPWATER SIX"
};
constexpr std::array cars{mustang,gtr,hellcat,nsx,chiron,audi,corvette,supra,nissan350z,classicHatchback,audiRs7,hondaPrelude,toyotaCorolla,hondaCivicFk8,porscheCarrera2,nissanSkylineR34,teslaP100d,nissan300zx,porscheCaymanGt4,mercedesAmgGtR,toyotaSupraA80};
static_assert(cars.size()==legacyCarCount);

// These are gameplay calibrations for geometry-only exports. They never add
// a vehicle to the fleet. Save slots, file order and mesh complexity are unrelated
// to a car's performance. Use the export ID, then its normalized display name.
struct VehicleProfile {
    std::string_view id, name;
    CarClass base;
    float output=1.f, mass=1.f;
};
constexpr VehicleProfile profileFor(const glb::Entry& row) {
    using enum CarClass;
    constexpr VehicleProfile profiles[]{
        {"glb-car-01","CITY CAR A-SEGMENT",ClassicHatchback,.86f,.91f},
        {"glb-car-02","URBAN HATCHBACK",ClassicHatchback},
        {"glb-car-03","COMPACT SEDAN",HondaPrelude,.83f,.98f},
        {"glb-car-04","CROSSOVER",QuarryRs,.82f,1.15f},
        {"glb-car-05","LIFTBACK",HondaPrelude},
        {"glb-car-06","WAGON",QuarryRs,.90f,1.10f},
        {"glb-car-08","NOTCHBACK",QuarryRs},
        {"glb-car-09","MPV",HondaPrelude,1.08f,1.25f},
        {"glb-car-10","WARM HATCH",HondaPrelude,1.12f,.93f},
        {"glb-car-11","FASTBACK COUPE",AsterGts,.84f,.97f},
        {"glb-car-12","SPORT ROADSTER",LumenS4},
        {"glb-car-13","CLUBSPORT HATCH",CalderaR},
        {"glb-car-14","TARGA SPORT",MeridianR6,.94f,1.04f},
        {"glb-car-15","SPORTBACK",AsterGts},
        {"glb-car-16","SPORT COUPE",MeridianR6},
        {"glb-car-17","SHOOTING BRAKE",VesperR,1.f,1.09f},
        {"glb-car-18","BERLINETTA",SolsticeGt},
        {"glb-car-19","GT FASTBACK",CipherGt},
        {"glb-car-20","TRACK COUPE",CalderaR,1.2f,.96f},
        {"glb-car-22","TRACK WIDEBODY",VeloraGt,.94f,1.03f},
        {"glb-car-23","MID SUPER COUPE",ArgentX10},
        {"glb-car-24","DOWNFORCE SPEEDSTER",ArgentX10,1.04f,.88f},
        {"glb-car-25","GT MUSCLE",CamaroV8},
        {"glb-car-26","TIME ATTACK",VeloraGt,1.15f,.90f},
        {"glb-car-27","GT3 ENDURANCE",SolsticeR,.84f,.97f},
        {"glb-car-28","TUNED MUSCLE",CamaroV8,1.31f,1.02f},
        {"glb-car-29","MID GT",VeloraGt},
        {"glb-car-30","ULTIMATE AERO",SolsticeR,1.18f,.95f}
    };
    for (const auto& profile:profiles) if (profile.id==row.stem) return profile;
    for (const auto& profile:profiles) if (profile.name==row.selector) return profile;
    if (row.length<4.05f && row.height>1.3f) return {{},{},ClassicHatchback};
    if (row.height<1.23f && row.width>1.85f) return {{},{},ArgentX10};
    if (row.length>4.75f) return {{},{},AsterGts};
    return {{},{},QuarryRs};
}

CarSpec withMeasuredAerodynamics(CarSpec spec,std::string_view model) {
    const auto found=std::ranges::find(vehicleAeroGeometry,model,&VehicleAeroGeometry::model);
    if (found==vehicleAeroGeometry.end()) throw std::logic_error("Missing aerodynamic geometry for "+std::string(model));
    const auto& geometry=*found;
    auto& surfaces=spec.aero.surfaces;
    const bool winged=geometry.wingSpan>0.f;
    const bool factoryWing=surfaces[AeroRearWing].area>0.f;
    // The projected underside includes exposed suspension and open edges.
    // Use effective areas calibrated for splitters, floors and rear exits.
    const std::array fractions{1.f,winged?.48f:.40f,factoryWing?.61f:.48f,winged?.40f:.29f,1.f};
    for (unsigned part=0;part<AeroPartCount;++part) {
        const auto& measured=geometry.projections[part];
        auto& surface=surfaces[part];
        surface.area=measured.area*fractions[part];
        surface.station=measured.station/spec.length;
        surface.height=spec.ride+measured.height;
    }
    if (winged && !factoryWing) {
        surfaces[AeroFront].coefficient=std::max(surfaces[AeroFront].coefficient,.29f);
        surfaces[AeroFloor].coefficient=std::max(surfaces[AeroFloor].coefficient,.105f);
    }
    auto& wing=surfaces[AeroRearWing];
    wing.span=geometry.wingSpan;
    wing.incidenceDegrees=geometry.wingIncidenceDegrees;
    spec.aero.activeRearWing=spec.aero.activeRearWing && winged;
    for (unsigned side=0;side<spec.aero.sides.size();++side) {
        const auto& panel=geometry.projections[AeroPartCount+side];
        spec.aero.sides[side]={panel.area,{0.f,panel.height,panel.station}};
    }
    const float nominalFrontalArea=spec.width*spec.height*.78f;
    spec.dragArea*=rf::clamp(surfaces[AeroBody].area/nominalFrontalArea,.82f,1.20f);
    return spec;
}

Color playerPaint(std::string_view hex) {
    if (hex.empty()) return jetBlack;
    if (hex.size()!=7 || hex.front()!='#') throw std::invalid_argument("Invalid default body paint");
    unsigned rgb{};
    const auto end=hex.data()+hex.size();
    const auto result=std::from_chars(hex.data()+1,end,rgb,16);
    if (result.ec!=std::errc{} || result.ptr!=end) throw std::invalid_argument("Invalid default body paint");
    // Sidecars use sRGB. Convert once, before the renderer packs its own
    // sqrt-linear pigment reference and target for imported surfaces.
    const auto linear=[](unsigned channel) {
        const float x=float(channel&255u)/255.f;
        return x<=.04045f?x/12.92f:std::pow((x+.055f)/1.055f,2.4f);
    };
    return {linear(rgb>>16u),linear(rgb>>8u),linear(rgb),1.f};
}

void applyPlayerStats(CarSpec& spec,const glb::CarStats& stats) {
    // Use the same values for the simulation, garage, race ratings and audio.
    // Wheels, model-space dimensions and aero surfaces still come from the GLB.
    spec.stats=&stats;
    spec.defaultPaint=playerPaint(stats.defaultColor);
    spec.drivetrain=stats.label;
    spec.description=stats.label;
    spec.brakeTorque*=stats.massKg/spec.mass;
    spec.mass=stats.massKg;
    spec.tank=stats.tank;
    spec.spring=stats.spring;
    spec.electric=stats.layout=="electric";
    spec.turbo=stats.turboBoostBar>0.f;
    spec.upgrades.superchargerBoostBar=stats.superchargerBoostBar;
    spec.cylinders=stats.cylinders;
    spec.torque=stats.torqueNm;
    spec.torqueRpm=stats.torqueRpm;
    spec.powerKw=stats.powerKw;
    spec.powerRpm=stats.powerRpm;
    spec.idle=stats.idle;
    spec.redline=stats.redline;
    spec.frontDrive=stats.frontDrive;
    spec.frontWeight=stats.frontWeight;
    spec.finalDrive=stats.finalDrive;
    spec.reverseRatio=stats.reverseRatio;
    spec.gears=stats.gears;
    spec.gearCount=stats.gearCount;
    spec.shiftSeconds=stats.shiftSeconds;
}

float rideOffset(const CarSpec& spec,unsigned tier) {
    if (!spec.stats)
        return -std::array{0.f,.011f,.022f,.033f}[tier]*rf::clamp(spec.aero.floorClearance/.13f,.38f,1.f);
    // Preserve floor clearance and the damper's compression stop on both axles.
    const float shortest=spec.ride+wheelMountHeight-std::max(spec.radius(true),spec.radius(false));
    const float available=std::max(0.f,std::min(spec.aero.floorClearance-.040f,shortest-.039f));
    return -std::min(available,spec.stats->loweringMm[tier]*.001f);
}
}

const CarSpec& carSpec(CarClass car) {
    if (car==CarClass::Count || retiredConcept(unsigned(car))) throw std::out_of_range("Invalid vehicle model");
    static const auto fleet=[] {
        std::array<CarSpec,carModelCount> result{};
        std::ranges::copy(cars,result.begin());
        for (unsigned i=0;i<importedCatalog.size();++i)
            result[unsigned(factoryCarAt(legacyCarCount+i))]=importedCatalog[i].spec;
        std::ranges::copy(trafficSpecs,result.begin()+firstTrafficVariant);
        for (const auto model:stockCalibrationCars) {
            auto& spec=result[unsigned(model)];
            spec=withMeasuredAerodynamics(spec,model==CarClass::HondaPrelude?"daybreak-20":spec.soundProfile);
        }
        // Geometry supplies the chassis and wheel dimensions. Use a known, fully
        // calibrated powertrain and suspension when the asset has no drivetrain data.
        for (unsigned slot=glb::first;slot<carModelCount;++slot) {
            if (slot>=carCount && slot<firstNpc) continue;
            const auto& row=vehicleEntry(CarClass(slot));
            auto& spec=result[slot];
            const auto profile=profileFor(row);
            const auto base=row.trafficSize==2?CarClass::Portliner:
                            row.trafficSize==1?CarClass::GritlineLorry:profile.base;
            spec=result[unsigned(base)];
            if (row.stem.empty()) continue; // Reserved save slot for a removed asset
            // Keep the calibrated torque curve when only one rating is given.
            const float output=row.powerKw>0.f?row.powerKw/spec.powerKw:
                               row.torqueNm>0.f?row.torqueNm/spec.torque:row.trafficSize?1.f:profile.output;
            const float weight=row.massKg>0.f?row.massKg/spec.mass:row.trafficSize?1.f:profile.mass;
            spec.powerKw=row.powerKw>0.f?row.powerKw:spec.powerKw*output;
            spec.torque=row.torqueNm>0.f?row.torqueNm:spec.torque*output;
            spec.mass=row.massKg>0.f?row.massKg:spec.mass*weight;
            spec.spring*=weight;
            spec.brakeTorque*=weight;
            // A geometry donor's electronic governor belongs to its original
            // drivetrain. Calibrated imports use their own gearing and redline.
            if (glb::statsFor(slot)) spec.upgrades.speedLimit=0.f;
            spec.name=row.name;
            spec.selectorName=row.selector;
            if (row.publicTransport) spec.steeringLockDegrees=45.f; // Rigid low-floor bus rack
            spec.reference=row.publicTransport?"GLB import / public transport":"GLB import / vehicle calibration";
            spec.description=spec.drivetrain;
            spec.color={1,1,1,1};
            const float areaScale=(row.width*row.height)/(spec.width*spec.height);
            spec.dragArea*=areaScale;
            for (auto& surface:spec.aero.surfaces) surface.area*=areaScale;
            spec.length=row.length;
            spec.width=row.width;
            spec.height=row.height;
            spec.halfHeight=row.height*.23f;
            spec.ride=row.ride;
            spec.wheelbase=row.wheelbase;
            spec.frontOverhang=row.overhang;
            spec.axleTrack={row.frontTrack,row.rearTrack};
            spec.wheelRadii={row.frontRadius,row.rearRadius};
            spec.treadWidths={row.frontTread,row.rearTread};
            for (unsigned axle=0;axle<2;++axle) {
                spec.upgrades.rimDiameter[axle]=1.5f*spec.wheelRadii[axle];
                spec.upgrades.brakeDiameter[axle]=1.08f*spec.wheelRadii[axle];
            }
        }
        for (unsigned i=firstTrafficVariant;i<firstNpc;++i)
            result[i]=withMeasuredAerodynamics(result[i],trafficBodies[i-firstTrafficVariant].asset);
        // Apply overrides last so editing a native player never changes NPCs
        // or other models that happen to use that player as a donor chassis.
        for (const auto slot:glb::players)
            if (const auto* stats=glb::statsFor(slot)) applyPlayerStats(result[slot],*stats);
        return result;
    }();
    return fleet.at(unsigned(car));
}
CarClass engineCalibration(CarClass model) {
    // Players own their sound. Traffic can reuse a donor calibration for their engine type.
    if (playableCar(model)) return model;
    if (truckSize(model) || publicTransport(model)) return CarClass::Ironwood57;
    if (activeGlbCar(model)) return profileFor(vehicleEntry(model)).base;
    return vehicleCalibrationFamily(model);
}
unsigned importedCarPrice(CarClass car) {
    return importedCatalog.at(factoryCarIndex(vehicleCalibrationFamily(car))-legacyCarCount).price;
}
std::string_view vehicleAssetStem(CarClass car) {
    car=availableModel(car);
    if (activeGlbCar(car)) return vehicleEntry(car).stem;
    if (trafficVariant(car)) return trafficBodies.at(unsigned(car)-firstTrafficVariant).asset;
    return car==CarClass::HondaPrelude?std::string_view("daybreak-20"):carSpec(car).soundProfile;
}
std::ostream& writeTune(std::ostream& out,const Tune& tune,TuneFormat format) {
    out<<tune.power<<' '<<tune.aero<<' '<<tune.efficiency;
    for (unsigned i=0;i<tunePartCount(format);++i) out<<' '<<unsigned(tune.parts[i]);
    return out;
}
bool readTune(std::istream& in,Tune& tune,TuneFormat format) {
    Tune loaded;
    if (!(in>>loaded.power>>loaded.aero>>loaded.efficiency) || loaded.power>2 || loaded.aero>2 || loaded.efficiency>2)
        return false;
    for (unsigned i=0;i<tunePartCount(format);++i) {
        unsigned tier=0;
        if (!(in>>tier) || tier>=upgradeTiers.size()) return false;
        loaded.parts[i]=static_cast<UpgradeTier>(tier);
    }
    tune=loaded;
    return true;
}
Setup setupFor(const CarSpec& spec,Tune tune) {
    constexpr float outputs[]={1,1.075f,1.155f};
    constexpr float ratios[]={1,1.045f,1.085f};
    constexpr float drag[]={.96f,1,1.047f};
    constexpr float mapping[]={1.035f,1,.91f};
    constexpr float fuel[]={1.15f,1,.77f};
    constexpr float rolling[]={1.03f,1,.87f};
    const unsigned p=std::min(tune.power,2u), a=std::min(tune.aero,2u), e=std::min(tune.efficiency,2u);
    const auto tier=[&](UpgradePart part) { return std::min(unsigned(tune.parts[unsigned(part)]),3u); };
    const auto engine=tier(UpgradePart::Engine),gearbox=tier(UpgradePart::Transmission),brakes=tier(UpgradePart::Brakes);
    const auto tires=tier(UpgradePart::Tires),suspension=tier(UpgradePart::Suspension),body=tier(UpgradePart::Aero);
    const auto factoryBoost=spec.upgrades.superchargerBoostBar;
    const unsigned charger=tier(UpgradePart::Supercharger);
    const float chargerBoost=spec.electric?0.f:spec.turbo?
        std::array{0.f,.13f,.26f,.37f}[charger]:std::array{0.f,.22f,.42f,.57f}[charger];
    return {
        spec.torque*outputs[p]*mapping[e]*spec.upgrades.engineOutput[engine],
        spec.finalDrive*ratios[p]*(e==2?.965f:1)*std::array{1.f,1.027f,1.059f,1.087f}[gearbox],
        spec.dragArea*drag[a]*std::array{1.f,1.01f,1.025f,1.050f}[body],
        float(a)-1.f+std::array{0.f,.20f,.43f,.70f}[body],
        fuel[e]*(1.f+.055f*float(p))*std::array{1.f,1.03f,1.08f,1.16f}[engine],
        rolling[e],
        spec.brakeTorque*std::array{1.f,1.105f,1.22f,1.34f}[brakes],
        spec.grip*std::array{1.f,1.045f,1.10f,1.17f}[tires],
        tires==0?spec.upgrades.factoryWetGrip:std::array{1.f,1.013f,.958f,.863f}[tires],
        spec.spring*std::array{1.f,1.08f,1.19f,1.30f}[suspension],
        spec.shiftSeconds*std::array{1.f,.93f,.83f,.74f}[gearbox],
        static_cast<UpgradeTier>(brakes),static_cast<UpgradeTier>(tires),
        static_cast<UpgradeTier>(suspension),static_cast<UpgradeTier>(body),
        static_cast<UpgradeTier>(engine),static_cast<UpgradeTier>(gearbox),
        rideOffset(spec,suspension),
        std::array{1.f,1.14f,1.28f,1.55f}[brakes],
        spec.electric?0.f:std::array{0.f,.90f,2.30f,3.80f}[tier(UpgradePart::Nitrous)],
        factoryBoost>0.f?factoryBoost:chargerBoost
    };
}
float tunedPowerKw(const CarSpec& spec,const Setup& setup) {
    return spec.powerKw*(tunedPeakTorque(spec,setup)/spec.torque);
}

} // namespace relay
