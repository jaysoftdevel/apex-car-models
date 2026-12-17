"""Source selection and dimensional calibration for the supplied cars."""

from dataclasses import dataclass
from math import pi


@dataclass(frozen=True)
class Source:
    id: str
    label: str
    filename: str
    color: tuple
    turn: float
    anchor: str
    # In oriented source coordinates, measured at the two axles and at the tire contact plane.
    front: float
    rear: float
    side: float
    ground: float
    # Body dimensions, wheelbase, track widths, rolling radii and tread widths in SI metres.
    size: tuple
    axle: float
    tracks: tuple
    tires: tuple
    tread: tuple
    ride: float
    spokes: int
    cabin: str
    position: float
    select: tuple = ()
    omit: tuple = ()
    all_wheels: tuple = ()
    metal: float = .56


SOURCES = (
    Source("quarry-rs","Quarry RS","CAR.blend",(.023,.126,.372),0.,"Car_Blue",
           -2.760,.259,-.180,14.642,(4.52,1.81,1.37),2.74,(1.54,1.55),(.326,.329),(.235,.245),.527,
           6,"touring",.13,("Car_Blue",),all_wheels=("TireFD","TireFP","TireRD","TireRP")),
    Source("ironwood-57","Ironwood 57","American+Muscle.blend",(.23,.042,.024),0.,"Body_body_0",
           -1.60,1.16,.009,.001,(4.88,2.04,1.37),2.76,(1.74,1.74),(.330,.346),(.255,.275),.546,
           5,"authored",-.10,omit=("Plane","Badges*","Numberplate*","Wheel_*","brakes_*","Suspension_*")),
    Source("meridian-r6","Meridian R6","Sport car.blend",(.31,.336,.36),0.,"Body",
           -2.108,4.829,-.190,.762,(4.51,1.96,1.25),2.62,(1.63,1.66),(.335,.351),(.249,.281),.482,
           10,"authored",.17,omit=("Studio","light plane*","wheels")),
    Source("velora-gt","Velora GT","Sport+car+-+gta+v.blend",(.63,.203,.024),0.,"front glass.003",
           -1.40,2.45,-.235,-.485,(4.60,2.03,1.19),2.77,(1.76,1.76),(.333,.352),(.265,.302),.480,
           7,"track",.11,("front glass.003","Plane.014"),all_wheels=("break pad.*",)),
    Source("cipher-gt","Cipher GT","Sport_Car.blend",(.46,.081,.145),0.,"CarGeo",
           -1.350,1.533,0.,0.,(4.66,1.98,1.24),2.70,(1.69,1.73),(.335,.349),(.260,.290),.478,
           9,"track",.15,("CarGeo",)),
    Source("argent-x10","Argent X10","Venero.blend",(.045,.327,.279),0.,"CarBody",
           .625,2.072,.579,0.,(4.46,2.00,1.14),2.69,(1.72,1.71),(.334,.354),(.260,.305),.469,
           10,"track",.13,omit=("Plane","Logo","*Registration","Wheel_ADV*")),
    Source("vesper-r","Vesper R","car(1).blend",(.215,.091,.34),pi/2,"Plane",
           -11.94,12.58,.05,-.10,(4.61,1.93,1.29),2.86,(1.62,1.63),(.337,.350),(.25,.275),.50,
           8,"touring",.12,("Cylinder.001","Plane","Plane.001","Plane.002","Plane.003","Plane.005",
                             "Plane.006","Plane.007","Plane.008","Plane.013","Plane.016")),
    Source("emberline-s","Emberline S","car+sene.2.blend",(.78,.65,.41),pi/2,"Cube.006",
           -1.38,1.33,0.,0.,(4.63,1.95,1.31),2.71,(1.57,1.59),(.315,.331),(.235,.255),.505,
           6,"touring",.13,("Cube","Cube.001","Cube.004","Cube.005","Cube.006",
                           "Plane.001","Plane.010","Plane.017","Plane.033","SurfPatch")),
    Source("caldera-r","Caldera R","upload+07.blend",(.076,.224,.563),pi/2,"hood ",
           -1.36,1.20,0.,0.,(4.32,1.86,1.27),2.56,(1.46,1.46),(.327,.333),(.230,.245),.490,
           5,"track",.10,omit=("Airstem*","Bolt*","Brake_rotor*","Calipers*","Plane.00*",
                              "Roundcube*","The_Rim*","Rim*","Cube.004")),
)

ASTER_GTS = Source(
    "aster-gts", "Aster GTS", "coupe+car.blend", (.036,.162,.178), -.03722393, "Plane.035",
    -.75506127, 2.71702895, -.34162751, -.03270645,
    (4.77,1.98,1.38), 2.79, (1.535,1.535), (.340,.340), (.270,.275), .517,
    8, "touring", .12,
    omit=("Text*", "Cube.008", "Circle.001", "Circle.006", "Plane.005", "Plane.023",
          "Plane.038", "Plane.043", "Plane.055"),
)

UPLOAD_NAMES = {
    "Sport car(1).blend": "Sport car.blend",
    "Sport+car+-+gta+v(1).blend": "Sport+car+-+gta+v.blend",
}


def source_for(filename):
    preferred = UPLOAD_NAMES.get(filename, filename)
    for source in (*SOURCES, ASTER_GTS):
        if source.filename == preferred:
            return source
    raise ValueError(f"No car extraction profile for {filename}")
