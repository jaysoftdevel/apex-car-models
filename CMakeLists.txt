add_library(relay-vehicles STATIC
    src/car_rating.cpp
    src/career_head_art.cpp
    src/driver_art.cpp
    src/driver_clothing_mesh.cpp
    src/driver_fit.cpp
    src/driver_head_mesh.cpp
    src/front_seat_rails.cpp
    src/paint_finishes.cpp
    src/vehicle.cpp
    src/vehicle/aerodynamics.cpp
    src/vehicle/catalog.cpp
    src/vehicle/damage.cpp
    src/vehicle/suspension.cpp
    src/vehicle_art.cpp
    src/vehicle_audio.cpp
    src/vehicle_fitment.cpp
    src/vehicle_internals.cpp
    src/vehicle_lamps.cpp
    src/workshop.cpp)
target_include_directories(relay-vehicles PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}/src")
target_link_libraries(relay-vehicles PUBLIC relay-world)


relay_warnings(relay-vehicles)
