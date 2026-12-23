# apex-car-models 0.0.1

Owns vehicle handling, tire contact, suspension, drivetrains, aero, damage, audio mixing, mesh loading, driver models and Blender export tools. It links to apex-world for road and ground data and to game-engine for rigid-body physics and graphics.

Extract into Apex Game Base 0.0.1 alongside apex-world and game-engine. Run build.sh or build.bat for the vehicle library and clean.sh or clean.bat for its standalone outputs.

Run this export from the base workspace to regenerate the active Daybreak 20 mesh.

    blender -b car-assets/authoring/daybreak-20.blend --disable-autoexec --python-exit-code 1 \
      --python apex-car-models/tools/export_vehicle.py -- car-assets/assets/vehicles/daybreak-20.glb

The five concept .blend files are in car-assets/authoring/concepts. Their procedural Blender scripts are in tools/concepts. These concepts are available for authoring.

The projects use an uncompressed Blender 4.3 file with a fresh solid-view workspace. To recover a scene into the same workspace, pass its source and output to `tools/repack_authoring.py` in Blender background mode. `tools/refine_daybreak.py` fits the new bumper covers to an editable Daybreak scene and bakes its runtime GLB.


## Fleet geometry

Bake the revised geometry from the calibrated vehicle GLBs in Apex Relay 0.0.6. Use Blender with NumPy and SciPy installed.

```bash
blender -b --python tools/rework_calibrated_fleet.py -- /path/to/0.0.6/car-assets/assets/vehicles /path/to/revised-vehicles
```

Generate an editable ground-level Blender scene with `tools/fleet_authoring.py`. Pass the revised GLB and the destination `.blend` path. Its optical locators remain editable with the chassis.

## Fleet surface and finish bake

Run the surface bake from the `apex-car-models` checkout with the calibrated Apex Relay 0.0.14 runtime fleet as input. Use Blender 4.3 or later with NumPy and SciPy.

```bash
blender -b --python-exit-code 1 --python tools/refine_fleet_surfaces.py -- /path/to/0.0.14/car-assets/assets/vehicles /path/to/refined-vehicles
```

The bake keeps the authored wheel mounts, lamp locators, and three geometry levels. It fairs the body panels, repairs missing tire UVs, and embeds small, tileable material maps. The paint textures control roughness while preserving the original color. Windows and fitted lamp covers retain their optical transmission. Solid materials use opaque coverage.

## Career vehicle rating

The `careerCarRating` function derives the displayed score and class from the vehicle model, fitted performance kits and installed finishes. Factory power-to-weight, grip and braking establish the stock score. Each 100 performance points advances the class until the vehicle reaches three classes above stock or Class 20. Fitted kits keep increasing the score at the class cap. Paint and body finishes add score points and leave class eligibility unchanged. The rating is recalculated from existing save data.

## Current vehicle exports

Use the four original scene filenames in `tools/fleet_sources.py`. Each import loads with script execution disabled, removes the studio, aligns the wheelbase and contact plane, and supplies a fitted cockpit. Generate the runtime models in stages using a separate output folder at each step. For each new vehicle, replace SOURCE with the input path and MODEL with the runtime stem.

```sh
blender -b --factory-startup --disable-autoexec --python-exit-code 1 --python tools/prepare_uploaded_fleet.py -- SOURCE raw --authoring ../car-assets/authoring
blender -b --factory-startup --disable-autoexec --python-exit-code 1 --python tools/rework_calibrated_fleet.py -- raw rigged MODEL
blender -b --factory-startup --disable-autoexec --python-exit-code 1 --python tools/refine_fleet_surfaces.py -- rigged surfaced MODEL
blender -b --factory-startup --disable-autoexec --python-exit-code 1 --python tools/bake_common_finishes.py -- surfaced finished
python3 tools/bake_fleet_audio.py ../car-assets/assets/audio/engines --model MODEL
```

Copy the finished GLBs into `../car-assets/assets/vehicles` before rebuilding the aerodynamic projections with `python3 tools/measure_aero_geometry.py ../car-assets/assets/vehicles src/vehicle/aero_geometry.hpp`. The common finish bake accepts previously calibrated models without the revision 2 stamp. It preserves painted wear and existing trim, then generates the same lacquer and tire maps for the entire fleet.
