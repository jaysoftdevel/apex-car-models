# apex-car-models 0.0.1

Owns vehicle handling, tire contact, suspension, drivetrains, aero, damage, audio mixing, mesh loading, driver models and Blender export tools. It links to apex-world for road and ground data and to game-engine for rigid-body physics and graphics.

Extract into Apex Game Base 0.0.1 alongside apex-world and game-engine. Run build.sh or build.bat for the vehicle library and clean.sh or clean.bat for its standalone outputs.

Run this export from the base workspace to regenerate the active Daybreak 20 mesh.

    blender -b car-assets/authoring/daybreak-20.blend --disable-autoexec --python-exit-code 1 \
      --python apex-car-models/tools/export_vehicle.py -- car-assets/assets/vehicles/daybreak-20.glb

The five concept .blend files are in car-assets/authoring/concepts. Their procedural Blender scripts are in tools/concepts. These concepts are available for authoring.

The projects use an uncompressed Blender 4.3 file with a fresh solid-view workspace. To recover a scene into the same workspace, pass its source and output to `tools/repack_authoring.py` in Blender background mode. `tools/refine_daybreak.py` fits the new bumper covers to an editable Daybreak scene and bakes its runtime GLB.
