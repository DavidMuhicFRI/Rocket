# Missing Files Audit

This repository has been cleaned into a Unity-style `Assets/RocketSim` layout, but it is currently an exported asset/code snapshot rather than a complete Unity project.

## Missing For A Complete Unity Project

1. `ProjectSettings/`
   - Required for Unity version, graphics/render pipeline settings, build settings, input settings, tags/layers, quality settings, and editor configuration.
   - Without this folder, another machine may open the files with different project defaults.

2. `Packages/manifest.json` and `Packages/packages-lock.json`
   - Required to restore exact Unity package dependencies.
   - The code references ML-Agents, Unity Inference Engine, TextMeshPro, UI Toolkit, and likely URP.

3. Scene files
   - No `*.unity` scene exists in the repository.
   - A scene should wire together `TrainingAreaManager`, camera/HUD objects, `UIDocument`, prefabs, lighting, and any global simulation objects.

4. Non-script `.meta` files
   - Existing script `.meta` files are present and should preserve script component GUIDs.
   - `Rocket.mat.meta` was recreated because `TrainingAreaUpgraded.prefab` references its GUID directly.
   - The remaining prefabs, materials, textures, and USS file are missing their original `.meta` files.
   - This is important because Unity references assets by GUID, not path.

5. Missing prefab sources
   - `TrainingAreaDummy.prefab` references a source prefab with GUID `4b8b53b4e9efa434f9d738b62bf7c5eb`.
   - `TrainingAreaUpgraded.prefab` contains a nested/source prefab reference with GUID `4dc79d0dcdb3f3d45bceb7a662560010`.
   - Those source prefab assets or their original `.meta` files are not currently present.

6. Trained inference models
   - Runtime inference expects models at `Assets/RocketSim/Resources/Models/<runId>.onnx`.
   - No model artifacts are currently included.

7. Training results
   - Training and UI code reads/writes run configs and results under `results/`.
   - These outputs are normally not committed unless you include a small curated example.

## Recommended Next Step

Copy the original Unity project folders into this repository in this order:

1. `ProjectSettings/`
2. `Packages/`
3. Original `.meta` files for all assets
4. Main `*.unity` scene files
5. Any base prefabs referenced by the exported prefabs
6. Optional demo model or screenshots for the CV

Do not commit `Library/`, `Temp/`, `Obj/`, `Logs/`, or `UserSettings/`.
