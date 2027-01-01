# Asset provenance and preservation

All paths are local to the development machine. No source material is included in the handover archive.

## AW109 helicopter candidate

The ADS-B Flight Tracker checkout contains the AW109 under `C:\Project\GIT\qml-qtatcx\adsbmodels\a109`. The `adsbmodels` submodule tracks `a109.obj`, `a109_1.obj` through `a109_5.obj`, matching MTL files and neutral and navy textures. The local tracker build also contains `build\a109-purchased-source\agusta_aw109.obj`. Verify the original licence and derivative asset terms before reuse. Commercial redistribution rights remain unverified.

## Project locations

- `C:\Project\GIT\FlightSimulator` owns current production integrations. CMake checks images, Models, RigidBodies, Scenery, skyboxes, Sounds, Terrain, Textures and Fonts. Inspect source and deployed copies separately. Models includes TrackerA320 and TrackerA380 (base and _1 through _5 OBJ with materials), BAA320, BAA380, SR22, Harrier, AudiA8, AircraftCarrier, GibraltarTower and Heathrow assets. Preserve ArchivedAssets. A historical asset need not be loaded.
- `C:\Project\GIT\FlightSimulator\sdk` is the shared gitlink, pinned and checked out at `5ba6beab8067435905efbfacc5d00b39ad6fe8cd`. Inspect include/jibbs math and geographic helpers, include/HeightData.h and shared graphics helpers. Verify changes in the owning project separately. Do not advance the pointer as part of simulator documentation or calibration.
- Supplied `C:\Project\GIT\qmlatcx` was absent. The tracker checkout found is **`C:\Project\GIT\qml-qtatcx`**. Prefer it for newer mesh, livery, helicopter, airport, navigation and visual-effect research. Examples include adsbmodels/ec135/ec135_5.obj, adsbmodels/a380/a380_1.obj, AirportsCSVfile.cpp, data/runways_ext.csv and data/aviation/aviation-lookup.bin, aviation-metadata.bin, aviation-spatial.bin and aviation-startup.bin. These are reference candidates only. Keep that repository read-only.
- `C:\Project\Models` contains turbosquid\F1\F1.zip and turbosquid\F1\prep\F1.3DS, turbosquid\AHarrier\prep\av8bh2.3ds and av8bh2_3ds.zip one level up, helicopter\Dauphin\zip\Dauphin_Ambulance_3ds.zip and Dauphin_Ambulance_Lwo.zip, Custom\unitrunway.bdf, turbosquid\CityStreetSystem and HighwayStreetInterchange. Preserve original user assets. No confirmed Folkestone racing scene was identifiable by filename. Do not substitute a generic road for the original.

The tracker licenses/license_RPP_ec135.txt names RipPipPip and CC-BY-4.0. Retain author, attribution, changes and licence record. Check the separate R44 and AN124 records. data/aviation/LICENSE contains public-domain language for software. It alone cannot establish all underlying data, model, livery, trademark, texture or commercial distribution rights. Audit each source and dependency before reuse. No permission inferred from local possession.

## Local terrain archive

`C:\Project\Data\World Elevation` holds `SRTM3.zip` (14,049 distinct 1201 × 1201 HGT addresses, including voids) and `SRTM30.zip` (27 coarse DEMs, 60°S to 90°N). `C:\Project\Data\Terrain Data` holds imagery and land-cover layers. Preserve the simulator's separately processed HGT files. Commercial redistribution rights remain unverified. See the local audit at `build/terrain-audit/20261231_201839_569/TerrainAudit.md`.

## Challenge planning

For [future challenges](gameplay/FLIGHT_CHALLENGES.md), review C:\Project\Models and C:\Project\GIT\qml-qtatcx for scenery, aircraft, AW109 and ADS-B navigation candidates. The identified Formula car asset is `C:\Project\Models\turbosquid\F1\prep\F1.3DS`. The Folkestone racing scenery remains unidentified. Verify licensing and commercial redistribution rights before any import or release.

## Recovered RingRoad • Stage 4F-L

RingRoad.h contains the inactive procedural generator. QtSimulatorWindow.cpp retains the commented presets. The new StuntRoad.h and StuntLab.cpp reuse images/Roads/road_doubleyellow_512.png from the normal installation. The proving ground is anchored at 51.440° N, 0.435° W, 65 m. C:\Project\Models\Custom\unitrunway.bdf is a runway candidate with no evidence of the recovered loop. No terrain import. [Controls](gameplay/VEHICLE_PROVING_GROUND.md).
