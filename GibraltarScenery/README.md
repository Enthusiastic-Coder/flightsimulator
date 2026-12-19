# Gibraltar scenery review package — LXGB (19 December 2026)

Prepared against the supplied AeroControlSurface.zip C++ snapshot. Not a built or tested
FlightSimulator runtime; review against the current native Windows checkout before applying.

## Contents
- GibraltarScenery.patch: six-file integration draft, including header-only layout and tower.
- GibraltarLayout.h: independent copy for review and unit testing (also in patch).
- test_layout.cpp: standalone C++17 geometry and light distribution test.
- Textures: original runway and apron artwork, no reuse of satellite runway strips.
- generate_textures.py: reproducible texture generator (Pillow).
- Models/GibraltarTower: original supplied generic OBJ/MTL and all accompanying textures.

## Geometry and source references
Gibraltar AIP LXGB AD 2.12, 2.14, 2.19 and aerodrome/lighting charts published by
UK military AIP: https://www.aidu.mod.uk/ (consult Gibraltar AIP package for effective amendments).
Runway 09/27 physical length 1798 m, width 45 m, true headings 87.50/267.50.
Published threshold 09 36.1508805556, -5.3581000000; threshold 27
36.1514694444, -5.3411694444. Nominal LDA 1528 m. Nominal displaced threshold
positions are 133 and 1661 m measured westward from the calculated east physical
end (36.1515276131, -5.3396765779). Local tangent solution differs from published
threshold coordinates by about 2 m. These are simulated pavement positions, not a
survey or navigation product. Check terrain registration visually.
TORA 1666 m (09) and 1662 m (27); red end light offsets are modelled separately
using published chart offsets 91 m beyond western threshold and 61 m beyond
eastern threshold.

- White runway edge lights, green threshold lights and wingbars, red end lights.
- Simplified steady 300 m SALS at each end, including lights on simulated over-water
  supports; no Heathrow-style inset centreline, touchdown zone or sequential flash arrays.
- PAPI left and right, 3 degree nominal slope, MEHT 31 ft.
- Blue lights on provisional taxi routes. AIP taxiway width 19 m; A–E route and apron
  footprints are schematic, not surveyed, and must be checked against existing imagery.
- No invented ILS. Existing Heathrow geometry and lighting remain untouched.
- Actual RWY09 locator strobes/buoy and any damaged or temporarily unavailable lights
  remain unmodelled; this is a simplified representation, not a perfect replica.
- Tower mapped approximate position 36.15259, -5.34813, from OpenStreetMap contributors
  (https://www.openstreetmap.org/?mlat=36.15259&mlon=-5.34813#map=19/36.15259/-5.34813).
  The supplied generic tower is 32 m tall at unit scale; actual tower height and
  orientation not established. Ground placement uses the existing terrain query.
- No road crossing model or new terrain flattening; artwork is illustrative.

## Integration (later, after reviewing current checkout)
The package is intended to live in FlightSimulator/GibraltarScenery, alongside
the A320HighLift and SR22Physics review packages. Keep the SDK and ADSB tracker
untouched; no shared component refactor. From the FlightSimulator root:
  git apply --check GibraltarScenery/GibraltarScenery.patch
  git apply GibraltarScenery/GibraltarScenery.patch
  Copy-Item .\GibraltarScenery\Textures\*.png .\Textures\ -Force
  Copy-Item .\GibraltarScenery\Models\GibraltarTower .\Models\ -Recurse -Force

If patch context differs, port it manually without discarding intervening changes.
Do not commit review folder duplicates if only integrated output is needed.

## Verification
g++ -std=c++17 -Wall -Wextra -Werror GibraltarScenery/test_layout.cpp -o lxgbtest
./lxgbtest

Standalone tests passed. Patch checked against supplied source snapshot and all
tower material texture paths present. Full build was not possible: no SDK,
CMake checkout, Windows Qt environment or terrain assets supplied. For integration,
verify both approaches daytime and night, tower elevation, terrain/runway alignment,
PAPI indications, taxiway and apron overlap, RWY control, and repeatedly switch
EGLL/LXGB. Retain original carrier, aircraft starts and all flight dynamics.
