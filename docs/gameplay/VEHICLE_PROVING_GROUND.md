# Heathrow vehicle proving ground

At Heathrow open F11 and select **Vehicle Proving Ground** at the right end of the tab strip. Use the tab arrows on narrow windows. Show the facility to preview the mesh. A placement selects the Audi. Changes to the preset or ramp take effect at the next placement. The tab fields are launch settings, not measurements. Watch the readouts below the plot for live values.

1. Choose **Original 15 m / 1 deg**, **Loop side**, and **100.8 km/h**. Press **Run loop test**. Keep the controls neutral. For an inverted cockpit view choose **Driver**. The entry heading includes 2° of lead for this curved approach. The authored exit still climbs.
2. For the loop, ramp and landing in one coast choose **Comparison 30 m**, ramp **15**, speed **136.8 km/h**. Use **Run loop test**. At **108 km/h** on this loop the Audi falls away. **Loop overview** shows the nearby banked runway. **Heathrow overview** shows the wider site.
3. Choose **Launch** or **Landing**, **108 km/h**, **15** and **Run jump test** to start 65 m before the ramp. The camera stays at its observation station. Reset before the car reaches the landing edge.
4. Resets place the Audi at the chosen speed and pause. **Start stationary** starts on the long straight at zero speed. Use normal Audi controls, I forward, M reverse, B progressive brake, Shift+B full brake, and mouse steering when enabled. Re-centre the pointer when returning focus. Manual runs remain sensitive to steering and timestep.
5. Unchecking the facility removes its support immediately. Pause first and return to ordinary vehicle placement. The experiment is off by default. Recordings store vehicle motion only. Recreate the same road before viewing. Do not infer historical wheel forces from replay.

The side plot shows actual path in yellow, suspension probes in cyan, loaded patches and surface normals in green and unloaded probes in red. Arc is the last loaded strip parameter, not a reliable progress measure during falls. Peak height is measured above the facility datum. The first impact window begins on wheel recovery after more than 0.1 s of zero wheel load. Roof forces are separate.

## Programme

| Stage | Facility | Status |
|---|---|---|
| VP1 | Circular banked runway | Existing 4F-B |
| VP2 | Vertical loop and inverted road | 4F-L experimental |
| VP3 | Vehicle jump and landing | 4F-L experimental |
| VP4 | Corkscrew and twisted roads | Future |
| VP5 | Gradient and hill-climb facility | Future |
| VP6 | Braking and slalom course | Future |
| VP7 | Uneven-road suspension testing | Future |
| VP8 | Structural impact experiments | Future |
| VP9 | Vehicle challenge scoring | Future |
| VP10 | Formula racing vehicle validation | Future |

See [roadmap](../DEVELOPMENT_ROADMAP.md) and [issues](../KNOWN_ISSUES.md). The three RingRoad presets preserve different historical inputs. The coarse 10 m crossing can falsely engage a later surface. The 50 m preset runs out of lateral room in the nominal sweep. Neither is an accepted benchmark.
