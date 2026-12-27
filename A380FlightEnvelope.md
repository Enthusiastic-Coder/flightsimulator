# A380 PFD speed envelope

The simulator's Trent 970 model corresponds to the A380-841 engine installation. The limit schedule follows the Airbus A380-800 Flight Deck & Systems Briefing STL 945.1380/05, pp. 1.5–1.6. Display rules and speed relationships come from Airbus A380 FCOM DSC-22-27-10. [EASA A380 type certificate, engine installations](https://www.easa.europa.eu/sites/default/files/dfu/TCDS_EASA_A_110_A380_Iss_16_0.pdf#page=10) · [Airbus systems briefing](https://studylib.net/doc/27103287/a380-briefing-for-pilots-part-2) · [Airbus FCOM](https://studylib.net/doc/27930363/airbus-a380-fcom--part-1-)

| Lever | Configuration | Flap / slat | Current limit when settled | VFE NEXT below FL200 |
| --- | --- | --- | --- | --- |
| 0 | CLEAN | 0° / 0° | 340 KCAS / Mach 0.89 | 263 KCAS |
| 1 | 1 | 0° / 20° | 263 KCAS | 220 KCAS |
| 1 | 1+F | 8° / 20° | 222 KCAS | 220 KCAS |
| 2 | 2 | 17° / 20° | 220 KCAS | 196 KCAS |
| 3 | 3 | 26° / 23° | 196 KCAS | 182 KCAS |
| 4 | FULL | 33° / 23° | 182 KCAS | |

VMAX takes the lowest applicable operating, flap and gear limit. Gear transit and extension apply 250 KCAS or Mach 0.55, whichever is lower. Extension immediately applies the selected flap limit. Retraction retains the limit for the actual surface envelope until both angles enter the next range. This also covers the CONF 1+F to CONF 1 automatic retraction. VFE NEXT follows the next selectable lever detent. The A380 tape uses an airborne gate based on available main-wheel contact geometry, with no separate three-second liftoff timer.

## Simulator estimates

- The display uses ideal subsonic pitot CAS from local pressure and air-relative Mach. The 1 g stall estimate uses local density, actual mass and an 845 m² reference area. The wing-only surrogate uses the A380 polar in `Models/BAA380/A380.afl`, the projected geometry in `BAAirbusA380.body`, its finite-wing correction and the existing high-lift increments. The projected control-device coverage is about 61% of the wing area for each surface type. Actual angles continuously change the lift increment and reference AoA.
- Green Dot uses a clean best-L/D estimate. The induced and wing profile terms come from the geometry and polar. An engineering allowance uses about 1,800 m² of wetted area for the body, nacelles and tail, with an effective skin-friction coefficient of 0.0035. There is no OEI drag schedule. This proxy can exceed the Mach limit at a high mass near the cruise ceiling. [Airbus Green Dot description](https://safetyfirst.airbus.com/app/themes/mh_newsdesk/pdf/safety_first_24.pdf#page=9) · [A380 general dimensions](https://www.aircraft.airbus.com/sites/g/files/jlcbta126/files/2023-12/ac_a380_1223.pdf#page=34)
- S and F use the FCOM approach relationships with their upper VFE caps. VLS uses the nominal 1.23 stall-speed multiplier. The simulator has no VMCL floor, takeoff-specific schedule, separate automatic-retraction VLS factor, speedbrake correction or buffet model for these indications.
- Advisory Alpha Prot and Alpha Max default to Off for the A380. The source margins are 3.5° and 1.5° below the estimated body-axis stall AoA. The predictor uses a linear lift approximation at the current load and stops extrapolating at reference stall. Live display filtering uses a 0.35 s time constant. Replay and export evaluate the sampled frame directly. These thresholds describe simulator cues and provide no flight protection.

### Static examples

Estimated stall / VLS in KCAS at ISA sea level.

| Configuration | 276.8 t | 400 t | 500 t |
| --- | ---: | ---: | ---: |
| CLEAN | 110 / 135 | 132 / 162 | 148 / 181 |
| 1 | 108 / 133 | 130 / 159 | 145 / 178 |
| 1+F | 104 / 128 | 125 / 154 | 140 / 172 |
| 2 | 101 / 124 | 121 / 149 | 135 / 167 |
| 3 | 98 / 120 | 117 / 144 | 131 / 161 |
| FULL | 96 / 118 | 115 / 141 | 128 / 158 |

At 400 t and ISA sea level, the estimate gives Green Dot 245, S 160, F in CONF 2 174 and F in CONF 3 155 KCAS. At FL380, the Mach 0.89 and Mach 0.55 limits convert to approximately 286 and 169 KCAS respectively.

## Runtime verification

Use F11 → Overview to compare the tape markers against lever, actual angles, VFE and VMAX in all six configurations. Check a FULL-to-CLEAN retraction, gear transit, clean cruise, approach and advisory Off/On. Check the same A380 v6 sample after a replay seek and in an MP4 cockpit frame. Older A380 recordings lack the surface channel, so the envelope is omitted while CAS remains available. The current replay aircraft mass supplies the lift-speed estimate because BIN does not store mass. Compare the estimates with the simulator's A380 calibration sweeps, especially Green Dot near the ceiling and stall and advisory AoA across configurations.
