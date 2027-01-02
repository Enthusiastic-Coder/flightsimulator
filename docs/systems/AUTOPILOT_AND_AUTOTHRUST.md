# Shared guidance and energy control

## Stage 4G-B • 2027-01-02

See [longitudinal control, trim and recovery candidates](LONGITUDINAL_RECOVERY.md). F0 remains the production feedback path.


Stage 4 is the accepted ordinary configuration. Each Airbus owns its state. Factory Direct, AP off, A/THR off. Explicitly select Normal for guidance. Flight director advice, AP path control and thrust ownership are separate. FCU and F11 use the same commands. A staged target or armed altitude is not active guidance. Verify actual modes after every action.

1. AirbusAutopilot.h captures attitude and existing demand and blends through Normal Law. Off, Requested, Engaging, Engaged and Inhibited describe channel status. Manual takeover or invalid data releases references. Preserve trim, throttle and actuator state. Re-engagement must be deliberate.
2. AirbusGuidance.h maintains independent lateral and vertical modes. TRUE heading from attitude and TRUE track from valid horizontal ground velocity use wrapped error and bounded bank. Selected V/S is signed, altitude MSL. Arm capture toward a selected altitude and observe actual capture then hold. Flight path is achieved through load demand.
3. AirbusAutothrust.h selects CAS or Mach independently. Preserve pilot levers and distinguish actual engine lag from command. Energy monitoring separates selected and effective targets. 3B added optional vertical relief and filtering. 3C added pressure prediction and reserve. Check actual settings. Neither maximum thrust nor reserve guarantees airspeed. Idle may still be excessive on descent.
4. AirbusFCU.h and AirbusAvionics.h present commands, FD and FMA. The Stage 4 suite completed 80 trajectories with 40 identical physical comparisons including eight FD isolation pairs. [Operating guide](COCKPIT_AND_INSTRUMENTS.md).

## Failure references

Keep original disturbed ground-speed launches distinct from matched-airflow and settled wind changes. At low pressure AP eligibility can fail while centred Normal Law and independent A/THR continue. In A320 BASE C, reserve prevention held minimum CAS 109.53 kt with minimum q 1944.25 Pa. Deliberate AP withdrawal still produced 74.84 kt, 18.61° alpha and 45.29° pitch at baseline. Stabiliser bias near −3.57°, nose-up thrust moment near 470–486 kN m and integral saturation leave poor energy recovery. There was remaining physical elevator travel. Protection indication alone does not demonstrate effective unloading.

- 4B pressure-gated experimental unloading improved the 90 s minimum to 91.90 kt but reached only 72.05 kt over 180 s. Higher A380 pressure can coexist with poor VLS margin.
- 4C experimental sustained recovery improved 300 s minima from 72.05 to 103.85 kt and 117.72 to 137.28 kt respectively. A320 missed settling and throttle criteria. A380 ended below VLS.
- 4D experimental phase handover inhibits premature rebound release. At 60 Hz the 350 t peak fell from 36.16 to 5.51 g, yet 240 Hz reached 27.60 g. A380 ended just .017 kt above VLS. Both 600 s high-clearance cases failed. Use F11 comparator selection. Keep experimental recovery paths off for routine flight.
- 4E corrected measurement reporting only. 4F traced actual structural impulse, 4F-B corrected runway support and 4F-C identified passivity and braking problems. These constrain feedback migration and recovery validation before Stage 5 ILS.
