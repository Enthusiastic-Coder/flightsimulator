# Authored reference properties

SI body axes, CG from model origin, inertia about CG in kg m². Rebuild the symmetric tensor using the **signed matrix entries** in the final column. These are source reference values, not a loading envelope.

|Vehicle|kg|CG x,y,z m|Ixx,Iyy,Izz|Ixy,Ixz,Iyz|
|---|---:|---|---|---|
|A320|42800|.00102732,3.88644481,−.982947826|5104543,6558638,2382769|59.2410393,−192.062073,−322454.875|
|A380|276800|−.00657698419,6.37984705,−2.96835423|115029264,179224928,99366464|16361.0293,43649.0234,−480819.656|
|SR22|1400|0,1,−1.45|3000,4650,1800|0,0,0|
|Harrier|8000|−.0216314923,1.9121238,.05476616|136857.359,160755.828,64614.457|623.122131,−1211.83386,5154.53076|
|Audi A8|1833.5|0,.6,−.29|3612.6822,4784.15374,1171.47155|0,0,0|

Trace TrackerAirbusRigidBody.cpp, SR22RigidBody.cpp, HarrierRigidBody.cpp and AudiA8RigidBody.cpp. AircraftMassProperties.h and MassProperties.h support diagnostic loading. The reviewed Airbus tensors preserve a legacy 3× mesh multiplier. SR22 inertia is authored. Scalar mass changes in calibrated runs need not shift CG or scale inertia. In particular 350 t pod studies retain the A380 tensor. The three-aircraft mass audit examined 42,800–62,500, 276,800–500,000 and 1,250–1,632.932532 kg respectively. Check actual fixture state after trim or reset.

For component estimates use mass-weighted CG and sum rotated component tensors plus m[(d·d)I₃−ddᵀ]. Verify symmetry, positive eigenvalues and principal triangle inequalities. Treat estimates as isolated hypotheses until validated. At fixed force a CG shift d changes torque by −d×F. The audit measured maximum error 5.45644e−8 N m. Preserve frame agreement and recording compatibility. See [historical reports](../calibration/CALIBRATION_HISTORY.md).
