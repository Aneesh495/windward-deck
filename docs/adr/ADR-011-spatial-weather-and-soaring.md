# ADR-011: Spatial 3D Meteorology, Orographic Soaring Lift, and Mountain Wave Modeling

- Status: Accepted
- Date: 2026-12-23
- Context: Soaring gliders (`wd24_albatross`), backcountry bush aircraft, and high-altitude alpine helicopters require realistic vertical airmass motion, freezing-level icing hazards, visibility attenuation, and convective storm cell reflectivity beyond scalar global wind vectors.
- Decision: Build `wd-weather` atop `wd-math` and `wd-scenery`:
  1. `met_grid`: Multi-layer winds aloft interpolation and temperature lapse profiles computing freezing level MSL.
  2. `soaring`: Combines terrain slope gradient projection (ridge lift), spatial thermal updraft/sink annular profiles, and sub-crest rotor shear.
  3. `precipitation` and `sigmet`: Computes Supercooled Liquid Water icing accumulation rates, Koschmieder RVR visibility, and regional AIRMET/SIGMET hazard briefings.
  4. `mountain_waves_and_fronts`: Evaluates standing lee-wave vertical velocities, rotor turbulence indices, and Gaussian convective weather cell reflectivity (dBZ).
- Consequences:
  - Positive: Glider cross-country soaring, carb/pitot/airframe icing, and alpine turbulence emergencies operate from spatial physics fields queried deterministically by `wd-sim` and briefed in `wd-dispatch`.
  - Negative: Convective storm cells remain analytical Gaussian cores rather than full Eulerian mesoscale CFD grids.
