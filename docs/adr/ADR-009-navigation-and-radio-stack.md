# ADR-009: Regional NAVAID Database, Dual Radio Stack, and Wind-Triangle Flight Planning

- Status: Accepted
- Date: 2026-12-22
- Context: Civilian instrument and VFR cross-country training requires realistic VOR/DME, ILS localizer/glideslope deviation needles, airport radio frequencies, and wind-corrected flight plan legs anchored to WGS84 coordinates.
- Decision: Create `wd-nav` with a regional NAVAID catalog across all six operating areas (`PAE/IPAE/SEA`, `SFO/ISQL`, `DBL/IASE`, `ACK/IACK`, `FLG/ISEZ`, `JNU/SSR`), a validated `NavComRadioStack` rejecting invalid frequencies and non-octal transponder codes before mutating state, real slant-range DME and `+-2.5 deg` ILS / `+-10 deg` VOR CDI solvers, and a `FlightPlan` builder computing wind-triangle headings, groundspeed, fuel burn, cross-track error (`XTK`), and 3:1 Top-of-Descent cues.
- Consequences:
  - Positive: Both cockpit HSI/CDI instruments and CLI flight-planning queries compute identical navigation geometry directly on WGS84 geodetic coordinates.
  - Negative: Radio line-of-sight uses nominal service-volume range rather than terrain-raycasted VHF shadow masking.
