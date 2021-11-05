# Known Limitations and Simplifications

Windward Deck prioritizes deterministic fixed-timestep reproducibility, broad multi-class aviation fidelity, and verifiable offline tolerances. The following explicit engineering boundaries apply:

1. **Tabulated vs CFD Aerodynamics**:
   - Aircraft lift, drag, and pitching moments interpolate 1D/2D lookup tables (`wd-aircraft::AeroTables`) with Mach wave-drag rise, rate damping, and Prandtl-style induced drag rather than solving real-time panel methods or Navier-Stokes CFD.
2. **Simplified JSBSim Differential Comparison Envelope**:
   - `wd-sim::jsbsim_ref` evaluates isolated equilibrium/differential test configurations (steady glide ratio, power-off stall onset, climb excess power, coordinated 60-degree turn load factor `1 / cos(phi)`) using deterministic flat terrain and steady ISA atmosphere rather than coupling live external C++ JSBSim IPC sockets during test execution.
3. **Blade-Element Rotor Approximation**:
   - `wd-sim::rotorcraft` models collective disk thrust, coning/flapping tip-path plane tilt, ground effect, main-rotor rotational inertia, anti-torque pedal yaw balance, and VRS descent thresholds rather than individual elastic blade finite-element structural modes.
4. **Regional Scenery Coverage and Vector Detail**:
   - Built-in scenery synthesizes high-resolution DEM terrain, runway/taxiway/apron geometry, approach/PAPI lighting, and key airport structures across 9 airfields in 6 regions and a >150 km stitched corridor (`wd-scenery::corridor`) rather than streaming global petabyte photogrammetry tiles.
5. **Procedural Audio and Text ATC**:
   - Acoustic synthesis (`wd-audio`) generates multi-harmonic propulsion/rotor waveforms, DSP slipstream/rain beds, and GPWS/TCAS/Morse chimes natively without external proprietary sound banks; ATC clearances (`wd-atc`) output structured ICAO/FAA text directives and advisory chimes rather than neural voice synthesis.
6. **Desktop Swapchain vs Headless Render Checks**:
   - Automated acceptance suites exercise offscreen `wgpu` Metal/Vulkan shadow + sky + world pipelines (`GpuRenderer::render_scene_offscreen`) and CPU reference rasterization (`wd-render-soft`) directly; window creation (`winit` event loop + `egui` overlay) requires an active graphical display session.
