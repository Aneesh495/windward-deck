//! Shared SimulatorSession wiring physics, scenery streaming, controls, cockpit, missions, and telemetry.

use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;
use std::time::Instant;
use wd_aircraft::{
    compute_performance_card, get_aircraft_by_id, liveries_for_aircraft, AircraftLivery,
    AircraftSpec, CockpitPanelSpec, GltfAsset, PerformanceCard, ShippedAircraftId,
    WeightBalanceEvaluation, WeightBalanceManifest,
};
use wd_atc::{
    evaluate_tcas, AtcController, AtcInstruction, RunwayIncursionAlert, TcasAdvisory,
    TrafficPatternManager,
};
use wd_audio::{AudioMixTelemetry, ProceduralAudioEngine};
use wd_cockpit::{
    AccessibilitySettings, AvionicsSuite, CameraMode, CasManager, ChecklistPhase, ChecklistState,
    CockpitCamera, CockpitInstruments,
};
use wd_logbook::PilotLogbook;
use wd_controls::{
    CalibrationWizard, ControlAxis, ControlBindingProfile, ControllerHealthMonitor,
    ControllerStatus, FlightRecorder, FlightReplay, HeadLookState,
};
use wd_math::DVec3;
use wd_missions::{
    get_mission_by_id, AutoFlightPilot, CampaignProgress, FlightDebrief, FlightDebriefTracker,
    MissionOutcome, MissionRunner, MissionSpec,
};
use wd_nav::{
    radio_frequencies_for_airport, AirwayNetwork, AtisBroadcast, NavComRadioStack, RoutePlanSummary,
    ToFromFlag,
};
use wd_render_gpu::{build_scene_buffers_with_wind, GpuSceneData};
use wd_scenery::{
    get_airport_by_icao, render_offline_map_rgba, AirportSpec, OfflineMapStyle, PapiIndication,
    SceneryWorld, SkyLightingState, StreamingBudget, TerrainStreamer, TimeOfDayPreset,
    WeatherCondition, WeatherPreset,
};
use wd_sim::{ControlInputs, DigitalAutopilot, FlightSimulator, SimProfile, FIXED_SIM_DT};

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum SessionMode {
    FreeFlight,
    Mission,
    ReplayPlayback,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize, Default)]
pub struct FramePacingMetrics {
    pub last_sim_step_ms: f64,
    pub worst_sim_step_ms: f64,
    pub last_stream_update_ms: f64,
    pub worst_stream_update_ms: f64,
    pub last_render_ms: f64,
    pub worst_render_ms: f64,
    pub total_frames: u64,
}

pub struct SimulatorSession {
    pub mode: SessionMode,
    pub paused: bool,
    pub auto_pilot_assist: bool,
    pub spec: AircraftSpec,
    pub gltf_asset: GltfAsset,
    pub cockpit_panel: CockpitPanelSpec,
    pub airport: AirportSpec,
    pub world: SceneryWorld,
    pub streamer: TerrainStreamer,
    pub weather: WeatherCondition,
    pub lighting: SkyLightingState,
    pub sim: FlightSimulator,
    pub inputs: ControlInputs,
    pub binding_profile: ControlBindingProfile,
    pub controller_health: ControllerHealthMonitor,
    pub calibration_wizard: CalibrationWizard,
    pub head_look: HeadLookState,
    pub camera: CockpitCamera,
    pub instruments: CockpitInstruments,
    pub checklist: ChecklistState,
    pub a11y: AccessibilitySettings,
    pub avionics: AvionicsSuite,
    pub cas: CasManager,
    pub logbook: PilotLogbook,
    pub radio_stack: NavComRadioStack,
    pub airway_network: AirwayNetwork,
    pub active_route: Option<RoutePlanSummary>,
    pub atis: AtisBroadcast,
    pub wb_manifest: WeightBalanceManifest,
    pub livery: AircraftLivery,
    pub digital_ap: DigitalAutopilot,
    pub atc: AtcController,
    pub traffic_mgr: TrafficPatternManager,
    pub last_tcas: TcasAdvisory,
    pub last_incursion: RunwayIncursionAlert,
    pub audio: ProceduralAudioEngine,
    pub last_audio_mix: Option<AudioMixTelemetry>,
    pub mission_runner: Option<MissionRunner>,
    pub debrief_tracker: FlightDebriefTracker,
    pub last_debrief: Option<FlightDebrief>,
    pub last_mission_outcome: Option<MissionOutcome>,
    pub campaign_progress: CampaignProgress,
    pub recorder: Option<FlightRecorder>,
    pub active_replay: Option<FlightReplay>,
    pub replay_tick_cursor: usize,
    pub track_history_ned: Vec<DVec3>,
    pub kollsman_inhg: f64,
    pub pacing: FramePacingMetrics,
    sim_accum_s: f64,
}

impl SimulatorSession {
    pub fn new(
        aircraft_id: ShippedAircraftId,
        airport_icao: &str,
        profile: SimProfile,
        weather_preset: WeatherPreset,
        time_of_day: TimeOfDayPreset,
        spawn_on_parking_stand: bool,
    ) -> Result<Self, String> {
        let spec = get_aircraft_by_id(aircraft_id.as_str()).map_err(|e| e.to_string())?;
        let gltf_asset = GltfAsset::generate_for_aircraft(&spec).map_err(|e| e.to_string())?;
        let cockpit_panel = CockpitPanelSpec::for_aircraft(&spec);
        let airport = get_airport_by_icao(airport_icao).map_err(|e| e.to_string())?;
        let world = SceneryWorld::for_airport(airport.clone());
        let rwy = airport.primary_runway();
        let weather = WeatherCondition::from_presets(
            weather_preset,
            time_of_day,
            rwy.end_a.heading_true_deg,
        );
        let lighting = weather.compute_lighting();

        let mut sim = FlightSimulator::new(
            spec.clone(),
            profile,
            weather.atmosphere,
            weather.wind.clone(),
            2026,
        )
        .map_err(|e| e.to_string())?;

        if spec.family.is_rotorcraft() {
            if let Some(pad) = airport.helipads.first() {
                sim.place_on_ground(pad.north_m, pad.east_m, rwy.end_a.heading_true_deg, &world, true);
            } else {
                sim.place_on_ground(0.0, 0.0, rwy.end_a.heading_true_deg, &world, true);
            }
        } else if spawn_on_parking_stand && !airport.parking_stands.is_empty() {
            let stand = &airport.parking_stands[0];
            sim.place_on_ground(stand.north_m, stand.east_m, stand.heading_true_deg, &world, true);
        } else {
            let hdg = rwy.end_a.heading_true_deg;
            let n = rwy.end_a.threshold_north_m + hdg.to_radians().cos() * 45.0;
            let e = rwy.end_a.threshold_east_m + hdg.to_radians().sin() * 45.0;
            sim.place_on_ground(n, e, hdg, &world, true);
        }

        let mut streamer = TerrainStreamer::new(StreamingBudget::default());
        streamer.preload_around(&world, sim.state.pos_ned_m);

        let inputs = ControlInputs::default();
        let checklist_phase = if spec.family.is_rotorcraft() {
            ChecklistPhase::HelicopterHoverAndAutorot
        } else {
            ChecklistPhase::BeforeTakeoff
        };
        let mut checklist = ChecklistState::for_aircraft(&spec, checklist_phase);
        checklist.update_from_sim(&spec, &sim.state, &sim.last_telemetry, &inputs);

        let mag_var = airport.datum.approx_mag_variation_deg();
        let papi = Some(rwy.evaluate_papi(sim.state.pos_ned_m));
        let instruments = CockpitInstruments::update_from_sim(
            None,
            &spec,
            &sim.state,
            &sim.last_telemetry,
            &inputs,
            mag_var,
            29.92,
            papi,
            ControllerStatus::KeyboardFallbackOnly,
            FIXED_SIM_DT,
        );

        let mut camera = CockpitCamera::default();
        camera.tower_pos_ned = airport.tower_ned_m;
        camera.mode = CameraMode::ExternalChase;

        let recorder = Some(FlightRecorder::start(&airport.icao, &sim));
        let wb_manifest = WeightBalanceManifest::default_for_aircraft(&spec);
        let avionics = AvionicsSuite::for_aircraft(&spec);
        let freqs = radio_frequencies_for_airport(&airport.icao);
        let mut radio_stack = NavComRadioStack::default();
        radio_stack.com1_active_mhz = freqs.tower_mhz;
        radio_stack.com1_standby_mhz = freqs.atis_mhz;
        let airway_network = AirwayNetwork::build_catalog();
        let atis = AtisBroadcast::generate(&airport, &weather, 0, &[]);
        let livery = liveries_for_aircraft(&spec).into_iter().next().unwrap();
        let digital_ap = DigitalAutopilot::default();
        let atc = AtcController::new(airport.clone(), &livery.registration, &atis.info_letter);
        let traffic_mgr = TrafficPatternManager::seed_for_airport(airport.clone());
        let last_tcas = evaluate_tcas(sim.state.pos_ned_m, sim.state.vel_ned_mps, &traffic_mgr.traffic);
        let last_incursion = traffic_mgr.check_ownship_runway_incursion(
            sim.state.pos_ned_m,
            sim.state.on_ground,
            false,
        );

        Ok(Self {
            mode: SessionMode::FreeFlight,
            paused: false,
            auto_pilot_assist: false,
            spec,
            gltf_asset,
            cockpit_panel,
            airport,
            world,
            streamer,
            weather,
            lighting,
            sim,
            inputs,
            binding_profile: ControlBindingProfile::default_hotas(),
            controller_health: ControllerHealthMonitor::default(),
            calibration_wizard: CalibrationWizard::new(),
            head_look: HeadLookState::default(),
            camera,
            instruments,
            checklist,
            a11y: AccessibilitySettings::default(),
            avionics,
            cas: CasManager::default(),
            logbook: PilotLogbook::new("Windward Pilot", "WD-PIC-001"),
            radio_stack,
            airway_network,
            active_route: None,
            atis,
            wb_manifest,
            livery,
            digital_ap,
            atc,
            traffic_mgr,
            last_tcas,
            last_incursion,
            audio: ProceduralAudioEngine::new(),
            last_audio_mix: None,
            mission_runner: None,
            debrief_tracker: FlightDebriefTracker::new(),
            last_debrief: None,
            last_mission_outcome: None,
            campaign_progress: CampaignProgress::new(),
            recorder,
            active_replay: None,
            replay_tick_cursor: 0,
            track_history_ned: Vec::new(),
            kollsman_inhg: 29.92,
            pacing: FramePacingMetrics::default(),
            sim_accum_s: 0.0,
        })
    }

    pub fn load_mission(&mut self, mission_id: &str) -> Result<(), String> {
        let mission: MissionSpec = get_mission_by_id(mission_id).map_err(|e| e.to_string())?;
        let runner = MissionRunner::start(mission.clone()).map_err(|e| e.to_string())?;
        self.spec = runner.sim.spec.clone();
        self.gltf_asset = GltfAsset::generate_for_aircraft(&self.spec).map_err(|e| e.to_string())?;
        self.cockpit_panel = CockpitPanelSpec::for_aircraft(&self.spec);
        self.airport = runner.airport.clone();
        self.world = runner.world.clone();
        self.sim = runner.sim.clone();
        let rwy = self.airport.primary_runway();
        self.weather = WeatherCondition::from_presets(
            mission.weather,
            mission.time_of_day,
            rwy.end_a.heading_true_deg,
        );
        self.lighting = self.weather.compute_lighting();
        self.streamer = TerrainStreamer::new(StreamingBudget::default());
        self.streamer.preload_around(&self.world, self.sim.state.pos_ned_m);
        self.camera.tower_pos_ned = self.airport.tower_ned_m;
        self.mode = SessionMode::Mission;
        self.wb_manifest = WeightBalanceManifest::default_for_aircraft(&self.spec);
        self.livery = liveries_for_aircraft(&self.spec).into_iter().next().unwrap();
        self.digital_ap = DigitalAutopilot::default();
        self.atc = AtcController::new(self.airport.clone(), &self.livery.registration, &self.atis.info_letter);
        self.traffic_mgr = TrafficPatternManager::seed_for_airport(self.airport.clone());
        self.avionics = AvionicsSuite::for_aircraft(&self.spec);
        self.atis = AtisBroadcast::generate(&self.airport, &self.weather, 0, &[]);
        self.debrief_tracker = FlightDebriefTracker::new();
        self.last_debrief = None;
        self.last_mission_outcome = None;
        self.track_history_ned.clear();
        self.recorder = Some(FlightRecorder::start(&self.airport.icao, &self.sim));
        self.mission_runner = Some(runner);
        Ok(())
    }

    pub fn switch_free_flight(
        &mut self,
        aircraft_id: ShippedAircraftId,
        airport_icao: &str,
        profile: SimProfile,
        weather_preset: WeatherPreset,
        time_of_day: TimeOfDayPreset,
        spawn_on_parking_stand: bool,
    ) -> Result<(), String> {
        let next = Self::new(
            aircraft_id,
            airport_icao,
            profile,
            weather_preset,
            time_of_day,
            spawn_on_parking_stand,
        )?;
        let saved_progress = self.campaign_progress.clone();
        let saved_a11y = self.a11y;
        let saved_bindings = self.binding_profile.clone();
        *self = next;
        self.campaign_progress = saved_progress;
        self.a11y = saved_a11y;
        self.binding_profile = saved_bindings;
        Ok(())
    }

    pub fn set_weather_and_time(&mut self, weather: WeatherPreset, time: TimeOfDayPreset) {
        let rwy_hdg = self.airport.primary_runway().end_a.heading_true_deg;
        self.weather = WeatherCondition::from_presets(weather, time, rwy_hdg);
        self.lighting = self.weather.compute_lighting();
        self.sim.atmosphere = self.weather.atmosphere;
        self.sim.wind = self.weather.wind.clone();
        if let Some(runner) = &mut self.mission_runner {
            runner.sim.atmosphere = self.weather.atmosphere;
            runner.sim.wind = self.weather.wind.clone();
        }
        self.atis = AtisBroadcast::generate(&self.airport, &self.weather, 0, &[]);
    }

    pub fn plan_route_to(&mut self, dest_icao: &str, cruise_alt_ft: f64) -> Result<(), String> {
        let tas = self.spec.limits.vno_kt.max(100.0) * 0.85;
        let route = self
            .airway_network
            .plan_airway_route(
                &self.airport.icao,
                dest_icao,
                cruise_alt_ft,
                tas,
                &self.spec,
                &self.weather.wind,
            )
            .map_err(|e| e.to_string())?;
        self.active_route = Some(route);
        Ok(())
    }

    pub fn current_weight_balance(&self) -> WeightBalanceEvaluation {
        let s = &self.active_sim().state;
        self.wb_manifest
            .evaluate(&self.spec, s.fuel_left_kg, s.fuel_right_kg, s.fuel_aux_kg)
    }

    pub fn current_performance_card(&self) -> PerformanceCard {
        let sim = self.active_sim();
        let atm = sim.atmosphere.sample(self.airport.elevation_m);
        let hw = self.weather.wind.surface_speed_mps * wd_math::MPS_TO_KT;
        compute_performance_card(
            &self.spec,
            sim.spec
                .mass
                .total_mass_kg(sim.state.total_fuel_kg(), sim.state.payload_kg),
            &atm,
            hw,
            0.0,
        )
    }

    pub fn ingest_hotas_axes(&mut self, device_present: bool, raw_axes: &BTreeMap<ControlAxis, f64>) {
        let axes_ok = raw_axes.values().all(|v| v.is_finite());
        if device_present && axes_ok {
            self.binding_profile.map_raw_axes(raw_axes, &mut self.inputs);
        }
        self.controller_health
            .apply_or_safe_hold(device_present, axes_ok, &mut self.inputs);
    }

    pub fn start_replay_from_current_recorder(&mut self) {
        if let Some(rec) = self.recorder.take() {
            let replay = rec.finish(&self.active_sim().clone());
            self.active_replay = Some(replay);
            self.replay_tick_cursor = 0;
            self.mode = SessionMode::ReplayPlayback;
            if let Some(rep) = &self.active_replay {
                let _ = self.sim.restore_snapshot(&rep.initial_snapshot);
            }
        }
    }

    pub fn active_sim(&self) -> &FlightSimulator {
        match &self.mission_runner {
            Some(r) => &r.sim,
            None => &self.sim,
        }
    }

    /// Advances simulation at fixed 120 Hz ticks (bounded to prevent spiral-of-death)
    /// and updates scenery streaming, cockpit instruments, checklist, and audio telemetry separately.
    pub fn tick_frame(&mut self, wall_dt_s: f64) {
        if !self.paused {
            let t_sim = Instant::now();
            let accel = self.active_sim().time_accel.substeps_per_frame_tick() as f64;
            self.sim_accum_s = (self.sim_accum_s + wall_dt_s.min(0.05) * accel).min(0.25);

            while self.sim_accum_s >= FIXED_SIM_DT {
                self.sim_accum_s -= FIXED_SIM_DT;
                match self.mode {
                    SessionMode::FreeFlight => {
                        if self.digital_ap.cfg.master_engaged {
                            self.inputs = self.digital_ap.update_controls(
                                &self.spec,
                                &self.sim,
                                &self.inputs,
                                FIXED_SIM_DT,
                            );
                        }
                        let _ = self.sim.step_fixed(&self.inputs, &self.world);
                        if let Some(rec) = &mut self.recorder {
                            rec.record_tick(&self.inputs, &self.sim);
                        }
                    }
                    SessionMode::Mission => {
                        if let Some(runner) = &mut self.mission_runner {
                            if self.auto_pilot_assist {
                                self.inputs = AutoFlightPilot::compute_mission_inputs(runner);
                            }
                            let _ = runner.step(&self.inputs);
                            self.debrief_tracker
                                .observe(&runner.sim.last_telemetry, FIXED_SIM_DT);
                            if let Some(rec) = &mut self.recorder {
                                rec.record_tick(&self.inputs, &runner.sim);
                            }
                            if runner.is_complete() && self.last_mission_outcome.is_none() {
                                let out = runner.evaluate_outcome();
                                let deb = self.debrief_tracker.finalize(&self.spec, &out);
                                self.campaign_progress.record_attempt(
                                    &out.mission_id,
                                    out.passed,
                                    out.score,
                                    out.airborne_duration_s,
                                );
                                self.logbook.record_mission_outcome(&out, self.spec.family);
                                self.last_debrief = Some(deb);
                                self.last_mission_outcome = Some(out);
                            }
                        }
                    }
                    SessionMode::ReplayPlayback => {
                        if let Some(rep) = &self.active_replay {
                            if let Some(inp) = lookup_replay_input(rep, self.replay_tick_cursor) {
                                let _ = self.sim.step_fixed(&inp, &self.world);
                                self.replay_tick_cursor += 1;
                            } else {
                                self.paused = true;
                            }
                        }
                    }
                }
            }
            let sim_ms = t_sim.elapsed().as_secs_f64() * 1000.0;
            self.pacing.last_sim_step_ms = sim_ms;
            self.pacing.worst_sim_step_ms = self.pacing.worst_sim_step_ms.max(sim_ms);
        }

        let (pos_ned, attitude, state_clone, tel_clone) = {
            let s = self.active_sim();
            (s.state.pos_ned_m, s.state.attitude, s.state.clone(), s.last_telemetry.clone())
        };

        if self.track_history_ned.last().map(|p| (*p - pos_ned).length() > 15.0).unwrap_or(true) {
            self.track_history_ned.push(pos_ned);
            if self.track_history_ned.len() > 800 {
                self.track_history_ned.remove(0);
            }
        }

        // Streaming update measured separately
        let t_stream = Instant::now();
        self.streamer.update_around(&self.world, pos_ned);
        let stream_ms = t_stream.elapsed().as_secs_f64() * 1000.0;
        self.pacing.last_stream_update_ms = stream_ms;
        self.pacing.worst_stream_update_ms = self.pacing.worst_stream_update_ms.max(stream_ms);

        let mag_var = self.airport.datum.approx_mag_variation_deg();
        let papi = Some(self.airport.primary_runway().evaluate_papi(pos_ned));
        self.instruments = CockpitInstruments::update_from_sim(
            Some(&self.instruments),
            &self.spec,
            &state_clone,
            &tel_clone,
            &self.inputs,
            mag_var,
            self.kollsman_inhg,
            papi,
            self.controller_health.status,
            wall_dt_s.max(FIXED_SIM_DT),
        );
        self.checklist
            .update_from_sim(&self.spec, &state_clone, &tel_clone, &self.inputs);
        let sys_fx = self.active_sim().last_systems_effects;
        self.cas
            .update(&self.spec, &state_clone, &tel_clone, sys_fx.as_ref());
        let ac_geo = self.airport.tangent_frame().ned_to_geo(pos_ned);
        let cdi = self.radio_stack.evaluate_nav1(ac_geo);
        self.avionics.nav1_ident = cdi.tuned_ident.unwrap_or_else(|| "---".into());
        self.avionics.nav1_cdi_dots = cdi.lateral_deflection_norm * 2.0;
        self.avionics.nav1_gs_dots = cdi.glideslope_deflection_norm.map(|g| g * 2.0);
        self.avionics.nav1_dme_nm = cdi.dme_distance_nm.unwrap_or(0.0);
        self.avionics.nav1_to_from = match cdi.to_from {
            ToFromFlag::To => "TO".into(),
            ToFromFlag::From => "FR".into(),
            ToFromFlag::Off => "--".into(),
        };
        self.avionics.fd.update(&self.instruments);
        self.traffic_mgr.step(wall_dt_s.clamp(FIXED_SIM_DT, 0.05));
        self.last_tcas = evaluate_tcas(pos_ned, state_clone.vel_ned_mps, &self.traffic_mgr.traffic);
        let cleared = self
            .atc
            .radio_log
            .iter()
            .any(|l| matches!(l.clearance, wd_atc::ClearanceKind::ClearedForTakeoff | wd_atc::ClearanceKind::ClearedToLand));
        self.last_incursion =
            self.traffic_mgr
                .check_ownship_runway_incursion(pos_ned, state_clone.on_ground, cleared);
        let (_, mix) = self.audio.synthesize_frame(&self.spec, &tel_clone, 368);
        self.last_audio_mix = Some(mix);
        let _ = attitude;
    }

    pub fn build_gpu_scene(&mut self, wall_dt_s: f64) -> (GpuSceneData, wd_cockpit::CameraPose, wd_math::Vec3) {
        let (pos_ned, attitude, state_clone) = {
            let s = self.active_sim();
            (s.state.pos_ned_m, s.state.attitude, s.state.clone())
        };
        let pose = self.camera.compute_pose(
            &self.spec,
            pos_ned,
            attitude,
            &self.head_look,
            &self.streamer.rebase,
            wall_dt_s.max(1.0 / 120.0),
        );
        let papi: Option<PapiIndication> = self.instruments.papi;
        let scene = build_scene_buffers_with_wind(
            &self.world,
            &self.streamer.active_tiles(),
            &self.gltf_asset,
            &self.cockpit_panel,
            &state_clone,
            &self.inputs,
            self.camera.mode,
            &self.streamer.rebase,
            &self.lighting,
            papi,
            self.weather.wind.surface_from_deg,
            self.weather.wind.surface_speed_mps,
        );
        let focus = self.streamer.rebase.to_render_yup(pos_ned);
        (scene, pose, focus)
    }

    pub fn request_atc_taxi(&mut self) -> AtcInstruction {
        self.atc.request_taxi(&self.weather)
    }

    pub fn request_atc_takeoff(&mut self) -> AtcInstruction {
        self.atc.request_takeoff_clearance(&self.weather, &self.traffic_mgr)
    }

    pub fn render_offline_map(&self, width: u32, height: u32) -> Vec<u8> {
        let s = self.active_sim();
        let style = if self.a11y.high_contrast_gauges {
            OfflineMapStyle::HighContrastNight
        } else {
            OfflineMapStyle::SectionalHypsometric
        };
        let (_, rgba) = render_offline_map_rgba(
            &self.world,
            s.state.pos_ned_m,
            s.state.pos_ned_m,
            s.last_telemetry.heading_true_deg,
            &self.track_history_ned,
            7500.0,
            width,
            height,
            style,
        );
        rgba
    }
}

fn lookup_replay_input(replay: &FlightReplay, tick: usize) -> Option<ControlInputs> {
    let mut acc = 0usize;
    for delta in &replay.frames {
        let end = acc + delta.repeat_ticks as usize;
        if tick < end {
            return Some(delta.inputs);
        }
        acc = end;
    }
    None
}
