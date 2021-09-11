//! Multi-stage civilian fixed-wing and rotary-wing training syllabus and progression tracker.

use serde::{Deserialize, Serialize};
use wd_aircraft::ShippedAircraftId;
use wd_missions::CampaignProgress;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum TrainingStageKind {
    PrivatePilotFixedWing,
    MountainAndCrosswind,
    GliderSoaringCheckout,
    CommercialTurbineTransition,
    RotorcraftRating,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct SyllabusModule {
    pub module_id: String,
    pub stage: TrainingStageKind,
    pub title: String,
    pub aircraft: ShippedAircraftId,
    pub airport_icao: String,
    pub mission_ids: Vec<String>,
    pub prerequisite_module: Option<String>,
    pub target_min_score: u32,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct StudentProgressSummary {
    pub completed_modules: Vec<String>,
    pub unlocked_modules: Vec<String>,
    pub total_modules: usize,
    pub graduation_ready: bool,
}

pub fn build_training_syllabus() -> Vec<SyllabusModule> {
    vec![
        SyllabusModule {
            module_id: "MOD_PPL_BASIC".into(),
            stage: TrainingStageKind::PrivatePilotFixedWing,
            title: "Stage 1: Primary Takeoff, Climb & Pattern Work".into(),
            aircraft: ShippedAircraftId::Wd172Skycrest,
            airport_icao: "KPAE".into(),
            mission_ids: vec![
                "L01_trainer_first_takeoff".into(),
                "L02_trainer_crosswind_landing".into(),
            ],
            prerequisite_module: None,
            target_min_score: 75,
        },
        SyllabusModule {
            module_id: "MOD_SOAR_GLIDER".into(),
            stage: TrainingStageKind::GliderSoaringCheckout,
            title: "Stage 2: Winch Launch, Thermal Soaring & Spot Landing".into(),
            aircraft: ShippedAircraftId::Wd24Albatross,
            airport_icao: "WN42".into(),
            mission_ids: vec!["L03_glider_thermal_circuit".into()],
            prerequisite_module: Some("MOD_PPL_BASIC".into()),
            target_min_score: 75,
        },
        SyllabusModule {
            module_id: "MOD_TURBINE_MTN".into(),
            stage: TrainingStageKind::MountainAndCrosswind,
            title: "Stage 3: High-Altitude & Short-Field Operations".into(),
            aircraft: ShippedAircraftId::Wd208Caravaner,
            airport_icao: "KASE".into(),
            mission_ids: vec![
                "L04_turboprop_short_field".into(),
                "L05_regional_jet_ils".into(),
            ],
            prerequisite_module: Some("MOD_PPL_BASIC".into()),
            target_min_score: 78,
        },
        SyllabusModule {
            module_id: "MOD_ROTOR_PRIMARY".into(),
            stage: TrainingStageKind::RotorcraftRating,
            title: "Stage 4: Rotary Hover, IGE Transition & Pattern".into(),
            aircraft: ShippedAircraftId::Wd22Sparrowhawk,
            airport_icao: "KSEZ".into(),
            mission_ids: vec![
                "L06_rotary_sparrowhawk_hover".into(),
                "L07_rotary_alpine_confined".into(),
            ],
            prerequisite_module: Some("MOD_PPL_BASIC".into()),
            target_min_score: 80,
        },
        SyllabusModule {
            module_id: "MOD_ROTOR_AUTOROT".into(),
            stage: TrainingStageKind::RotorcraftRating,
            title: "Stage 5: Utility Rotorcraft High-DA & Autorotation".into(),
            aircraft: ShippedAircraftId::Wd412Alpine,
            airport_icao: "CO88".into(),
            mission_ids: vec!["L08_rotary_alpine_autorotation".into()],
            prerequisite_module: Some("MOD_ROTOR_PRIMARY".into()),
            target_min_score: 80,
        },
    ]
}

pub fn evaluate_student_syllabus(progress: &CampaignProgress) -> StudentProgressSummary {
    let syllabus = build_training_syllabus();
    let mut completed = Vec::new();
    let mut unlocked = Vec::new();

    for mod_spec in &syllabus {
        let all_done = mod_spec.mission_ids.iter().all(|id| {
            progress
                .records
                .get(id)
                .map(|r| r.completions > 0 && r.best_score >= mod_spec.target_min_score)
                .unwrap_or(false)
        });
        if all_done {
            completed.push(mod_spec.module_id.clone());
        }
        let prereq_met = match &mod_spec.prerequisite_module {
            None => true,
            Some(pre) => completed.contains(pre),
        };
        if prereq_met {
            unlocked.push(mod_spec.module_id.clone());
        }
    }

    let graduation_ready = completed.len() == syllabus.len();
    StudentProgressSummary {
        completed_modules: completed,
        unlocked_modules: unlocked,
        total_modules: syllabus.len(),
        graduation_ready,
    }
}
