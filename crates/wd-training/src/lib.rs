//! Structured training syllabus, real-time CFI technique coaching, and emergency drills.

pub mod checkride_scenarios;
pub mod curriculum;
pub mod emergency_drills;
pub mod instructor;

pub use checkride_scenarios::{
    acs_standards_for, grade_checkride_maneuver, AcsToleranceSpec, CheckrideManeuverGrade,
    CheckrideManeuverKind,
};
pub use curriculum::{
    build_training_syllabus, evaluate_student_syllabus, StudentProgressSummary, SyllabusModule,
    TrainingStageKind,
};
pub use emergency_drills::{run_emergency_drill, DrillOutcome, EmergencyDrillKind};
pub use instructor::{CfiCoach, CfiPrompt, CoachPriority};
