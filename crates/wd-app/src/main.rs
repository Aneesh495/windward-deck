use clap::Parser;
use wd_aircraft::ShippedAircraftId;
use wd_app::{launch_desktop_app, DesktopLaunchConfig};
use wd_scenery::{TimeOfDayPreset, WeatherPreset};
use wd_sim::SimProfile;

#[derive(Parser, Debug)]
#[command(name = "windward-desktop", about = "Windward Deck 3D Desktop Flight Simulator")]
struct Args {
    #[arg(long, default_value = "KPAE")]
    airport: String,
    #[arg(long, default_value = "wd172_skycrest")]
    aircraft: String,
    #[arg(long)]
    mission: Option<String>,
    #[arg(long)]
    auto_demo: bool,
    #[arg(long)]
    parking_stand: bool,
    #[arg(long)]
    max_frames: Option<u64>,
}

fn main() {
    let args = Args::parse();
    let normalized = args.aircraft.trim().to_ascii_lowercase();
    let Some(aircraft_id) = ShippedAircraftId::ALL
        .iter()
        .copied()
        .find(|id| id.as_str() == normalized)
    else {
        eprintln!("Windward Deck Desktop: unknown aircraft id '{}'", args.aircraft);
        std::process::exit(1);
    };

    let cfg = DesktopLaunchConfig {
        aircraft_id,
        airport_icao: args.airport,
        profile: SimProfile::Assisted,
        weather: WeatherPreset::ScatteredClouds,
        time_of_day: TimeOfDayPreset::GoldenHour,
        spawn_on_parking_stand: args.parking_stand,
        mission_id: args.mission,
        auto_demo: args.auto_demo,
        capture_frames_dir: None,
        max_frames: args.max_frames,
    };

    if let Err(e) = launch_desktop_app(cfg) {
        eprintln!("Windward Deck Desktop exited with error: {}", e);
        std::process::exit(1);
    }
}
