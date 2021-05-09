//! Free-look mouse drag and OpenTrack-compatible 6-DoF headset/head-tracking offsets.

use serde::{Deserialize, Serialize};
use wd_math::DVec3;

#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct HeadLookState {
    /// Head yaw offset in radians (positive = look right).
    pub yaw_rad: f64,
    /// Head pitch offset in radians (positive = look up).
    pub pitch_rad: f64,
    /// Head roll offset in radians.
    pub roll_rad: f64,
    /// Head translation inside cockpit (meters, FRD).
    pub offset_body_m: DVec3,
    pub free_look_active: bool,
    pub head_tracker_connected: bool,
}

impl Default for HeadLookState {
    fn default() -> Self {
        Self {
            yaw_rad: 0.0,
            pitch_rad: 0.0,
            roll_rad: 0.0,
            offset_body_m: DVec3::ZERO,
            free_look_active: false,
            head_tracker_connected: false,
        }
    }
}

impl HeadLookState {
    pub fn reset(&mut self) {
        self.yaw_rad = 0.0;
        self.pitch_rad = 0.0;
        self.roll_rad = 0.0;
        self.offset_body_m = DVec3::ZERO;
    }

    pub fn apply_mouse_delta(&mut self, dx: f64, dy: f64, sensitivity: f64) {
        if !dx.is_finite() || !dy.is_finite() {
            return;
        }
        self.yaw_rad = (self.yaw_rad + dx * sensitivity).clamp(-2.45, 2.45);
        self.pitch_rad = (self.pitch_rad - dy * sensitivity).clamp(-1.25, 1.35);
    }

    /// Parses a standard 48-byte OpenTrack 6-DoF UDP packet (`[x, y, z, yaw, pitch, roll]` f64 LE).
    pub fn ingest_opentrack_udp(&mut self, packet: &[u8]) -> bool {
        if packet.len() < 48 {
            return false;
        }
        let mut vals = [0.0_f64; 6];
        for i in 0..6 {
            let chunk: [u8; 8] = packet[i * 8..(i + 1) * 8].try_into().unwrap();
            let v = f64::from_le_bytes(chunk);
            if !v.is_finite() {
                return false;
            }
            vals[i] = v;
        }
        // OpenTrack translations are in cm, angles in degrees
        let tx = (vals[2] * 0.01).clamp(-0.35, 0.35);
        let ty = (vals[0] * 0.01).clamp(-0.35, 0.35);
        let tz = (-vals[1] * 0.01).clamp(-0.25, 0.25);
        self.offset_body_m = self.offset_body_m.lerp(DVec3::new(tx, ty, tz), 0.35);
        self.yaw_rad = (vals[3].to_radians()).clamp(-2.45, 2.45);
        self.pitch_rad = (vals[4].to_radians()).clamp(-1.25, 1.35);
        self.roll_rad = (vals[5].to_radians()).clamp(-0.75, 0.75);
        self.head_tracker_connected = true;
        true
    }
}
