//! FAA GDL-90 EFB binary framing (Heartbeat ID 0, Ownship Report ID 10, Geo Altitude ID 11)
//! with genuine CCITT CRC-16 and 0x7E/0x7D asynchronous HDLC byte stuffing.

use crate::fdr::FdrSample;

const FLAG_BYTE: u8 = 0x7E;
const ESCAPE_BYTE: u8 = 0x7D;

/// Computes FAA GDL90 CCITT CRC-16 (poly 0x1021) LSB-first order matching Garmin/ForeFlight spec.
pub fn gdl90_crc16(data: &[u8]) -> [u8; 2] {
    let mut crc: u16 = 0;
    for &b in data {
        crc ^= (b as u16) << 8;
        for _ in 0..8 {
            crc = if (crc & 0x8000) != 0 {
                (crc << 1) ^ 0x1021
            } else {
                crc << 1
            };
        }
    }
    [(crc & 0xFF) as u8, (crc >> 8) as u8]
}

pub fn frame_gdl90_packet(payload: &[u8]) -> Vec<u8> {
    let crc = gdl90_crc16(payload);
    let mut framed = Vec::with_capacity(payload.len() + 8);
    framed.push(FLAG_BYTE);
    for &b in payload.iter().chain(crc.iter()) {
        if b == FLAG_BYTE || b == ESCAPE_BYTE {
            framed.push(ESCAPE_BYTE);
            framed.push(b ^ 0x20);
        } else {
            framed.push(b);
        }
    }
    framed.push(FLAG_BYTE);
    framed
}

pub fn encode_heartbeat(utc_seconds_since_midnight: u32) -> Vec<u8> {
    let mut msg = [0u8; 7];
    msg[0] = 0x00; // Heartbeat ID
    msg[1] = 0x81; // GPS Pos Valid + UAT Init
    msg[2] = if utc_seconds_since_midnight > 65535 { 0x80 } else { 0x00 };
    let ts = (utc_seconds_since_midnight & 0xFFFF) as u16;
    msg[3] = (ts & 0xFF) as u8;
    msg[4] = (ts >> 8) as u8;
    frame_gdl90_packet(&msg)
}

/// Encodes FAA GDL90 Ownship Report (Message ID 10 = 0x0A, 28 bytes).
pub fn encode_ownship_report(s: &FdrSample, icao_addr: u32) -> Vec<u8> {
    let mut msg = [0u8; 28];
    msg[0] = 0x0A; // Msg ID 10
    msg[1] = 0x00; // Address type ADS-B with ICAO
    msg[2] = ((icao_addr >> 16) & 0xFF) as u8;
    msg[3] = ((icao_addr >> 8) & 0xFF) as u8;
    msg[4] = (icao_addr & 0xFF) as u8;

    // 24-bit semicircle latitude & longitude
    let lat_sc = ((s.lat_deg / 180.0) * 8_388_608.0).round() as i32;
    let lon_sc = ((s.lon_deg / 180.0) * 8_388_608.0).round() as i32;
    msg[5] = ((lat_sc >> 16) & 0xFF) as u8;
    msg[6] = ((lat_sc >> 8) & 0xFF) as u8;
    msg[7] = (lat_sc & 0xFF) as u8;
    msg[8] = ((lon_sc >> 16) & 0xFF) as u8;
    msg[9] = ((lon_sc >> 8) & 0xFF) as u8;
    msg[10] = (lon_sc & 0xFF) as u8;

    // Pressure altitude encoded in 25 ft increments offset by +1000 ft (12 bits)
    let alt_enc = (((s.alt_msl_ft + 1000.0) / 25.0).clamp(0.0, 4094.0).round() as u16) & 0x0FFF;
    msg[11] = (alt_enc >> 4) as u8;
    msg[12] = (((alt_enc & 0x0F) as u8) << 4) | 0x09; // Misc: airborne + true track

    msg[13] = 0x99; // NACp=9, NIC=9
    let h_vel = (s.gs_kt.clamp(0.0, 4094.0).round() as u16) & 0x0FFF;
    let v_vel_units = ((s.vsi_fpm / 64.0).clamp(-510.0, 510.0).round() as i16) & 0x0FFF;
    msg[14] = (h_vel >> 4) as u8;
    msg[15] = (((h_vel & 0x0F) as u8) << 4) | (((v_vel_units >> 8) & 0x0F) as u8);
    msg[16] = (v_vel_units & 0xFF) as u8;

    msg[17] = ((s.heading_deg.rem_euclid(360.0) / 360.0) * 256.0).round() as u8;
    msg[18] = 1; // Light aircraft emitter category
    let callsign = b"WD172   ";
    msg[19..27].copy_from_slice(callsign);
    msg[27] = 0x00;

    frame_gdl90_packet(&msg)
}
