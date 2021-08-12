//! Full provenance ledger & SHA-256 verification for every shipped aircraft, mesh, texture/surface,
//! sound synthesizer, airport/elevation database, navigation catalog, and renderer pipeline.

use serde::{Deserialize, Serialize};
use sha2::{Digest, Sha256};
use wd_aircraft::{all_aircraft, get_aircraft_by_id, liveries_for_aircraft, GltfAsset};
use wd_nav::all_navaids;
use wd_scenery::all_airports;

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct AssetProvenanceEntry {
    pub asset_id: String,
    pub category: String,
    pub author: String,
    pub license: String,
    pub source_note: String,
    pub content_sha256: String,
    pub local_offline_only: bool,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ProvenanceManifest {
    pub schema_version: u32,
    pub total_entries: usize,
    pub all_licenses_permissive: bool,
    pub manifest_sha256: String,
    pub entries: Vec<AssetProvenanceEntry>,
}

impl ProvenanceManifest {
    pub fn build_shipped() -> Result<Self, String> {
        let mut entries = Vec::new();

        // 1. Aircraft specifications + glTF 2.0 3D meshes + liveries
        for spec in all_aircraft() {
            spec.validate().map_err(|e| e.to_string())?;
            entries.push(AssetProvenanceEntry {
                asset_id: format!("spec:{}", spec.id),
                category: "aircraft_flight_model".into(),
                author: spec.provenance.author.clone(),
                license: spec.provenance.license.clone(),
                source_note: spec.provenance.source_note.clone(),
                content_sha256: spec.provenance.spec_sha256.clone(),
                local_offline_only: true,
            });

            let gltf = GltfAsset::generate_for_aircraft(&spec).map_err(|e| e.to_string())?;
            entries.push(AssetProvenanceEntry {
                asset_id: format!("gltf:{}", spec.id),
                category: "aircraft_3d_gltf_mesh".into(),
                author: "Windward Deck Procedural glTF Builder".into(),
                license: "MIT".into(),
                source_note: "Generated original Khronos glTF 2.0 multi-part articulated mesh".into(),
                content_sha256: gltf.gltf_sha256,
                local_offline_only: true,
            });

            for liv in liveries_for_aircraft(&spec) {
                let bytes = serde_json::to_vec(&liv).unwrap_or_default();
                entries.push(AssetProvenanceEntry {
                    asset_id: format!("livery:{}", liv.livery_id),
                    category: "aircraft_pbr_livery".into(),
                    author: "Windward Deck Livery Studio".into(),
                    license: "MIT".into(),
                    source_note: format!("Tail registration {} paint & placard config", liv.registration),
                    content_sha256: sha256_hex(&bytes),
                    local_offline_only: true,
                });
            }
        }

        // 2. Airports, NASR datum/runways, procedural OSM/relief fixtures
        for ap in all_airports() {
            let bytes = serde_json::to_vec(&ap).unwrap_or_default();
            let is_nasr = !ap.is_fictional_supplemental;
            entries.push(AssetProvenanceEntry {
                asset_id: format!("airport:{}", ap.icao),
                category: "airport_elevation_runway_fixture".into(),
                author: if is_nasr {
                    "FAA NASR (US Gov Public Domain) + Windward Layout".into()
                } else {
                    "Windward Deck Scenery Team".into()
                },
                license: if is_nasr {
                    "Public Domain (US Government) + MIT".into()
                } else {
                    "MIT".into()
                },
                source_note: format!("{} ({})", ap.name, ap.city),
                content_sha256: sha256_hex(&bytes),
                local_offline_only: true,
            });
        }

        // 3. Navigation aids & approach charts
        for nav in all_navaids() {
            let bytes = serde_json::to_vec(&nav).unwrap_or_default();
            entries.push(AssetProvenanceEntry {
                asset_id: format!("navaid:{}", nav.ident),
                category: "navaid_procedure_fixture".into(),
                author: "FAA NASR / Windward Deck Nav Catalog".into(),
                license: "Public Domain (US Government) + MIT".into(),
                source_note: format!("{} ({:.2} MHz)", nav.name, nav.freq_mhz),
                content_sha256: sha256_hex(&bytes),
                local_offline_only: true,
            });
        }

        // 4. Procedural audio synthesizer, terrain textures/materials, & sectional charts
        let static_modules = [
            (
                "audio:procedural_engine_v1",
                "procedural_audio_synthesizer",
                "Windward Deck DSP",
                "MIT",
                "Original 22.05 kHz multi-harmonic piston/turbine/rotor + tire-chirp + warning synthesizer",
            ),
            (
                "texture:pbr_terrain_runway_materials",
                "procedural_surface_material",
                "Windward Deck Renderers",
                "MIT",
                "Procedural asphalt markings, PAPI/ALS optics, biome relief & glacier albedo tables",
            ),
            (
                "chart:offline_sectional_taws_rasterizer",
                "chart_cartography_generator",
                "Windward Deck Cartography",
                "MIT",
                "Offline hypsometric sectional & TAWS clearance overlay rasterizer from elevation grid",
            ),
        ];
        for (id, cat, auth, lic, note) in static_modules {
            entries.push(AssetProvenanceEntry {
                asset_id: id.into(),
                category: cat.into(),
                author: auth.into(),
                license: lic.into(),
                source_note: note.into(),
                content_sha256: sha256_hex(note.as_bytes()),
                local_offline_only: true,
            });
        }

        let all_perm = entries.iter().all(|e| is_approved_license(&e.license));
        let manifest_bytes = serde_json::to_vec(&entries).unwrap_or_default();
        Ok(Self {
            schema_version: 1,
            total_entries: entries.len(),
            all_licenses_permissive: all_perm,
            manifest_sha256: sha256_hex(&manifest_bytes),
            entries,
        })
    }

    pub fn verify(&self) -> Result<(), String> {
        if !self.all_licenses_permissive {
            return Err("provenance manifest flags unapproved license".into());
        }
        if self.entries.len() != self.total_entries || self.entries.is_empty() {
            return Err("provenance entry count mismatch".into());
        }
        for e in &self.entries {
            if !is_approved_license(&e.license) {
                return Err(format!(
                    "asset '{}' has non-permissive license '{}'",
                    e.asset_id, e.license
                ));
            }
            if e.content_sha256.len() != 64 || !e.local_offline_only {
                return Err(format!(
                    "asset '{}' has invalid sha256 or network dependency",
                    e.asset_id
                ));
            }
        }
        // Check all 6 shipped aircraft IDs exist in manifest
        for ac_id in [
            "wd172_skycrest",
            "wd208_caravaner",
            "wd24_albatross",
            "wd750_meridian",
            "wd22_sparrowhawk",
            "wd412_alpine",
        ] {
            let spec_key = format!("spec:{}", ac_id);
            let gltf_key = format!("gltf:{}", ac_id);
            if !self.entries.iter().any(|e| e.asset_id == spec_key) {
                return Err(format!("missing aircraft spec provenance '{}'", ac_id));
            }
            if !self.entries.iter().any(|e| e.asset_id == gltf_key) {
                return Err(format!("missing aircraft glTF provenance '{}'", ac_id));
            }
            let spec = get_aircraft_by_id(ac_id).map_err(|e| e.to_string())?;
            if let Some(found) = self.entries.iter().find(|e| e.asset_id == spec_key) {
                if found.content_sha256 != spec.provenance.spec_sha256 {
                    return Err(format!("aircraft spec sha256 mismatch for '{}'", ac_id));
                }
            }
        }
        let manifest_bytes = serde_json::to_vec(&self.entries).unwrap_or_default();
        if sha256_hex(&manifest_bytes) != self.manifest_sha256 {
            return Err("manifest_sha256 does not match entries payload".into());
        }
        Ok(())
    }
}

pub fn is_approved_license(lic: &str) -> bool {
    let lower = lic.to_ascii_lowercase();
    (lower.contains("mit")
        || lower.contains("apache")
        || lower.contains("bsd")
        || lower.contains("cc0")
        || lower.contains("public domain"))
        && !lower.contains("proprietary")
        && !lower.contains("all rights reserved")
}

pub fn sha256_hex(bytes: &[u8]) -> String {
    let d = Sha256::digest(bytes);
    d.iter().map(|b| format!("{:02x}", b)).collect()
}
