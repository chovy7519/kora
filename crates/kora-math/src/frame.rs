use glam::DVec3;
use serde::{Deserialize, Serialize};

/// Local right-handed Z-up metric coordinate frame.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct GeoFrame {
    /// Optional projected CRS identifier (e.g. "EPSG:4547").
    pub crs: Option<String>,
    /// Offset of the local origin in external CAD/GIS world coordinates (meters).
    pub world_origin: DVec3,
    /// Angle of true North relative to local +Y axis in degrees (clockwise positive).
    pub north_angle_deg: f64,
}

impl Default for GeoFrame {
    fn default() -> Self {
        Self {
            crs: None,
            world_origin: DVec3::ZERO,
            north_angle_deg: 0.0,
        }
    }
}

/// Unified geometric tolerance policy across all kernel crates.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct Tolerance {
    /// Vertex welding / snapping distance (default 0.1 mm).
    pub snap_dist: f64,
    /// Coplanar point-to-plane distance threshold (default 0.1 mm).
    pub plane_dist: f64,
    /// Coplanar / parallel normal angular tolerance in radians.
    pub angle_rad: f64,
    /// Minimum valid polygon area (m^2); smaller slivers are pruned.
    pub min_area: f64,
}

impl Default for Tolerance {
    fn default() -> Self {
        Self {
            snap_dist: 1e-4,
            plane_dist: 1e-4,
            angle_rad: 1e-5,
            min_area: 1e-4,
        }
    }
}

/// Progressive semantics provenance hierarchy.
/// Human-pinned tags always take precedence over AI-authored and auto-inferred metadata.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(tag = "source", rename_all = "snake_case")]
pub enum SemanticOrigin {
    UserPinned,
    AiAuthored,
    AutoInferred { confidence: f32 },
}

impl SemanticOrigin {
    pub fn precedence(self) -> u8 {
        match self {
            SemanticOrigin::UserPinned => 3,
            SemanticOrigin::AiAuthored => 2,
            SemanticOrigin::AutoInferred { .. } => 1,
        }
    }

    pub fn can_be_overwritten_by(self, incoming: SemanticOrigin) -> bool {
        incoming.precedence() >= self.precedence()
    }
}
