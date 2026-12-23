use glam::{DMat4, DVec2, DVec3};
use kora_brep::PlanarBRep;
use kora_math::{Polygon2D, SemanticOrigin};
use serde::{Deserialize, Serialize};

use crate::world::{DefId, NodeId};

#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum MassPart {
    Podium,
    Tower,
    Slab,
    Courtyard,
    Terrace,
    Pavilion,
    Bridge,
    Canopy,
    Core,
    Custom,
}

impl MassPart {
    pub fn as_uds_str(self) -> &'static str {
        match self {
            MassPart::Podium => "podium",
            MassPart::Tower => "tower",
            MassPart::Slab => "slab",
            MassPart::Courtyard => "courtyard",
            MassPart::Terrace => "terrace",
            MassPart::Pavilion => "pavilion",
            MassPart::Bridge => "bridge",
            MassPart::Canopy => "pavilion",
            MassPart::Core => "tower",
            MassPart::Custom => "slab",
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum BuildingUse {
    Residential,
    Commercial,
    Employment,
    Office,
    Industry,
    Research,
    Education,
    Healthcare,
    Culture,
    Community,
    Mixed,
}

impl BuildingUse {
    pub fn as_str(self) -> &'static str {
        match self {
            BuildingUse::Residential => "residential",
            BuildingUse::Commercial => "commercial",
            BuildingUse::Employment => "employment",
            BuildingUse::Office => "office",
            BuildingUse::Industry => "industry",
            BuildingUse::Research => "research",
            BuildingUse::Education => "education",
            BuildingUse::Healthcare => "healthcare",
            BuildingUse::Culture => "culture",
            BuildingUse::Community => "community",
            BuildingUse::Mixed => "mixed",
        }
    }
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct ProgramShare {
    #[serde(rename = "use")]
    pub use_kind: BuildingUse,
    pub share: f64,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct FloorStructure {
    pub base_elevation: f64,
    pub ground_floor_height: Option<f64>,
    pub typical_floor_height: f64,
    #[serde(default)]
    pub custom_levels: Option<Vec<f64>>,
}

impl FloorStructure {
    pub fn new(
        base_elevation: f64,
        typical_floor_height: f64,
        ground_floor_height: Option<f64>,
    ) -> Self {
        Self {
            base_elevation,
            ground_floor_height,
            typical_floor_height: typical_floor_height.max(2.2),
            custom_levels: None,
        }
    }

    /// Compute mid-floor sampling elevations inside `[min_z, max_z]` for exact BRep slice GFA calculation.
    pub fn floor_sample_elevations(&self, min_z: f64, max_z: f64) -> Vec<f64> {
        if let Some(levels) = &self.custom_levels {
            let mut out = Vec::new();
            for pair in levels.windows(2) {
                let mid = 0.5 * (pair[0] + pair[1]);
                if mid > min_z && mid < max_z {
                    out.push(mid);
                }
            }
            if !out.is_empty() {
                return out;
            }
        }
        let mut out = Vec::new();
        let mut z = min_z.max(self.base_elevation);
        let mut first = true;
        while z + 0.5 < max_z {
            let fh = if first {
                first = false;
                self.ground_floor_height
                    .unwrap_or(self.typical_floor_height)
            } else {
                self.typical_floor_height
            };
            let next_z = (z + fh).min(max_z);
            if next_z - z >= 1.5 {
                out.push(0.5 * (z + next_z));
            }
            z += fh;
        }
        if out.is_empty() && max_z - min_z >= 1.5 {
            out.push(0.5 * (min_z + max_z));
        }
        out
    }
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct MassSemantics {
    pub part: MassPart,
    pub origin: SemanticOrigin,
    #[serde(default)]
    pub program_mix: Vec<ProgramShare>,
    pub floors: FloorStructure,
    #[serde(default)]
    pub tags: Vec<String>,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct ComponentDef {
    pub uid: String,
    pub name: String,
    pub brep: PlanarBRep,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(tag = "kind", rename_all = "snake_case")]
pub enum NodePayload {
    Group,
    Mass {
        def: DefId,
        semantics: MassSemantics,
    },
    Instance {
        def: DefId,
        override_semantics: Option<MassSemantics>,
    },
    Guide {
        points: Vec<DVec3>,
    },
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct SceneNode {
    pub uid: String,
    pub name: String,
    pub parent: Option<NodeId>,
    #[serde(default)]
    pub children: Vec<NodeId>,
    pub transform: DMat4,
    #[serde(default)]
    pub locked: bool,
    pub payload: NodePayload,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum AxisType {
    Pedestrian,
    Sightline,
    Wind,
    Alley,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum PlazaRole {
    Corner,
    Waterfront,
    Entry,
    Central,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(tag = "kind", rename_all = "snake_case")]
pub enum VoidKind {
    Courtyard {
        #[serde(default)]
        open_sides: Vec<String>,
    },
    AxisCorridor {
        #[serde(default)]
        centerline: Vec<DVec2>,
        min_width_m: f64,
        axis_type: AxisType,
    },
    Plaza {
        role: PlazaRole,
    },
    StiltSpace {
        under_mass_uid: String,
        clearance_height: f64,
    },
    SetbackStrip {
        site_edge: u32,
    },
}

#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct VoidMetrics {
    pub area_m2: f64,
    pub perimeter_m: f64,
    pub min_width_m: f64,
    pub enclosure_ratio: f64,
}

/// Negative space (courtyard, corridor, plaza, ground stilt void) as a first-class spatial entity.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct VoidEntity {
    pub uid: String,
    pub name: String,
    pub kind: VoidKind,
    pub origin: SemanticOrigin,
    pub footprint: Polygon2D,
    pub elevation_range: (f64, Option<f64>),
    #[serde(default)]
    pub metrics: VoidMetrics,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct SpatialConstraint {
    pub uid: String,
    pub hard: bool,
    pub description: String,
}
