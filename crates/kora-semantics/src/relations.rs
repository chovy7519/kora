use kora_math::SemanticOrigin;
use serde::{Deserialize, Serialize};

use crate::site::SiteEdgeKind;

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct SpatialRelation {
    pub kind: RelationKind,
    pub origin: SemanticOrigin,
    #[serde(default)]
    pub is_constraint: bool,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(tag = "type", rename_all = "snake_case")]
pub enum RelationKind {
    FacesSiteEdge {
        mass_uid: String,
        edge_idx: u32,
        edge_uid: String,
        edge_kind: SiteEdgeKind,
        frontage_length: f64,
        min_setback: f64,
        angle_diff_deg: f64,
    },
    SitsOn {
        upper_uid: String,
        lower_uid: String,
        overlap_area: f64,
    },
    Bridges {
        bridge_uid: String,
        from_uid: String,
        to_uid: String,
        floor_level: u32,
        clearance_z: f64,
    },
    Encloses {
        mass_uid: String,
        void_uid: String,
        shared_edge_len: f64,
    },
    OpensTo {
        void_uid: String,
        target_edge_uid: String,
        edge_kind: SiteEdgeKind,
        opening_width: f64,
    },
    StepsBackToward {
        mass_uid: String,
        edge_uid: String,
        tier_count: u32,
        avg_depth: f64,
    },
    Clearance {
        a_uid: String,
        b_uid: String,
        min_horizontal_dist: f64,
        z_overlap: Option<(f64, f64)>,
    },
}
