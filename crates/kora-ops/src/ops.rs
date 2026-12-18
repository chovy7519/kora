use kora_brep::{FacadeControl, PushPullMode, SliceKeep};
use kora_math::GeoFrame;
use kora_semantics::{MassPart, ProgramShare, SiteEdge, VoidKind, ZoningControls};
use serde::{Deserialize, Serialize};

use crate::selector::FootprintSpec;

/// Tier B: Urban architectural compositional primitives (AI's primary, high-reliability modeling layer).
#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(tag = "op")]
pub enum TierBOp {
    InitSite {
        parcel_id: String,
        outer_ring: Vec<[f64; 2]>,
        #[serde(default)]
        holes: Vec<Vec<[f64; 2]>>,
        #[serde(default)]
        edges: Vec<SiteEdge>,
        #[serde(default)]
        controls: ZoningControls,
        #[serde(default)]
        frame: GeoFrame,
    },
    PlaceMass {
        uid: String,
        #[serde(default)]
        name: Option<String>,
        part: MassPart,
        footprint: FootprintSpec,
        #[serde(default)]
        base_z: f64,
        floors: u32,
        #[serde(default)]
        floor_height: Option<f64>,
        #[serde(default)]
        ground_floor_height: Option<f64>,
        #[serde(default)]
        program: Vec<ProgramShare>,
        #[serde(default)]
        tags: Vec<String>,
    },
    /// Real 3D stepped-back volume sculpting away from a site edge (e.g. waterfront terracing).
    StepBack {
        target: String,
        toward_edge: String,
        start_floor: u32,
        #[serde(default = "default_tier_floors")]
        tier_floors: u32,
        depth: f64,
    },
    /// Declare a void (courtyard / plaza / corridor) or carve a real ground-level stilt void through a mass.
    CarveVoid {
        uid: String,
        #[serde(default)]
        name: Option<String>,
        #[serde(default)]
        target_mass: Option<String>,
        void_kind: VoidKind,
        footprint: FootprintSpec,
        #[serde(default = "default_z_range")]
        elevation_range: (f64, Option<f64>),
    },
    /// Automatically bridge two existing masses at a given floor level with a watertight skybridge.
    SpanBridge {
        uid: String,
        #[serde(default)]
        name: Option<String>,
        from_mass: String,
        to_mass: String,
        floor: u32,
        width: f64,
        #[serde(default)]
        height: Option<f64>,
        #[serde(default)]
        program: Vec<ProgramShare>,
    },
    /// Split a mass along a 2D axis with an optional pedestrian/sightline corridor gap.
    SplitMass {
        target: String,
        line: [[f64; 2]; 2],
        #[serde(default)]
        gap: f64,
        new_uids: [String; 2],
        #[serde(default)]
        corridor_void_uid: Option<String>,
    },
    /// Adjust floor count of an existing mass cleanly.
    AdjustFloors {
        target: String,
        #[serde(default)]
        target_floors: Option<u32>,
        #[serde(default)]
        delta_floors: Option<i32>,
    },
    /// Pin/override mass semantic role, program mix, tags, or human-AI co-editing lock.
    AnnotateMass {
        target: String,
        #[serde(default)]
        part: Option<MassPart>,
        #[serde(default)]
        program: Option<Vec<ProgramShare>>,
        #[serde(default)]
        tags: Option<Vec<String>>,
        #[serde(default)]
        locked: Option<bool>,
        #[serde(default)]
        pin: bool,
    },
    /// Pin/override urban design facade character controls on faces matched by a selector.
    AnnotateFacade {
        face_selector: String,
        control: FacadeControl,
    },
}

fn default_tier_floors() -> u32 {
    1
}

fn default_z_range() -> (f64, Option<f64>) {
    (0.0, None)
}

/// Tier A: SketchUp-level direct geometry operations on the underlying PlanarBRep.
#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(tag = "op")]
pub enum TierAOp {
    SketchEdge {
        target_face: String,
        p0: [f64; 3],
        p1: [f64; 3],
    },
    PushPull {
        target_face: String,
        distance: f64,
        #[serde(default = "default_push_mode")]
        mode: PushPullMode,
    },
    OffsetLoop {
        target_face: String,
        inset_dist: f64,
    },
    SliceByPlane {
        target_mass: String,
        point: [f64; 3],
        normal: [f64; 3],
        #[serde(default = "default_slice_keep")]
        keep: SliceKeep,
    },
    AddArc {
        target_mass: String,
        center: [f64; 3],
        normal: [f64; 3],
        radius: f64,
        start_dir: [f64; 3],
        sweep_deg: f64,
        #[serde(default = "default_arc_segs")]
        segments: u32,
    },
    Transform {
        target: String,
        #[serde(default)]
        translate: [f64; 3],
        #[serde(default)]
        rotate_z_deg: f64,
    },
    DeleteEntity {
        target: String,
    },
}

fn default_push_mode() -> PushPullMode {
    PushPullMode::MoveFace
}

fn default_slice_keep() -> SliceKeep {
    SliceKeep::KeepNegative
}

fn default_arc_segs() -> u32 {
    16
}

/// Unified command IR shared by both human interactive gestures and AI MCP calls.
#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(untagged)]
pub enum SpatialOp {
    Compose(TierBOp),
    Sketch(TierAOp),
}
