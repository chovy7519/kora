use glam::DVec3;
use kora_math::{CurveMeta, Plane64};
use serde::{Deserialize, Serialize};
use slotmap::{new_key_type, SlotMap};
use smallvec::SmallVec;
use thiserror::Error;

use crate::facade::{FacadeControl, FaceRole};

new_key_type! {
    pub struct VertId;
    pub struct EdgeId;
    pub struct CoEdgeId;
    pub struct LoopId;
    pub struct FaceId;
    pub struct ShellId;
}

#[derive(Error, Debug)]
pub enum BRepError {
    #[error("degenerate polygon: {0}")]
    DegeneratePolygon(String),
    #[error("face not found")]
    FaceNotFound,
    #[error("edge not found")]
    EdgeNotFound,
    #[error("operation failed: {0}")]
    OperationFailed(String),
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Default, Serialize, Deserialize)]
pub struct EdgeFlags {
    pub hard: bool,
    pub soft_smooth: bool,
    pub construction: bool,
}

impl EdgeFlags {
    pub fn hard() -> Self {
        Self {
            hard: true,
            soft_smooth: false,
            construction: false,
        }
    }

    pub fn construction() -> Self {
        Self {
            hard: false,
            soft_smooth: false,
            construction: true,
        }
    }
}

#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(tag = "kind", rename_all = "snake_case")]
pub enum ProvenanceKind {
    InitialCap {
        is_top: bool,
    },
    ExtrudedSide {
        source_edge_idx: u32,
    },
    ExtrudedHoleWall {
        hole_idx: u32,
        source_edge_idx: u32,
    },
    SplitChild {
        parent_name: Option<String>,
        sub_index: u16,
    },
    OffsetInner {
        parent_name: Option<String>,
    },
    OffsetRing {
        parent_name: Option<String>,
    },
    CarvedWall {
        void_uid: String,
    },
    HealedMerge,
    Custom,
}

#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct FaceProvenance {
    pub origin_txn: u64,
    pub kind: ProvenanceKind,
    pub local_name: Option<String>,
}

impl FaceProvenance {
    pub fn named(txn: u64, kind: ProvenanceKind, name: impl Into<String>) -> Self {
        Self {
            origin_txn: txn,
            kind,
            local_name: Some(name.into()),
        }
    }
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct Vertex {
    pub pos: DVec3,
    pub edges: SmallVec<[EdgeId; 6]>,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct Edge {
    pub v0: VertId,
    pub v1: VertId,
    /// Supports 0 (dangling), 1 (boundary), 2 (manifold), or 3+ (non-manifold) incident coedges.
    pub coedges: SmallVec<[CoEdgeId; 2]>,
    pub flags: EdgeFlags,
    pub curve_id: Option<u32>,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct CoEdge {
    pub edge: EdgeId,
    pub loop_id: LoopId,
    pub face: FaceId,
    pub forward: bool,
    pub next: CoEdgeId,
    pub prev: CoEdgeId,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct Loop {
    pub face: FaceId,
    pub start: CoEdgeId,
    pub is_hole: bool,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct Face {
    pub shell: Option<ShellId>,
    pub plane: Plane64,
    pub outer: LoopId,
    pub holes: SmallVec<[LoopId; 2]>,
    pub provenance: FaceProvenance,
    pub role: Option<FaceRole>,
    pub facade: Option<FacadeControl>,
    pub material_id: Option<u32>,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct Shell {
    pub faces: SmallVec<[FaceId; 12]>,
    pub is_closed: bool,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct BRepCurve {
    pub meta: CurveMeta,
    pub edges: Vec<EdgeId>,
}

/// Non-manifold planar polyhedral B-Rep representing one SketchUp sticky-geometry scope.
#[derive(Clone, Debug, Default, Serialize, Deserialize)]
pub struct PlanarBRep {
    pub verts: SlotMap<VertId, Vertex>,
    pub edges: SlotMap<EdgeId, Edge>,
    pub coedges: SlotMap<CoEdgeId, CoEdge>,
    pub loops: SlotMap<LoopId, Loop>,
    pub faces: SlotMap<FaceId, Face>,
    pub shells: SlotMap<ShellId, Shell>,
    #[serde(default)]
    pub curves: Vec<BRepCurve>,
    #[serde(default)]
    pub next_curve_id: u32,
}
