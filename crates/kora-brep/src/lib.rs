pub mod brep;
pub mod facade;
pub mod ops;
pub mod triangulate;
pub mod types;
pub mod validate;

pub use facade::{FacadeControl, FacadeInterface, FacadeRhythm, FaceRole};
pub use ops::{PushPullMode, PushPullResult, SliceKeep};
pub use triangulate::TriMesh;
pub use types::{
    BRepCurve, BRepError, CoEdge, CoEdgeId, Edge, EdgeFlags, EdgeId, Face, FaceId, FaceProvenance,
    Loop, LoopId, PlanarBRep, ProvenanceKind, Shell, ShellId, VertId, Vertex,
};
pub use validate::BRepValidationReport;
