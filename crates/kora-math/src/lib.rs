pub mod aabb;
pub mod curve;
pub mod frame;
pub mod plane;
pub mod poly2d;

pub use aabb::{Aabb2, Aabb3};
pub use curve::{CurveKind, CurveMeta};
pub use frame::{GeoFrame, SemanticOrigin, Tolerance};
pub use plane::Plane64;
pub use poly2d::{
    clip_polygon_halfplane, clip_polygon_halfplane_multi, compute_obb_2d, courtyard_ring_with_hole,
    ensure_ccw, ensure_cw, inset_ring, l_shape_ring, point_in_polygon, point_in_ring, polygon_area,
    polygon_centroid, polygon_min_distance_2d, rect_along_edge, ring_centroid, ring_perimeter,
    segment_distance_2d, segment_intersection_2d, signed_area, u_shape_ring, Obb2D, Polygon2D,
};
