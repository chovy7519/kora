use glam::{DVec2, DVec3};
use serde::{Deserialize, Serialize};

use crate::Tolerance;

/// Exact 3D plane equation: `normal.dot(p) + d = 0`, where `normal` is unit-length.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct Plane64 {
    pub normal: DVec3,
    pub d: f64,
}

impl Plane64 {
    pub fn xy(z: f64) -> Self {
        Self {
            normal: DVec3::Z,
            d: -z,
        }
    }

    pub fn from_point_normal(point: DVec3, normal: DVec3) -> Option<Self> {
        let len = normal.length();
        if len < 1e-12 {
            return None;
        }
        let n = normal / len;
        Some(Self {
            normal: n,
            d: -n.dot(point),
        })
    }

    /// Newell's method for robust plane normal computation from arbitrary 3D polygon points.
    pub fn from_polygon_ccw(points: &[DVec3]) -> Option<Self> {
        if points.len() < 3 {
            return None;
        }
        let mut normal = DVec3::ZERO;
        let mut centroid = DVec3::ZERO;
        for i in 0..points.len() {
            let cur = points[i];
            let next = points[(i + 1) % points.len()];
            normal.x += (cur.y - next.y) * (cur.z + next.z);
            normal.y += (cur.z - next.z) * (cur.x + next.x);
            normal.z += (cur.x - next.x) * (cur.y + next.y);
            centroid += cur;
        }
        centroid /= points.len() as f64;
        Self::from_point_normal(centroid, normal)
    }

    pub fn flipped(self) -> Self {
        Self {
            normal: -self.normal,
            d: -self.d,
        }
    }

    pub fn signed_distance(self, point: DVec3) -> f64 {
        self.normal.dot(point) + self.d
    }

    pub fn project_point(self, point: DVec3) -> DVec3 {
        point - self.normal * self.signed_distance(point)
    }

    pub fn origin(self) -> DVec3 {
        -self.normal * self.d
    }

    /// Orthonormal right-handed basis `(origin, u, v)` embedded in the plane (`u x v = normal`).
    pub fn local_basis(self) -> (DVec3, DVec3, DVec3) {
        let ref_axis = if self.normal.z.abs() < 0.9 {
            DVec3::Z
        } else {
            DVec3::Y
        };
        let u = ref_axis.cross(self.normal).normalize();
        let v = self.normal.cross(u).normalize();
        (self.origin(), u, v)
    }

    pub fn to_2d(self, point: DVec3) -> DVec2 {
        let (origin, u, v) = self.local_basis();
        let rel = point - origin;
        DVec2::new(rel.dot(u), rel.dot(v))
    }

    pub fn from_2d(self, uv: DVec2) -> DVec3 {
        let (origin, u, v) = self.local_basis();
        origin + u * uv.x + v * uv.y
    }

    pub fn is_coplanar(self, other: Plane64, tol: &Tolerance) -> bool {
        let dot = self.normal.dot(other.normal);
        let cos_tol = tol.angle_rad.cos();
        if dot >= cos_tol {
            (self.d - other.d).abs() <= tol.plane_dist
        } else if dot <= -cos_tol {
            (self.d + other.d).abs() <= tol.plane_dist
        } else {
            false
        }
    }

    pub fn is_same_oriented_plane(self, other: Plane64, tol: &Tolerance) -> bool {
        self.normal.dot(other.normal) >= tol.angle_rad.cos()
            && (self.d - other.d).abs() <= tol.plane_dist
    }
}
