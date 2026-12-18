use glam::{DVec2, DVec3};
use serde::{Deserialize, Serialize};

/// SketchUp-style curve metadata: geometry is discretized as planar segments
/// while analytical arc/circle parameters are preserved for re-editing and semantics.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(tag = "kind", rename_all = "snake_case")]
pub enum CurveKind {
    Arc {
        center: DVec3,
        normal: DVec3,
        radius: f64,
        start_dir: DVec3,
        sweep_angle_rad: f64,
        segments: u32,
    },
    Circle {
        center: DVec3,
        normal: DVec3,
        radius: f64,
        segments: u32,
    },
    Polyline,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct CurveMeta {
    pub id: u32,
    pub kind: CurveKind,
}

impl CurveMeta {
    pub fn sample_points_3d(&self) -> Vec<DVec3> {
        match &self.kind {
            CurveKind::Arc {
                center,
                normal,
                radius,
                start_dir,
                sweep_angle_rad,
                segments,
            } => {
                let segs = (*segments).max(3);
                let n = normal.normalize_or(DVec3::Z);
                let u = (*start_dir - n * start_dir.dot(n)).normalize_or(DVec3::X);
                let v = n.cross(u).normalize();
                (0..=segs)
                    .map(|i| {
                        let t = i as f64 / segs as f64;
                        let a = sweep_angle_rad * t;
                        *center + (u * a.cos() + v * a.sin()) * *radius
                    })
                    .collect()
            }
            CurveKind::Circle {
                center,
                normal,
                radius,
                segments,
            } => {
                let segs = (*segments).max(6);
                let n = normal.normalize_or(DVec3::Z);
                let ref_axis = if n.z.abs() < 0.9 { DVec3::Z } else { DVec3::Y };
                let u = ref_axis.cross(n).normalize();
                let v = n.cross(u).normalize();
                (0..segs)
                    .map(|i| {
                        let a = std::f64::consts::TAU * (i as f64 / segs as f64);
                        *center + (u * a.cos() + v * a.sin()) * *radius
                    })
                    .collect()
            }
            CurveKind::Polyline => Vec::new(),
        }
    }

    pub fn sample_points_2d_xy(&self) -> Vec<DVec2> {
        self.sample_points_3d()
            .into_iter()
            .map(|p| DVec2::new(p.x, p.y))
            .collect()
    }
}
