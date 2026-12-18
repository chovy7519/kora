use glam::DVec2;
use kora_math::{ensure_ccw, inset_ring, signed_area};
use serde::{Deserialize, Serialize};

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum SiteEdgeKind {
    Street,
    Water,
    Side,
    Rear,
    Park,
    Transit,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum RoadClass {
    Arterial,
    Secondary,
    Local,
    Alley,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct SiteEdge {
    pub index: u32,
    pub uid: String,
    pub kind: SiteEdgeKind,
    pub road_width: Option<f64>,
    pub road_class: Option<RoadClass>,
    pub default_setback: f64,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct ZoningControls {
    pub target_far: Option<f64>,
    pub max_far: Option<f64>,
    pub max_coverage: Option<f64>,
    pub max_height: Option<f64>,
    pub default_setback: f64,
    pub default_floor_height: f64,
    pub min_building_spacing: Option<f64>,
}

impl Default for ZoningControls {
    fn default() -> Self {
        Self {
            target_far: Some(2.2),
            max_far: Some(2.5),
            max_coverage: Some(0.45),
            max_height: Some(60.0),
            default_setback: 6.0,
            default_floor_height: 3.6,
            min_building_spacing: Some(12.0),
        }
    }
}

#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct SiteContext {
    pub parcel_id: String,
    pub outer_ring: Vec<DVec2>,
    #[serde(default)]
    pub holes: Vec<Vec<DVec2>>,
    #[serde(default)]
    pub edges: Vec<SiteEdge>,
    #[serde(default)]
    pub controls: ZoningControls,
}

impl SiteContext {
    pub fn new(
        parcel_id: impl Into<String>,
        outer_ring: Vec<DVec2>,
        holes: Vec<Vec<DVec2>>,
        mut edges: Vec<SiteEdge>,
        controls: ZoningControls,
    ) -> Self {
        let ccw = ensure_ccw(outer_ring);
        if edges.is_empty() {
            for i in 0..ccw.len() {
                edges.push(SiteEdge {
                    index: i as u32,
                    uid: format!("E{i}"),
                    kind: if i == 0 {
                        SiteEdgeKind::Street
                    } else {
                        SiteEdgeKind::Side
                    },
                    road_width: None,
                    road_class: None,
                    default_setback: controls.default_setback,
                });
            }
        }
        Self {
            parcel_id: parcel_id.into(),
            outer_ring: ccw,
            holes,
            edges,
            controls,
        }
    }

    pub fn area(&self) -> f64 {
        let outer = signed_area(&self.outer_ring).abs();
        let holes: f64 = self.holes.iter().map(|h| signed_area(h).abs()).sum();
        (outer - holes).max(0.0)
    }

    pub fn edge_segment(&self, edge_idx: u32) -> Option<(DVec2, DVec2)> {
        let n = self.outer_ring.len();
        let i = edge_idx as usize;
        if n < 2 || i >= n {
            return None;
        }
        Some((self.outer_ring[i], self.outer_ring[(i + 1) % n]))
    }

    /// Outward-pointing unit normal for CCW outer ring edge.
    pub fn edge_outward_normal(&self, edge_idx: u32) -> Option<DVec2> {
        let (a, b) = self.edge_segment(edge_idx)?;
        let dir = (b - a).normalize_or_zero();
        if dir.length_squared() < 1e-12 {
            return None;
        }
        Some(DVec2::new(dir.y, -dir.x))
    }

    /// Inward-pointing unit normal into the parcel for CCW outer ring edge.
    pub fn edge_inward_normal(&self, edge_idx: u32) -> Option<DVec2> {
        self.edge_outward_normal(edge_idx).map(|n| -n)
    }

    pub fn edge_length(&self, edge_idx: u32) -> f64 {
        self.edge_segment(edge_idx)
            .map(|(a, b)| a.distance(b))
            .unwrap_or(0.0)
    }

    pub fn find_edge_by_uid(&self, uid: &str) -> Option<&SiteEdge> {
        self.edges
            .iter()
            .find(|e| e.uid.eq_ignore_ascii_case(uid) || format!("edge:{}", e.uid).eq_ignore_ascii_case(uid))
    }

    pub fn setback_envelope(&self) -> Option<Vec<DVec2>> {
        if self.outer_ring.len() < 3 {
            return None;
        }
        let insets: Vec<f64> = (0..self.outer_ring.len())
            .map(|i| {
                self.edges
                    .iter()
                    .find(|e| e.index == i as u32)
                    .map(|e| e.default_setback)
                    .unwrap_or(self.controls.default_setback)
            })
            .collect();
        inset_ring(&self.outer_ring, &insets)
    }
}
