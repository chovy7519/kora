use glam::{DVec2, DVec3};
use serde::{Deserialize, Serialize};

#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct Aabb2 {
    pub min: DVec2,
    pub max: DVec2,
}

impl Aabb2 {
    pub fn from_points(pts: &[DVec2]) -> Option<Self> {
        let first = *pts.first()?;
        let mut b = Self {
            min: first,
            max: first,
        };
        for &p in &pts[1..] {
            b.expand(p);
        }
        Some(b)
    }

    pub fn expand(&mut self, p: DVec2) {
        self.min = self.min.min(p);
        self.max = self.max.max(p);
    }

    pub fn merge(&mut self, other: Aabb2) {
        self.min = self.min.min(other.min);
        self.max = self.max.max(other.max);
    }

    pub fn size(self) -> DVec2 {
        self.max - self.min
    }

    pub fn center(self) -> DVec2 {
        (self.min + self.max) * 0.5
    }

    pub fn intersects(self, other: Aabb2, pad: f64) -> bool {
        self.min.x - pad <= other.max.x
            && self.max.x + pad >= other.min.x
            && self.min.y - pad <= other.max.y
            && self.max.y + pad >= other.min.y
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct Aabb3 {
    pub min: DVec3,
    pub max: DVec3,
}

impl Aabb3 {
    pub fn from_points(pts: &[DVec3]) -> Option<Self> {
        let first = *pts.first()?;
        let mut b = Self {
            min: first,
            max: first,
        };
        for &p in &pts[1..] {
            b.expand(p);
        }
        Some(b)
    }

    pub fn expand(&mut self, p: DVec3) {
        self.min = self.min.min(p);
        self.max = self.max.max(p);
    }

    pub fn merge(&mut self, other: Aabb3) {
        self.min = self.min.min(other.min);
        self.max = self.max.max(other.max);
    }

    pub fn size(self) -> DVec3 {
        self.max - self.min
    }

    pub fn center(self) -> DVec3 {
        (self.min + self.max) * 0.5
    }

    pub fn intersects(self, other: Aabb3, pad: f64) -> bool {
        self.min.x - pad <= other.max.x
            && self.max.x + pad >= other.min.x
            && self.min.y - pad <= other.max.y
            && self.max.y + pad >= other.min.y
            && self.min.z - pad <= other.max.z
            && self.max.z + pad >= other.min.z
    }

    pub fn xy(self) -> Aabb2 {
        Aabb2 {
            min: DVec2::new(self.min.x, self.min.y),
            max: DVec2::new(self.max.x, self.max.y),
        }
    }
}
