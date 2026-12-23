use earcutr::earcut;
use glam::DVec3;
use serde::{Deserialize, Serialize};

use crate::types::{FaceId, PlanarBRep};

#[derive(Clone, Debug, Default, Serialize, Deserialize)]
pub struct TriMesh {
    /// Vertex positions in local Z-up meters (converted to f32 at render/export boundary).
    pub positions: Vec<[f32; 3]>,
    pub normals: Vec<[f32; 3]>,
    pub indices: Vec<u32>,
    pub face_ranges: Vec<(FaceId, usize, usize)>,
}

impl PlanarBRep {
    /// Lazily triangulate all planar faces (including arbitrary inner holes) via `earcutr`.
    pub fn triangulate(&self) -> TriMesh {
        let mut mesh = TriMesh::default();
        for (fid, face) in &self.faces {
            let outer = self.face_outer_points(fid);
            if outer.len() < 3 {
                continue;
            }
            let holes = self.face_hole_points(fid);

            let mut pts_3d: Vec<DVec3> =
                Vec::with_capacity(outer.len() + holes.iter().map(|h| h.len()).sum::<usize>());
            let mut coords_2d: Vec<f64> = Vec::with_capacity(pts_3d.capacity() * 2);
            let mut hole_indices: Vec<usize> = Vec::with_capacity(holes.len());

            for &p in &outer {
                let uv = face.plane.to_2d(p);
                pts_3d.push(p);
                coords_2d.push(uv.x);
                coords_2d.push(uv.y);
            }
            for hole in &holes {
                if hole.len() < 3 {
                    continue;
                }
                hole_indices.push(pts_3d.len());
                for &p in hole {
                    let uv = face.plane.to_2d(p);
                    pts_3d.push(p);
                    coords_2d.push(uv.x);
                    coords_2d.push(uv.y);
                }
            }

            let Ok(tris) = earcut(&coords_2d, &hole_indices, 2) else {
                continue;
            };
            if tris.is_empty() {
                continue;
            }

            let base_vert = mesh.positions.len() as u32;
            let n = face.plane.normal;
            let nf = [n.x as f32, n.y as f32, n.z as f32];
            for p in &pts_3d {
                mesh.positions.push([p.x as f32, p.y as f32, p.z as f32]);
                mesh.normals.push(nf);
            }

            let idx_start = mesh.indices.len();
            for tri in tris.as_chunks::<3>().0 {
                let (i0, i1, i2) = (tri[0], tri[1], tri[2]);
                let p0 = pts_3d[i0];
                let p1 = pts_3d[i1];
                let p2 = pts_3d[i2];
                let cross = (p1 - p0).cross(p2 - p0);
                if cross.dot(n) >= 0.0 {
                    mesh.indices.push(base_vert + i0 as u32);
                    mesh.indices.push(base_vert + i1 as u32);
                    mesh.indices.push(base_vert + i2 as u32);
                } else {
                    mesh.indices.push(base_vert + i0 as u32);
                    mesh.indices.push(base_vert + i2 as u32);
                    mesh.indices.push(base_vert + i1 as u32);
                }
            }
            let idx_count = mesh.indices.len() - idx_start;
            mesh.face_ranges.push((fid, idx_start, idx_count));
        }
        mesh
    }
}
