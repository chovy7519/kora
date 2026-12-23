use glam::DVec3;
use kora_math::Tolerance;
use serde::{Deserialize, Serialize};

use crate::types::PlanarBRep;

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct BRepValidationReport {
    pub vertex_count: usize,
    pub edge_count: usize,
    pub face_count: usize,
    pub shell_count: usize,
    pub open_boundary_edges: usize,
    pub non_manifold_edges: usize,
    pub dangling_edges: usize,
    pub degenerate_faces: usize,
    pub non_planar_vertices: usize,
    pub is_watertight: bool,
    pub total_surface_area_m2: f64,
    pub signed_volume_m3: f64,
}

impl PlanarBRep {
    pub fn validate(&self, tol: &Tolerance) -> BRepValidationReport {
        let mut open_boundary_edges = 0;
        let mut non_manifold_edges = 0;
        let mut dangling_edges = 0;

        for e in self.edges.values() {
            match e.coedges.len() {
                0 => dangling_edges += 1,
                1 => open_boundary_edges += 1,
                2 => {}
                _ => non_manifold_edges += 1,
            }
        }

        let mut degenerate_faces = 0;
        let mut non_planar_vertices = 0;
        let mut total_surface_area_m2 = 0.0;

        for (fid, face) in &self.faces {
            let area = self.face_area(fid);
            if area < tol.min_area {
                degenerate_faces += 1;
            }
            total_surface_area_m2 += area;
            for p in self.face_outer_points(fid) {
                if face.plane.signed_distance(p).abs() > tol.plane_dist * 10.0 {
                    non_planar_vertices += 1;
                }
            }
        }

        // Compute volume via divergence theorem on triangulated faces.
        let mesh = self.triangulate();
        let mut vol6 = 0.0;
        for tri in mesh.indices.as_chunks::<3>().0 {
            let a = mesh.positions[tri[0] as usize];
            let b = mesh.positions[tri[1] as usize];
            let c = mesh.positions[tri[2] as usize];
            let va = DVec3::new(a[0] as f64, a[1] as f64, a[2] as f64);
            let vb = DVec3::new(b[0] as f64, b[1] as f64, b[2] as f64);
            let vc = DVec3::new(c[0] as f64, c[1] as f64, c[2] as f64);
            vol6 += va.dot(vb.cross(vc));
        }

        let is_watertight =
            !self.faces.is_empty() && open_boundary_edges == 0 && degenerate_faces == 0;

        BRepValidationReport {
            vertex_count: self.verts.len(),
            edge_count: self.edges.len(),
            face_count: self.faces.len(),
            shell_count: self.shells.len(),
            open_boundary_edges,
            non_manifold_edges,
            dangling_edges,
            degenerate_faces,
            non_planar_vertices,
            is_watertight,
            total_surface_area_m2,
            signed_volume_m3: (vol6 / 6.0).abs(),
        }
    }
}

#[cfg(test)]
mod tests {
    use glam::{DVec2, DVec3};
    use kora_math::{courtyard_ring_with_hole, CurveKind, Plane64, Polygon2D, Tolerance};

    use crate::{PlanarBRep, PushPullMode, SliceKeep};

    #[test]
    fn extrude_courtyard_push_pull_split_heal_slice() {
        let tol = Tolerance::default();
        let outer = vec![
            DVec2::new(0.0, 0.0),
            DVec2::new(40.0, 0.0),
            DVec2::new(40.0, 30.0),
            DVec2::new(0.0, 30.0),
        ];
        let poly = courtyard_ring_with_hole(outer, 8.0).unwrap();
        // Outer area = 1200, hole = 24 * 14 = 336 => footprint = 864
        let mut brep = PlanarBRep::new();
        brep.extrude_polygon_2d(&poly, 0.0, 12.0, 1, &tol).unwrap();

        let rep = brep.validate(&tol);
        assert!(rep.is_watertight);
        assert!((rep.signed_volume_m3 - 864.0 * 12.0).abs() < 1e-1);
        assert!((brep.horizontal_slice_area(6.0) - 864.0).abs() < 1e-2);

        // Push/Pull roof up by +4m (height becomes 16m)
        let top_fid = brep
            .faces
            .iter()
            .find(|(_, f)| f.provenance.local_name.as_deref() == Some("top"))
            .unwrap()
            .0;
        brep.push_pull_face(top_fid, 4.0, PushPullMode::MoveFace, 2, &tol)
            .unwrap();
        let rep2 = brep.validate(&tol);
        assert!(rep2.is_watertight);
        assert!((rep2.signed_volume_m3 - 864.0 * 16.0).abs() < 1e-1);

        // Test simple box: split top face -> heal back -> slice diagonally/horizontally
        let mut box_brep = PlanarBRep::new();
        let sq = Polygon2D::from_outer(vec![
            DVec2::new(0.0, 0.0),
            DVec2::new(20.0, 0.0),
            DVec2::new(20.0, 10.0),
            DVec2::new(0.0, 10.0),
        ]);
        box_brep
            .extrude_polygon_2d(&sq, 0.0, 10.0, 1, &tol)
            .unwrap();
        let top = box_brep
            .faces
            .iter()
            .find(|(_, f)| f.provenance.local_name.as_deref() == Some("top"))
            .unwrap()
            .0;
        let split = box_brep
            .sketch_edge_on_face(
                top,
                DVec3::new(10.0, -1.0, 10.0),
                DVec3::new(10.0, 11.0, 10.0),
                2,
                &tol,
            )
            .unwrap();
        assert_eq!(split.len(), 2);

        // Extrude one half of the split top face up by +6m (stepped roof!)
        box_brep
            .push_pull_face(split[0], 6.0, PushPullMode::ExtrudeNew, 3, &tol)
            .unwrap();
        assert!((box_brep.horizontal_slice_area(5.0) - 200.0).abs() < 1e-2);
        assert!((box_brep.horizontal_slice_area(13.0) - 100.0).abs() < 1e-2);

        // Slice at Z=13 keeping below => volume becomes 200*10 + 100*3 = 2300
        box_brep
            .slice_by_plane(Plane64::xy(13.0), SliceKeep::KeepNegative, 4, &tol)
            .unwrap();
        let rep3 = box_brep.validate(&tol);
        assert!((rep3.signed_volume_m3 - 2300.0).abs() < 1.0);

        // Arc curve metadata test
        let cid = box_brep
            .add_curve_edges(
                CurveKind::Arc {
                    center: DVec3::new(0.0, 0.0, 0.0),
                    normal: DVec3::Z,
                    radius: 10.0,
                    start_dir: DVec3::X,
                    sweep_angle_rad: std::f64::consts::FRAC_PI_2,
                    segments: 12,
                },
                &tol,
            )
            .unwrap();
        assert_eq!(cid, 0);
        assert_eq!(box_brep.curves[0].edges.len(), 12);
    }

    #[test]
    fn offset_loop_and_coplanar_heal() {
        let tol = Tolerance::default();
        let mut brep = PlanarBRep::new();
        let sq = Polygon2D::from_outer(vec![
            DVec2::new(0.0, 0.0),
            DVec2::new(20.0, 0.0),
            DVec2::new(20.0, 20.0),
            DVec2::new(0.0, 20.0),
        ]);
        brep.extrude_polygon_2d(&sq, 0.0, 8.0, 1, &tol).unwrap();

        // Split top face into two coplanar halves, then delete shared seam edge to heal back to 1 face!
        let top = brep
            .faces
            .iter()
            .find(|(_, f)| f.provenance.local_name.as_deref() == Some("top"))
            .unwrap()
            .0;
        let split = brep
            .sketch_edge_on_face(
                top,
                DVec3::new(10.0, -2.0, 8.0),
                DVec3::new(10.0, 22.0, 8.0),
                2,
                &tol,
            )
            .unwrap();
        assert_eq!(split.len(), 2);

        // Find the interior shared edge between split[0] and split[1]
        let seam_eid = brep
            .edges
            .iter()
            .find(|(_, e)| {
                e.coedges.len() == 2 && {
                    let fa = brep.coedges[e.coedges[0]].face;
                    let fb = brep.coedges[e.coedges[1]].face;
                    (fa == split[0] && fb == split[1]) || (fa == split[1] && fb == split[0])
                }
            })
            .unwrap()
            .0;
        let healed = brep
            .delete_edge_heal_coplanar(seam_eid, 3, &tol)
            .unwrap()
            .unwrap();
        assert!((brep.face_area(healed) - 400.0).abs() < 1e-2);

        // Offset healed top face inward by 4m -> outer ring (256 m^2) + inner square (144 m^2)
        let (ring_f, inner_f) = brep.offset_face_loop(healed, 4.0, 4, &tol).unwrap();
        assert!((brep.face_area(ring_f) - 256.0).abs() < 1e-2);
        assert!((brep.face_area(inner_f) - 144.0).abs() < 1e-2);
        assert!(brep.has_coplanar_neighbor(inner_f, &tol));

        // Negative Push/Pull recesses inner face by -3m -> volume decreases by 144 * 3 = 432
        brep.push_pull_face(inner_f, -3.0, PushPullMode::ExtrudeNew, 5, &tol)
            .unwrap();
        let rep = brep.validate(&tol);
        assert!(rep.is_watertight);
        assert!((rep.signed_volume_m3 - (400.0 * 8.0 - 144.0 * 3.0)).abs() < 1.0);

        // Imprint rectangle on a fresh box roof and extrude penthouse
        let mut b2 = PlanarBRep::new();
        b2.extrude_polygon_2d(&sq, 0.0, 10.0, 1, &tol).unwrap();
        let top2 = b2
            .faces
            .iter()
            .find(|(_, f)| f.provenance.local_name.as_deref() == Some("top"))
            .unwrap()
            .0;
        let (_, imp) = b2
            .imprint_polygon_on_face(
                top2,
                &[
                    DVec3::new(4.0, 4.0, 10.0),
                    DVec3::new(14.0, 4.0, 10.0),
                    DVec3::new(14.0, 12.0, 10.0),
                    DVec3::new(4.0, 12.0, 10.0),
                ],
                2,
                &tol,
            )
            .unwrap();
        assert!(b2.has_coplanar_neighbor(imp, &tol));
        b2.push_pull_face(imp, 6.0, PushPullMode::ExtrudeNew, 3, &tol)
            .unwrap();
        let rep2 = b2.validate(&tol);
        assert!(rep2.is_watertight);
        assert!((rep2.signed_volume_m3 - (400.0 * 10.0 + 80.0 * 6.0)).abs() < 1.0);
    }
}
