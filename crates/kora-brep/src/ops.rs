use std::collections::{HashMap, HashSet};

use glam::{DMat4, DVec2, DVec3};
use kora_math::{clip_polygon_halfplane, inset_ring, signed_area, Plane64, Tolerance};
use serde::{Deserialize, Serialize};

use crate::facade::FaceRole;
use crate::types::{
    BRepError, EdgeFlags, EdgeId, FaceId, FaceProvenance, PlanarBRep, ProvenanceKind, VertId,
};

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum PushPullMode {
    /// Moves the target face along its normal and adjusts connected vertices & adjacent faces.
    MoveFace,
    /// Keeps the original face footprint as a boundary and extrudes new side walls + displaced cap.
    ExtrudeNew,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct PushPullResult {
    pub cap_face: FaceId,
    pub side_faces: Vec<FaceId>,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum SliceKeep {
    KeepPositive,
    KeepNegative,
    KeepBoth,
}

impl PlanarBRep {
    /// SketchUp sticky-geometry edge sketch on a target face:
    /// - If the line crosses the face cleanly, splits the face into 2 coplanar faces inheriting provenance & facade metadata.
    /// - Otherwise inserts a non-manifold construction/interior edge.
    pub fn sketch_edge_on_face(
        &mut self,
        face_id: FaceId,
        p0: DVec3,
        p1: DVec3,
        txn_id: u64,
        tol: &Tolerance,
    ) -> Result<Vec<FaceId>, BRepError> {
        let face = self
            .faces
            .get(face_id)
            .ok_or(BRepError::FaceNotFound)?
            .clone();
        let plane = face.plane;
        let q0 = plane.project_point(p0);
        let q1 = plane.project_point(p1);
        if q0.distance(q1) <= tol.snap_dist {
            return Err(BRepError::DegeneratePolygon("sketch edge too short".into()));
        }

        let a2 = plane.to_2d(q0);
        let b2 = plane.to_2d(q1);
        let dir = (b2 - a2).normalize();
        let n_pos = DVec2::new(-dir.y, dir.x);
        let n_neg = -n_pos;

        let outer_3d = self.face_outer_points(face_id);
        let outer_2d: Vec<DVec2> = outer_3d.iter().map(|&p| plane.to_2d(p)).collect();

        let poly_pos = clip_polygon_halfplane(&outer_2d, a2, n_pos);
        let poly_neg = clip_polygon_halfplane(&outer_2d, a2, n_neg);

        if poly_pos.len() >= 3
            && poly_neg.len() >= 3
            && signed_area(&poly_pos).abs() > tol.min_area
            && signed_area(&poly_neg).abs() > tol.min_area
        {
            // Partition any existing holes to whichever side contains their centroid.
            let existing_holes_2d: Vec<Vec<DVec2>> = self
                .face_hole_points(face_id)
                .into_iter()
                .map(|ring| ring.into_iter().map(|p| plane.to_2d(p)).collect())
                .collect();

            let mut holes_pos: Vec<Vec<DVec3>> = Vec::new();
            let mut holes_neg: Vec<Vec<DVec3>> = Vec::new();
            for h in existing_holes_2d {
                let c = kora_math::ring_centroid(&h);
                let h3: Vec<DVec3> = h.into_iter().map(|uv| plane.from_2d(uv)).collect();
                if (c - a2).dot(n_pos) >= 0.0 {
                    holes_pos.push(h3);
                } else {
                    holes_neg.push(h3);
                }
            }

            let parent_name = face.provenance.local_name.clone();
            let role = face.role.clone();
            let facade = face.facade.clone();
            let material_id = face.material_id;

            self.remove_face(face_id);

            let pts_pos: Vec<DVec3> = poly_pos.into_iter().map(|uv| plane.from_2d(uv)).collect();
            let pts_neg: Vec<DVec3> = poly_neg.into_iter().map(|uv| plane.from_2d(uv)).collect();

            let f0 = self.add_face(
                &pts_pos,
                &holes_pos,
                FaceProvenance {
                    origin_txn: txn_id,
                    kind: ProvenanceKind::SplitChild {
                        parent_name: parent_name.clone(),
                        sub_index: 0,
                    },
                    local_name: parent_name.as_ref().map(|n| format!("{n}:a")),
                },
                role.clone(),
                tol,
            )?;
            let f1 = self.add_face(
                &pts_neg,
                &holes_neg,
                FaceProvenance {
                    origin_txn: txn_id,
                    kind: ProvenanceKind::SplitChild {
                        parent_name: parent_name.clone(),
                        sub_index: 1,
                    },
                    local_name: parent_name.as_ref().map(|n| format!("{n}:b")),
                },
                role,
                tol,
            )?;
            for fid in [f0, f1] {
                if let Some(f) = self.faces.get_mut(fid) {
                    f.facade = facade.clone();
                    f.material_id = material_id;
                }
            }
            self.stitch_t_junctions(tol);
            let split_ids: Vec<FaceId> = self
                .faces
                .iter()
                .filter(|(_, f)| {
                    f.provenance.origin_txn == txn_id
                        && matches!(f.provenance.kind, ProvenanceKind::SplitChild { .. })
                })
                .map(|(id, _)| id)
                .collect();
            return Ok(if split_ids.len() == 2 {
                split_ids
            } else {
                vec![f0, f1]
            });
        }

        // Non-splitting dangling interior edge (non-manifold supported)
        let v0 = self.find_or_insert_vertex(q0, tol);
        let v1 = self.find_or_insert_vertex(q1, tol);
        let _ = self.find_or_insert_edge(v0, v1, EdgeFlags::construction());
        Ok(vec![face_id])
    }

    /// SketchUp Offset tool on a planar face: creates `(outer_ring_face, inner_face)`.
    pub fn offset_face_loop(
        &mut self,
        face_id: FaceId,
        inset_dist: f64,
        txn_id: u64,
        tol: &Tolerance,
    ) -> Result<(FaceId, FaceId), BRepError> {
        if inset_dist <= tol.snap_dist {
            return Err(BRepError::OperationFailed(
                "inset distance must be positive".into(),
            ));
        }
        let face = self
            .faces
            .get(face_id)
            .ok_or(BRepError::FaceNotFound)?
            .clone();
        let plane = face.plane;
        let outer_3d = self.face_outer_points(face_id);
        let outer_2d: Vec<DVec2> = outer_3d.iter().map(|&p| plane.to_2d(p)).collect();
        let inner_2d = inset_ring(&outer_2d, &[inset_dist])
            .ok_or_else(|| BRepError::OperationFailed("offset collapsed face".into()))?;

        let inner_3d: Vec<DVec3> = inner_2d.iter().map(|&uv| plane.from_2d(uv)).collect();
        let mut existing_holes = self.face_hole_points(face_id);
        existing_holes.push(inner_3d.clone());

        let parent_name = face.provenance.local_name.clone();
        let role = face.role.clone();
        let facade = face.facade.clone();

        self.remove_face(face_id);

        let outer_face = self.add_face(
            &outer_3d,
            &existing_holes,
            FaceProvenance {
                origin_txn: txn_id,
                kind: ProvenanceKind::OffsetRing {
                    parent_name: parent_name.clone(),
                },
                local_name: parent_name.as_ref().map(|n| format!("{n}:ring")),
            },
            role.clone(),
            tol,
        )?;
        let inner_face = self.add_face(
            &inner_3d,
            &[],
            FaceProvenance {
                origin_txn: txn_id,
                kind: ProvenanceKind::OffsetInner {
                    parent_name: parent_name.clone(),
                },
                local_name: parent_name.as_ref().map(|n| format!("{n}:inner")),
            },
            role,
            tol,
        )?;
        for fid in [outer_face, inner_face] {
            if let Some(f) = self.faces.get_mut(fid) {
                f.facade = facade.clone();
            }
        }
        self.rebuild_shells();
        Ok((outer_face, inner_face))
    }

    /// Imprint a coplanar polygon (e.g. a drawn rectangle) strictly inside `face_id`,
    /// creating `(outer_holed_face, inner_face)` ready for immediate SketchUp Push/Pull.
    pub fn imprint_polygon_on_face(
        &mut self,
        face_id: FaceId,
        poly_3d: &[DVec3],
        txn_id: u64,
        tol: &Tolerance,
    ) -> Result<(FaceId, FaceId), BRepError> {
        let face = self
            .faces
            .get(face_id)
            .ok_or(BRepError::FaceNotFound)?
            .clone();
        let plane = face.plane;
        let mut inner_3d: Vec<DVec3> = poly_3d.iter().map(|&p| plane.project_point(p)).collect();
        inner_3d = crate::brep::dedup_points_3d(&inner_3d, tol.snap_dist);
        if inner_3d.len() < 3 {
            return Err(BRepError::DegeneratePolygon(
                "imprint polygon has < 3 vertices".into(),
            ));
        }

        let outer_3d = self.face_outer_points(face_id);
        let outer_2d: Vec<DVec2> = outer_3d.iter().map(|&p| plane.to_2d(p)).collect();
        let mut inner_2d: Vec<DVec2> = inner_3d.iter().map(|&p| plane.to_2d(p)).collect();
        if signed_area(&inner_2d) < 0.0 {
            inner_2d.reverse();
            inner_3d.reverse();
        }
        if signed_area(&inner_2d).abs() < tol.min_area {
            return Err(BRepError::DegeneratePolygon(
                "imprint polygon area too small".into(),
            ));
        }

        // Clip the imprinted polygon against the host face outer ring if host is convex,
        // or ensure at least its centroid lies inside the host face.
        let inner_centroid = kora_math::ring_centroid(&inner_2d);
        if !kora_math::point_in_ring(inner_centroid, &outer_2d) {
            return Err(BRepError::OperationFailed(
                "imprinted rectangle center must lie inside target face".into(),
            ));
        }

        // Slightly inset inner loop if any vertex touches the outer boundary to keep a valid hole ring;
        // if vertices sit strictly inside, use exact points!
        let mut existing_holes = self.face_hole_points(face_id);
        let touches_boundary = inner_2d.iter().any(|&p| {
            (0..outer_2d.len()).any(|i| {
                kora_math::segment_distance_2d(
                    p,
                    p,
                    outer_2d[i],
                    outer_2d[(i + 1) % outer_2d.len()],
                ) < 0.05
            })
        });
        let final_inner_3d = if touches_boundary {
            if let Some(shrunk) = inset_ring(&inner_2d, &[0.08]) {
                shrunk.into_iter().map(|uv| plane.from_2d(uv)).collect()
            } else {
                inner_3d
            }
        } else {
            inner_3d
        };

        existing_holes.push(final_inner_3d.clone());

        let parent_name = face.provenance.local_name.clone();
        let role = face.role.clone();
        let facade = face.facade.clone();
        let mat = face.material_id;

        self.remove_face(face_id);

        let outer_face = self.add_face(
            &outer_3d,
            &existing_holes,
            FaceProvenance {
                origin_txn: txn_id,
                kind: ProvenanceKind::OffsetRing {
                    parent_name: parent_name.clone(),
                },
                local_name: parent_name.as_ref().map(|n| format!("{n}:host")),
            },
            role.clone(),
            tol,
        )?;
        let inner_face = self.add_face(
            &final_inner_3d,
            &[],
            FaceProvenance {
                origin_txn: txn_id,
                kind: ProvenanceKind::OffsetInner {
                    parent_name: parent_name.clone(),
                },
                local_name: parent_name.as_ref().map(|n| format!("{n}:imprint")),
            },
            role,
            tol,
        )?;
        for fid in [outer_face, inner_face] {
            if let Some(f) = self.faces.get_mut(fid) {
                f.facade = facade.clone();
                f.material_id = mat;
            }
        }
        self.rebuild_shells();
        Ok((outer_face, inner_face))
    }

    /// Check whether `face_id` shares an edge with another coplanar face (e.g. after Line split or Offset/Imprint),
    /// in which case SketchUp automatically extrudes a new volume rather than dragging shared vertices.
    pub fn has_coplanar_neighbor(&self, face_id: FaceId, tol: &Tolerance) -> bool {
        let Some(face) = self.faces.get(face_id) else {
            return false;
        };
        for cid in self.loop_coedges(face.outer) {
            let eid = self.coedges[cid].edge;
            for &other_cid in &self.edges[eid].coedges {
                let other_fid = self.coedges[other_cid].face;
                if other_fid != face_id {
                    if let Some(of) = self.faces.get(other_fid) {
                        if face.plane.is_same_oriented_plane(of.plane, tol) {
                            return true;
                        }
                    }
                }
            }
        }
        false
    }

    /// SketchUp Push/Pull on a face along its normal vector.
    pub fn push_pull_face(
        &mut self,
        face_id: FaceId,
        distance: f64,
        mode: PushPullMode,
        txn_id: u64,
        tol: &Tolerance,
    ) -> Result<PushPullResult, BRepError> {
        let face = self.faces.get(face_id).ok_or(BRepError::FaceNotFound)?;
        let dir = face.plane.normal;
        self.push_pull_face_along(face_id, dir, distance, mode, txn_id, tol)
    }

    /// Coordinate-axis or arbitrary-vector Push/Pull on a face (`delta = direction.normalize() * distance`).
    pub fn push_pull_face_along(
        &mut self,
        face_id: FaceId,
        direction: DVec3,
        distance: f64,
        mode: PushPullMode,
        txn_id: u64,
        tol: &Tolerance,
    ) -> Result<PushPullResult, BRepError> {
        if distance.abs() <= tol.snap_dist {
            return Ok(PushPullResult {
                cap_face: face_id,
                side_faces: Vec::new(),
            });
        }
        let dir_norm = direction.normalize_or_zero();
        if dir_norm.length_squared() < 0.5 {
            return Err(BRepError::OperationFailed(
                "zero push/pull direction".into(),
            ));
        }
        let face = self
            .faces
            .get(face_id)
            .ok_or(BRepError::FaceNotFound)?
            .clone();
        let delta = dir_norm * distance;
        // If direction is nearly tangent to the face plane, extrude_new would create degenerate zero-height walls -> use MoveFace.
        let effective_mode =
            if mode == PushPullMode::ExtrudeNew && dir_norm.dot(face.plane.normal).abs() < 0.1 {
                PushPullMode::MoveFace
            } else {
                mode
            };

        match effective_mode {
            PushPullMode::MoveFace => {
                // Collect all unique vertices on this face (outer + holes) and translate them.
                let mut vert_set: HashSet<VertId> = HashSet::new();
                for vid in self.loop_vertices(face.outer) {
                    vert_set.insert(vid);
                }
                for &hl in &face.holes {
                    for vid in self.loop_vertices(hl) {
                        vert_set.insert(vid);
                    }
                }
                for vid in &vert_set {
                    if let Some(v) = self.verts.get_mut(*vid) {
                        v.pos += delta;
                    }
                }
                // Recompute planes for all faces touching any moved vertex.
                let affected_faces: Vec<FaceId> = self.faces.keys().collect();
                for fid in affected_faces {
                    let pts = self.face_outer_points(fid);
                    if let Some(new_plane) = Plane64::from_polygon_ccw(&pts) {
                        if let Some(f) = self.faces.get_mut(fid) {
                            // Keep consistent orientation with previous normal when parallel.
                            let aligned = if new_plane.normal.dot(f.plane.normal) < 0.0 {
                                new_plane.flipped()
                            } else {
                                new_plane
                            };
                            f.plane = aligned;
                        }
                    }
                }
                self.rebuild_shells();
                Ok(PushPullResult {
                    cap_face: face_id,
                    side_faces: Vec::new(),
                })
            }
            PushPullMode::ExtrudeNew => {
                let outer_pts = self.face_outer_points(face_id);
                let hole_pts = self.face_hole_points(face_id);
                let role = face.role.clone();
                let facade = face.facade.clone();
                let parent_name = face.provenance.local_name.clone();

                // Remove original face so the extruded volume connects cleanly without internal coplanar wall.
                self.remove_face(face_id);

                let displaced_outer: Vec<DVec3> = outer_pts.iter().map(|&p| p + delta).collect();
                let displaced_holes: Vec<Vec<DVec3>> = hole_pts
                    .iter()
                    .map(|ring| ring.iter().map(|&p| p + delta).collect())
                    .collect();

                let cap_face = self.add_face(
                    &displaced_outer,
                    &displaced_holes,
                    FaceProvenance {
                        origin_txn: txn_id,
                        kind: face.provenance.kind.clone(),
                        local_name: parent_name.clone(),
                    },
                    role,
                    tol,
                )?;
                if let Some(f) = self.faces.get_mut(cap_face) {
                    f.facade = facade;
                }

                let mut side_faces = Vec::new();
                let add_ring_walls = |brep: &mut PlanarBRep,
                                      base_ring: &[DVec3],
                                      disp_ring: &[DVec3],
                                      side_faces: &mut Vec<FaceId>|
                 -> Result<(), BRepError> {
                    let n = base_ring.len();
                    for i in 0..n {
                        let a0 = base_ring[i];
                        let a1 = base_ring[(i + 1) % n];
                        let b0 = disp_ring[i];
                        let b1 = disp_ring[(i + 1) % n];
                        // Because `disp - base` follows `sign(distance) * normal`,
                        // `[a0, a1, b1, b0]` automatically yields outward normals for extrusion (distance > 0)
                        // and inward cavity normals for recessing (distance < 0)!
                        let quad = vec![a0, a1, b1, b0];
                        let sf = brep.add_face(
                            &quad,
                            &[],
                            FaceProvenance::named(
                                txn_id,
                                ProvenanceKind::ExtrudedSide {
                                    source_edge_idx: i as u32,
                                },
                                format!(
                                    "{}:extrude_side:{i}",
                                    parent_name.as_deref().unwrap_or("face")
                                ),
                            ),
                            Some(FaceRole::Facade {
                                facing_site_edge: None,
                            }),
                            tol,
                        )?;
                        side_faces.push(sf);
                    }
                    Ok(())
                };

                add_ring_walls(self, &outer_pts, &displaced_outer, &mut side_faces)?;
                for (base_h, disp_h) in hole_pts.iter().zip(displaced_holes.iter()) {
                    add_ring_walls(self, base_h, disp_h, &mut side_faces)?;
                }

                self.rebuild_shells();
                Ok(PushPullResult {
                    cap_face,
                    side_faces,
                })
            }
        }
    }

    /// Slice the BRep against an arbitrary 3D plane, capping the cut section watertight.
    pub fn slice_by_plane(
        &mut self,
        cut_plane: Plane64,
        keep: SliceKeep,
        txn_id: u64,
        tol: &Tolerance,
    ) -> Result<Vec<FaceId>, BRepError> {
        type PendingFace = (
            Vec<DVec3>,
            Vec<Vec<DVec3>>,
            FaceProvenance,
            Option<FaceRole>,
            Option<crate::FacadeControl>,
            Option<u32>,
        );
        let existing_faces: Vec<FaceId> = self.faces.keys().collect();
        let mut new_faces: Vec<PendingFace> = Vec::new();
        let mut cut_segments_2d: Vec<(DVec2, DVec2)> = Vec::new();

        for fid in existing_faces {
            let face = self.faces[fid].clone();
            let outer = self.face_outer_points(fid);
            let holes = self.face_hole_points(fid);
            let dists: Vec<f64> = outer
                .iter()
                .map(|&p| cut_plane.signed_distance(p))
                .collect();
            let has_pos = dists.iter().any(|&d| d > tol.plane_dist);
            let has_neg = dists.iter().any(|&d| d < -tol.plane_dist);

            if !has_pos && !has_neg {
                // Coplanar with cut plane
                if matches!(keep, SliceKeep::KeepBoth | SliceKeep::KeepPositive) {
                    new_faces.push((
                        outer,
                        holes,
                        face.provenance,
                        face.role,
                        face.facade,
                        face.material_id,
                    ));
                }
                continue;
            }
            if has_pos && !has_neg {
                if matches!(keep, SliceKeep::KeepPositive | SliceKeep::KeepBoth) {
                    new_faces.push((
                        outer,
                        holes,
                        face.provenance,
                        face.role,
                        face.facade,
                        face.material_id,
                    ));
                }
                continue;
            }
            if has_neg && !has_pos {
                if matches!(keep, SliceKeep::KeepNegative | SliceKeep::KeepBoth) {
                    new_faces.push((
                        outer,
                        holes,
                        face.provenance,
                        face.role,
                        face.facade,
                        face.material_id,
                    ));
                }
                continue;
            }

            // Face straddles cut_plane -> clip in 3D against positive & negative halfspaces
            let (pos_ring, cross_pts) = clip_ring_3d(&outer, cut_plane, true, tol.plane_dist);
            let (neg_ring, _) = clip_ring_3d(&outer, cut_plane, false, tol.plane_dist);

            if cross_pts.len() >= 2 {
                // Orient segment on cut plane using face.plane.normal x cut_plane.normal
                let tangent3 = cut_plane.normal.cross(face.plane.normal);
                let mut pts2: Vec<DVec2> = cross_pts.iter().map(|&p| cut_plane.to_2d(p)).collect();
                let t2 = {
                    let (_, u, v) = cut_plane.local_basis();
                    DVec2::new(tangent3.dot(u), tangent3.dot(v)).normalize_or(DVec2::X)
                };
                pts2.sort_by(|a, b| {
                    a.dot(t2)
                        .partial_cmp(&b.dot(t2))
                        .unwrap_or(std::cmp::Ordering::Equal)
                });
                for pair in pts2.as_chunks::<2>().0 {
                    if pair[0].distance(pair[1]) > tol.snap_dist {
                        cut_segments_2d.push((pair[0], pair[1]));
                    }
                }
            }

            if matches!(keep, SliceKeep::KeepPositive | SliceKeep::KeepBoth) && pos_ring.len() >= 3
            {
                new_faces.push((
                    pos_ring,
                    Vec::new(),
                    FaceProvenance {
                        origin_txn: txn_id,
                        kind: ProvenanceKind::SplitChild {
                            parent_name: face.provenance.local_name.clone(),
                            sub_index: 0,
                        },
                        local_name: face.provenance.local_name.clone(),
                    },
                    face.role.clone(),
                    face.facade.clone(),
                    face.material_id,
                ));
            }
            if matches!(keep, SliceKeep::KeepNegative | SliceKeep::KeepBoth) && neg_ring.len() >= 3
            {
                new_faces.push((
                    neg_ring,
                    Vec::new(),
                    FaceProvenance {
                        origin_txn: txn_id,
                        kind: ProvenanceKind::SplitChild {
                            parent_name: face.provenance.local_name.clone(),
                            sub_index: 1,
                        },
                        local_name: face.provenance.local_name.clone(),
                    },
                    face.role,
                    face.facade,
                    face.material_id,
                ));
            }
        }

        // Rebuild BRep cleanly from surviving faces + cut caps.
        let preserved_curves = self.curves.clone();
        let preserved_next = self.next_curve_id;
        *self = PlanarBRep::new();
        self.curves = preserved_curves;
        self.next_curve_id = preserved_next;

        for (outer, holes, prov, role, facade, mat) in new_faces {
            if let Ok(fid) = self.add_face(&outer, &holes, prov, role, tol) {
                if let Some(f) = self.faces.get_mut(fid) {
                    f.facade = facade;
                    f.material_id = mat;
                }
            }
        }

        // Chain cut segments into closed cap loops on `cut_plane`.
        let cap_loops = chain_segments_2d(&cut_segments_2d, tol.snap_dist * 10.0);
        let mut cap_faces = Vec::new();
        for (idx, mut loop2d) in cap_loops.into_iter().enumerate() {
            if loop2d.len() < 3 || signed_area(&loop2d).abs() < tol.min_area {
                continue;
            }
            // If keeping negative halfspace, outward cap normal is +cut_plane.normal (CCW in cut_plane);
            // if keeping positive halfspace, outward cap normal is -cut_plane.normal (CW in cut_plane).
            if matches!(keep, SliceKeep::KeepNegative | SliceKeep::KeepBoth) {
                if signed_area(&loop2d) < 0.0 {
                    loop2d.reverse();
                }
                let cap3: Vec<DVec3> = loop2d.iter().map(|&uv| cut_plane.from_2d(uv)).collect();
                if let Ok(cf) = self.add_face(
                    &cap3,
                    &[],
                    FaceProvenance::named(
                        txn_id,
                        ProvenanceKind::SplitChild {
                            parent_name: Some("slice_cap".into()),
                            sub_index: idx as u16,
                        },
                        format!("cut_cap:{idx}"),
                    ),
                    Some(if cut_plane.normal.z.abs() > 0.9 {
                        FaceRole::StepBackRoof
                    } else {
                        FaceRole::CutSection
                    }),
                    tol,
                ) {
                    cap_faces.push(cf);
                }
            }
            if matches!(keep, SliceKeep::KeepPositive) {
                if signed_area(&loop2d) > 0.0 {
                    loop2d.reverse();
                }
                let cap3: Vec<DVec3> = loop2d.iter().map(|&uv| cut_plane.from_2d(uv)).collect();
                if let Ok(cf) = self.add_face(
                    &cap3,
                    &[],
                    FaceProvenance::named(
                        txn_id,
                        ProvenanceKind::SplitChild {
                            parent_name: Some("slice_cap".into()),
                            sub_index: idx as u16,
                        },
                        format!("cut_cap:{idx}"),
                    ),
                    Some(FaceRole::CutSection),
                    tol,
                ) {
                    cap_faces.push(cf);
                }
            }
        }

        self.rebuild_shells();
        Ok(cap_faces)
    }

    /// SketchUp coplanar healing: deletes an interior edge shared by two coplanar same-oriented faces
    /// and merges them into a single face.
    pub fn delete_edge_heal_coplanar(
        &mut self,
        edge_id: EdgeId,
        txn_id: u64,
        tol: &Tolerance,
    ) -> Result<Option<FaceId>, BRepError> {
        let edge = self
            .edges
            .get(edge_id)
            .ok_or(BRepError::EdgeNotFound)?
            .clone();
        if edge.coedges.len() != 2 {
            // If dangling construction edge, just remove it cleanly.
            if edge.coedges.is_empty() {
                self.edges.remove(edge_id);
                if let Some(v0) = self.verts.get_mut(edge.v0) {
                    v0.edges.retain(|x| *x != edge_id);
                }
                if let Some(v1) = self.verts.get_mut(edge.v1) {
                    v1.edges.retain(|x| *x != edge_id);
                }
                return Ok(None);
            }
            return Err(BRepError::OperationFailed(
                "edge must be shared by exactly 2 faces to heal".into(),
            ));
        }

        let f0_id = self.coedges[edge.coedges[0]].face;
        let f1_id = self.coedges[edge.coedges[1]].face;
        if f0_id == f1_id {
            return Err(BRepError::OperationFailed("self-shared edge".into()));
        }
        let f0 = self.faces[f0_id].clone();
        let f1 = self.faces[f1_id].clone();
        if !f0.plane.is_same_oriented_plane(f1.plane, tol) {
            return Err(BRepError::OperationFailed(
                "adjacent faces are not coplanar with matching orientation".into(),
            ));
        }

        // Collect all directed boundary edges of both faces excluding shared edges between f0 and f1.
        let mut shared_edges: HashSet<EdgeId> = HashSet::new();
        for cid in self.loop_coedges(f0.outer) {
            let eid = self.coedges[cid].edge;
            if self.edges[eid]
                .coedges
                .iter()
                .any(|&c| self.coedges[c].face == f1_id)
            {
                shared_edges.insert(eid);
            }
        }

        let mut next_map: HashMap<VertId, VertId> = HashMap::new();
        for &fid in &[f0_id, f1_id] {
            let outer = self.faces[fid].outer;
            for cid in self.loop_coedges(outer) {
                let ce = &self.coedges[cid];
                if shared_edges.contains(&ce.edge) {
                    continue;
                }
                let e = &self.edges[ce.edge];
                let (from, to) = if ce.forward {
                    (e.v0, e.v1)
                } else {
                    (e.v1, e.v0)
                };
                next_map.insert(from, to);
            }
        }

        let start = *next_map
            .keys()
            .next()
            .ok_or_else(|| BRepError::OperationFailed("empty merged boundary".into()))?;
        let mut merged_pts = Vec::new();
        let mut cur = start;
        for _ in 0..=next_map.len() {
            merged_pts.push(self.verts[cur].pos);
            match next_map.get(&cur) {
                Some(&nxt) => {
                    cur = nxt;
                    if cur == start {
                        break;
                    }
                }
                None => break,
            }
        }

        if merged_pts.len() < 3 || cur != start {
            return Err(BRepError::OperationFailed(
                "failed to trace closed healed loop".into(),
            ));
        }

        let mut holes = self.face_hole_points(f0_id);
        holes.extend(self.face_hole_points(f1_id));

        self.remove_face(f0_id);
        self.remove_face(f1_id);

        let merged_id = self.add_face(
            &merged_pts,
            &holes,
            FaceProvenance {
                origin_txn: txn_id,
                kind: ProvenanceKind::HealedMerge,
                local_name: f0.provenance.local_name.or(f1.provenance.local_name),
            },
            f0.role.or(f1.role),
            tol,
        )?;
        if let Some(f) = self.faces.get_mut(merged_id) {
            f.facade = f0.facade.or(f1.facade);
            f.material_id = f0.material_id.or(f1.material_id);
        }
        self.rebuild_shells();
        Ok(Some(merged_id))
    }

    pub fn transform(&mut self, mat: DMat4) {
        for v in self.verts.values_mut() {
            v.pos = mat.transform_point3(v.pos);
        }
        let face_ids: Vec<FaceId> = self.faces.keys().collect();
        for fid in face_ids {
            let pts = self.face_outer_points(fid);
            if let Some(p) = Plane64::from_polygon_ccw(&pts) {
                if let Some(f) = self.faces.get_mut(fid) {
                    f.plane = p;
                }
            }
        }
    }

    pub fn rotate_z_around(&mut self, pivot: DVec3, angle_rad: f64) {
        let mat = DMat4::from_translation(pivot)
            * DMat4::from_rotation_z(angle_rad)
            * DMat4::from_translation(-pivot);
        self.transform(mat);
    }

    pub fn scale_around(&mut self, pivot: DVec3, scale: DVec3) {
        let safe = DVec3::new(scale.x.max(0.05), scale.y.max(0.05), scale.z.max(0.05));
        let mat = DMat4::from_translation(pivot)
            * DMat4::from_scale(safe)
            * DMat4::from_translation(-pivot);
        self.transform(mat);
    }

    /// Eliminate T-junctions by inserting any existing BRep vertex that lies strictly on the
    /// open interior of a face boundary segment, restoring watertight edge-sharing.
    pub fn stitch_t_junctions(&mut self, tol: &Tolerance) {
        let all_pts: Vec<DVec3> = self.verts.values().map(|v| v.pos).collect();
        let eps = tol.snap_dist * 5.0;

        let refine_ring = |ring: &[DVec3]| -> Vec<DVec3> {
            let mut out = Vec::with_capacity(ring.len());
            for i in 0..ring.len() {
                let a = ring[i];
                let b = ring[(i + 1) % ring.len()];
                out.push(a);
                let ab = b - a;
                let len_sq = ab.length_squared();
                if len_sq < eps * eps {
                    continue;
                }
                let mut mids: Vec<(f64, DVec3)> = Vec::new();
                for &p in &all_pts {
                    let t = (p - a).dot(ab) / len_sq;
                    if t > 1e-4 && t < 1.0 - 1e-4 {
                        let proj = a + ab * t;
                        if proj.distance(p) <= eps {
                            mids.push((t, p));
                        }
                    }
                }
                mids.sort_by(|x, y| x.0.partial_cmp(&y.0).unwrap_or(std::cmp::Ordering::Equal));
                for (_, mp) in mids {
                    if out.last().map(|q| q.distance(mp) > eps).unwrap_or(true)
                        && mp.distance(b) > eps
                    {
                        out.push(mp);
                    }
                }
            }
            out
        };

        let mut rebuilt = Vec::with_capacity(self.faces.len());
        for (fid, face) in &self.faces {
            let outer = refine_ring(&self.face_outer_points(fid));
            let holes: Vec<Vec<DVec3>> = self
                .face_hole_points(fid)
                .iter()
                .map(|h| refine_ring(h))
                .collect();
            rebuilt.push((
                outer,
                holes,
                face.provenance.clone(),
                face.role.clone(),
                face.facade.clone(),
                face.material_id,
            ));
        }

        let curves = self.curves.clone();
        let next_cid = self.next_curve_id;
        *self = PlanarBRep::new();
        self.curves = curves;
        self.next_curve_id = next_cid;

        for (outer, holes, prov, role, facade, mat) in rebuilt {
            if let Ok(fid) = self.add_face(&outer, &holes, prov, role, tol) {
                if let Some(f) = self.faces.get_mut(fid) {
                    f.facade = facade;
                    f.material_id = mat;
                }
            }
        }
        self.rebuild_shells();
    }

    /// Greedily merge adjacent coplanar same-oriented faces (with compatible roles/facades)
    /// and simplify redundant collinear boundary vertices, producing pure minimal SketchUp faces.
    pub fn heal_all_coplanar(&mut self, txn_id: u64, tol: &Tolerance) {
        for _ in 0..256 {
            let candidate = self.edges.iter().find_map(|(eid, e)| {
                if e.coedges.len() != 2 {
                    return None;
                }
                let f0_id = self.coedges[e.coedges[0]].face;
                let f1_id = self.coedges[e.coedges[1]].face;
                if f0_id == f1_id {
                    return None;
                }
                let f0 = &self.faces[f0_id];
                let f1 = &self.faces[f1_id];
                if !f0.plane.is_same_oriented_plane(f1.plane, tol) {
                    return None;
                }
                if f0.role != f1.role {
                    return None;
                }
                if f0.facade != f1.facade {
                    return None;
                }
                if !f0.holes.is_empty() || !f1.holes.is_empty() {
                    return None;
                }
                Some(eid)
            });
            let Some(eid) = candidate else {
                break;
            };
            if self.delete_edge_heal_coplanar(eid, txn_id, tol).is_err() {
                break;
            }
        }
    }
}

fn clip_ring_3d(
    ring: &[DVec3],
    plane: Plane64,
    keep_positive: bool,
    eps: f64,
) -> (Vec<DVec3>, Vec<DVec3>) {
    let mut out = Vec::new();
    let mut crossings = Vec::new();
    let sign = if keep_positive { 1.0 } else { -1.0 };

    for i in 0..ring.len() {
        let a = ring[i];
        let b = ring[(i + 1) % ring.len()];
        let da = plane.signed_distance(a) * sign;
        let db = plane.signed_distance(b) * sign;
        let a_in = da >= -eps;
        if a_in {
            out.push(a);
        }
        if (da > eps && db < -eps) || (da < -eps && db > eps) {
            let t = (da / (da - db)).clamp(0.0, 1.0);
            let p = a.lerp(b, t);
            out.push(p);
            crossings.push(p);
        } else if da.abs() <= eps {
            crossings.push(a);
        }
    }
    (
        crate::brep::dedup_points_3d(&out, eps),
        crate::brep::dedup_points_3d(&crossings, eps),
    )
}

fn chain_segments_2d(segments: &[(DVec2, DVec2)], tol: f64) -> Vec<Vec<DVec2>> {
    let mut remaining: Vec<(DVec2, DVec2)> = segments.to_vec();
    let mut loops = Vec::new();

    while let Some((start, mut cur)) = remaining.pop() {
        let mut poly = vec![start, cur];
        let mut closed = false;
        loop {
            if cur.distance(start) <= tol && poly.len() >= 3 {
                poly.pop();
                closed = true;
                break;
            }
            let next_idx = remaining
                .iter()
                .position(|&(a, b)| a.distance(cur) <= tol || b.distance(cur) <= tol);
            let Some(idx) = next_idx else {
                break;
            };
            let (a, b) = remaining.swap_remove(idx);
            let nxt = if a.distance(cur) <= tol { b } else { a };
            if nxt.distance(cur) > tol {
                poly.push(nxt);
                cur = nxt;
            }
        }
        if closed && poly.len() >= 3 {
            loops.push(poly);
        }
    }
    loops
}
