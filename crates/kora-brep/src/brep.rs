use std::collections::{HashMap, HashSet, VecDeque};

use glam::{DVec2, DVec3};
use kora_math::{signed_area, Aabb3, CurveKind, CurveMeta, Plane64, Polygon2D, Tolerance};
use smallvec::SmallVec;

use crate::facade::FaceRole;
use crate::types::{
    BRepCurve, BRepError, CoEdge, CoEdgeId, Edge, EdgeFlags, EdgeId, Face, FaceId, FaceProvenance,
    Loop, LoopId, PlanarBRep, ProvenanceKind, Shell, ShellId, VertId, Vertex,
};

impl PlanarBRep {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn find_or_insert_vertex(&mut self, pos: DVec3, tol: &Tolerance) -> VertId {
        let eps_sq = tol.snap_dist * tol.snap_dist;
        for (id, v) in &self.verts {
            if v.pos.distance_squared(pos) <= eps_sq {
                return id;
            }
        }
        self.verts.insert(Vertex {
            pos,
            edges: SmallVec::new(),
        })
    }

    pub fn find_edge_between(&self, a: VertId, b: VertId) -> Option<(EdgeId, bool)> {
        let va = self.verts.get(a)?;
        for &eid in &va.edges {
            if let Some(e) = self.edges.get(eid) {
                if e.v0 == a && e.v1 == b {
                    return Some((eid, true));
                }
                if e.v0 == b && e.v1 == a {
                    return Some((eid, false));
                }
            }
        }
        None
    }

    pub fn find_or_insert_edge(
        &mut self,
        a: VertId,
        b: VertId,
        flags: EdgeFlags,
    ) -> Option<(EdgeId, bool)> {
        if a == b {
            return None;
        }
        if let Some(found) = self.find_edge_between(a, b) {
            return Some(found);
        }
        let eid = self.edges.insert(Edge {
            v0: a,
            v1: b,
            coedges: SmallVec::new(),
            flags,
            curve_id: None,
        });
        if let Some(va) = self.verts.get_mut(a) {
            va.edges.push(eid);
        }
        if let Some(vb) = self.verts.get_mut(b) {
            vb.edges.push(eid);
        }
        Some((eid, true))
    }

    /// Insert a planar face with an outer CCW ring and zero or more CW hole rings.
    pub fn add_face(
        &mut self,
        outer_pts: &[DVec3],
        hole_rings: &[Vec<DVec3>],
        provenance: FaceProvenance,
        role: Option<FaceRole>,
        tol: &Tolerance,
    ) -> Result<FaceId, BRepError> {
        let cleaned_outer = dedup_points_3d(outer_pts, tol.snap_dist);
        if cleaned_outer.len() < 3 {
            return Err(BRepError::DegeneratePolygon(
                "outer ring has fewer than 3 unique vertices".into(),
            ));
        }
        let plane = Plane64::from_polygon_ccw(&cleaned_outer).ok_or_else(|| {
            BRepError::DegeneratePolygon("cannot compute plane for outer ring".into())
        })?;

        let outer_2d: Vec<DVec2> = cleaned_outer.iter().map(|&p| plane.to_2d(p)).collect();
        let outer_area = signed_area(&outer_2d);
        if outer_area.abs() < tol.min_area {
            return Err(BRepError::DegeneratePolygon(
                "face area below tolerance".into(),
            ));
        }
        let plane = if outer_area < 0.0 {
            plane.flipped()
        } else {
            plane
        };

        let outer_verts: Vec<VertId> = cleaned_outer
            .iter()
            .map(|&p| self.find_or_insert_vertex(p, tol))
            .collect();

        // Placeholder ids until loops are inserted.
        let placeholder_loop = self.loops.insert(Loop {
            face: FaceId::default(),
            start: CoEdgeId::default(),
            is_hole: false,
        });

        let face_id = self.faces.insert(Face {
            shell: None,
            plane,
            outer: placeholder_loop,
            holes: SmallVec::new(),
            provenance,
            role,
            facade: None,
            material_id: None,
        });

        self.build_loop_into(placeholder_loop, face_id, &outer_verts, false)?;

        let mut hole_ids = SmallVec::new();
        for hole_pts in hole_rings {
            let cleaned_hole = dedup_points_3d(hole_pts, tol.snap_dist);
            if cleaned_hole.len() < 3 {
                continue;
            }
            let mut h2d: Vec<DVec2> = cleaned_hole.iter().map(|&p| plane.to_2d(p)).collect();
            let mut oriented = cleaned_hole;
            if signed_area(&h2d) > 0.0 {
                oriented.reverse();
                h2d.reverse();
            }
            if signed_area(&h2d).abs() < tol.min_area {
                continue;
            }
            let hverts: Vec<VertId> = oriented
                .iter()
                .map(|&p| self.find_or_insert_vertex(p, tol))
                .collect();
            let lid = self.loops.insert(Loop {
                face: face_id,
                start: CoEdgeId::default(),
                is_hole: true,
            });
            self.build_loop_into(lid, face_id, &hverts, true)?;
            hole_ids.push(lid);
        }

        if let Some(f) = self.faces.get_mut(face_id) {
            f.holes = hole_ids;
        }
        Ok(face_id)
    }

    fn build_loop_into(
        &mut self,
        loop_id: LoopId,
        face_id: FaceId,
        verts: &[VertId],
        is_hole: bool,
    ) -> Result<(), BRepError> {
        let n = verts.len();
        if n < 3 {
            return Err(BRepError::DegeneratePolygon("loop < 3 verts".into()));
        }
        let mut coedge_ids = Vec::with_capacity(n);
        for i in 0..n {
            let v0 = verts[i];
            let v1 = verts[(i + 1) % n];
            let Some((edge_id, forward)) = self.find_or_insert_edge(v0, v1, EdgeFlags::hard())
            else {
                return Err(BRepError::DegeneratePolygon("zero-length edge".into()));
            };
            let ce_id = self.coedges.insert(CoEdge {
                edge: edge_id,
                loop_id,
                face: face_id,
                forward,
                next: CoEdgeId::default(),
                prev: CoEdgeId::default(),
            });
            if let Some(edge) = self.edges.get_mut(edge_id) {
                edge.coedges.push(ce_id);
            }
            coedge_ids.push(ce_id);
        }
        for i in 0..n {
            let cur = coedge_ids[i];
            let next = coedge_ids[(i + 1) % n];
            let prev = coedge_ids[(i + n - 1) % n];
            if let Some(ce) = self.coedges.get_mut(cur) {
                ce.next = next;
                ce.prev = prev;
            }
        }
        if let Some(lp) = self.loops.get_mut(loop_id) {
            lp.face = face_id;
            lp.start = coedge_ids[0];
            lp.is_hole = is_hole;
        }
        Ok(())
    }

    pub fn remove_face(&mut self, face_id: FaceId) -> Option<Face> {
        let face = self.faces.remove(face_id)?;
        let mut loop_ids = vec![face.outer];
        loop_ids.extend(face.holes.iter().copied());
        for lid in loop_ids {
            let coedges = self.loop_coedges(lid);
            for cid in coedges {
                if let Some(ce) = self.coedges.remove(cid) {
                    if let Some(edge) = self.edges.get_mut(ce.edge) {
                        edge.coedges.retain(|x| *x != cid);
                    }
                }
            }
            self.loops.remove(lid);
        }
        self.prune_orphan_edges_and_verts();
        Some(face)
    }

    pub fn prune_orphan_edges_and_verts(&mut self) {
        let orphan_edges: Vec<EdgeId> = self
            .edges
            .iter()
            .filter(|(_, e)| e.coedges.is_empty() && !e.flags.construction)
            .map(|(id, _)| id)
            .collect();
        for eid in orphan_edges {
            if let Some(e) = self.edges.remove(eid) {
                if let Some(v0) = self.verts.get_mut(e.v0) {
                    v0.edges.retain(|x| *x != eid);
                }
                if let Some(v1) = self.verts.get_mut(e.v1) {
                    v1.edges.retain(|x| *x != eid);
                }
            }
        }
        let orphan_verts: Vec<VertId> = self
            .verts
            .iter()
            .filter(|(_, v)| v.edges.is_empty())
            .map(|(id, _)| id)
            .collect();
        for vid in orphan_verts {
            self.verts.remove(vid);
        }
    }

    pub fn loop_coedges(&self, loop_id: LoopId) -> Vec<CoEdgeId> {
        let Some(lp) = self.loops.get(loop_id) else {
            return Vec::new();
        };
        let mut out = Vec::new();
        let mut cur = lp.start;
        let max_guard = self.coedges.len().max(1) + 1;
        for _ in 0..max_guard {
            if !self.coedges.contains_key(cur) {
                break;
            }
            out.push(cur);
            cur = self.coedges[cur].next;
            if cur == lp.start {
                break;
            }
        }
        out
    }

    pub fn loop_vertices(&self, loop_id: LoopId) -> Vec<VertId> {
        self.loop_coedges(loop_id)
            .into_iter()
            .filter_map(|cid| {
                let ce = self.coedges.get(cid)?;
                let e = self.edges.get(ce.edge)?;
                Some(if ce.forward { e.v0 } else { e.v1 })
            })
            .collect()
    }

    pub fn loop_points(&self, loop_id: LoopId) -> Vec<DVec3> {
        self.loop_vertices(loop_id)
            .into_iter()
            .filter_map(|vid| self.verts.get(vid).map(|v| v.pos))
            .collect()
    }

    pub fn face_outer_points(&self, face_id: FaceId) -> Vec<DVec3> {
        self.faces
            .get(face_id)
            .map(|f| self.loop_points(f.outer))
            .unwrap_or_default()
    }

    pub fn face_hole_points(&self, face_id: FaceId) -> Vec<Vec<DVec3>> {
        self.faces
            .get(face_id)
            .map(|f| f.holes.iter().map(|&h| self.loop_points(h)).collect())
            .unwrap_or_default()
    }

    pub fn face_area(&self, face_id: FaceId) -> f64 {
        let Some(face) = self.faces.get(face_id) else {
            return 0.0;
        };
        let outer_2d: Vec<DVec2> = self
            .loop_points(face.outer)
            .iter()
            .map(|&p| face.plane.to_2d(p))
            .collect();
        let mut area = signed_area(&outer_2d).abs();
        for &h in &face.holes {
            let h2d: Vec<DVec2> = self
                .loop_points(h)
                .iter()
                .map(|&p| face.plane.to_2d(p))
                .collect();
            area -= signed_area(&h2d).abs();
        }
        area.max(0.0)
    }

    pub fn face_centroid(&self, face_id: FaceId) -> DVec3 {
        let pts = self.face_outer_points(face_id);
        if pts.is_empty() {
            return DVec3::ZERO;
        }
        pts.iter().copied().sum::<DVec3>() / pts.len() as f64
    }

    pub fn bounds(&self) -> Option<Aabb3> {
        let pts: Vec<DVec3> = self.verts.values().map(|v| v.pos).collect();
        Aabb3::from_points(&pts)
    }

    /// Recompute connected shells from edge adjacency.
    pub fn rebuild_shells(&mut self) {
        self.shells.clear();
        for f in self.faces.values_mut() {
            f.shell = None;
        }
        let all_faces: Vec<FaceId> = self.faces.keys().collect();
        let mut visited: HashSet<FaceId> = HashSet::new();

        for start in all_faces {
            if visited.contains(&start) {
                continue;
            }
            let mut queue = VecDeque::new();
            let mut comp: SmallVec<[FaceId; 12]> = SmallVec::new();
            let mut shell_edges: HashMap<EdgeId, usize> = HashMap::new();
            visited.insert(start);
            queue.push_back(start);

            while let Some(fid) = queue.pop_front() {
                comp.push(fid);
                let Some(face) = self.faces.get(fid) else {
                    continue;
                };
                let mut lids = vec![face.outer];
                lids.extend(face.holes.iter().copied());
                for lid in lids {
                    for cid in self.loop_coedges(lid) {
                        let eid = self.coedges[cid].edge;
                        *shell_edges.entry(eid).or_insert(0) += 1;
                        for &other_cid in &self.edges[eid].coedges {
                            let neighbor = self.coedges[other_cid].face;
                            if visited.insert(neighbor) {
                                queue.push_back(neighbor);
                            }
                        }
                    }
                }
            }

            let is_closed = !comp.is_empty() && shell_edges.values().all(|&c| c >= 2);
            let sid = self.shells.insert(Shell {
                faces: comp.clone(),
                is_closed,
            });
            for fid in comp {
                if let Some(f) = self.faces.get_mut(fid) {
                    f.shell = Some(sid);
                }
            }
        }
    }

    /// Exact horizontal cross-section area at elevation `z` via Green's Theorem on oriented face slices.
    /// Works accurately for prisms, courtyard rings with holes, stepped-back volumes, and cantilevers.
    pub fn horizontal_slice_area(&self, z: f64) -> f64 {
        let mut area_sum = 0.0;
        for (fid, face) in &self.faces {
            let n = face.plane.normal;
            let horiz_len_sq = n.x * n.x + n.y * n.y;
            if horiz_len_sq < 1e-8 {
                continue; // horizontal face does not bound cross-section
            }
            // Oriented tangent for CCW outer / CW hole boundary in XY plane: (-ny, nx)
            let tangent = DVec2::new(-n.y, n.x).normalize();

            let mut crossings: Vec<DVec2> = Vec::new();
            let mut rings = vec![self.face_outer_points(fid)];
            rings.extend(self.face_hole_points(fid));

            for ring in rings {
                let m = ring.len();
                for i in 0..m {
                    let a = ring[i];
                    let b = ring[(i + 1) % m];
                    let crosses = (a.z <= z && b.z > z) || (b.z <= z && a.z > z);
                    if crosses {
                        let dz = b.z - a.z;
                        if dz.abs() > 1e-12 {
                            let t = (z - a.z) / dz;
                            let p = a.lerp(b, t);
                            crossings.push(DVec2::new(p.x, p.y));
                        }
                    }
                }
            }

            if crossings.len() >= 2 {
                crossings.sort_by(|a, b| {
                    a.dot(tangent)
                        .partial_cmp(&b.dot(tangent))
                        .unwrap_or(std::cmp::Ordering::Equal)
                });
                for pair in crossings.as_chunks::<2>().0 {
                    let p0 = pair[0];
                    let p1 = pair[1];
                    area_sum += 0.5 * (p0.x * p1.y - p1.x * p0.y);
                }
            }
        }
        area_sum.max(0.0)
    }

    /// Extrude a 2D polygon (with optional holes) vertically from `base_z` by `height` into a closed watertight shell.
    pub fn extrude_polygon_2d(
        &mut self,
        poly: &Polygon2D,
        base_z: f64,
        height: f64,
        txn_id: u64,
        tol: &Tolerance,
    ) -> Result<ShellId, BRepError> {
        if height <= tol.snap_dist {
            return Err(BRepError::DegeneratePolygon(
                "extrusion height must be positive".into(),
            ));
        }
        let top_z = base_z + height;
        let outer = kora_math::ensure_ccw(poly.outer.clone());
        let holes: Vec<Vec<DVec2>> = poly
            .holes
            .iter()
            .cloned()
            .map(kora_math::ensure_cw)
            .collect();

        // Bottom cap (normal -Z: outer reversed to CW from +Z view, holes reversed to CCW from +Z view)
        let mut bottom_outer: Vec<DVec3> =
            outer.iter().map(|p| DVec3::new(p.x, p.y, base_z)).collect();
        bottom_outer.reverse();
        let bottom_holes: Vec<Vec<DVec3>> = holes
            .iter()
            .map(|h| {
                let mut pts: Vec<DVec3> = h.iter().map(|p| DVec3::new(p.x, p.y, base_z)).collect();
                pts.reverse();
                pts
            })
            .collect();
        self.add_face(
            &bottom_outer,
            &bottom_holes,
            FaceProvenance::named(
                txn_id,
                ProvenanceKind::InitialCap { is_top: false },
                "bottom",
            ),
            Some(if base_z > 0.5 {
                FaceRole::Soffit
            } else {
                FaceRole::Ground
            }),
            tol,
        )?;

        // Top cap (normal +Z)
        let top_outer: Vec<DVec3> = outer.iter().map(|p| DVec3::new(p.x, p.y, top_z)).collect();
        let top_holes: Vec<Vec<DVec3>> = holes
            .iter()
            .map(|h| h.iter().map(|p| DVec3::new(p.x, p.y, top_z)).collect())
            .collect();
        self.add_face(
            &top_outer,
            &top_holes,
            FaceProvenance::named(txn_id, ProvenanceKind::InitialCap { is_top: true }, "top"),
            Some(FaceRole::Roof),
            tol,
        )?;

        // Outer side walls (outward normals)
        for i in 0..outer.len() {
            let p0 = outer[i];
            let p1 = outer[(i + 1) % outer.len()];
            let wall = vec![
                DVec3::new(p0.x, p0.y, base_z),
                DVec3::new(p1.x, p1.y, base_z),
                DVec3::new(p1.x, p1.y, top_z),
                DVec3::new(p0.x, p0.y, top_z),
            ];
            self.add_face(
                &wall,
                &[],
                FaceProvenance::named(
                    txn_id,
                    ProvenanceKind::ExtrudedSide {
                        source_edge_idx: i as u32,
                    },
                    format!("side:{i}"),
                ),
                Some(FaceRole::Facade {
                    facing_site_edge: None,
                }),
                tol,
            )?;
        }

        // Inner hole walls (normals point inward into the hole/courtyard)
        for (hi, hole) in holes.iter().enumerate() {
            for i in 0..hole.len() {
                let p0 = hole[i];
                let p1 = hole[(i + 1) % hole.len()];
                let wall = vec![
                    DVec3::new(p0.x, p0.y, base_z),
                    DVec3::new(p1.x, p1.y, base_z),
                    DVec3::new(p1.x, p1.y, top_z),
                    DVec3::new(p0.x, p0.y, top_z),
                ];
                self.add_face(
                    &wall,
                    &[],
                    FaceProvenance::named(
                        txn_id,
                        ProvenanceKind::ExtrudedHoleWall {
                            hole_idx: hi as u32,
                            source_edge_idx: i as u32,
                        },
                        format!("hole:{hi}:side:{i}"),
                    ),
                    Some(FaceRole::CourtWall { void_uid: None }),
                    tol,
                )?;
            }
        }

        self.rebuild_shells();
        self.shells
            .keys()
            .last()
            .ok_or_else(|| BRepError::OperationFailed("failed to build shell".into()))
    }

    /// Add a SketchUp-style segmented arc/circle while retaining analytical CurveMeta.
    pub fn add_curve_edges(&mut self, kind: CurveKind, tol: &Tolerance) -> Result<u32, BRepError> {
        let id = self.next_curve_id;
        self.next_curve_id += 1;
        let meta = CurveMeta {
            id,
            kind: kind.clone(),
        };
        let pts = meta.sample_points_3d();
        if pts.len() < 2 {
            return Err(BRepError::DegeneratePolygon("curve has < 2 points".into()));
        }
        let is_closed = matches!(kind, CurveKind::Circle { .. });
        let v_ids: Vec<VertId> = pts
            .iter()
            .map(|&p| self.find_or_insert_vertex(p, tol))
            .collect();
        let seg_count = if is_closed {
            v_ids.len()
        } else {
            v_ids.len() - 1
        };
        let mut edge_ids = Vec::with_capacity(seg_count);
        for i in 0..seg_count {
            let v0 = v_ids[i];
            let v1 = v_ids[(i + 1) % v_ids.len()];
            if let Some((eid, _)) = self.find_or_insert_edge(v0, v1, EdgeFlags::construction()) {
                if let Some(e) = self.edges.get_mut(eid) {
                    e.curve_id = Some(id);
                }
                edge_ids.push(eid);
            }
        }
        self.curves.push(BRepCurve {
            meta,
            edges: edge_ids,
        });
        Ok(id)
    }
}

pub(crate) fn dedup_points_3d(pts: &[DVec3], eps: f64) -> Vec<DVec3> {
    let mut out: Vec<DVec3> = Vec::with_capacity(pts.len());
    for &p in pts {
        if out.last().map(|q| q.distance(p) > eps).unwrap_or(true) {
            out.push(p);
        }
    }
    while out.len() > 1 && out.first().unwrap().distance(*out.last().unwrap()) <= eps {
        out.pop();
    }
    out
}
