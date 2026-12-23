use std::collections::{HashMap, HashSet};

use glam::{DVec2, DVec3};
use kora_brep::{FacadeControl, FacadeInterface, FaceRole, PlanarBRep};
use kora_math::{
    compute_obb_2d, polygon_min_distance_2d, ring_perimeter, segment_distance_2d, Aabb3, GeoFrame,
    SemanticOrigin, Tolerance,
};
use serde::{Deserialize, Serialize};
use slotmap::{new_key_type, SlotMap};

use crate::entities::{
    ComponentDef, MassPart, MassSemantics, NodePayload, SceneNode, SpatialConstraint, VoidEntity,
    VoidKind, VoidMetrics,
};
use crate::relations::{RelationKind, SpatialRelation};
use crate::site::{SiteContext, SiteEdgeKind};

new_key_type! {
    pub struct DefId;
    pub struct NodeId;
    pub struct VoidId;
    pub struct RelId;
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(tag = "kind", rename_all = "snake_case")]
pub enum EntityHandle {
    Node(NodeId),
    Void(VoidId),
}

/// Complete serializable, cloneable spatial prototype world (geometry + urban semantics + graph).
#[derive(Clone, Debug, Default, Serialize, Deserialize)]
pub struct SpatialWorld {
    pub schema_version: u32,
    pub frame: GeoFrame,
    pub site: SiteContext,
    pub defs: SlotMap<DefId, ComponentDef>,
    pub nodes: SlotMap<NodeId, SceneNode>,
    #[serde(default)]
    pub root_nodes: Vec<NodeId>,
    pub voids: SlotMap<VoidId, VoidEntity>,
    pub relations: SlotMap<RelId, SpatialRelation>,
    #[serde(default)]
    pub uid_index: HashMap<String, EntityHandle>,
    #[serde(default)]
    pub constraints: Vec<SpatialConstraint>,
    pub revision: u64,
}

impl SpatialWorld {
    pub fn new(site: SiteContext, frame: GeoFrame) -> Self {
        Self {
            schema_version: 1,
            frame,
            site,
            defs: SlotMap::with_key(),
            nodes: SlotMap::with_key(),
            root_nodes: Vec::new(),
            voids: SlotMap::with_key(),
            relations: SlotMap::with_key(),
            uid_index: HashMap::new(),
            constraints: Vec::new(),
            revision: 0,
        }
    }

    pub fn node_by_uid(&self, uid: &str) -> Option<(NodeId, &SceneNode)> {
        if let Some(EntityHandle::Node(nid)) = self.uid_index.get(uid) {
            return self.nodes.get(*nid).map(|n| (*nid, n));
        }
        self.nodes.iter().find(|(_, n)| n.uid == uid)
    }

    pub fn void_by_uid(&self, uid: &str) -> Option<(VoidId, &VoidEntity)> {
        if let Some(EntityHandle::Void(vid)) = self.uid_index.get(uid) {
            return self.voids.get(*vid).map(|v| (*vid, v));
        }
        self.voids.iter().find(|(_, v)| v.uid == uid)
    }

    pub fn mass_nodes(&self) -> Vec<(NodeId, &SceneNode, DefId, &MassSemantics)> {
        let mut out = Vec::new();
        for (nid, node) in &self.nodes {
            match &node.payload {
                NodePayload::Mass { def, semantics } => out.push((nid, node, *def, semantics)),
                NodePayload::Instance {
                    def,
                    override_semantics: Some(sem),
                } => out.push((nid, node, *def, sem)),
                _ => {}
            }
        }
        out.sort_by(|a, b| a.1.uid.cmp(&b.1.uid));
        out
    }

    pub fn brep_for_node(&self, nid: NodeId) -> Option<&PlanarBRep> {
        let node = self.nodes.get(nid)?;
        match &node.payload {
            NodePayload::Mass { def, .. } | NodePayload::Instance { def, .. } => {
                self.defs.get(*def).map(|d| &d.brep)
            }
            _ => None,
        }
    }

    pub fn brep_for_node_mut(&mut self, nid: NodeId) -> Option<&mut PlanarBRep> {
        let def_id = match &self.nodes.get(nid)?.payload {
            NodePayload::Mass { def, .. } | NodePayload::Instance { def, .. } => *def,
            _ => return None,
        };
        self.defs.get_mut(def_id).map(|d| &mut d.brep)
    }

    /// World-space 3D bounds of a mass node.
    pub fn mass_world_bounds(&self, nid: NodeId) -> Option<Aabb3> {
        let node = self.nodes.get(nid)?;
        let brep = self.brep_for_node(nid)?;
        let pts: Vec<DVec3> = brep
            .verts
            .values()
            .map(|v| node.transform.transform_point3(v.pos))
            .collect();
        Aabb3::from_points(&pts)
    }

    /// Extract the primary outer 2D polygon footprint of a mass in world XY (bottom cap or lowest horizontal face).
    pub fn mass_world_footprint_ring(&self, nid: NodeId) -> Vec<DVec2> {
        let Some(node) = self.nodes.get(nid) else {
            return Vec::new();
        };
        let Some(brep) = self.brep_for_node(nid) else {
            return Vec::new();
        };
        let Some(bounds) = self.mass_world_bounds(nid) else {
            return Vec::new();
        };

        // Pick largest downward-facing face near min.z, or fallback to convex/AABB projection.
        let mut best_ring: Vec<DVec2> = Vec::new();
        let mut best_area = 0.0;
        for (fid, face) in &brep.faces {
            if face.plane.normal.z < -0.8 {
                let pts: Vec<DVec3> = brep
                    .face_outer_points(fid)
                    .into_iter()
                    .map(|p| node.transform.transform_point3(p))
                    .collect();
                let avg_z = pts.iter().map(|p| p.z).sum::<f64>() / pts.len().max(1) as f64;
                if (avg_z - bounds.min.z).abs() < 1.5 {
                    let ring2: Vec<DVec2> = pts.into_iter().map(|p| DVec2::new(p.x, p.y)).collect();
                    let area = kora_math::signed_area(&ring2).abs();
                    if area > best_area {
                        best_area = area;
                        best_ring = kora_math::ensure_ccw(ring2);
                    }
                }
            }
        }
        if best_ring.len() >= 3 {
            best_ring
        } else {
            vec![
                DVec2::new(bounds.min.x, bounds.min.y),
                DVec2::new(bounds.max.x, bounds.min.y),
                DVec2::new(bounds.max.x, bounds.max.y),
                DVec2::new(bounds.min.x, bounds.max.y),
            ]
        }
    }

    /// Extract inner courtyard hole rings of a mass at its base if any.
    pub fn mass_world_hole_rings(&self, nid: NodeId) -> Vec<Vec<DVec2>> {
        let Some(node) = self.nodes.get(nid) else {
            return Vec::new();
        };
        let Some(brep) = self.brep_for_node(nid) else {
            return Vec::new();
        };
        let Some(bounds) = self.mass_world_bounds(nid) else {
            return Vec::new();
        };
        for (fid, face) in &brep.faces {
            if face.plane.normal.z < -0.8 && !face.holes.is_empty() {
                let pts = brep.face_outer_points(fid);
                let avg_z = pts
                    .iter()
                    .map(|&p| node.transform.transform_point3(p).z)
                    .sum::<f64>()
                    / pts.len().max(1) as f64;
                if (avg_z - bounds.min.z).abs() < 1.5 {
                    return brep
                        .face_hole_points(fid)
                        .into_iter()
                        .map(|h| {
                            h.into_iter()
                                .map(|p| {
                                    let w = node.transform.transform_point3(p);
                                    DVec2::new(w.x, w.y)
                                })
                                .collect()
                        })
                        .collect();
                }
            }
        }
        Vec::new()
    }

    /// Incrementally refresh auto-inferred face roles, default facade controls, void metrics,
    /// and the spatial relation graph while preserving all UserPinned / AiAuthored data.
    pub fn recompute_semantics_and_relations(&mut self, _tol: &Tolerance) {
        // Keep only non-auto-inferred relations (UserPinned / AiAuthored).
        let to_remove: Vec<RelId> = self
            .relations
            .iter()
            .filter(|(_, r)| matches!(r.origin, SemanticOrigin::AutoInferred { .. }))
            .map(|(id, _)| id)
            .collect();
        for rid in to_remove {
            self.relations.remove(rid);
        }

        // Snapshot mass summaries for relation derivation.
        struct MassSnap {
            nid: NodeId,
            def_id: DefId,
            uid: String,
            part: MassPart,
            bounds: Aabb3,
            ring: Vec<DVec2>,
            floors: crate::entities::FloorStructure,
        }

        let mut snaps: Vec<MassSnap> = Vec::new();
        for (nid, node, def_id, sem) in self.mass_nodes() {
            if let Some(bounds) = self.mass_world_bounds(nid) {
                let ring = self.mass_world_footprint_ring(nid);
                snaps.push(MassSnap {
                    nid,
                    def_id,
                    uid: node.uid.clone(),
                    part: sem.part,
                    bounds,
                    ring,
                    floors: sem.floors.clone(),
                });
            }
        }

        let site_edges = self.site.edges.clone();
        let mut auto_relations: Vec<SpatialRelation> = Vec::new();

        // 1. Face -> SiteEdge matching + auto FacadeControl inference + StepBack detection.
        for snap in &snaps {
            let transform = self.nodes[snap.nid].transform;
            // Per edge: (projected 1D intervals along edge, min_setback, min_angle_deg)
            type EdgeFrontageAcc = (Vec<(f64, f64)>, f64, f64);
            let mut best_per_edge: HashMap<u32, EdgeFrontageAcc> = HashMap::new();

            if let Some(def) = self.defs.get_mut(snap.def_id) {
                let face_ids: Vec<_> = def.brep.faces.keys().collect();
                for fid in face_ids {
                    let face_normal_local = def.brep.faces[fid].plane.normal;
                    let n_world = transform
                        .transform_vector3(face_normal_local)
                        .normalize_or_zero();
                    if n_world.z.abs() >= 0.25 {
                        continue; // skip roofs/ground/soffits
                    }
                    let n2 = DVec2::new(n_world.x, n_world.y).normalize_or_zero();
                    let pts_world: Vec<DVec3> = def
                        .brep
                        .face_outer_points(fid)
                        .into_iter()
                        .map(|p| transform.transform_point3(p))
                        .collect();
                    let pts2: Vec<DVec2> = pts_world.iter().map(|p| DVec2::new(p.x, p.y)).collect();
                    if pts2.len() < 2 {
                        continue;
                    }

                    let mut best_edge: Option<(u32, SiteEdgeKind, f64, f64, f64, f64)> = None;
                    for se in &site_edges {
                        let Some((ea, eb)) = self.site.edge_segment(se.index) else {
                            continue;
                        };
                        let Some(out_n) = self.site.edge_outward_normal(se.index) else {
                            continue;
                        };
                        let cos_a = n2.dot(out_n).clamp(-1.0, 1.0);
                        let angle_deg = cos_a.acos().to_degrees();
                        if angle_deg > 35.0 {
                            continue;
                        }
                        let inward = -out_n;
                        let min_d = pts2
                            .iter()
                            .map(|&p| (p - ea).dot(inward))
                            .fold(f64::INFINITY, f64::min);
                        let edir = (eb - ea).normalize_or_zero();
                        let elen = ea.distance(eb);
                        let mut pmin = f64::INFINITY;
                        let mut pmax = f64::NEG_INFINITY;
                        for &p in &pts2 {
                            let proj = (p - ea).dot(edir);
                            pmin = pmin.min(proj);
                            pmax = pmax.max(proj);
                        }
                        let cmin = pmin.max(0.0);
                        let cmax = pmax.min(elen);
                        if cmax - cmin < 1.0 {
                            continue;
                        }
                        if min_d <= 30.0 {
                            let replace = best_edge
                                .map(|(_, _, prev_d, _, _, _)| min_d.abs() < prev_d.abs())
                                .unwrap_or(true);
                            if replace {
                                best_edge = Some((se.index, se.kind, min_d, angle_deg, cmin, cmax));
                            }
                        }
                    }

                    if let Some((eidx, ekind, dist, angle_deg, cmin, cmax)) = best_edge {
                        let entry = best_per_edge.entry(eidx).or_insert((
                            Vec::new(),
                            f64::INFINITY,
                            angle_deg,
                        ));
                        entry.0.push((cmin, cmax));
                        entry.1 = entry.1.min(dist);
                        entry.2 = entry.2.min(angle_deg);

                        if let Some(f) = def.brep.faces.get_mut(fid) {
                            let is_court_wall = matches!(f.role, Some(FaceRole::CourtWall { .. }));
                            if !is_court_wall {
                                f.role = Some(FaceRole::Facade {
                                    facing_site_edge: Some(eidx),
                                });
                                let inferred_iface = match ekind {
                                    SiteEdgeKind::Street | SiteEdgeKind::Transit => {
                                        FacadeInterface::ActiveStreet
                                    }
                                    SiteEdgeKind::Water | SiteEdgeKind::Park => {
                                        FacadeInterface::Waterfront
                                    }
                                    SiteEdgeKind::Side | SiteEdgeKind::Rear => {
                                        FacadeInterface::Secondary
                                    }
                                };
                                let can_set = f
                                    .facade
                                    .as_ref()
                                    .map(|fc| {
                                        fc.origin.can_be_overwritten_by(
                                            SemanticOrigin::AutoInferred { confidence: 0.85 },
                                        )
                                    })
                                    .unwrap_or(true);
                                if can_set {
                                    f.facade = Some(FacadeControl::default_for_interface(
                                        inferred_iface,
                                        SemanticOrigin::AutoInferred { confidence: 0.85 },
                                    ));
                                }
                            }
                        }
                    }
                }
            }

            for (eidx, (mut intervals, min_setback, angle_deg)) in best_per_edge {
                // Merge 1D intervals so stacked floors / stepped tiers never double-count frontage length.
                intervals
                    .sort_by(|a, b| a.0.partial_cmp(&b.0).unwrap_or(std::cmp::Ordering::Equal));
                let mut frontage_len = 0.0;
                let mut cur: Option<(f64, f64)> = None;
                for (a, b) in intervals {
                    match cur {
                        Some((ca, cb)) if a <= cb + 0.2 => cur = Some((ca, cb.max(b))),
                        Some((ca, cb)) => {
                            frontage_len += (cb - ca).max(0.0);
                            cur = Some((a, b));
                        }
                        None => cur = Some((a, b)),
                    }
                }
                if let Some((ca, cb)) = cur {
                    frontage_len += (cb - ca).max(0.0);
                }
                if let Some(se) = site_edges.iter().find(|e| e.index == eidx) {
                    auto_relations.push(SpatialRelation {
                        kind: RelationKind::FacesSiteEdge {
                            mass_uid: snap.uid.clone(),
                            edge_idx: eidx,
                            edge_uid: se.uid.clone(),
                            edge_kind: se.kind,
                            frontage_length: frontage_len,
                            min_setback,
                            angle_diff_deg: angle_deg,
                        },
                        origin: SemanticOrigin::AutoInferred { confidence: 0.9 },
                        is_constraint: false,
                    });
                }
            }

            // Detect stepped-back tiers from horizontal slices.
            if let Some(brep) = self.defs.get(snap.def_id).map(|d| &d.brep) {
                let zs = snap
                    .floors
                    .floor_sample_elevations(snap.bounds.min.z, snap.bounds.max.z);
                if zs.len() >= 2 {
                    let areas: Vec<f64> =
                        zs.iter().map(|&z| brep.horizontal_slice_area(z)).collect();
                    let first_a = areas[0];
                    let mut distinct_tiers = 1u32;
                    let mut prev = first_a;
                    for &a in &areas[1..] {
                        if a < prev * 0.94 && a > 1.0 {
                            distinct_tiers += 1;
                            prev = a;
                        }
                    }
                    if distinct_tiers >= 2 {
                        // Match dominant waterfront or street edge if present.
                        let target_edge = site_edges
                            .iter()
                            .find(|e| e.kind == SiteEdgeKind::Water)
                            .or_else(|| site_edges.first());
                        if let Some(se) = target_edge {
                            let est_depth = ((first_a - *areas.last().unwrap_or(&first_a))
                                .max(0.0)
                                / snap.bounds.size().x.max(snap.bounds.size().y).max(1.0))
                            .max(1.5);
                            auto_relations.push(SpatialRelation {
                                kind: RelationKind::StepsBackToward {
                                    mass_uid: snap.uid.clone(),
                                    edge_uid: se.uid.clone(),
                                    tier_count: distinct_tiers,
                                    avg_depth: est_depth,
                                },
                                origin: SemanticOrigin::AutoInferred { confidence: 0.85 },
                                is_constraint: false,
                            });
                        }
                    }
                }
            }
        }

        // 2. Pairwise SitsOn, Bridges, and Clearance relations.
        let mut connected_pairs: HashSet<(String, String)> = HashSet::new();
        for a in &snaps {
            for b in &snaps {
                if a.uid == b.uid {
                    continue;
                }
                // SitsOn: a.min.z ≈ b.max.z and XY intersect
                if (a.bounds.min.z - b.bounds.max.z).abs() <= 0.4
                    && a.bounds.xy().intersects(b.bounds.xy(), -0.1)
                {
                    let ox = (a.bounds.max.x.min(b.bounds.max.x)
                        - a.bounds.min.x.max(b.bounds.min.x))
                    .max(0.0);
                    let oy = (a.bounds.max.y.min(b.bounds.max.y)
                        - a.bounds.min.y.max(b.bounds.min.y))
                    .max(0.0);
                    let overlap_area = ox * oy;
                    if overlap_area > 4.0 {
                        connected_pairs.insert((a.uid.clone(), b.uid.clone()));
                        connected_pairs.insert((b.uid.clone(), a.uid.clone()));
                        auto_relations.push(SpatialRelation {
                            kind: RelationKind::SitsOn {
                                upper_uid: a.uid.clone(),
                                lower_uid: b.uid.clone(),
                                overlap_area,
                            },
                            origin: SemanticOrigin::AutoInferred { confidence: 0.95 },
                            is_constraint: false,
                        });
                    }
                }
            }
        }

        // Bridges relation
        for br in snaps.iter().filter(|s| s.part == MassPart::Bridge) {
            let mut touched: Vec<(f64, &MassSnap)> = snaps
                .iter()
                .filter(|other| other.uid != br.uid && other.part != MassPart::Bridge)
                .filter(|other| {
                    other.bounds.max.z >= br.bounds.min.z - 0.5
                        && other.bounds.min.z <= br.bounds.max.z + 0.5
                })
                .map(|other| (polygon_min_distance_2d(&br.ring, &other.ring), other))
                .filter(|(d, _)| *d <= 3.0)
                .collect();
            touched.sort_by(|a, b| a.0.partial_cmp(&b.0).unwrap_or(std::cmp::Ordering::Equal));
            if touched.len() >= 2 {
                let from = touched[0].1;
                let to = touched[1].1;
                for m in [from, to] {
                    connected_pairs.insert((br.uid.clone(), m.uid.clone()));
                    connected_pairs.insert((m.uid.clone(), br.uid.clone()));
                }
                let fl = (br.bounds.min.z / self.site.controls.default_floor_height.max(1.0))
                    .round() as u32;
                auto_relations.push(SpatialRelation {
                    kind: RelationKind::Bridges {
                        bridge_uid: br.uid.clone(),
                        from_uid: from.uid.clone(),
                        to_uid: to.uid.clone(),
                        floor_level: fl,
                        clearance_z: br.bounds.min.z,
                    },
                    origin: SemanticOrigin::AutoInferred { confidence: 0.92 },
                    is_constraint: false,
                });
            }
        }

        // Clearance between distinct non-connected masses with overlapping Z
        for i in 0..snaps.len() {
            for j in (i + 1)..snaps.len() {
                let a = &snaps[i];
                let b = &snaps[j];
                if connected_pairs.contains(&(a.uid.clone(), b.uid.clone())) {
                    continue;
                }
                if a.part == MassPart::Bridge || b.part == MassPart::Bridge {
                    continue;
                }
                let z0 = a.bounds.min.z.max(b.bounds.min.z);
                let z1 = a.bounds.max.z.min(b.bounds.max.z);
                if z1 <= z0 + 0.2 {
                    continue;
                }
                let dist = polygon_min_distance_2d(&a.ring, &b.ring);
                auto_relations.push(SpatialRelation {
                    kind: RelationKind::Clearance {
                        a_uid: a.uid.clone(),
                        b_uid: b.uid.clone(),
                        min_horizontal_dist: dist,
                        z_overlap: Some((z0, z1)),
                    },
                    origin: SemanticOrigin::AutoInferred { confidence: 0.95 },
                    is_constraint: false,
                });
            }
        }

        // 3. VoidEntity metrics, Encloses, and OpensTo derivation.
        let void_ids: Vec<VoidId> = self.voids.keys().collect();
        for vid in void_ids {
            let (v_uid, v_outer, v_area, v_perim, v_min_w) = {
                let v = &self.voids[vid];
                let obb = compute_obb_2d(&v.footprint.outer);
                (
                    v.uid.clone(),
                    v.footprint.outer.clone(),
                    v.footprint.area(),
                    ring_perimeter(&v.footprint.outer),
                    obb.width.min(obb.depth),
                )
            };

            let mut enclosed_len_total = 0.0;
            let mut per_edge_enclosed = vec![false; v_outer.len()];

            for snap in &snaps {
                if snap.part == MassPart::Bridge {
                    continue;
                }
                let mut shared_len = 0.0;
                for i in 0..v_outer.len() {
                    let va = v_outer[i];
                    let vb = v_outer[(i + 1) % v_outer.len()];
                    let seg_len = va.distance(vb);
                    // Check distance from void edge to mass outer ring and hole rings.
                    let mut best_d = f64::INFINITY;
                    let mut mass_rings = vec![snap.ring.clone()];
                    mass_rings.extend(self.mass_world_hole_rings(snap.nid));
                    for mr in &mass_rings {
                        for k in 0..mr.len() {
                            let d = segment_distance_2d(va, vb, mr[k], mr[(k + 1) % mr.len()]);
                            if d < best_d {
                                best_d = d;
                            }
                        }
                    }
                    if best_d <= 3.5 {
                        shared_len += seg_len;
                        per_edge_enclosed[i] = true;
                    }
                }
                if shared_len > 2.0 {
                    enclosed_len_total += shared_len;
                    auto_relations.push(SpatialRelation {
                        kind: RelationKind::Encloses {
                            mass_uid: snap.uid.clone(),
                            void_uid: v_uid.clone(),
                            shared_edge_len: shared_len,
                        },
                        origin: SemanticOrigin::AutoInferred { confidence: 0.88 },
                        is_constraint: false,
                    });
                }
            }

            // Detect open sides toward site edges.
            let mut detected_open_sides: Vec<String> = Vec::new();
            for i in 0..v_outer.len() {
                if per_edge_enclosed[i] {
                    continue;
                }
                let va = v_outer[i];
                let vb = v_outer[(i + 1) % v_outer.len()];
                let edge_len = va.distance(vb);
                let out_n = {
                    let d = (vb - va).normalize_or_zero();
                    DVec2::new(d.y, -d.x)
                };
                for se in &site_edges {
                    if let Some(se_out) = self.site.edge_outward_normal(se.index) {
                        if out_n.dot(se_out) > 0.75 {
                            detected_open_sides.push(se.uid.clone());
                            auto_relations.push(SpatialRelation {
                                kind: RelationKind::OpensTo {
                                    void_uid: v_uid.clone(),
                                    target_edge_uid: se.uid.clone(),
                                    edge_kind: se.kind,
                                    opening_width: edge_len,
                                },
                                origin: SemanticOrigin::AutoInferred { confidence: 0.85 },
                                is_constraint: false,
                            });
                        }
                    }
                }
            }

            let enclosure_ratio = if v_perim > 1e-6 {
                (enclosed_len_total / v_perim).clamp(0.0, 1.0)
            } else {
                0.0
            };

            if let Some(v) = self.voids.get_mut(vid) {
                v.metrics = VoidMetrics {
                    area_m2: v_area,
                    perimeter_m: v_perim,
                    min_width_m: v_min_w,
                    enclosure_ratio,
                };
                if let VoidKind::Courtyard { open_sides } = &mut v.kind {
                    if open_sides.is_empty() && !detected_open_sides.is_empty() {
                        *open_sides = detected_open_sides;
                    }
                }
            }
        }

        for r in auto_relations {
            self.relations.insert(r);
        }
    }
}
