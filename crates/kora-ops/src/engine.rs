use std::collections::{BTreeMap, HashMap};
use std::sync::Arc;

use glam::{DMat4, DVec2, DVec3};
use kora_brep::{BRepError, FaceRole, PlanarBRep, PushPullMode};
use kora_math::{
    clip_polygon_halfplane, clip_polygon_halfplane_multi, compute_obb_2d, ensure_ccw,
    polygon_min_distance_2d, segment_intersection_2d, signed_area, CurveKind, GeoFrame, Plane64,
    Polygon2D, SemanticOrigin, Tolerance,
};
use kora_semantics::{
    evaluate_world, extract_uds_prototype_spec_v2, AxisType, ComponentDef, Diagnostic,
    DiagnosticSeverity, EntityHandle, FloorStructure, MassPart, MassSemantics, NodeId, NodePayload,
    RelationKind, SceneNode, SiteContext, SpatialRelation, SpatialWorld, UrbanMetrics, VoidEntity,
    VoidKind, VoidMetrics, ZoningControls,
};
use serde::{Deserialize, Serialize};
use serde_json::{json, Value};
use thiserror::Error;

use crate::ops::{SpatialOp, TierAOp, TierBOp};
use crate::selector::{resolve_faces, resolve_footprint, resolve_mass_nodes};

#[derive(Error, Debug)]
pub enum OpsError {
    #[error("not found: {0}")]
    NotFound(String),
    #[error("invalid selector: {0}")]
    InvalidSelector(String),
    #[error("invalid geometry: {0}")]
    InvalidGeometry(String),
    #[error("entity `{0}` is locked by user and cannot be modified")]
    LockedEntity(String),
    #[error("branch error: {0}")]
    BranchError(String),
    #[error("brep error: {0}")]
    BRep(#[from] BRepError),
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum MutationStatus {
    Ok,
    DryRunOk,
    Rejected,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct ScalarDelta {
    pub before: f64,
    pub after: f64,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub target: Option<f64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub limit: Option<f64>,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct MetricsDelta {
    pub far: ScalarDelta,
    pub coverage: ScalarDelta,
    pub total_gfa_m2: ScalarDelta,
    pub max_height_m: ScalarDelta,
    pub street_frontage_ratio: ScalarDelta,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct MutationResult {
    pub status: MutationStatus,
    pub txn_id: u64,
    pub branch: String,
    #[serde(default)]
    pub created: Vec<String>,
    #[serde(default)]
    pub modified: Vec<String>,
    #[serde(default)]
    pub deleted: Vec<String>,
    #[serde(default)]
    pub semantic_updates: Vec<String>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub metrics_delta: Option<MetricsDelta>,
    #[serde(default)]
    pub diagnostics: Vec<Diagnostic>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub error: Option<String>,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct BranchSummary {
    pub name: String,
    pub active: bool,
    pub revision: u64,
    pub op_count: usize,
    pub far: f64,
    pub coverage: f64,
    pub mass_count: usize,
    pub void_count: usize,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct BranchDiff {
    pub branch_a: String,
    pub branch_b: String,
    pub far_delta: f64,
    pub coverage_delta: f64,
    pub gfa_delta_m2: f64,
    pub max_height_delta_m: f64,
    pub only_in_a: Vec<String>,
    pub only_in_b: Vec<String>,
    pub modified_in_both: Vec<String>,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(tag = "query", rename_all = "snake_case")]
pub enum SpatialQuery {
    SetbackEnvelope,
    Distance {
        from: String,
        to: String,
    },
    Sightline {
        from: [f64; 2],
        to: [f64; 2],
        elevation_z: f64,
    },
    FindByRelation {
        relation_type: String,
    },
    ExtractGrammar {
        #[serde(default = "default_proto_id")]
        id: String,
        #[serde(default = "default_proto_name")]
        name: String,
        #[serde(default)]
        subtitle: String,
    },
}

fn default_proto_id() -> String {
    "custom:kora_prototype".into()
}
fn default_proto_name() -> String {
    "Kora Spatial Prototype".into()
}

#[derive(Clone, Debug)]
pub struct BranchState {
    pub name: String,
    pub head: Arc<SpatialWorld>,
    pub history: Vec<SpatialOp>,
    pub undo_stack: Vec<Arc<SpatialWorld>>,
    pub redo_stack: Vec<Arc<SpatialWorld>>,
}

pub struct KoraEngine {
    pub tol: Tolerance,
    pub active_branch: String,
    pub branches: BTreeMap<String, BranchState>,
    pub next_txn_id: u64,
}

impl Default for KoraEngine {
    fn default() -> Self {
        Self::new()
    }
}

impl KoraEngine {
    pub fn new() -> Self {
        let default_site = SiteContext::new(
            "parcel_default",
            vec![
                DVec2::new(0.0, 0.0),
                DVec2::new(100.0, 0.0),
                DVec2::new(100.0, 80.0),
                DVec2::new(0.0, 80.0),
            ],
            Vec::new(),
            Vec::new(),
            ZoningControls::default(),
        );
        let world = SpatialWorld::new(default_site, GeoFrame::default());
        let mut branches = BTreeMap::new();
        branches.insert(
            "main".into(),
            BranchState {
                name: "main".into(),
                head: Arc::new(world),
                history: Vec::new(),
                undo_stack: Vec::new(),
                redo_stack: Vec::new(),
            },
        );
        Self {
            tol: Tolerance::default(),
            active_branch: "main".into(),
            branches,
            next_txn_id: 1,
        }
    }

    pub fn from_world(world: SpatialWorld) -> Self {
        let mut eng = Self::new();
        eng.branches.get_mut("main").unwrap().head = Arc::new(world);
        eng
    }

    pub fn world(&self) -> &SpatialWorld {
        &self.branches[&self.active_branch].head
    }

    pub fn active_branch_state(&self) -> &BranchState {
        &self.branches[&self.active_branch]
    }

    /// Execute a batch of `SpatialOp`s inside an atomic transaction with full rollback on error.
    pub fn apply_ops(
        &mut self,
        ops: Vec<SpatialOp>,
        dry_run: bool,
        _intent_note: Option<String>,
    ) -> MutationResult {
        let txn_id = self.next_txn_id;
        let branch_name = self.active_branch.clone();
        let before_world = Arc::clone(&self.branches[&branch_name].head);
        let (before_metrics, _) = evaluate_world(&before_world, &self.tol);

        let mut working = (*before_world).clone();
        let mut created = Vec::new();
        let mut modified = Vec::new();
        let mut deleted = Vec::new();
        let mut semantic_updates = Vec::new();

        for op in &ops {
            let res = match op {
                SpatialOp::Compose(b) => self.exec_tier_b(
                    &mut working,
                    b,
                    txn_id,
                    &mut created,
                    &mut modified,
                    &mut semantic_updates,
                ),
                SpatialOp::Sketch(a) => self.exec_tier_a(
                    &mut working,
                    a,
                    txn_id,
                    &mut modified,
                    &mut deleted,
                    &mut semantic_updates,
                ),
            };
            if let Err(err) = res {
                return MutationResult {
                    status: MutationStatus::Rejected,
                    txn_id,
                    branch: branch_name,
                    created: Vec::new(),
                    modified: Vec::new(),
                    deleted: Vec::new(),
                    semantic_updates: Vec::new(),
                    metrics_delta: None,
                    diagnostics: vec![Diagnostic {
                        severity: DiagnosticSeverity::Error,
                        code: "TXN_REJECTED".into(),
                        message: err.to_string(),
                        entities: Vec::new(),
                        measured: None,
                        limit: None,
                        suggested_op: None,
                    }],
                    error: Some(err.to_string()),
                };
            }
        }

        working.recompute_semantics_and_relations(&self.tol);
        working.revision += 1;
        let (after_metrics, diagnostics) = evaluate_world(&working, &self.tol);

        let metrics_delta = MetricsDelta {
            far: ScalarDelta {
                before: before_metrics.far,
                after: after_metrics.far,
                target: working.site.controls.target_far,
                limit: working.site.controls.max_far,
            },
            coverage: ScalarDelta {
                before: before_metrics.coverage,
                after: after_metrics.coverage,
                target: None,
                limit: working.site.controls.max_coverage,
            },
            total_gfa_m2: ScalarDelta {
                before: before_metrics.total_gfa_m2,
                after: after_metrics.total_gfa_m2,
                target: None,
                limit: None,
            },
            max_height_m: ScalarDelta {
                before: before_metrics.max_height_m,
                after: after_metrics.max_height_m,
                target: None,
                limit: working.site.controls.max_height,
            },
            street_frontage_ratio: ScalarDelta {
                before: before_metrics.street_frontage_ratio,
                after: after_metrics.street_frontage_ratio,
                target: None,
                limit: None,
            },
        };

        if !dry_run {
            self.next_txn_id += 1;
            let bstate = self.branches.get_mut(&branch_name).unwrap();
            bstate.undo_stack.push(before_world);
            bstate.redo_stack.clear();
            bstate.head = Arc::new(working);
            bstate.history.extend(ops);
        }

        MutationResult {
            status: if dry_run {
                MutationStatus::DryRunOk
            } else {
                MutationStatus::Ok
            },
            txn_id,
            branch: branch_name,
            created,
            modified,
            deleted,
            semantic_updates,
            metrics_delta: Some(metrics_delta),
            diagnostics,
            error: None,
        }
    }

    fn exec_tier_b(
        &self,
        world: &mut SpatialWorld,
        op: &TierBOp,
        txn_id: u64,
        created: &mut Vec<String>,
        modified: &mut Vec<String>,
        semantic_updates: &mut Vec<String>,
    ) -> Result<(), OpsError> {
        match op {
            TierBOp::InitSite {
                parcel_id,
                outer_ring,
                holes,
                edges,
                controls,
                frame,
            } => {
                let outer: Vec<DVec2> = outer_ring.iter().map(|p| DVec2::new(p[0], p[1])).collect();
                let hole_rings: Vec<Vec<DVec2>> = holes
                    .iter()
                    .map(|h| h.iter().map(|p| DVec2::new(p[0], p[1])).collect())
                    .collect();
                let site = SiteContext::new(
                    parcel_id.clone(),
                    outer,
                    hole_rings,
                    edges.clone(),
                    controls.clone(),
                );
                *world = SpatialWorld::new(site, frame.clone());
                created.push(format!("site:{parcel_id}"));
                semantic_updates.push(format!(
                    "Initialized site `{parcel_id}` (area={:.1}m², {} edges)",
                    world.site.area(),
                    world.site.edges.len()
                ));
                Ok(())
            }
            TierBOp::PlaceMass {
                uid,
                name,
                part,
                footprint,
                base_z,
                floors,
                floor_height,
                ground_floor_height,
                program,
                tags,
            } => {
                let poly = resolve_footprint(footprint, world)?;
                let typical_fh = floor_height.unwrap_or(world.site.controls.default_floor_height);
                let gfh = ground_floor_height.unwrap_or(typical_fh);
                let fl_count = (*floors).max(1);
                let total_h = if fl_count == 1 {
                    gfh
                } else {
                    gfh + typical_fh * (fl_count - 1) as f64
                };

                // If placing OnTopOf host mass and base_z is 0, auto-snap base_z to host top!
                let resolved_base_z = if *base_z == 0.0 {
                    if let crate::selector::FootprintSpec::OnTopOf { host_mass, .. } = footprint {
                        world
                            .node_by_uid(host_mass)
                            .and_then(|(nid, _)| world.mass_world_bounds(nid))
                            .map(|b| b.max.z)
                            .unwrap_or(*base_z)
                    } else {
                        *base_z
                    }
                } else {
                    *base_z
                };

                let mut brep = PlanarBRep::new();
                brep.extrude_polygon_2d(&poly, resolved_base_z, total_h, txn_id, &self.tol)?;

                // Preserve CurveMeta if circular footprint.
                if let crate::selector::FootprintSpec::ArcCircle {
                    center,
                    radius,
                    segments,
                } = footprint
                {
                    let _ = brep.add_curve_edges(
                        CurveKind::Circle {
                            center: DVec3::new(center[0], center[1], resolved_base_z),
                            normal: DVec3::Z,
                            radius: *radius,
                            segments: (*segments).max(8),
                        },
                        &self.tol,
                    );
                }

                let def_id = world.defs.insert(ComponentDef {
                    uid: format!("def:{uid}"),
                    name: name.clone().unwrap_or_else(|| uid.clone()),
                    brep,
                });
                let semantics = MassSemantics {
                    part: *part,
                    origin: SemanticOrigin::AiAuthored,
                    program_mix: program.clone(),
                    floors: FloorStructure::new(resolved_base_z, typical_fh, *ground_floor_height),
                    tags: tags.clone(),
                };
                let nid = world.nodes.insert(SceneNode {
                    uid: uid.clone(),
                    name: name.clone().unwrap_or_else(|| uid.clone()),
                    parent: None,
                    children: Vec::new(),
                    transform: DMat4::IDENTITY,
                    locked: false,
                    payload: NodePayload::Mass {
                        def: def_id,
                        semantics,
                    },
                });
                world.root_nodes.push(nid);
                world.uid_index.insert(uid.clone(), EntityHandle::Node(nid));
                created.push(uid.clone());
                semantic_updates.push(format!(
                    "Placed `{uid}` ({:?}, {}F, {:.1}m..{:.1}m, footprint={:.0}m²)",
                    part,
                    fl_count,
                    resolved_base_z,
                    resolved_base_z + total_h,
                    poly.area()
                ));
                Ok(())
            }
            TierBOp::StepBack {
                target,
                toward_edge,
                start_floor,
                tier_floors,
                depth,
            } => {
                let (nid, _) = world
                    .node_by_uid(target)
                    .ok_or_else(|| OpsError::NotFound(format!("mass `{target}` not found")))?;
                if world.nodes[nid].locked {
                    return Err(OpsError::LockedEntity(target.clone()));
                }
                let se = world
                    .site
                    .find_edge_by_uid(toward_edge)
                    .ok_or_else(|| {
                        OpsError::NotFound(format!("site edge `{toward_edge}` not found"))
                    })?
                    .clone();
                let edge_inward = world
                    .site
                    .edge_inward_normal(se.index)
                    .ok_or_else(|| OpsError::InvalidGeometry("edge has no normal".into()))?;
                let bounds = world
                    .mass_world_bounds(nid)
                    .ok_or_else(|| OpsError::InvalidGeometry("mass has no bounds".into()))?;
                let base_ring = world.mass_world_footprint_ring(nid);
                let base_holes = world.mass_world_hole_rings(nid);
                let floors_spec = match &world.nodes[nid].payload {
                    NodePayload::Mass { semantics, .. } => semantics.floors.clone(),
                    _ => return Err(OpsError::InvalidGeometry("target is not a mass".into())),
                };

                // Find the extreme projection of the mass closest to `toward_edge` (smallest dot along edge_inward).
                let min_inward_proj = base_ring
                    .iter()
                    .map(|&p| p.dot(edge_inward))
                    .fold(f64::INFINITY, f64::min);

                let gfh = floors_spec
                    .ground_floor_height
                    .unwrap_or(floors_spec.typical_floor_height);
                let tfh = floors_spec.typical_floor_height;
                let total_h = bounds.max.z - bounds.min.z;
                let total_floors = if total_h <= gfh + 0.5 {
                    1
                } else {
                    1 + ((total_h - gfh) / tfh).round().max(0.0) as u32
                };

                let start_fl = (*start_floor).max(1);
                if start_fl >= total_floors {
                    return Err(OpsError::InvalidGeometry(format!(
                        "start_floor ({start_fl}) >= total_floors ({total_floors})"
                    )));
                }

                // Preserve any pinned/authored facade controls before rebuilding stepped tiers.
                let mut preserved_controls: Vec<(DVec2, kora_brep::FacadeControl)> = Vec::new();
                if let Some(old_brep) = world.brep_for_node(nid) {
                    for f in old_brep.faces.values() {
                        if let Some(fc) = &f.facade {
                            if fc.origin != (SemanticOrigin::AutoInferred { confidence: 0.85 })
                                && f.plane.normal.z.abs() < 0.25
                            {
                                preserved_controls.push((
                                    DVec2::new(f.plane.normal.x, f.plane.normal.y)
                                        .normalize_or_zero(),
                                    fc.clone(),
                                ));
                            }
                        }
                    }
                }

                let floor_z = |fl: u32| -> f64 {
                    if fl == 0 {
                        bounds.min.z
                    } else {
                        bounds.min.z + gfh + (fl - 1) as f64 * tfh
                    }
                };

                // Compute footprint rings per vertical tier first so we omit buried internal caps!
                struct TierSlice {
                    z0: f64,
                    z1: f64,
                    ring: Vec<DVec2>,
                }
                let mut tiers: Vec<TierSlice> = Vec::new();
                let mut cur_fl = 0u32;
                let mut step_idx = 0u32;
                let step_span = (*tier_floors).max(1);

                while cur_fl < total_floors {
                    let next_fl = if cur_fl < start_fl {
                        start_fl.min(total_floors)
                    } else {
                        (cur_fl + step_span).min(total_floors)
                    };
                    let z0 = floor_z(cur_fl);
                    let z1 = floor_z(next_fl).min(bounds.max.z);
                    if z1 - z0 > 0.5 {
                        let ring_for_tier = if step_idx == 0 {
                            base_ring.clone()
                        } else {
                            let shift = min_inward_proj + (*depth) * (step_idx as f64);
                            let line_pt = edge_inward * shift;
                            clip_polygon_halfplane_multi(&base_ring, line_pt, edge_inward)
                                .into_iter()
                                .max_by(|a, b| {
                                    signed_area(a)
                                        .abs()
                                        .partial_cmp(&signed_area(b).abs())
                                        .unwrap_or(std::cmp::Ordering::Equal)
                                })
                                .unwrap_or_default()
                        };
                        if ring_for_tier.len() >= 3 && signed_area(&ring_for_tier).abs() > 16.0 {
                            tiers.push(TierSlice {
                                z0,
                                z1,
                                ring: ring_for_tier,
                            });
                        }
                    }
                    if cur_fl >= start_fl {
                        step_idx += 1;
                    } else {
                        step_idx = 1;
                    }
                    cur_fl = next_fl;
                }

                // Build a single clean watertight stepped shell with ZERO buried internal coplanar caps!
                let mut stepped_brep = PlanarBRep::new();
                let tier_count = tiers.len();
                for (ti, tier) in tiers.iter().enumerate() {
                    let outer = ensure_ccw(tier.ring.clone());
                    let holes: Vec<Vec<DVec2>> = base_holes
                        .iter()
                        .cloned()
                        .map(kora_math::ensure_cw)
                        .collect();

                    // 1. Bottom cap only on the lowest tier.
                    if ti == 0 {
                        let mut bot: Vec<DVec3> = outer
                            .iter()
                            .map(|p| DVec3::new(p.x, p.y, tier.z0))
                            .collect();
                        bot.reverse();
                        let bot_holes: Vec<Vec<DVec3>> = holes
                            .iter()
                            .map(|h| {
                                let mut pts: Vec<DVec3> =
                                    h.iter().map(|p| DVec3::new(p.x, p.y, tier.z0)).collect();
                                pts.reverse();
                                pts
                            })
                            .collect();
                        stepped_brep.add_face(
                            &bot,
                            &bot_holes,
                            kora_brep::FaceProvenance::named(
                                txn_id,
                                kora_brep::ProvenanceKind::InitialCap { is_top: false },
                                "bottom",
                            ),
                            Some(FaceRole::Ground),
                            &self.tol,
                        )?;
                    }

                    // 2. Vertical side walls for this tier.
                    for i in 0..outer.len() {
                        let p0 = outer[i];
                        let p1 = outer[(i + 1) % outer.len()];
                        let wall = vec![
                            DVec3::new(p0.x, p0.y, tier.z0),
                            DVec3::new(p1.x, p1.y, tier.z0),
                            DVec3::new(p1.x, p1.y, tier.z1),
                            DVec3::new(p0.x, p0.y, tier.z1),
                        ];
                        let fid = stepped_brep.add_face(
                            &wall,
                            &[],
                            kora_brep::FaceProvenance::named(
                                txn_id,
                                kora_brep::ProvenanceKind::ExtrudedSide {
                                    source_edge_idx: i as u32,
                                },
                                format!("tier:{ti}:side:{i}"),
                            ),
                            Some(FaceRole::Facade {
                                facing_site_edge: None,
                            }),
                            &self.tol,
                        )?;
                        if let Some(f) = stepped_brep.faces.get_mut(fid) {
                            let n2 =
                                DVec2::new(f.plane.normal.x, f.plane.normal.y).normalize_or_zero();
                            for (pn, fc) in &preserved_controls {
                                if n2.dot(*pn) > 0.9 {
                                    f.facade = Some(fc.clone());
                                }
                            }
                        }
                    }

                    // 3. Top cap: full roof on topmost tier, or ONLY the exposed setback terrace strip on lower tiers!
                    if ti + 1 == tier_count {
                        let top: Vec<DVec3> = outer
                            .iter()
                            .map(|p| DVec3::new(p.x, p.y, tier.z1))
                            .collect();
                        let top_holes: Vec<Vec<DVec3>> = holes
                            .iter()
                            .map(|h| h.iter().map(|p| DVec3::new(p.x, p.y, tier.z1)).collect())
                            .collect();
                        stepped_brep.add_face(
                            &top,
                            &top_holes,
                            kora_brep::FaceProvenance::named(
                                txn_id,
                                kora_brep::ProvenanceKind::InitialCap { is_top: true },
                                "top",
                            ),
                            Some(FaceRole::Roof),
                            &self.tol,
                        )?;
                    } else {
                        // Exposed terrace strips = ALL disconnected components of tier.ring clipped toward `toward_edge`!
                        let next_shift = min_inward_proj + (*depth) * ((ti + 1) as f64);
                        let cut_pt = edge_inward * next_shift;
                        let terrace_rings =
                            clip_polygon_halfplane_multi(&outer, cut_pt, -edge_inward);
                        for (sub_i, terrace_ring) in terrace_rings.into_iter().enumerate() {
                            if terrace_ring.len() >= 3 && signed_area(&terrace_ring).abs() > 1.0 {
                                let t_pts: Vec<DVec3> = terrace_ring
                                    .iter()
                                    .map(|p| DVec3::new(p.x, p.y, tier.z1))
                                    .collect();
                                let _ = stepped_brep.add_face(
                                    &t_pts,
                                    &[],
                                    kora_brep::FaceProvenance::named(
                                        txn_id,
                                        kora_brep::ProvenanceKind::SplitChild {
                                            parent_name: Some("step_roof".into()),
                                            sub_index: (ti * 8 + sub_i) as u16,
                                        },
                                        format!("step_roof:{ti}:{sub_i}"),
                                    ),
                                    Some(FaceRole::StepBackRoof),
                                    &self.tol,
                                );
                            }
                        }
                    }
                }
                stepped_brep.stitch_t_junctions(&self.tol);
                stepped_brep.heal_all_coplanar(txn_id, &self.tol);

                if let Some(brep_mut) = world.brep_for_node_mut(nid) {
                    *brep_mut = stepped_brep;
                }
                world.relations.insert(SpatialRelation {
                    kind: RelationKind::StepsBackToward {
                        mass_uid: target.clone(),
                        edge_uid: se.uid.clone(),
                        tier_count: step_idx.max(2),
                        avg_depth: *depth,
                    },
                    origin: SemanticOrigin::AiAuthored,
                    is_constraint: false,
                });
                modified.push(target.clone());
                semantic_updates.push(format!(
                    "Sculpted {} step-back tiers on `{target}` away from `{}` (depth={:.1}m from F{})",
                    step_idx.max(2),
                    se.uid,
                    depth,
                    start_fl
                ));
                Ok(())
            }
            TierBOp::CarveVoid {
                uid,
                name,
                target_mass,
                void_kind,
                footprint,
                elevation_range,
            } => {
                let poly = resolve_footprint(footprint, world)?;
                // If carving a ground StiltSpace through a target mass, physically carve the lower tier of that mass!
                if let (
                    Some(mass_uid),
                    VoidKind::StiltSpace {
                        clearance_height, ..
                    },
                ) = (target_mass, void_kind)
                {
                    let (nid, _) = world.node_by_uid(mass_uid).ok_or_else(|| {
                        OpsError::NotFound(format!("mass `{mass_uid}` not found"))
                    })?;
                    if world.nodes[nid].locked {
                        return Err(OpsError::LockedEntity(mass_uid.clone()));
                    }
                    let bounds = world
                        .mass_world_bounds(nid)
                        .ok_or_else(|| OpsError::InvalidGeometry("mass has no bounds".into()))?;
                    let mass_ring = world.mass_world_footprint_ring(nid);
                    let mass_obb = compute_obb_2d(&mass_ring);
                    let void_obb = compute_obb_2d(&poly.outer);
                    let axis = if mass_obb.width >= mass_obb.depth {
                        mass_obb.axis_u
                    } else {
                        mass_obb.axis_v
                    };
                    let cut_half_w = (void_obb.width.min(void_obb.depth) * 0.5).max(3.0);
                    let vc = void_obb.center;

                    let left_leg =
                        clip_polygon_halfplane(&mass_ring, vc - axis * cut_half_w, -axis);
                    let right_leg =
                        clip_polygon_halfplane(&mass_ring, vc + axis * cut_half_w, axis);
                    let stilt_strip_1 =
                        clip_polygon_halfplane(&mass_ring, vc - axis * cut_half_w, axis);
                    let stilt_strip =
                        clip_polygon_halfplane(&stilt_strip_1, vc + axis * cut_half_w, -axis);

                    let stilt_h = clearance_height
                        .min((bounds.max.z - bounds.min.z) * 0.5)
                        .max(3.6);
                    let mid_z = bounds.min.z + stilt_h;
                    let top_z = bounds.max.z;

                    // Build ONE unified clean stilt shell with ZERO buried internal coplanar top/bottom caps!
                    let mut carved = PlanarBRep::new();
                    let add_walls = |brep: &mut PlanarBRep,
                                     ring: &[DVec2],
                                     z0: f64,
                                     z1: f64,
                                     prefix: &str|
                     -> Result<(), OpsError> {
                        let ccw = ensure_ccw(ring.to_vec());
                        for i in 0..ccw.len() {
                            let p0 = ccw[i];
                            let p1 = ccw[(i + 1) % ccw.len()];
                            let wall = vec![
                                DVec3::new(p0.x, p0.y, z0),
                                DVec3::new(p1.x, p1.y, z0),
                                DVec3::new(p1.x, p1.y, z1),
                                DVec3::new(p0.x, p0.y, z1),
                            ];
                            brep.add_face(
                                &wall,
                                &[],
                                kora_brep::FaceProvenance::named(
                                    txn_id,
                                    kora_brep::ProvenanceKind::ExtrudedSide {
                                        source_edge_idx: i as u32,
                                    },
                                    format!("{prefix}:side:{i}"),
                                ),
                                Some(FaceRole::Facade {
                                    facing_site_edge: None,
                                }),
                                &self.tol,
                            )?;
                        }
                        Ok(())
                    };

                    // Lower left & right legs: bottom cap + side walls ONLY (no buried roof under upper floor!)
                    for (leg_name, leg_ring) in [("leg_l", &left_leg), ("leg_r", &right_leg)] {
                        if leg_ring.len() >= 3 && signed_area(leg_ring).abs() > 10.0 {
                            let ccw = ensure_ccw(leg_ring.clone());
                            let mut bot: Vec<DVec3> = ccw
                                .iter()
                                .map(|p| DVec3::new(p.x, p.y, bounds.min.z))
                                .collect();
                            bot.reverse();
                            carved.add_face(
                                &bot,
                                &[],
                                kora_brep::FaceProvenance::named(
                                    txn_id,
                                    kora_brep::ProvenanceKind::InitialCap { is_top: false },
                                    format!("{leg_name}:bottom"),
                                ),
                                Some(FaceRole::Ground),
                                &self.tol,
                            )?;
                            add_walls(&mut carved, &ccw, bounds.min.z, mid_z, leg_name)?;
                        }
                    }

                    // Exposed stilt ceiling soffit ONLY over the carved passage strip (normal -Z)
                    if stilt_strip.len() >= 3 && signed_area(&stilt_strip).abs() > 4.0 {
                        let ccw = ensure_ccw(stilt_strip);
                        let mut soffit: Vec<DVec3> =
                            ccw.iter().map(|p| DVec3::new(p.x, p.y, mid_z)).collect();
                        soffit.reverse();
                        carved.add_face(
                            &soffit,
                            &[],
                            kora_brep::FaceProvenance::named(
                                txn_id,
                                kora_brep::ProvenanceKind::CarvedWall {
                                    void_uid: uid.clone(),
                                },
                                "stilt_soffit",
                            ),
                            Some(FaceRole::Soffit),
                            &self.tol,
                        )?;
                    }

                    // Upper body: side walls + top roof ONLY (no buried floor over legs!)
                    if top_z - mid_z > 0.5 {
                        let ccw = ensure_ccw(mass_ring);
                        add_walls(&mut carved, &ccw, mid_z, top_z, "upper")?;
                        let top: Vec<DVec3> =
                            ccw.iter().map(|p| DVec3::new(p.x, p.y, top_z)).collect();
                        carved.add_face(
                            &top,
                            &[],
                            kora_brep::FaceProvenance::named(
                                txn_id,
                                kora_brep::ProvenanceKind::InitialCap { is_top: true },
                                "top",
                            ),
                            Some(FaceRole::Roof),
                            &self.tol,
                        )?;
                    }
                    carved.stitch_t_junctions(&self.tol);
                    carved.heal_all_coplanar(txn_id, &self.tol);
                    if let Some(bm) = world.brep_for_node_mut(nid) {
                        *bm = carved;
                    }
                    modified.push(mass_uid.clone());
                }

                let v_area = poly.area();
                let void_ent = VoidEntity {
                    uid: uid.clone(),
                    name: name.clone().unwrap_or_else(|| uid.clone()),
                    kind: void_kind.clone(),
                    origin: SemanticOrigin::AiAuthored,
                    footprint: poly,
                    elevation_range: *elevation_range,
                    metrics: VoidMetrics {
                        area_m2: v_area,
                        ..Default::default()
                    },
                };
                let vid = world.voids.insert(void_ent);
                world.uid_index.insert(uid.clone(), EntityHandle::Void(vid));
                created.push(uid.clone());
                semantic_updates.push(format!(
                    "Declared/carved void `{uid}` (area={:.0}m²)",
                    v_area
                ));
                Ok(())
            }
            TierBOp::SpanBridge {
                uid,
                name,
                from_mass,
                to_mass,
                floor,
                width,
                height,
                program,
            } => {
                let (nid_a, _) = world
                    .node_by_uid(from_mass)
                    .ok_or_else(|| OpsError::NotFound(format!("mass `{from_mass}` not found")))?;
                let (nid_b, _) = world
                    .node_by_uid(to_mass)
                    .ok_or_else(|| OpsError::NotFound(format!("mass `{to_mass}` not found")))?;

                let ring_a = world.mass_world_footprint_ring(nid_a);
                let ring_b = world.mass_world_footprint_ring(nid_b);
                let (p_a, p_b) = closest_points_between_rings(&ring_a, &ring_b);
                let span_vec = p_b - p_a;
                let span_len = span_vec.length();
                if span_len < 1.0 {
                    return Err(OpsError::InvalidGeometry(
                        "masses are touching; no span gap for skybridge".into(),
                    ));
                }
                let dir = span_vec / span_len;
                let perp = DVec2::new(-dir.y, dir.x) * (width * 0.5);
                // Overlap 1.2m into each mass for clean structural connection.
                let start = p_a - dir * 1.2;
                let end = p_b + dir * 1.2;
                let bridge_poly = Polygon2D::from_outer(ensure_ccw(vec![
                    start - perp,
                    end - perp,
                    end + perp,
                    start + perp,
                ]));

                let fh = world.site.controls.default_floor_height;
                let base_z = (*floor as f64) * fh;
                let bridge_h = height.unwrap_or(fh);

                let mut brep = PlanarBRep::new();
                brep.extrude_polygon_2d(&bridge_poly, base_z, bridge_h, txn_id, &self.tol)?;
                for f in brep.faces.values_mut() {
                    if f.plane.normal.z > 0.8 {
                        f.role = Some(FaceRole::BridgeDeck);
                    } else if f.plane.normal.z < -0.8 {
                        f.role = Some(FaceRole::Soffit);
                    }
                }

                let def_id = world.defs.insert(ComponentDef {
                    uid: format!("def:{uid}"),
                    name: name.clone().unwrap_or_else(|| uid.clone()),
                    brep,
                });
                let nid = world.nodes.insert(SceneNode {
                    uid: uid.clone(),
                    name: name.clone().unwrap_or_else(|| uid.clone()),
                    parent: None,
                    children: Vec::new(),
                    transform: DMat4::IDENTITY,
                    locked: false,
                    payload: NodePayload::Mass {
                        def: def_id,
                        semantics: MassSemantics {
                            part: MassPart::Bridge,
                            origin: SemanticOrigin::AiAuthored,
                            program_mix: program.clone(),
                            floors: FloorStructure::new(base_z, bridge_h, None),
                            tags: vec!["skybridge".into()],
                        },
                    },
                });
                world.root_nodes.push(nid);
                world.uid_index.insert(uid.clone(), EntityHandle::Node(nid));
                world.relations.insert(SpatialRelation {
                    kind: RelationKind::Bridges {
                        bridge_uid: uid.clone(),
                        from_uid: from_mass.clone(),
                        to_uid: to_mass.clone(),
                        floor_level: *floor,
                        clearance_z: base_z,
                    },
                    origin: SemanticOrigin::AiAuthored,
                    is_constraint: false,
                });
                created.push(uid.clone());
                semantic_updates.push(format!(
                    "Spanned skybridge `{uid}` connecting `{from_mass}` <-> `{to_mass}` at F{floor} (span={span_len:.1}m, clearance={base_z:.1}m)"
                ));
                Ok(())
            }
            TierBOp::SplitMass {
                target,
                line,
                gap,
                new_uids,
                corridor_void_uid,
            } => {
                let (nid, _) = world
                    .node_by_uid(target)
                    .ok_or_else(|| OpsError::NotFound(format!("mass `{target}` not found")))?;
                if world.nodes[nid].locked {
                    return Err(OpsError::LockedEntity(target.clone()));
                }
                let bounds = world
                    .mass_world_bounds(nid)
                    .ok_or_else(|| OpsError::InvalidGeometry("mass has no bounds".into()))?;
                let ring = world.mass_world_footprint_ring(nid);
                let sem = match &world.nodes[nid].payload {
                    NodePayload::Mass { semantics, .. } => semantics.clone(),
                    _ => return Err(OpsError::InvalidGeometry("target not a mass".into())),
                };

                let a = DVec2::new(line[0][0], line[0][1]);
                let b = DVec2::new(line[1][0], line[1][1]);
                let dir = (b - a).normalize_or_zero();
                if dir.length_squared() < 1e-8 {
                    return Err(OpsError::InvalidGeometry("split line too short".into()));
                }
                let n = DVec2::new(-dir.y, dir.x);
                let half_gap = (*gap * 0.5).max(0.0);
                let r0 = clip_polygon_halfplane(&ring, a + n * half_gap, n);
                let r1 = clip_polygon_halfplane(&ring, a - n * half_gap, -n);
                if r0.len() < 3 || r1.len() < 3 {
                    return Err(OpsError::InvalidGeometry(
                        "split line did not divide mass into two valid halves".into(),
                    ));
                }

                // Remove original mass and insert two children.
                world.nodes.remove(nid);
                world.root_nodes.retain(|&x| x != nid);
                world.uid_index.remove(target);

                let height = bounds.max.z - bounds.min.z;
                for (child_uid, child_ring) in [(&new_uids[0], r0), (&new_uids[1], r1)] {
                    let mut brep = PlanarBRep::new();
                    brep.extrude_polygon_2d(
                        &Polygon2D::from_outer(child_ring),
                        bounds.min.z,
                        height,
                        txn_id,
                        &self.tol,
                    )?;
                    let def_id = world.defs.insert(ComponentDef {
                        uid: format!("def:{child_uid}"),
                        name: child_uid.clone(),
                        brep,
                    });
                    let cnid = world.nodes.insert(SceneNode {
                        uid: child_uid.clone(),
                        name: child_uid.clone(),
                        parent: None,
                        children: Vec::new(),
                        transform: DMat4::IDENTITY,
                        locked: false,
                        payload: NodePayload::Mass {
                            def: def_id,
                            semantics: sem.clone(),
                        },
                    });
                    world.root_nodes.push(cnid);
                    world
                        .uid_index
                        .insert(child_uid.clone(), EntityHandle::Node(cnid));
                    created.push(child_uid.clone());
                }

                if let Some(cv_uid) = corridor_void_uid {
                    if *gap > 1.0 {
                        let strip = ensure_ccw(vec![
                            a - n * half_gap,
                            b - n * half_gap,
                            b + n * half_gap,
                            a + n * half_gap,
                        ]);
                        let poly = Polygon2D::from_outer(strip);
                        let vid = world.voids.insert(VoidEntity {
                            uid: cv_uid.clone(),
                            name: cv_uid.clone(),
                            kind: VoidKind::AxisCorridor {
                                centerline: vec![a, b],
                                min_width_m: *gap,
                                axis_type: AxisType::Pedestrian,
                            },
                            origin: SemanticOrigin::AiAuthored,
                            metrics: VoidMetrics {
                                area_m2: poly.area(),
                                ..Default::default()
                            },
                            footprint: poly,
                            elevation_range: (bounds.min.z, None),
                        });
                        world
                            .uid_index
                            .insert(cv_uid.clone(), EntityHandle::Void(vid));
                        created.push(cv_uid.clone());
                    }
                }
                semantic_updates.push(format!(
                    "Split `{target}` into `{}` & `{}` (gap={gap:.1}m)",
                    new_uids[0], new_uids[1]
                ));
                Ok(())
            }
            TierBOp::AdjustFloors {
                target,
                target_floors,
                delta_floors,
            } => {
                let (nid, _) = world
                    .node_by_uid(target)
                    .ok_or_else(|| OpsError::NotFound(format!("mass `{target}` not found")))?;
                if world.nodes[nid].locked {
                    return Err(OpsError::LockedEntity(target.clone()));
                }
                let bounds = world
                    .mass_world_bounds(nid)
                    .ok_or_else(|| OpsError::InvalidGeometry("mass has no bounds".into()))?;
                let floors_spec = match &world.nodes[nid].payload {
                    NodePayload::Mass { semantics, .. } => semantics.floors.clone(),
                    _ => return Err(OpsError::InvalidGeometry("target not a mass".into())),
                };
                let gfh = floors_spec
                    .ground_floor_height
                    .unwrap_or(floors_spec.typical_floor_height);
                let tfh = floors_spec.typical_floor_height;
                let cur_floors = floors_spec
                    .floor_sample_elevations(bounds.min.z, bounds.max.z)
                    .len() as i32;
                let desired = if let Some(tf) = target_floors {
                    (*tf).max(1) as i32
                } else if let Some(df) = delta_floors {
                    (cur_floors + *df).max(1)
                } else {
                    cur_floors
                };
                let desired_top = bounds.min.z + gfh + (desired - 1).max(0) as f64 * tfh;
                let dz = desired_top - bounds.max.z;

                if dz.abs() > 0.05 {
                    let top_faces = resolve_faces(&format!("{target}/top"), world)?;
                    for (tnid, fid) in top_faces {
                        if let Some(brep) = world.brep_for_node_mut(tnid) {
                            brep.push_pull_face(
                                fid,
                                dz,
                                PushPullMode::MoveFace,
                                txn_id,
                                &self.tol,
                            )?;
                        }
                    }
                }
                modified.push(target.clone());
                semantic_updates.push(format!(
                    "Adjusted `{target}` floors: {cur_floors}F -> {desired}F (top={desired_top:.1}m)"
                ));
                Ok(())
            }
            TierBOp::AnnotateMass {
                target,
                part,
                program,
                tags,
                locked,
                pin,
            } => {
                let nids = resolve_mass_nodes(target, world);
                if nids.is_empty() {
                    return Err(OpsError::NotFound(format!("entity `{target}` not found")));
                }
                for nid in nids {
                    let node = world.nodes.get_mut(nid).unwrap();
                    if let Some(lk) = locked {
                        node.locked = *lk;
                    }
                    if let NodePayload::Mass { semantics, .. } = &mut node.payload {
                        if let Some(p) = part {
                            semantics.part = *p;
                            semantics.origin = if *pin {
                                SemanticOrigin::UserPinned
                            } else {
                                SemanticOrigin::AiAuthored
                            };
                        }
                        if let Some(prog) = program {
                            semantics.program_mix = prog.clone();
                        }
                        if let Some(t) = tags {
                            semantics.tags = t.clone();
                        }
                    }
                    modified.push(node.uid.clone());
                }
                semantic_updates.push(format!("Annotated mass semantics on `{target}`"));
                Ok(())
            }
            TierBOp::AnnotateFacade {
                face_selector,
                control,
            } => {
                let targets = resolve_faces(face_selector, world)?;
                let count = targets.len();
                for (nid, fid) in targets {
                    let uid = world.nodes[nid].uid.clone();
                    if let Some(brep) = world.brep_for_node_mut(nid) {
                        if let Some(face) = brep.faces.get_mut(fid) {
                            let allowed = face
                                .facade
                                .as_ref()
                                .map(|existing| {
                                    existing.origin.can_be_overwritten_by(control.origin)
                                })
                                .unwrap_or(true);
                            if allowed {
                                face.facade = Some(control.clone());
                            }
                        }
                    }
                    if !modified.contains(&uid) {
                        modified.push(uid);
                    }
                }
                semantic_updates.push(format!(
                    "Applied FacadeControl ({:?}) to {} face(s) matching `{face_selector}`",
                    control.interface_type, count
                ));
                Ok(())
            }
        }
    }

    fn exec_tier_a(
        &self,
        world: &mut SpatialWorld,
        op: &TierAOp,
        txn_id: u64,
        modified: &mut Vec<String>,
        deleted: &mut Vec<String>,
        semantic_updates: &mut Vec<String>,
    ) -> Result<(), OpsError> {
        match op {
            TierAOp::SketchEdge {
                target_face,
                p0,
                p1,
            } => {
                let targets = resolve_faces(target_face, world)?;
                for (nid, fid) in targets {
                    let uid = world.nodes[nid].uid.clone();
                    if world.nodes[nid].locked {
                        return Err(OpsError::LockedEntity(uid));
                    }
                    if let Some(brep) = world.brep_for_node_mut(nid) {
                        let new_faces = brep.sketch_edge_on_face(
                            fid,
                            DVec3::from_array(*p0),
                            DVec3::from_array(*p1),
                            txn_id,
                            &self.tol,
                        )?;
                        semantic_updates.push(format!(
                            "SketchEdge on `{target_face}` produced {} face(s)",
                            new_faces.len()
                        ));
                    }
                    modified.push(uid);
                }
                Ok(())
            }
            TierAOp::PushPull {
                target_face,
                distance,
                mode,
            } => {
                let targets = resolve_faces(target_face, world)?;
                for (nid, fid) in targets {
                    let uid = world.nodes[nid].uid.clone();
                    if world.nodes[nid].locked {
                        return Err(OpsError::LockedEntity(uid));
                    }
                    if let Some(brep) = world.brep_for_node_mut(nid) {
                        brep.push_pull_face(fid, *distance, *mode, txn_id, &self.tol)?;
                    }
                    if !modified.contains(&uid) {
                        modified.push(uid);
                    }
                }
                semantic_updates.push(format!(
                    "PushPull `{target_face}` by {distance:+.2}m ({mode:?})"
                ));
                Ok(())
            }
            TierAOp::OffsetLoop {
                target_face,
                inset_dist,
            } => {
                let targets = resolve_faces(target_face, world)?;
                for (nid, fid) in targets {
                    let uid = world.nodes[nid].uid.clone();
                    if world.nodes[nid].locked {
                        return Err(OpsError::LockedEntity(uid));
                    }
                    if let Some(brep) = world.brep_for_node_mut(nid) {
                        brep.offset_face_loop(fid, *inset_dist, txn_id, &self.tol)?;
                    }
                    modified.push(uid);
                }
                semantic_updates.push(format!(
                    "OffsetLoop `{target_face}` inward by {inset_dist:.2}m"
                ));
                Ok(())
            }
            TierAOp::SliceByPlane {
                target_mass,
                point,
                normal,
                keep,
            } => {
                let (nid, _) = world
                    .node_by_uid(target_mass)
                    .ok_or_else(|| OpsError::NotFound(format!("mass `{target_mass}` not found")))?;
                if world.nodes[nid].locked {
                    return Err(OpsError::LockedEntity(target_mass.clone()));
                }
                let plane = Plane64::from_point_normal(
                    DVec3::from_array(*point),
                    DVec3::from_array(*normal),
                )
                .ok_or_else(|| OpsError::InvalidGeometry("zero plane normal".into()))?;
                if let Some(brep) = world.brep_for_node_mut(nid) {
                    brep.slice_by_plane(plane, *keep, txn_id, &self.tol)?;
                }
                modified.push(target_mass.clone());
                semantic_updates.push(format!("Sliced `{target_mass}` by plane ({keep:?})"));
                Ok(())
            }
            TierAOp::AddArc {
                target_mass,
                center,
                normal,
                radius,
                start_dir,
                sweep_deg,
                segments,
            } => {
                let (nid, _) = world
                    .node_by_uid(target_mass)
                    .ok_or_else(|| OpsError::NotFound(format!("mass `{target_mass}` not found")))?;
                if let Some(brep) = world.brep_for_node_mut(nid) {
                    let cid = brep.add_curve_edges(
                        CurveKind::Arc {
                            center: DVec3::from_array(*center),
                            normal: DVec3::from_array(*normal),
                            radius: *radius,
                            start_dir: DVec3::from_array(*start_dir),
                            sweep_angle_rad: sweep_deg.to_radians(),
                            segments: (*segments).max(4),
                        },
                        &self.tol,
                    )?;
                    semantic_updates.push(format!(
                        "Added SU-style segmented Arc curve #{cid} ({segments} segs) to `{target_mass}`"
                    ));
                }
                modified.push(target_mass.clone());
                Ok(())
            }
            TierAOp::Transform {
                target,
                translate,
                rotate_z_deg,
            } => {
                let (nid, _) = world
                    .node_by_uid(target)
                    .ok_or_else(|| OpsError::NotFound(format!("entity `{target}` not found")))?;
                if world.nodes[nid].locked {
                    return Err(OpsError::LockedEntity(target.clone()));
                }
                let mat = DMat4::from_translation(DVec3::from_array(*translate))
                    * DMat4::from_rotation_z(rotate_z_deg.to_radians());
                if let Some(brep) = world.brep_for_node_mut(nid) {
                    brep.transform(mat);
                }
                modified.push(target.clone());
                semantic_updates.push(format!(
                    "Transformed `{target}` (translate={translate:?}, rotZ={rotate_z_deg:.1}°)"
                ));
                Ok(())
            }
            TierAOp::DeleteEntity { target } => {
                if let Some((nid, _)) = world.node_by_uid(target) {
                    if world.nodes[nid].locked {
                        return Err(OpsError::LockedEntity(target.clone()));
                    }
                    world.nodes.remove(nid);
                    world.root_nodes.retain(|&x| x != nid);
                    world.uid_index.remove(target);
                    deleted.push(target.clone());
                    return Ok(());
                }
                if let Some((vid, _)) = world.void_by_uid(target) {
                    world.voids.remove(vid);
                    world.uid_index.remove(target);
                    deleted.push(target.clone());
                    return Ok(());
                }
                Err(OpsError::NotFound(format!("entity `{target}` not found")))
            }
        }
    }

    // ---- Branching & Undo/Redo ----

    pub fn fork_branch(&mut self, new_name: &str) -> Result<BranchSummary, OpsError> {
        if self.branches.contains_key(new_name) {
            return Err(OpsError::BranchError(format!(
                "branch `{new_name}` already exists"
            )));
        }
        let cur = self.branches[&self.active_branch].clone();
        self.branches.insert(
            new_name.into(),
            BranchState {
                name: new_name.into(),
                head: Arc::clone(&cur.head),
                history: cur.history,
                undo_stack: Vec::new(),
                redo_stack: Vec::new(),
            },
        );
        self.active_branch = new_name.into();
        Ok(self.summarize_branch(new_name))
    }

    pub fn switch_branch(&mut self, name: &str) -> Result<BranchSummary, OpsError> {
        if !self.branches.contains_key(name) {
            return Err(OpsError::BranchError(format!("branch `{name}` not found")));
        }
        self.active_branch = name.into();
        Ok(self.summarize_branch(name))
    }

    pub fn list_branches(&self) -> Vec<BranchSummary> {
        self.branches
            .keys()
            .map(|k| self.summarize_branch(k))
            .collect()
    }

    pub fn diff_branches(&self, a: &str, b: &str) -> Result<BranchDiff, OpsError> {
        let wa = &self
            .branches
            .get(a)
            .ok_or_else(|| OpsError::BranchError(format!("branch `{a}` not found")))?
            .head;
        let wb = &self
            .branches
            .get(b)
            .ok_or_else(|| OpsError::BranchError(format!("branch `{b}` not found")))?
            .head;
        let (ma, _) = evaluate_world(wa, &self.tol);
        let (mb, _) = evaluate_world(wb, &self.tol);

        let map_a: HashMap<&str, &kora_semantics::MassMetrics> =
            ma.masses.iter().map(|m| (m.uid.as_str(), m)).collect();
        let map_b: HashMap<&str, &kora_semantics::MassMetrics> =
            mb.masses.iter().map(|m| (m.uid.as_str(), m)).collect();

        let only_in_a: Vec<String> = map_a
            .keys()
            .filter(|k| !map_b.contains_key(*k))
            .map(|s| (*s).to_string())
            .collect();
        let only_in_b: Vec<String> = map_b
            .keys()
            .filter(|k| !map_a.contains_key(*k))
            .map(|s| (*s).to_string())
            .collect();
        let modified_in_both: Vec<String> = map_a
            .iter()
            .filter_map(|(k, va)| {
                let vb = map_b.get(k)?;
                if (va.gfa_m2 - vb.gfa_m2).abs() > 1.0
                    || (va.height_m - vb.height_m).abs() > 0.1
                    || va.controlled_facade_faces != vb.controlled_facade_faces
                {
                    Some((*k).to_string())
                } else {
                    None
                }
            })
            .collect();

        Ok(BranchDiff {
            branch_a: a.into(),
            branch_b: b.into(),
            far_delta: ((mb.far - ma.far) * 100.0).round() / 100.0,
            coverage_delta: ((mb.coverage - ma.coverage) * 1000.0).round() / 1000.0,
            gfa_delta_m2: ((mb.total_gfa_m2 - ma.total_gfa_m2) * 100.0).round() / 100.0,
            max_height_delta_m: ((mb.max_height_m - ma.max_height_m) * 100.0).round() / 100.0,
            only_in_a,
            only_in_b,
            modified_in_both,
        })
    }

    pub fn merge_branch(&mut self, source: &str) -> Result<BranchSummary, OpsError> {
        let src = self
            .branches
            .get(source)
            .ok_or_else(|| OpsError::BranchError(format!("branch `{source}` not found")))?
            .clone();
        let active = self.active_branch.clone();
        let dst = self.branches.get_mut(&active).unwrap();
        dst.undo_stack.push(Arc::clone(&dst.head));
        dst.redo_stack.clear();
        dst.head = Arc::clone(&src.head);
        dst.history = src.history;
        Ok(self.summarize_branch(&active))
    }

    pub fn undo(&mut self) -> Result<BranchSummary, OpsError> {
        let active = self.active_branch.clone();
        let b = self.branches.get_mut(&active).unwrap();
        let prev = b
            .undo_stack
            .pop()
            .ok_or_else(|| OpsError::BranchError("nothing to undo".into()))?;
        b.redo_stack.push(Arc::clone(&b.head));
        b.head = prev;
        Ok(self.summarize_branch(&active))
    }

    pub fn redo(&mut self) -> Result<BranchSummary, OpsError> {
        let active = self.active_branch.clone();
        let b = self.branches.get_mut(&active).unwrap();
        let next = b
            .redo_stack
            .pop()
            .ok_or_else(|| OpsError::BranchError("nothing to redo".into()))?;
        b.undo_stack.push(Arc::clone(&b.head));
        b.head = next;
        Ok(self.summarize_branch(&active))
    }

    fn summarize_branch(&self, name: &str) -> BranchSummary {
        let b = &self.branches[name];
        let (m, _) = evaluate_world(&b.head, &self.tol);
        BranchSummary {
            name: b.name.clone(),
            active: self.active_branch == b.name,
            revision: b.head.revision,
            op_count: b.history.len(),
            far: m.far,
            coverage: m.coverage,
            mass_count: m.masses.len(),
            void_count: b.head.voids.len(),
        }
    }

    // ---- SSP Perception & Query API ----

    /// Progressive LOD spatial inspection for AI agents (LOD 0: digest, LOD 1: topology & facades, LOD 2: exact vertices).
    pub fn inspect(&self, lod: u8, targets: Option<&[String]>, include_relations: bool) -> Value {
        let w = self.world();
        let (metrics, diagnostics) = evaluate_world(w, &self.tol);

        let edges_summary: Vec<Value> = w
            .site
            .edges
            .iter()
            .map(|e| {
                json!({
                    "uid": e.uid,
                    "index": e.index,
                    "kind": e.kind,
                    "length_m": (w.site.edge_length(e.index) * 100.0).round() / 100.0,
                    "default_setback_m": e.default_setback,
                    "road_width_m": e.road_width,
                })
            })
            .collect();

        let filter_set: Option<Vec<NodeId>> = targets.map(|ts| {
            ts.iter()
                .flat_map(|s| resolve_mass_nodes(s, w))
                .collect::<Vec<_>>()
        });

        let masses_json: Vec<Value> = w
            .mass_nodes()
            .into_iter()
            .filter(|(nid, _, _, _)| {
                filter_set
                    .as_ref()
                    .map(|fs| fs.contains(nid))
                    .unwrap_or(true)
            })
            .map(|(nid, node, _, sem)| {
                let mm = metrics.masses.iter().find(|m| m.uid == node.uid);
                let bounds = w.mass_world_bounds(nid);
                let mut obj = json!({
                    "uid": node.uid,
                    "name": node.name,
                    "part": sem.part,
                    "locked": node.locked,
                    "floors": mm.map(|m| m.floor_count).unwrap_or(0),
                    "z_range": bounds.map(|b| [b.min.z, b.max.z]),
                    "footprint_m2": mm.map(|m| m.footprint_area_m2).unwrap_or(0.0),
                    "gfa_m2": mm.map(|m| m.gfa_m2).unwrap_or(0.0),
                    "program_mix": sem.program_mix,
                });
                if lod >= 1 {
                    let ring = w.mass_world_footprint_ring(nid);
                    let obb = compute_obb_2d(&ring);
                    let brep = w.brep_for_node(nid).unwrap();
                    let faces: Vec<Value> = brep
                        .faces
                        .iter()
                        .map(|(fid, f)| {
                            let mut fobj = json!({
                                "local_name": f.provenance.local_name,
                                "role": f.role,
                                "normal": [
                                    (f.plane.normal.x * 1000.0).round() / 1000.0,
                                    (f.plane.normal.y * 1000.0).round() / 1000.0,
                                    (f.plane.normal.z * 1000.0).round() / 1000.0
                                ],
                                "area_m2": (brep.face_area(fid) * 100.0).round() / 100.0,
                                "facade_control": f.facade,
                            });
                            if lod >= 2 {
                                let pts: Vec<[f64; 3]> = brep
                                    .face_outer_points(fid)
                                    .into_iter()
                                    .map(|p| [p.x, p.y, p.z])
                                    .collect();
                                fobj["vertices"] = json!(pts);
                            }
                            fobj
                        })
                        .collect();
                    obj["obb_2d"] = json!(obb);
                    obj["faces"] = json!(faces);
                    obj["curve_count"] = json!(brep.curves.len());
                }
                obj
            })
            .collect();

        let voids_json: Vec<Value> = w
            .voids
            .values()
            .map(|v| {
                json!({
                    "uid": v.uid,
                    "name": v.name,
                    "kind": v.kind,
                    "area_m2": (v.metrics.area_m2 * 100.0).round() / 100.0,
                    "enclosure_ratio": (v.metrics.enclosure_ratio * 1000.0).round() / 1000.0,
                    "min_width_m": (v.metrics.min_width_m * 100.0).round() / 100.0,
                    "elevation_range": v.elevation_range,
                })
            })
            .collect();

        let mut out = json!({
            "branch": self.active_branch,
            "revision": w.revision,
            "lod": lod,
            "site": {
                "parcel_id": w.site.parcel_id,
                "area_m2": metrics.site_area_m2,
                "edges": edges_summary,
                "controls": w.site.controls,
            },
            "metrics": {
                "far": metrics.far,
                "coverage": metrics.coverage,
                "total_gfa_m2": metrics.total_gfa_m2,
                "max_height_m": metrics.max_height_m,
                "open_space_ratio": metrics.open_space_ratio,
                "street_frontage_ratio": metrics.street_frontage_ratio,
                "waterfront_frontage_ratio": metrics.waterfront_frontage_ratio,
                "facade_control_ratio": metrics.facade_control_ratio,
                "gfa_by_use": metrics.gfa_by_use,
            },
            "masses": masses_json,
            "voids": voids_json,
            "diagnostics": diagnostics,
        });

        if include_relations {
            let rels: Vec<&SpatialRelation> = w.relations.values().collect();
            out["relations"] = json!(rels);
        }
        out
    }

    pub fn query(&self, q: SpatialQuery) -> Result<Value, OpsError> {
        let w = self.world();
        match q {
            SpatialQuery::SetbackEnvelope => {
                let env = w
                    .site
                    .setback_envelope()
                    .ok_or_else(|| OpsError::InvalidGeometry("no valid setback envelope".into()))?;
                let area = signed_area(&env).abs();
                Ok(json!({
                    "parcel_id": w.site.parcel_id,
                    "buildable_area_m2": (area * 100.0).round() / 100.0,
                    "envelope_ring": env.iter().map(|p| [p.x, p.y]).collect::<Vec<_>>(),
                }))
            }
            SpatialQuery::Distance { from, to } => {
                let ring_of = |uid: &str| -> Result<Vec<DVec2>, OpsError> {
                    if let Some((nid, _)) = w.node_by_uid(uid) {
                        Ok(w.mass_world_footprint_ring(nid))
                    } else if let Some((_, v)) = w.void_by_uid(uid) {
                        Ok(v.footprint.outer.clone())
                    } else if let Some(se) = w.site.find_edge_by_uid(uid) {
                        let (a, b) = w.site.edge_segment(se.index).unwrap();
                        Ok(vec![a, b])
                    } else {
                        Err(OpsError::NotFound(format!("entity `{uid}` not found")))
                    }
                };
                let ra = ring_of(&from)?;
                let rb = ring_of(&to)?;
                let d = polygon_min_distance_2d(&ra, &rb);
                Ok(json!({
                    "from": from,
                    "to": to,
                    "min_horizontal_distance_m": (d * 100.0).round() / 100.0,
                }))
            }
            SpatialQuery::Sightline {
                from,
                to,
                elevation_z,
            } => {
                let p0 = DVec2::new(from[0], from[1]);
                let p1 = DVec2::new(to[0], to[1]);
                let mut blockers = Vec::new();
                for (nid, node, _, _) in w.mass_nodes() {
                    let Some(b) = w.mass_world_bounds(nid) else {
                        continue;
                    };
                    if elevation_z < b.min.z || elevation_z > b.max.z {
                        continue;
                    }
                    let ring = w.mass_world_footprint_ring(nid);
                    let hits = (0..ring.len()).any(|i| {
                        segment_intersection_2d(p0, p1, ring[i], ring[(i + 1) % ring.len()], 1e-6)
                            .is_some()
                    });
                    if hits {
                        blockers.push(node.uid.clone());
                    }
                }
                Ok(json!({
                    "clear": blockers.is_empty(),
                    "distance_m": (p0.distance(p1) * 100.0).round() / 100.0,
                    "elevation_z": elevation_z,
                    "blockers": blockers,
                }))
            }
            SpatialQuery::FindByRelation { relation_type } => {
                let matched: Vec<Value> = w
                    .relations
                    .values()
                    .filter_map(|r| {
                        let v = serde_json::to_value(&r.kind).ok()?;
                        if v.get("type")?.as_str()? == relation_type {
                            Some(v)
                        } else {
                            None
                        }
                    })
                    .collect();
                Ok(json!({
                    "relation_type": relation_type,
                    "count": matched.len(),
                    "matches": matched,
                }))
            }
            SpatialQuery::ExtractGrammar { id, name, subtitle } => {
                let spec = extract_uds_prototype_spec_v2(w, id, name, subtitle, &self.tol);
                Ok(serde_json::to_value(spec).unwrap())
            }
        }
    }

    pub fn evaluate(&self) -> (UrbanMetrics, Vec<Diagnostic>) {
        evaluate_world(self.world(), &self.tol)
    }
}

fn closest_points_between_rings(a: &[DVec2], b: &[DVec2]) -> (DVec2, DVec2) {
    let mut best_d = f64::INFINITY;
    let sample_ring = |ring: &[DVec2]| -> Vec<DVec2> {
        let mut pts = Vec::with_capacity(ring.len() * 8);
        for i in 0..ring.len() {
            let p0 = ring[i];
            let p1 = ring[(i + 1) % ring.len()];
            for k in 0..8 {
                pts.push(p0.lerp(p1, k as f64 / 8.0));
            }
        }
        pts
    };
    let pa = sample_ring(a);
    let pb = sample_ring(b);
    for &x in &pa {
        for &y in &pb {
            let d = x.distance(y);
            if d < best_d {
                best_d = d;
            }
        }
    }
    // Average all pairs within 0.35m of minimum distance so parallel bars bridge cleanly at center rather than an edge corner.
    let mut sum_a = DVec2::ZERO;
    let mut sum_b = DVec2::ZERO;
    let mut count = 0usize;
    for &x in &pa {
        for &y in &pb {
            if x.distance(y) <= best_d + 0.35 {
                sum_a += x;
                sum_b += y;
                count += 1;
            }
        }
    }
    if count > 0 {
        (sum_a / count as f64, sum_b / count as f64)
    } else {
        (
            a.first().copied().unwrap_or(DVec2::ZERO),
            b.first().copied().unwrap_or(DVec2::ZERO),
        )
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::io::{export_gltf_embedded, export_kora_json, import_kora_json};
    use crate::selector::FootprintSpec;

    #[test]
    fn split_undo_redo_branch_diff_and_io_roundtrip() {
        let mut eng = KoraEngine::new();
        let res = eng.apply_ops(
            vec![SpatialOp::Compose(TierBOp::PlaceMass {
                uid: "mass:bar".into(),
                name: None,
                part: MassPart::Slab,
                footprint: FootprintSpec::AbsolutePolygon {
                    outer: vec![[10.0, 10.0], [70.0, 10.0], [70.0, 28.0], [10.0, 28.0]],
                    holes: Vec::new(),
                },
                base_z: 0.0,
                floors: 4,
                floor_height: Some(3.6),
                ground_floor_height: None,
                program: Vec::new(),
                tags: Vec::new(),
            })],
            false,
            None,
        );
        assert_eq!(res.status, MutationStatus::Ok);
        let far_before = res.metrics_delta.unwrap().far.after;

        // Split mass with an 8m pedestrian corridor gap
        let sp = eng.apply_ops(
            vec![SpatialOp::Compose(TierBOp::SplitMass {
                target: "mass:bar".into(),
                line: [[40.0, 0.0], [40.0, 40.0]],
                gap: 8.0,
                new_uids: ["mass:bar_w".into(), "mass:bar_e".into()],
                corridor_void_uid: Some("void:alley_1".into()),
            })],
            false,
            None,
        );
        assert_eq!(sp.status, MutationStatus::Ok);
        assert!(eng.world().node_by_uid("mass:bar_w").is_some());
        assert!(eng.world().node_by_uid("mass:bar_e").is_some());
        assert!(eng.world().void_by_uid("void:alley_1").is_some());

        // Undo & Redo
        let u = eng.undo().unwrap();
        assert!((u.far - far_before).abs() < 1e-2);
        assert!(eng.world().node_by_uid("mass:bar").is_some());
        let r = eng.redo().unwrap();
        assert_eq!(r.mass_count, 2);

        // .kora.json roundtrip + glTF 2.0 export validation
        let pkg_str = export_kora_json(&eng).unwrap();
        let restored = import_kora_json(&pkg_str).unwrap();
        assert_eq!(restored.world().mass_nodes().len(), 2);

        let gltf_str = export_gltf_embedded(eng.world()).unwrap();
        let gltf: Value = serde_json::from_str(&gltf_str).unwrap();
        assert_eq!(gltf["asset"]["version"], "2.0");
        assert_eq!(gltf["meshes"].as_array().unwrap().len(), 2);
    }
}
