use std::collections::BTreeMap;

use kora_brep::FaceRole;
use kora_math::{point_in_ring, Tolerance};
use serde::{Deserialize, Serialize};
use serde_json::json;

use crate::entities::MassPart;
use crate::relations::RelationKind;
use crate::site::SiteEdgeKind;
use crate::world::SpatialWorld;

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum DiagnosticSeverity {
    Info,
    Warning,
    Error,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Diagnostic {
    pub severity: DiagnosticSeverity,
    pub code: String,
    pub message: String,
    #[serde(default)]
    pub entities: Vec<String>,
    pub measured: Option<f64>,
    pub limit: Option<f64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub suggested_op: Option<serde_json::Value>,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct MassMetrics {
    pub uid: String,
    pub part: MassPart,
    pub footprint_area_m2: f64,
    pub gfa_m2: f64,
    pub base_z: f64,
    pub top_z: f64,
    pub height_m: f64,
    pub floor_count: usize,
    pub locked: bool,
    pub controlled_facade_faces: usize,
    pub total_facade_faces: usize,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct UrbanMetrics {
    pub site_area_m2: f64,
    pub total_footprint_m2: f64,
    pub total_gfa_m2: f64,
    pub far: f64,
    pub coverage: f64,
    pub max_height_m: f64,
    pub open_space_ratio: f64,
    pub street_frontage_ratio: f64,
    pub waterfront_frontage_ratio: f64,
    pub facade_control_ratio: f64,
    pub gfa_by_use: BTreeMap<String, f64>,
    pub masses: Vec<MassMetrics>,
}

fn round2(v: f64) -> f64 {
    (v * 100.0).round() / 100.0
}

fn round3(v: f64) -> f64 {
    (v * 1000.0).round() / 1000.0
}

pub fn evaluate_world(world: &SpatialWorld, tol: &Tolerance) -> (UrbanMetrics, Vec<Diagnostic>) {
    let site_area = world.site.area().max(1.0);
    let mut total_footprint = 0.0;
    let mut total_gfa = 0.0;
    let mut max_height = 0.0f64;
    let mut gfa_by_use: BTreeMap<String, f64> = BTreeMap::new();
    let mut masses_out = Vec::new();
    let mut diags = Vec::new();
    let mut total_facade_faces = 0usize;
    let mut total_controlled_facades = 0usize;

    for (nid, node, def_id, sem) in world.mass_nodes() {
        let Some(brep) = world.defs.get(def_id).map(|d| &d.brep) else {
            continue;
        };
        let Some(bounds) = world.mass_world_bounds(nid) else {
            continue;
        };

        // Topology validation check.
        let brep_rep = brep.validate(tol);
        if !brep_rep.is_watertight {
            diags.push(Diagnostic {
                severity: DiagnosticSeverity::Warning,
                code: "TOPOLOGY_NOT_WATERTIGHT".into(),
                message: format!(
                    "Mass `{}` has {} open boundary edges and {} degenerate faces",
                    node.uid, brep_rep.open_boundary_edges, brep_rep.degenerate_faces
                ),
                entities: vec![node.uid.clone()],
                measured: Some(brep_rep.open_boundary_edges as f64),
                limit: Some(0.0),
                suggested_op: None,
            });
        }

        // Exact floor-slice GFA via Green's Theorem on real 3D BRep.
        let slice_zs = sem
            .floors
            .floor_sample_elevations(bounds.min.z, bounds.max.z);
        let floor_areas: Vec<f64> = slice_zs
            .iter()
            .map(|&z| brep.horizontal_slice_area(z))
            .collect();
        let gfa: f64 = floor_areas.iter().sum();
        let ground_fp = if bounds.min.z < 1.5 && sem.part != MassPart::Bridge {
            floor_areas.first().copied().unwrap_or(0.0)
        } else {
            0.0
        };

        total_footprint += ground_fp;
        total_gfa += gfa;
        max_height = max_height.max(bounds.max.z);

        // Allocate GFA across program mix.
        if sem.program_mix.is_empty() {
            *gfa_by_use.entry("mixed".into()).or_insert(0.0) += gfa;
        } else {
            let sum_share: f64 = sem.program_mix.iter().map(|p| p.share.max(0.0)).sum();
            let norm = if sum_share > 1e-6 { sum_share } else { 1.0 };
            for p in &sem.program_mix {
                *gfa_by_use.entry(p.use_kind.as_str().into()).or_insert(0.0) +=
                    gfa * (p.share.max(0.0) / norm);
            }
        }

        // Facade control coverage on vertical faces.
        let mut f_total = 0usize;
        let mut f_ctrl = 0usize;
        for f in brep.faces.values() {
            if matches!(
                f.role,
                Some(FaceRole::Facade { .. } | FaceRole::CourtWall { .. })
            ) {
                f_total += 1;
                if f.facade.is_some() {
                    f_ctrl += 1;
                }
            }
        }
        total_facade_faces += f_total;
        total_controlled_facades += f_ctrl;

        // Height limit check.
        if let Some(h_lim) = world.site.controls.max_height {
            if bounds.max.z > h_lim + 0.05 {
                let excess = bounds.max.z - h_lim;
                let cut_floors = (excess / sem.floors.typical_floor_height).ceil() as i32;
                diags.push(Diagnostic {
                    severity: DiagnosticSeverity::Error,
                    code: "HEIGHT_LIMIT_EXCEEDED".into(),
                    message: format!(
                        "Mass `{}` top elevation {:.2}m exceeds height limit {:.2}m",
                        node.uid, bounds.max.z, h_lim
                    ),
                    entities: vec![node.uid.clone()],
                    measured: Some(round2(bounds.max.z)),
                    limit: Some(round2(h_lim)),
                    suggested_op: Some(json!({
                        "op": "AdjustFloors",
                        "target": node.uid,
                        "delta_floors": -cut_floors
                    })),
                });
            }
        }

        // Site boundary check.
        if world.site.outer_ring.len() >= 3 {
            let fp_ring = world.mass_world_footprint_ring(nid);
            let outside_count = fp_ring
                .iter()
                .filter(|&&p| !point_in_ring(p, &world.site.outer_ring))
                .count();
            if outside_count > 0 {
                diags.push(Diagnostic {
                    severity: DiagnosticSeverity::Error,
                    code: "OUTSIDE_SITE_BOUNDARY".into(),
                    message: format!(
                        "Mass `{}` has {} footprint vertices outside parcel `{}`",
                        node.uid, outside_count, world.site.parcel_id
                    ),
                    entities: vec![node.uid.clone()],
                    measured: Some(outside_count as f64),
                    limit: Some(0.0),
                    suggested_op: None,
                });
            }
        }

        masses_out.push(MassMetrics {
            uid: node.uid.clone(),
            part: sem.part,
            footprint_area_m2: round2(floor_areas.first().copied().unwrap_or(0.0)),
            gfa_m2: round2(gfa),
            base_z: round2(bounds.min.z),
            top_z: round2(bounds.max.z),
            height_m: round2(bounds.max.z - bounds.min.z),
            floor_count: floor_areas.len(),
            locked: node.locked,
            controlled_facade_faces: f_ctrl,
            total_facade_faces: f_total,
        });
    }

    // Frontage ratio & setback violations + clearance violations from SpatialRelation graph.
    let mut street_edge_len = 0.0;
    let mut water_edge_len = 0.0;
    for se in &world.site.edges {
        let len = world.site.edge_length(se.index);
        match se.kind {
            SiteEdgeKind::Street | SiteEdgeKind::Transit => street_edge_len += len,
            SiteEdgeKind::Water | SiteEdgeKind::Park => water_edge_len += len,
            _ => {}
        }
    }
    let mut street_frontage_acc = 0.0;
    let mut water_frontage_acc = 0.0;

    for rel in world.relations.values() {
        match &rel.kind {
            RelationKind::FacesSiteEdge {
                mass_uid,
                edge_idx,
                edge_uid,
                edge_kind,
                frontage_length,
                min_setback,
                ..
            } => {
                match edge_kind {
                    SiteEdgeKind::Street | SiteEdgeKind::Transit => {
                        street_frontage_acc += *frontage_length;
                    }
                    SiteEdgeKind::Water | SiteEdgeKind::Park => {
                        water_frontage_acc += *frontage_length;
                    }
                    _ => {}
                }
                let req_sb = world
                    .site
                    .edges
                    .iter()
                    .find(|e| e.index == *edge_idx)
                    .map(|e| e.default_setback)
                    .unwrap_or(world.site.controls.default_setback);
                if *min_setback < req_sb - 0.15 {
                    let deficit = round2(req_sb - *min_setback);
                    diags.push(Diagnostic {
                        severity: DiagnosticSeverity::Warning,
                        code: "SETBACK_VIOLATION".into(),
                        message: format!(
                            "Mass `{}` setback from `{}` is {:.2}m (< required {:.2}m)",
                            mass_uid, edge_uid, min_setback, req_sb
                        ),
                        entities: vec![mass_uid.clone(), edge_uid.clone()],
                        measured: Some(round2(*min_setback)),
                        limit: Some(round2(req_sb)),
                        suggested_op: Some(json!({
                            "op": "PushPull",
                            "target_face": format!("{}/facade:facing(edge:{})", mass_uid, edge_uid),
                            "distance": -deficit,
                            "mode": "move_face"
                        })),
                    });
                }
            }
            RelationKind::Clearance {
                a_uid,
                b_uid,
                min_horizontal_dist,
                ..
            } => {
                if let Some(min_sp) = world.site.controls.min_building_spacing {
                    if *min_horizontal_dist < min_sp - 0.15 {
                        let deficit = round2(min_sp - *min_horizontal_dist);
                        diags.push(Diagnostic {
                            severity: DiagnosticSeverity::Warning,
                            code: "CLEARANCE_BELOW_MIN".into(),
                            message: format!(
                                "Horizontal clearance between `{}` and `{}` is {:.2}m (< min {:.2}m)",
                                a_uid, b_uid, min_horizontal_dist, min_sp
                            ),
                            entities: vec![a_uid.clone(), b_uid.clone()],
                            measured: Some(round2(*min_horizontal_dist)),
                            limit: Some(round2(min_sp)),
                            suggested_op: Some(json!({
                                "op": "PushPull",
                                "target_face": format!("{}/facade:facing({})", b_uid, a_uid),
                                "distance": -deficit,
                                "mode": "move_face"
                            })),
                        });
                    }
                }
            }
            _ => {}
        }
    }

    let far = total_gfa / site_area;
    let coverage = (total_footprint / site_area).clamp(0.0, 1.0);
    let void_area: f64 = world.voids.values().map(|v| v.metrics.area_m2).sum();
    let open_space_ratio =
        ((site_area - total_footprint).max(void_area) / site_area).clamp(0.0, 1.0);

    if let Some(max_far) = world.site.controls.max_far {
        if far > max_far + 0.02 {
            diags.push(Diagnostic {
                severity: DiagnosticSeverity::Error,
                code: "FAR_EXCEEDS_MAX".into(),
                message: format!("FAR {:.2} exceeds max FAR {:.2}", far, max_far),
                entities: vec![world.site.parcel_id.clone()],
                measured: Some(round2(far)),
                limit: Some(round2(max_far)),
                suggested_op: None,
            });
        }
    }
    if let Some(target_far) = world.site.controls.target_far {
        if far < target_far * 0.90 {
            diags.push(Diagnostic {
                severity: DiagnosticSeverity::Info,
                code: "FAR_BELOW_TARGET".into(),
                message: format!("FAR {:.2} is below target FAR {:.2}", far, target_far),
                entities: vec![world.site.parcel_id.clone()],
                measured: Some(round2(far)),
                limit: Some(round2(target_far)),
                suggested_op: None,
            });
        }
    }
    if let Some(max_cov) = world.site.controls.max_coverage {
        if coverage > max_cov + 0.01 {
            diags.push(Diagnostic {
                severity: DiagnosticSeverity::Error,
                code: "COVERAGE_EXCEEDS_MAX".into(),
                message: format!(
                    "Building coverage {:.2}% exceeds max {:.2}%",
                    coverage * 100.0,
                    max_cov * 100.0
                ),
                entities: vec![world.site.parcel_id.clone()],
                measured: Some(round3(coverage)),
                limit: Some(round3(max_cov)),
                suggested_op: None,
            });
        }
    }

    let gfa_by_use_rounded = gfa_by_use
        .into_iter()
        .map(|(k, v)| (k, round2(v)))
        .collect();

    let metrics = UrbanMetrics {
        site_area_m2: round2(site_area),
        total_footprint_m2: round2(total_footprint),
        total_gfa_m2: round2(total_gfa),
        far: round2(far),
        coverage: round3(coverage),
        max_height_m: round2(max_height),
        open_space_ratio: round3(open_space_ratio),
        street_frontage_ratio: round3(if street_edge_len > 1.0 {
            (street_frontage_acc / street_edge_len).clamp(0.0, 1.0)
        } else {
            0.0
        }),
        waterfront_frontage_ratio: round3(if water_edge_len > 1.0 {
            (water_frontage_acc / water_edge_len).clamp(0.0, 1.0)
        } else {
            0.0
        }),
        facade_control_ratio: round3(if total_facade_faces > 0 {
            total_controlled_facades as f64 / total_facade_faces as f64
        } else {
            0.0
        }),
        gfa_by_use: gfa_by_use_rounded,
        masses: masses_out,
    };

    (metrics, diags)
}
