use std::sync::Arc;

use earcutr::earcut;
use glam::{DVec2, DVec3};
use kora_brep::{FacadeControl, FacadeInterface, FacadeRhythm, FaceRole, PushPullMode};
use kora_math::{GeoFrame, SemanticOrigin};
use kora_ops::{
    export_geojson, export_gltf_embedded, export_kora_json, export_obj_ngon, import_kora_json,
    FootprintSpec, KoraEngine, MutationResult, MutationStatus, SpatialOp, SpatialQuery, TierAOp,
    TierBOp,
};
use kora_render_svg::{render_svg, RenderOptions, RenderView};
use kora_semantics::{
    evaluate_world, extract_uds_prototype_spec_v2, BuildingUse, MassPart, PlazaRole, ProgramShare,
    RoadClass, SiteEdge, SiteEdgeKind, VoidKind, ZoningControls,
};
use serde::{Deserialize, Serialize};
use serde_json::json;
use slotmap::Key;
use wasm_bindgen::prelude::*;

/// Convert Kora kernel Z-up `(x, y, z)` meters to Three.js / glTF / OBJ Y-up `(x, z, -y)` meters.
#[inline]
fn to_yup_f32(p: DVec3) -> [f32; 3] {
    [p.x as f32, p.z as f32, (-p.y) as f32]
}

/// Convert Three.js Y-up `(x, y, z)` meters back to Kora kernel Z-up `(x, -z, y)` meters.
#[inline]
fn from_yup_f64(p: [f64; 3]) -> DVec3 {
    DVec3::new(p[0], -p[2], p[1])
}

#[derive(Serialize)]
struct ViewportSiteEdge {
    index: u32,
    uid: String,
    kind: SiteEdgeKind,
    p0: [f32; 3],
    p1: [f32; 3],
    default_setback: f64,
    length_m: f64,
}

#[derive(Serialize)]
struct ViewportFace {
    face_key: String,
    local_name: Option<String>,
    role: Option<FaceRole>,
    facade_control: Option<FacadeControl>,
    normal: [f32; 3],
    centroid: [f32; 3],
    area_m2: f64,
    /// Triangulated fill for WebGL shading (flat xyz triples in Three.js Y-up).
    positions: Vec<f32>,
    indices: Vec<u32>,
    /// ONLY true PlanarBRep outer + hole boundary edge segments (ZERO triangle diagonals!).
    outline_segments: Vec<f32>,
}

#[derive(Serialize)]
struct ViewportEdge {
    edge_key: String,
    p0: [f32; 3],
    p1: [f32; 3],
    healable: bool,
}

#[derive(Serialize)]
struct ViewportMass {
    uid: String,
    name: String,
    part: MassPart,
    locked: bool,
    floor_count: usize,
    gfa_m2: f64,
    height_m: f64,
    base_z: f64,
    top_z: f64,
    bbox_min_yup: [f32; 3],
    bbox_max_yup: [f32; 3],
    /// Exact kernel-space center XY & base Z (meters) for fixed numeric editing.
    center_kora: [f64; 3],
    /// Exact kernel-space AABB dimensions [size_x, size_y, size_z] (meters).
    size_kora: [f64; 3],
    /// Dominant OBB orientation angle in degrees (for Local Axes Gizmo).
    orientation_deg: f64,
    faces: Vec<ViewportFace>,
    edges: Vec<ViewportEdge>,
    vertices: Vec<[f32; 3]>,
}

#[derive(Serialize)]
struct ViewportVoid {
    uid: String,
    name: String,
    kind: VoidKind,
    area_m2: f64,
    enclosure_ratio: f64,
    elevation_y: f32,
    ring_yup: Vec<[f32; 3]>,
}

#[derive(Serialize)]
struct ViewportScene {
    branch: String,
    revision: u64,
    parcel_id: String,
    site_ring_yup: Vec<[f32; 3]>,
    setback_ring_yup: Vec<[f32; 3]>,
    site_edges: Vec<ViewportSiteEdge>,
    masses: Vec<ViewportMass>,
    voids: Vec<ViewportVoid>,
}

#[derive(Deserialize)]
struct UdsParcelInput {
    id: String,
    ring: Vec<[f64; 2]>,
    #[serde(default)]
    holes: Vec<Vec<[f64; 2]>>,
    #[serde(default)]
    edges: Vec<UdsParcelEdgeInput>,
}

#[derive(Deserialize)]
#[serde(rename_all = "camelCase")]
struct UdsParcelEdgeInput {
    index: u32,
    kind: String,
    #[serde(default)]
    road_width: Option<f64>,
    #[serde(default)]
    road_class: Option<String>,
}

#[derive(Deserialize)]
#[serde(rename_all = "camelCase")]
struct UdsControlsInput {
    #[serde(default)]
    far: Option<f64>,
    #[serde(default)]
    coverage: Option<f64>,
    #[serde(default)]
    max_height: Option<f64>,
    #[serde(default)]
    setback: Option<f64>,
    #[serde(default)]
    floor_height: Option<f64>,
}

#[wasm_bindgen]
pub struct KoraWasmSession {
    engine: KoraEngine,
}

impl Default for KoraWasmSession {
    fn default() -> Self {
        Self::new()
    }
}

#[wasm_bindgen]
impl KoraWasmSession {
    #[wasm_bindgen(constructor)]
    pub fn new() -> Self {
        Self {
            engine: KoraEngine::new(),
        }
    }

    /// Load the full Qingsheng Waterfront Courtyard + Lingnan Stilt + Facade Character demo offline.
    pub fn load_qingsheng_demo(&mut self) -> Result<String, JsValue> {
        self.engine = KoraEngine::new();
        let ops = build_qingsheng_demo_ops();
        let res = self.engine.apply_ops(
            ops,
            false,
            Some("Load Qingsheng waterfront prototype".into()),
        );
        if let Some(err) = &res.error {
            return Err(JsValue::from_str(err));
        }
        serde_json::to_string(&res).map_err(|e| JsValue::from_str(&e.to_string()))
    }

    /// Initialize Kora's SiteContext directly from a UDS Parcel + Parameters object.
    pub fn init_from_uds_parcel(
        &mut self,
        parcel_json: &str,
        controls_json: &str,
    ) -> Result<String, JsValue> {
        let parcel: UdsParcelInput = serde_json::from_str(parcel_json)
            .map_err(|e| JsValue::from_str(&format!("invalid UDS parcel JSON: {e}")))?;
        let ctrl: UdsControlsInput = serde_json::from_str(controls_json)
            .map_err(|e| JsValue::from_str(&format!("invalid UDS controls JSON: {e}")))?;

        let default_sb = ctrl.setback.unwrap_or(6.0).max(0.0);
        let edges: Vec<SiteEdge> = if parcel.edges.is_empty() {
            (0..parcel.ring.len())
                .map(|i| SiteEdge {
                    index: i as u32,
                    uid: if i == 0 {
                        "E0_street".into()
                    } else {
                        format!("E{i}_side")
                    },
                    kind: if i == 0 {
                        SiteEdgeKind::Street
                    } else {
                        SiteEdgeKind::Side
                    },
                    road_width: if i == 0 { Some(24.0) } else { None },
                    road_class: if i == 0 {
                        Some(RoadClass::Secondary)
                    } else {
                        None
                    },
                    default_setback: default_sb,
                })
                .collect()
        } else {
            parcel
                .edges
                .into_iter()
                .map(|e| {
                    let kind = match e.kind.as_str() {
                        "street" => SiteEdgeKind::Street,
                        "water" => SiteEdgeKind::Water,
                        "rear" => SiteEdgeKind::Rear,
                        _ => SiteEdgeKind::Side,
                    };
                    let sb = match kind {
                        SiteEdgeKind::Water => (default_sb * 1.4).max(8.0),
                        SiteEdgeKind::Street => default_sb.max(6.0),
                        _ => default_sb,
                    };
                    let rc = e.road_class.as_deref().and_then(|r| match r {
                        "arterial" => Some(RoadClass::Arterial),
                        "secondary" => Some(RoadClass::Secondary),
                        "local" => Some(RoadClass::Local),
                        "alley" => Some(RoadClass::Alley),
                        _ => None,
                    });
                    SiteEdge {
                        index: e.index,
                        uid: format!("E{}_{}", e.index, e.kind),
                        kind,
                        road_width: e.road_width,
                        road_class: rc,
                        default_setback: sb,
                    }
                })
                .collect()
        };

        let target_far = ctrl.far.unwrap_or(2.2);
        let op = SpatialOp::Compose(TierBOp::InitSite {
            parcel_id: parcel.id,
            outer_ring: parcel.ring,
            holes: parcel.holes,
            edges,
            controls: ZoningControls {
                target_far: Some(target_far),
                max_far: Some((target_far * 1.15).max(target_far + 0.3)),
                max_coverage: Some(ctrl.coverage.unwrap_or(0.45)),
                max_height: Some(ctrl.max_height.unwrap_or(60.0)),
                default_setback: default_sb,
                default_floor_height: ctrl.floor_height.unwrap_or(3.6),
                min_building_spacing: Some(12.0),
            },
            frame: GeoFrame::default(),
        });

        self.engine = KoraEngine::new();
        let res = self.engine.apply_ops(vec![op], false, None);
        serde_json::to_string(&res).map_err(|e| JsValue::from_str(&e.to_string()))
    }

    /// Execute any batch of Tier-A or Tier-B `SpatialOp`s atomically.
    pub fn apply_ops(&mut self, ops_json: &str, dry_run: bool) -> Result<String, JsValue> {
        let ops: Vec<SpatialOp> = serde_json::from_str(ops_json)
            .map_err(|e| JsValue::from_str(&format!("invalid SpatialOp array: {e}")))?;
        let res = self.engine.apply_ops(ops, dry_run, None);
        serde_json::to_string(&res).map_err(|e| JsValue::from_str(&e.to_string()))
    }

    /// Direct interactive SketchUp Push/Pull on a clicked Three.js face using its exact `face_key`.
    /// Automatically uses `ExtrudeNew` when the face borders a coplanar neighbor (e.g. after Line split or Offset/Imprint).
    pub fn push_pull_face(
        &mut self,
        mass_uid: &str,
        face_key: &str,
        distance: f64,
        extrude_new: bool,
    ) -> Result<String, JsValue> {
        let res = self.mutate_face_by_key(mass_uid, face_key, |brep, fid, txn, tol| {
            let mode = if extrude_new || brep.has_coplanar_neighbor(fid, tol) {
                PushPullMode::ExtrudeNew
            } else {
                PushPullMode::MoveFace
            };
            brep.push_pull_face(fid, distance, mode, txn, tol)
                .map_err(|e| e.to_string())?;
            brep.stitch_t_junctions(tol);
            Ok(format!(
                "PushPull `{mass_uid}` face by {distance:+.2}m ({mode:?})"
            ))
        });
        serde_json::to_string(&res).map_err(|e| JsValue::from_str(&e.to_string()))
    }

    /// SketchUp Line Tool: draw a line across a face (endpoints in Three.js Y-up) to split it cleanly.
    pub fn sketch_edge_on_face(
        &mut self,
        mass_uid: &str,
        face_key: &str,
        p0_yup_json: &str,
        p1_yup_json: &str,
    ) -> Result<String, JsValue> {
        let p0_arr: [f64; 3] = serde_json::from_str(p0_yup_json)
            .map_err(|e| JsValue::from_str(&format!("invalid p0: {e}")))?;
        let p1_arr: [f64; 3] = serde_json::from_str(p1_yup_json)
            .map_err(|e| JsValue::from_str(&format!("invalid p1: {e}")))?;
        let p0 = from_yup_f64(p0_arr);
        let p1 = from_yup_f64(p1_arr);

        let res = self.mutate_face_by_key(mass_uid, face_key, |brep, fid, txn, tol| {
            let faces = brep
                .sketch_edge_on_face(fid, p0, p1, txn, tol)
                .map_err(|e| e.to_string())?;
            brep.stitch_t_junctions(tol);
            Ok(format!(
                "SketchEdge on `{mass_uid}` produced {} face(s)",
                faces.len()
            ))
        });
        serde_json::to_string(&res).map_err(|e| JsValue::from_str(&e.to_string()))
    }

    /// SketchUp Rectangle Tool on an existing roof/facade: imprints a clean push-pullable sub-face.
    pub fn imprint_rect_on_face(
        &mut self,
        mass_uid: &str,
        face_key: &str,
        corners_yup_json: &str,
    ) -> Result<String, JsValue> {
        let corners_arr: Vec<[f64; 3]> = serde_json::from_str(corners_yup_json)
            .map_err(|e| JsValue::from_str(&format!("invalid corners: {e}")))?;
        let corners_3d: Vec<DVec3> = corners_arr.into_iter().map(from_yup_f64).collect();

        let res = self.mutate_face_by_key(mass_uid, face_key, |brep, fid, txn, tol| {
            brep.imprint_polygon_on_face(fid, &corners_3d, txn, tol)
                .map_err(|e| e.to_string())?;
            Ok(format!("Imprinted rectangle sub-face on `{mass_uid}`"))
        });
        serde_json::to_string(&res).map_err(|e| JsValue::from_str(&e.to_string()))
    }

    /// SketchUp Ground Rectangle / Closed Line Loop: create a brand-new semantic mass from Three.js Y-up polygon points.
    pub fn create_mass_from_ring_yup(
        &mut self,
        uid: &str,
        name: &str,
        part_str: &str,
        ring_yup_json: &str,
        floors: u32,
        floor_height: f64,
    ) -> Result<String, JsValue> {
        let pts_yup: Vec<[f64; 3]> = serde_json::from_str(ring_yup_json)
            .map_err(|e| JsValue::from_str(&format!("invalid ring_yup: {e}")))?;
        let outer_2d: Vec<[f64; 2]> = pts_yup
            .into_iter()
            .map(|p| {
                let k = from_yup_f64(p);
                [k.x, k.y]
            })
            .collect();
        let part: MassPart =
            serde_json::from_str(&format!("\"{part_str}\"")).unwrap_or(MassPart::Slab);

        let op = SpatialOp::Compose(TierBOp::PlaceMass {
            uid: uid.to_string(),
            name: Some(name.to_string()),
            part,
            footprint: FootprintSpec::AbsolutePolygon {
                outer: outer_2d,
                holes: Vec::new(),
            },
            base_z: 0.0,
            floors: floors.max(1),
            floor_height: Some(floor_height.max(2.6)),
            ground_floor_height: None,
            program: vec![ProgramShare {
                use_kind: BuildingUse::Research,
                share: 1.0,
            }],
            tags: vec!["sketched".into()],
        });
        let res = self.engine.apply_ops(vec![op], false, None);
        serde_json::to_string(&res).map_err(|e| JsValue::from_str(&e.to_string()))
    }

    /// SketchUp Eraser Tool: erase an edge to heal adjacent coplanar faces (or remove a dangling edge).
    pub fn erase_edge(&mut self, mass_uid: &str, edge_key: &str) -> Result<String, JsValue> {
        let txn_id = self.engine.next_txn_id;
        let branch_name = self.engine.active_branch.clone();
        let before_world = Arc::clone(&self.engine.branches[&branch_name].head);
        let (before_m, _) = evaluate_world(&before_world, &self.engine.tol);
        let mut working = (*before_world).clone();

        let err_res = |msg: String| MutationResult {
            status: MutationStatus::Rejected,
            txn_id,
            branch: branch_name.clone(),
            created: Vec::new(),
            modified: Vec::new(),
            deleted: Vec::new(),
            semantic_updates: Vec::new(),
            metrics_delta: None,
            diagnostics: Vec::new(),
            error: Some(msg),
        };

        let Some((nid, _)) = working.node_by_uid(mass_uid) else {
            return serde_json::to_string(&err_res(format!("mass `{mass_uid}` not found")))
                .map_err(|e| JsValue::from_str(&e.to_string()));
        };
        if working.nodes[nid].locked {
            return serde_json::to_string(&err_res(format!("entity `{mass_uid}` is locked")))
                .map_err(|e| JsValue::from_str(&e.to_string()));
        }

        let target_eid = working.brep_for_node(nid).and_then(|brep| {
            brep.edges
                .keys()
                .find(|eid| eid.data().as_ffi().to_string() == edge_key)
        });
        let Some(eid) = target_eid else {
            return serde_json::to_string(&err_res(format!("edge `{edge_key}` not found")))
                .map_err(|e| JsValue::from_str(&e.to_string()));
        };

        if let Some(brep) = working.brep_for_node_mut(nid) {
            if let Err(e) = brep.delete_edge_heal_coplanar(eid, txn_id, &self.engine.tol) {
                return serde_json::to_string(&err_res(e.to_string()))
                    .map_err(|e| JsValue::from_str(&e.to_string()));
            }
        }

        working.recompute_semantics_and_relations(&self.engine.tol);
        working.revision += 1;
        let (after_m, diagnostics) = evaluate_world(&working, &self.engine.tol);

        self.engine.next_txn_id += 1;
        let bstate = self.engine.branches.get_mut(&branch_name).unwrap();
        bstate.undo_stack.push(before_world);
        bstate.redo_stack.clear();
        bstate.head = Arc::new(working);

        let res = MutationResult {
            status: MutationStatus::Ok,
            txn_id,
            branch: branch_name,
            created: Vec::new(),
            modified: vec![mass_uid.to_string()],
            deleted: Vec::new(),
            semantic_updates: vec![format!(
                "Erased edge & healed coplanar faces on `{mass_uid}`"
            )],
            metrics_delta: Some(kora_ops::MetricsDelta {
                far: kora_ops::engine::ScalarDelta {
                    before: before_m.far,
                    after: after_m.far,
                    target: self.engine.world().site.controls.target_far,
                    limit: self.engine.world().site.controls.max_far,
                },
                coverage: kora_ops::engine::ScalarDelta {
                    before: before_m.coverage,
                    after: after_m.coverage,
                    target: None,
                    limit: self.engine.world().site.controls.max_coverage,
                },
                total_gfa_m2: kora_ops::engine::ScalarDelta {
                    before: before_m.total_gfa_m2,
                    after: after_m.total_gfa_m2,
                    target: None,
                    limit: None,
                },
                max_height_m: kora_ops::engine::ScalarDelta {
                    before: before_m.max_height_m,
                    after: after_m.max_height_m,
                    target: None,
                    limit: self.engine.world().site.controls.max_height,
                },
                street_frontage_ratio: kora_ops::engine::ScalarDelta {
                    before: before_m.street_frontage_ratio,
                    after: after_m.street_frontage_ratio,
                    target: None,
                    limit: None,
                },
            }),
            diagnostics,
            error: None,
        };
        serde_json::to_string(&res).map_err(|e| JsValue::from_str(&e.to_string()))
    }

    /// SketchUp Move Tool: translate a mass by a Three.js Y-up delta `(dx, dy, dz)`.
    pub fn translate_mass(
        &mut self,
        mass_uid: &str,
        dx_yup: f64,
        dy_yup: f64,
        dz_yup: f64,
    ) -> Result<String, JsValue> {
        let delta_k = from_yup_f64([dx_yup, dy_yup, dz_yup]);
        let op = SpatialOp::Sketch(TierAOp::Transform {
            target: mass_uid.to_string(),
            translate: [delta_k.x, delta_k.y, delta_k.z],
            rotate_z_deg: 0.0,
        });
        let res = self.engine.apply_ops(vec![op], false, None);
        serde_json::to_string(&res).map_err(|e| JsValue::from_str(&e.to_string()))
    }

    /// Coordinate-axis Push/Pull: push a selected face along an explicit Three.js Y-up direction vector
    /// (supports World Red/Green/Blue axes or Local rotated axes).
    pub fn push_face_along_axis(
        &mut self,
        mass_uid: &str,
        face_key: &str,
        dir_yup_json: &str,
        distance: f64,
        extrude_new: bool,
    ) -> Result<String, JsValue> {
        let dir_arr: [f64; 3] = serde_json::from_str(dir_yup_json)
            .map_err(|e| JsValue::from_str(&format!("invalid dir_yup: {e}")))?;
        let dir_k = from_yup_f64(dir_arr);
        let res = self.mutate_face_by_key(mass_uid, face_key, |brep, fid, txn, tol| {
            let mode = if extrude_new || brep.has_coplanar_neighbor(fid, tol) {
                PushPullMode::ExtrudeNew
            } else {
                PushPullMode::MoveFace
            };
            brep.push_pull_face_along(fid, dir_k, distance, mode, txn, tol)
                .map_err(|e| e.to_string())?;
            brep.stitch_t_junctions(tol);
            Ok(format!(
                "Axis PushPull `{mass_uid}` by {distance:+.2}m along ({:.2},{:.2},{:.2})",
                dir_k.x, dir_k.y, dir_k.z
            ))
        });
        serde_json::to_string(&res).map_err(|e| JsValue::from_str(&e.to_string()))
    }

    /// SketchUp Rotate Tool (Q): rotate a mass around a 3D pivot (in Three.js Y-up, or mass center if empty).
    pub fn rotate_mass_around(
        &mut self,
        mass_uid: &str,
        pivot_yup_json: &str,
        angle_deg: f64,
    ) -> Result<String, JsValue> {
        let pivot_opt: Option<[f64; 3]> =
            if pivot_yup_json.trim().is_empty() || pivot_yup_json.trim() == "null" {
                None
            } else {
                Some(
                    serde_json::from_str(pivot_yup_json)
                        .map_err(|e| JsValue::from_str(&format!("invalid pivot_yup: {e}")))?,
                )
            };
        let res = self.mutate_mass_brep(mass_uid, |brep, bounds, _tol| {
            let pivot_k = pivot_opt
                .map(from_yup_f64)
                .unwrap_or_else(|| DVec3::new(bounds.center().x, bounds.center().y, bounds.min.z));
            brep.rotate_z_around(pivot_k, angle_deg.to_radians());
            Ok(format!("Rotated `{mass_uid}` by {angle_deg:+.1}°"))
        });
        serde_json::to_string(&res).map_err(|e| JsValue::from_str(&e.to_string()))
    }

    /// SketchUp Scale Tool (S): non-uniform or uniform 3D scaling around a pivot (in Three.js Y-up).
    /// Parameters `sx_yup`, `sy_yup_height`, `sz_yup_plan` correspond to Three.js X, Y(height), Z(plan-Y).
    pub fn scale_mass_around(
        &mut self,
        mass_uid: &str,
        pivot_yup_json: &str,
        sx_yup: f64,
        sy_yup_height: f64,
        sz_yup_plan: f64,
    ) -> Result<String, JsValue> {
        let pivot_opt: Option<[f64; 3]> =
            if pivot_yup_json.trim().is_empty() || pivot_yup_json.trim() == "null" {
                None
            } else {
                Some(
                    serde_json::from_str(pivot_yup_json)
                        .map_err(|e| JsValue::from_str(&format!("invalid pivot_yup: {e}")))?,
                )
            };
        // Map Three.js (sx, sy=height, sz=planY) -> Kernel Z-up (sx, sy=planY, sz=height)
        let scale_k = DVec3::new(sx_yup, sz_yup_plan, sy_yup_height);
        let res = self.mutate_mass_brep(mass_uid, |brep, bounds, _tol| {
            let pivot_k = pivot_opt
                .map(from_yup_f64)
                .unwrap_or_else(|| DVec3::new(bounds.center().x, bounds.center().y, bounds.min.z));
            brep.scale_around(pivot_k, scale_k);
            Ok(format!(
                "Scaled `{mass_uid}` by ({:.2}x, {:.2}x, {:.2}x)",
                scale_k.x, scale_k.y, scale_k.z
            ))
        });
        serde_json::to_string(&res).map_err(|e| JsValue::from_str(&e.to_string()))
    }

    /// Fixed Numeric BoxEdit: directly set exact kernel-space center X/Y, base Z, and/or exact W/D/H dimensions (meters).
    #[allow(clippy::too_many_arguments)]
    pub fn set_mass_box_numeric(
        &mut self,
        mass_uid: &str,
        target_cx: f64,
        target_cy: f64,
        target_base_z: f64,
        target_sx: f64,
        target_sy: f64,
        target_sz: f64,
    ) -> Result<String, JsValue> {
        let res = self.mutate_mass_brep(mass_uid, |brep, bounds, _tol| {
            let cur_size = bounds.size();
            let cur_pivot = DVec3::new(bounds.center().x, bounds.center().y, bounds.min.z);
            let scale = DVec3::new(
                if cur_size.x > 0.1 && target_sx > 0.2 { target_sx / cur_size.x } else { 1.0 },
                if cur_size.y > 0.1 && target_sy > 0.2 { target_sy / cur_size.y } else { 1.0 },
                if cur_size.z > 0.1 && target_sz > 0.2 { target_sz / cur_size.z } else { 1.0 },
            );
            if (scale - DVec3::ONE).length() > 1e-4 {
                brep.scale_around(cur_pivot, scale);
            }
            let delta = DVec3::new(
                target_cx - cur_pivot.x,
                target_cy - cur_pivot.y,
                target_base_z - cur_pivot.z,
            );
            if delta.length() > 1e-4 {
                brep.transform(glam::DMat4::from_translation(delta));
            }
            Ok(format!(
                "Set `{mass_uid}` numeric box: pos=({target_cx:.1},{target_cy:.1},{target_base_z:.1}), size=({target_sx:.1}x{target_sy:.1}x{target_sz:.1}m)"
            ))
        });
        serde_json::to_string(&res).map_err(|e| JsValue::from_str(&e.to_string()))
    }

    /// Direct SketchUp Offset on a clicked face (creates inner face + outer ring ready for Push/Pull).
    pub fn offset_face(
        &mut self,
        mass_uid: &str,
        face_key: &str,
        inset_dist: f64,
    ) -> Result<String, JsValue> {
        let res = self.mutate_face_by_key(mass_uid, face_key, |brep, fid, txn, tol| {
            brep.offset_face_loop(fid, inset_dist, txn, tol)
                .map_err(|e| e.to_string())?;
            Ok(format!(
                "Offset `{mass_uid}` face inward by {inset_dist:.2}m"
            ))
        });
        serde_json::to_string(&res).map_err(|e| JsValue::from_str(&e.to_string()))
    }

    /// Pin/override urban `FacadeControl` directly onto a clicked face in Three.js.
    pub fn annotate_face(
        &mut self,
        mass_uid: &str,
        face_key: &str,
        control_json: &str,
    ) -> Result<String, JsValue> {
        let control: FacadeControl = serde_json::from_str(control_json)
            .map_err(|e| JsValue::from_str(&format!("invalid FacadeControl: {e}")))?;
        let res = self.mutate_face_by_key(mass_uid, face_key, |brep, fid, _txn, _tol| {
            let f = brep
                .faces
                .get_mut(fid)
                .ok_or_else(|| "face not found".to_string())?;
            f.facade = Some(control.clone());
            Ok(format!(
                "Pinned FacadeControl ({:?}) on `{mass_uid}`",
                control.interface_type
            ))
        });
        serde_json::to_string(&res).map_err(|e| JsValue::from_str(&e.to_string()))
    }

    /// Extract clean per-face Three.js geometry (triangulated fill + ZERO-diagonal B-Rep boundary lines!).
    pub fn get_viewport_scene(&self) -> Result<String, JsValue> {
        let w = self.engine.world();
        let (metrics, _) = evaluate_world(w, &self.engine.tol);

        let site_ring_yup: Vec<[f32; 3]> = w
            .site
            .outer_ring
            .iter()
            .map(|p| to_yup_f32(DVec3::new(p.x, p.y, 0.0)))
            .collect();
        let setback_ring_yup: Vec<[f32; 3]> = w
            .site
            .setback_envelope()
            .unwrap_or_default()
            .iter()
            .map(|p| to_yup_f32(DVec3::new(p.x, p.y, 0.02)))
            .collect();

        let site_edges: Vec<ViewportSiteEdge> = w
            .site
            .edges
            .iter()
            .filter_map(|e| {
                let (a, b) = w.site.edge_segment(e.index)?;
                Some(ViewportSiteEdge {
                    index: e.index,
                    uid: e.uid.clone(),
                    kind: e.kind,
                    p0: to_yup_f32(DVec3::new(a.x, a.y, 0.03)),
                    p1: to_yup_f32(DVec3::new(b.x, b.y, 0.03)),
                    default_setback: e.default_setback,
                    length_m: a.distance(b),
                })
            })
            .collect();

        let mut masses = Vec::new();
        for (nid, node, _, sem) in w.mass_nodes() {
            let Some(brep) = w.brep_for_node(nid) else {
                continue;
            };
            let mm = metrics.masses.iter().find(|m| m.uid == node.uid);
            let bounds = w.mass_world_bounds(nid);

            let mut vfaces = Vec::with_capacity(brep.faces.len());
            for (fid, face) in &brep.faces {
                let outer_local = brep.face_outer_points(fid);
                if outer_local.len() < 3 {
                    continue;
                }
                let holes_local = brep.face_hole_points(fid);

                // Triangulate this single face for crisp WebGL shading
                let mut pts_world: Vec<DVec3> = Vec::new();
                let mut coords_2d: Vec<f64> = Vec::new();
                let mut hole_indices: Vec<usize> = Vec::new();

                for &p in &outer_local {
                    let uv = face.plane.to_2d(p);
                    pts_world.push(node.transform.transform_point3(p));
                    coords_2d.push(uv.x);
                    coords_2d.push(uv.y);
                }
                for hole in &holes_local {
                    if hole.len() < 3 {
                        continue;
                    }
                    hole_indices.push(pts_world.len());
                    for &p in hole {
                        let uv = face.plane.to_2d(p);
                        pts_world.push(node.transform.transform_point3(p));
                        coords_2d.push(uv.x);
                        coords_2d.push(uv.y);
                    }
                }
                let Ok(tris) = earcut(&coords_2d, &hole_indices, 2) else {
                    continue;
                };
                let n_w = node
                    .transform
                    .transform_vector3(face.plane.normal)
                    .normalize_or_zero();

                let mut positions: Vec<f32> = Vec::with_capacity(pts_world.len() * 3);
                for &p in &pts_world {
                    positions.extend_from_slice(&to_yup_f32(p));
                }
                let mut indices: Vec<u32> = Vec::with_capacity(tris.len());
                for tri in tris.as_chunks::<3>().0 {
                    let (i0, i1, i2) = (tri[0], tri[1], tri[2]);
                    let cross =
                        (pts_world[i1] - pts_world[i0]).cross(pts_world[i2] - pts_world[i0]);
                    if cross.dot(n_w) >= 0.0 {
                        indices.push(i0 as u32);
                        indices.push(i1 as u32);
                        indices.push(i2 as u32);
                    } else {
                        indices.push(i0 as u32);
                        indices.push(i2 as u32);
                        indices.push(i1 as u32);
                    }
                }

                // Pure PlanarBRep boundary edge segments ONLY (outer + holes, ZERO diagonals!)
                let mut outline_segments: Vec<f32> = Vec::new();
                let push_ring_edges = |ring: &[DVec3], buf: &mut Vec<f32>| {
                    for i in 0..ring.len() {
                        let a = to_yup_f32(node.transform.transform_point3(ring[i]));
                        let b =
                            to_yup_f32(node.transform.transform_point3(ring[(i + 1) % ring.len()]));
                        buf.extend_from_slice(&a);
                        buf.extend_from_slice(&b);
                    }
                };
                push_ring_edges(&outer_local, &mut outline_segments);
                for hole in &holes_local {
                    push_ring_edges(hole, &mut outline_segments);
                }

                let centroid_w = node.transform.transform_point3(brep.face_centroid(fid));
                vfaces.push(ViewportFace {
                    face_key: fid.data().as_ffi().to_string(),
                    local_name: face.provenance.local_name.clone(),
                    role: face.role.clone(),
                    facade_control: face.facade.clone(),
                    normal: to_yup_f32(n_w),
                    centroid: to_yup_f32(centroid_w),
                    area_m2: (brep.face_area(fid) * 100.0).round() / 100.0,
                    positions,
                    indices,
                    outline_segments,
                });
            }

            let mut vedges = Vec::with_capacity(brep.edges.len());
            for (eid, edge) in &brep.edges {
                let Some(v0) = brep.verts.get(edge.v0) else {
                    continue;
                };
                let Some(v1) = brep.verts.get(edge.v1) else {
                    continue;
                };
                let healable = if edge.coedges.len() == 2 {
                    let fa = brep.coedges[edge.coedges[0]].face;
                    let fb = brep.coedges[edge.coedges[1]].face;
                    fa != fb
                        && brep.faces[fa]
                            .plane
                            .is_same_oriented_plane(brep.faces[fb].plane, &self.engine.tol)
                } else {
                    edge.coedges.is_empty()
                };
                vedges.push(ViewportEdge {
                    edge_key: eid.data().as_ffi().to_string(),
                    p0: to_yup_f32(node.transform.transform_point3(v0.pos)),
                    p1: to_yup_f32(node.transform.transform_point3(v1.pos)),
                    healable,
                });
            }

            let vertices: Vec<[f32; 3]> = brep
                .verts
                .values()
                .map(|v| to_yup_f32(node.transform.transform_point3(v.pos)))
                .collect();

            let b = bounds.unwrap_or(kora_math::Aabb3 {
                min: DVec3::ZERO,
                max: DVec3::ZERO,
            });
            let bbox_min_yup = [b.min.x as f32, b.min.z as f32, (-b.max.y) as f32];
            let bbox_max_yup = [b.max.x as f32, b.max.z as f32, (-b.min.y) as f32];
            let fp_ring = w.mass_world_footprint_ring(nid);
            let obb = kora_math::compute_obb_2d(&fp_ring);
            let r2 = |v: f64| (v * 100.0).round() / 100.0;

            masses.push(ViewportMass {
                uid: node.uid.clone(),
                name: node.name.clone(),
                part: sem.part,
                locked: node.locked,
                floor_count: mm.map(|m| m.floor_count).unwrap_or(1),
                gfa_m2: mm.map(|m| m.gfa_m2).unwrap_or(0.0),
                height_m: mm.map(|m| m.height_m).unwrap_or(0.0),
                base_z: b.min.z,
                top_z: b.max.z,
                bbox_min_yup,
                bbox_max_yup,
                center_kora: [r2(b.center().x), r2(b.center().y), r2(b.min.z)],
                size_kora: [r2(b.size().x), r2(b.size().y), r2(b.size().z)],
                orientation_deg: r2(obb.angle_deg),
                faces: vfaces,
                edges: vedges,
                vertices,
            });
        }

        let voids: Vec<ViewportVoid> = w
            .voids
            .values()
            .map(|v| {
                let z = v.elevation_range.0 + 0.04;
                ViewportVoid {
                    uid: v.uid.clone(),
                    name: v.name.clone(),
                    kind: v.kind.clone(),
                    area_m2: (v.metrics.area_m2 * 100.0).round() / 100.0,
                    enclosure_ratio: (v.metrics.enclosure_ratio * 1000.0).round() / 1000.0,
                    elevation_y: z as f32,
                    ring_yup: v
                        .footprint
                        .outer
                        .iter()
                        .map(|p| to_yup_f32(DVec3::new(p.x, p.y, z)))
                        .collect(),
                }
            })
            .collect();

        let scene = ViewportScene {
            branch: self.engine.active_branch.clone(),
            revision: w.revision,
            parcel_id: w.site.parcel_id.clone(),
            site_ring_yup,
            setback_ring_yup,
            site_edges,
            masses,
            voids,
        };
        serde_json::to_string(&scene).map_err(|e| JsValue::from_str(&e.to_string()))
    }

    pub fn inspect(&self, lod: u8, include_relations: bool) -> String {
        let val = self.engine.inspect(lod, None, include_relations);
        serde_json::to_string(&val).unwrap_or_else(|_| "{}".into())
    }

    pub fn evaluate(&self) -> String {
        let (metrics, diagnostics) = self.engine.evaluate();
        serde_json::to_string(&json!({
            "branch": self.engine.active_branch,
            "metrics": metrics,
            "diagnostics": diagnostics
        }))
        .unwrap_or_else(|_| "{}".into())
    }

    pub fn query(&self, query_json: &str) -> Result<String, JsValue> {
        let q: SpatialQuery = serde_json::from_str(query_json)
            .map_err(|e| JsValue::from_str(&format!("invalid query JSON: {e}")))?;
        let val = self
            .engine
            .query(q)
            .map_err(|e| JsValue::from_str(&e.to_string()))?;
        serde_json::to_string(&val).map_err(|e| JsValue::from_str(&e.to_string()))
    }

    pub fn undo(&mut self) -> Result<String, JsValue> {
        let sum = self
            .engine
            .undo()
            .map_err(|e| JsValue::from_str(&e.to_string()))?;
        serde_json::to_string(&sum).map_err(|e| JsValue::from_str(&e.to_string()))
    }

    pub fn redo(&mut self) -> Result<String, JsValue> {
        let sum = self
            .engine
            .redo()
            .map_err(|e| JsValue::from_str(&e.to_string()))?;
        serde_json::to_string(&sum).map_err(|e| JsValue::from_str(&e.to_string()))
    }

    pub fn fork_branch(&mut self, name: &str) -> Result<String, JsValue> {
        let sum = self
            .engine
            .fork_branch(name)
            .map_err(|e| JsValue::from_str(&e.to_string()))?;
        serde_json::to_string(&sum).map_err(|e| JsValue::from_str(&e.to_string()))
    }

    pub fn switch_branch(&mut self, name: &str) -> Result<String, JsValue> {
        let sum = self
            .engine
            .switch_branch(name)
            .map_err(|e| JsValue::from_str(&e.to_string()))?;
        serde_json::to_string(&sum).map_err(|e| JsValue::from_str(&e.to_string()))
    }

    pub fn list_branches(&self) -> String {
        serde_json::to_string(&self.engine.list_branches()).unwrap_or_else(|_| "[]".into())
    }

    pub fn diff_branches(&self, branch_a: &str, branch_b: &str) -> Result<String, JsValue> {
        let diff = self
            .engine
            .diff_branches(branch_a, branch_b)
            .map_err(|e| JsValue::from_str(&e.to_string()))?;
        serde_json::to_string(&diff).map_err(|e| JsValue::from_str(&e.to_string()))
    }

    pub fn export_kora_json(&self) -> Result<String, JsValue> {
        export_kora_json(&self.engine).map_err(|e| JsValue::from_str(&e.to_string()))
    }

    pub fn import_kora_json(&mut self, raw: &str) -> Result<String, JsValue> {
        self.engine = import_kora_json(raw).map_err(|e| JsValue::from_str(&e.to_string()))?;
        Ok(self.inspect(0, true))
    }

    pub fn export_obj_ngon(&self) -> String {
        export_obj_ngon(self.engine.world(), true)
    }

    pub fn export_gltf(&self) -> Result<String, JsValue> {
        export_gltf_embedded(self.engine.world()).map_err(|e| JsValue::from_str(&e.to_string()))
    }

    pub fn export_geojson(&self) -> String {
        serde_json::to_string_pretty(&export_geojson(self.engine.world()))
            .unwrap_or_else(|_| "{}".into())
    }

    /// Losslessly export UDS `PrototypeSpecV2` + `previewBlocks` normalized for UDS sidebar cards!
    pub fn export_uds_prototype_v2(
        &self,
        id: &str,
        name: &str,
        subtitle: &str,
    ) -> Result<String, JsValue> {
        let w = self.engine.world();
        let spec = extract_uds_prototype_spec_v2(w, id, name, subtitle, &self.engine.tol);
        let mut val = serde_json::to_value(&spec).map_err(|e| JsValue::from_str(&e.to_string()))?;

        // Attach normalized previewBlocks (unit square [0..1]x[0..1]) so UDS sidebar renders a crisp miniature!
        let bounds =
            kora_math::Aabb2::from_points(&w.site.outer_ring).unwrap_or(kora_math::Aabb2 {
                min: DVec2::ZERO,
                max: DVec2::new(100.0, 100.0),
            });
        let span = bounds.size().x.max(bounds.size().y).max(1.0);
        let (metrics, _) = evaluate_world(w, &self.engine.tol);

        let mut preview_blocks = Vec::new();
        for (nid, node, _, _) in w.mass_nodes() {
            let fp = w.mass_world_footprint_ring(nid);
            let holes = w.mass_world_hole_rings(nid);
            let mm = metrics.masses.iter().find(|m| m.uid == node.uid);
            let norm = |p: DVec2| -> [f64; 2] {
                [
                    (((p.x - bounds.min.x) / span) * 1000.0).round() / 1000.0,
                    (((p.y - bounds.min.y) / span) * 1000.0).round() / 1000.0,
                ]
            };
            preview_blocks.push(json!({
                "ring": fp.into_iter().map(norm).collect::<Vec<_>>(),
                "holes": holes.into_iter().map(|h| h.into_iter().map(norm).collect::<Vec<_>>()).collect::<Vec<_>>(),
                "floors": mm.map(|m| m.floor_count).unwrap_or(1),
                "base": mm.map(|m| m.base_z).unwrap_or(0.0),
            }));
        }
        val["previewBlocks"] = json!(preview_blocks);
        val["previewScale"] = json!({
            "span": (span * 10.0).round() / 10.0,
            "floorHeight": w.site.controls.default_floor_height
        });

        serde_json::to_string_pretty(&val).map_err(|e| JsValue::from_str(&e.to_string()))
    }

    pub fn render_svg(&self, view_kind: &str) -> String {
        let view = match view_kind {
            "plan" => RenderView::Plan,
            "elevation" => RenderView::Elevation { from_edge: None },
            _ => RenderView::Iso,
        };
        render_svg(self.engine.world(), &view, &RenderOptions::default())
    }
}

impl KoraWasmSession {
    fn mutate_mass_brep<F>(&mut self, mass_uid: &str, f: F) -> MutationResult
    where
        F: FnOnce(
            &mut kora_brep::PlanarBRep,
            kora_math::Aabb3,
            &kora_math::Tolerance,
        ) -> Result<String, String>,
    {
        let txn_id = self.engine.next_txn_id;
        let branch_name = self.engine.active_branch.clone();
        let before_world = Arc::clone(&self.engine.branches[&branch_name].head);
        let (before_m, _) = evaluate_world(&before_world, &self.engine.tol);
        let mut working = (*before_world).clone();

        let err_res = |msg: String| MutationResult {
            status: MutationStatus::Rejected,
            txn_id,
            branch: branch_name.clone(),
            created: Vec::new(),
            modified: Vec::new(),
            deleted: Vec::new(),
            semantic_updates: Vec::new(),
            metrics_delta: None,
            diagnostics: Vec::new(),
            error: Some(msg),
        };

        let Some((nid, _)) = working.node_by_uid(mass_uid) else {
            return err_res(format!("mass `{mass_uid}` not found"));
        };
        if working.nodes[nid].locked {
            return err_res(format!(
                "entity `{mass_uid}` is locked by user and cannot be modified"
            ));
        }
        let Some(bounds) = working.mass_world_bounds(nid) else {
            return err_res(format!("mass `{mass_uid}` has no bounds"));
        };

        let update_msg = match working.brep_for_node_mut(nid) {
            Some(brep) => match f(brep, bounds, &self.engine.tol) {
                Ok(msg) => msg,
                Err(e) => return err_res(e),
            },
            None => return err_res("mass has no brep".into()),
        };

        working.recompute_semantics_and_relations(&self.engine.tol);
        working.revision += 1;
        let (after_m, diagnostics) = evaluate_world(&working, &self.engine.tol);

        self.engine.next_txn_id += 1;
        let bstate = self.engine.branches.get_mut(&branch_name).unwrap();
        bstate.undo_stack.push(before_world);
        bstate.redo_stack.clear();
        bstate.head = Arc::new(working);

        MutationResult {
            status: MutationStatus::Ok,
            txn_id,
            branch: branch_name,
            created: Vec::new(),
            modified: vec![mass_uid.to_string()],
            deleted: Vec::new(),
            semantic_updates: vec![update_msg],
            metrics_delta: Some(kora_ops::MetricsDelta {
                far: kora_ops::engine::ScalarDelta {
                    before: before_m.far,
                    after: after_m.far,
                    target: self.engine.world().site.controls.target_far,
                    limit: self.engine.world().site.controls.max_far,
                },
                coverage: kora_ops::engine::ScalarDelta {
                    before: before_m.coverage,
                    after: after_m.coverage,
                    target: None,
                    limit: self.engine.world().site.controls.max_coverage,
                },
                total_gfa_m2: kora_ops::engine::ScalarDelta {
                    before: before_m.total_gfa_m2,
                    after: after_m.total_gfa_m2,
                    target: None,
                    limit: None,
                },
                max_height_m: kora_ops::engine::ScalarDelta {
                    before: before_m.max_height_m,
                    after: after_m.max_height_m,
                    target: None,
                    limit: self.engine.world().site.controls.max_height,
                },
                street_frontage_ratio: kora_ops::engine::ScalarDelta {
                    before: before_m.street_frontage_ratio,
                    after: after_m.street_frontage_ratio,
                    target: None,
                    limit: None,
                },
            }),
            diagnostics,
            error: None,
        }
    }

    fn mutate_face_by_key<F>(&mut self, mass_uid: &str, face_key: &str, f: F) -> MutationResult
    where
        F: FnOnce(
            &mut kora_brep::PlanarBRep,
            kora_brep::FaceId,
            u64,
            &kora_math::Tolerance,
        ) -> Result<String, String>,
    {
        let txn_id = self.engine.next_txn_id;
        let branch_name = self.engine.active_branch.clone();
        let before_world = Arc::clone(&self.engine.branches[&branch_name].head);
        let (before_m, _) = evaluate_world(&before_world, &self.engine.tol);
        let mut working = (*before_world).clone();

        let err_res = |msg: String| MutationResult {
            status: MutationStatus::Rejected,
            txn_id,
            branch: branch_name.clone(),
            created: Vec::new(),
            modified: Vec::new(),
            deleted: Vec::new(),
            semantic_updates: Vec::new(),
            metrics_delta: None,
            diagnostics: Vec::new(),
            error: Some(msg),
        };

        let Some((nid, _)) = working.node_by_uid(mass_uid) else {
            return err_res(format!("mass `{mass_uid}` not found"));
        };
        if working.nodes[nid].locked {
            return err_res(format!(
                "entity `{mass_uid}` is locked by user and cannot be modified"
            ));
        }

        let target_fid = working.brep_for_node(nid).and_then(|brep| {
            brep.faces
                .keys()
                .find(|fid| fid.data().as_ffi().to_string() == face_key)
        });
        let Some(fid) = target_fid else {
            return err_res(format!("face key `{face_key}` not found on `{mass_uid}`"));
        };

        let update_msg = match working.brep_for_node_mut(nid) {
            Some(brep) => match f(brep, fid, txn_id, &self.engine.tol) {
                Ok(msg) => msg,
                Err(e) => return err_res(e),
            },
            None => return err_res("mass has no brep".into()),
        };

        working.recompute_semantics_and_relations(&self.engine.tol);
        working.revision += 1;
        let (after_m, diagnostics) = evaluate_world(&working, &self.engine.tol);

        self.engine.next_txn_id += 1;
        let bstate = self.engine.branches.get_mut(&branch_name).unwrap();
        bstate.undo_stack.push(before_world);
        bstate.redo_stack.clear();
        bstate.head = Arc::new(working);

        MutationResult {
            status: MutationStatus::Ok,
            txn_id,
            branch: branch_name,
            created: Vec::new(),
            modified: vec![mass_uid.to_string()],
            deleted: Vec::new(),
            semantic_updates: vec![update_msg],
            metrics_delta: Some(kora_ops::MetricsDelta {
                far: kora_ops::engine::ScalarDelta {
                    before: before_m.far,
                    after: after_m.far,
                    target: self.engine.world().site.controls.target_far,
                    limit: self.engine.world().site.controls.max_far,
                },
                coverage: kora_ops::engine::ScalarDelta {
                    before: before_m.coverage,
                    after: after_m.coverage,
                    target: None,
                    limit: self.engine.world().site.controls.max_coverage,
                },
                total_gfa_m2: kora_ops::engine::ScalarDelta {
                    before: before_m.total_gfa_m2,
                    after: after_m.total_gfa_m2,
                    target: None,
                    limit: None,
                },
                max_height_m: kora_ops::engine::ScalarDelta {
                    before: before_m.max_height_m,
                    after: after_m.max_height_m,
                    target: None,
                    limit: self.engine.world().site.controls.max_height,
                },
                street_frontage_ratio: kora_ops::engine::ScalarDelta {
                    before: before_m.street_frontage_ratio,
                    after: after_m.street_frontage_ratio,
                    target: None,
                    limit: None,
                },
            }),
            diagnostics,
            error: None,
        }
    }
}

fn build_qingsheng_demo_ops() -> Vec<SpatialOp> {
    vec![
        SpatialOp::Compose(TierBOp::InitSite {
            parcel_id: "qingsheng_waterfront_w1".into(),
            outer_ring: vec![[0.0, 0.0], [112.0, 0.0], [112.0, 92.0], [0.0, 92.0]],
            holes: Vec::new(),
            edges: vec![
                SiteEdge {
                    index: 0,
                    uid: "E0_street".into(),
                    kind: SiteEdgeKind::Street,
                    road_width: Some(30.0),
                    road_class: Some(RoadClass::Arterial),
                    default_setback: 8.0,
                },
                SiteEdge {
                    index: 1,
                    uid: "E1_water".into(),
                    kind: SiteEdgeKind::Water,
                    road_width: None,
                    road_class: None,
                    default_setback: 12.0,
                },
                SiteEdge {
                    index: 2,
                    uid: "E2_side".into(),
                    kind: SiteEdgeKind::Side,
                    road_width: Some(12.0),
                    road_class: Some(RoadClass::Local),
                    default_setback: 6.0,
                },
                SiteEdge {
                    index: 3,
                    uid: "E3_rear".into(),
                    kind: SiteEdgeKind::Rear,
                    road_width: None,
                    road_class: None,
                    default_setback: 6.0,
                },
            ],
            controls: ZoningControls {
                target_far: Some(2.1),
                max_far: Some(2.6),
                max_coverage: Some(0.45),
                max_height: Some(45.0),
                default_setback: 6.0,
                default_floor_height: 3.6,
                min_building_spacing: Some(12.0),
            },
            frame: GeoFrame {
                crs: Some("EPSG:4547".into()),
                world_origin: DVec3::ZERO,
                north_angle_deg: 0.0,
            },
        }),
        SpatialOp::Compose(TierBOp::PlaceMass {
            uid: "mass:south_bar".into(),
            name: Some("沿街骑楼裙房板楼".into()),
            part: MassPart::Podium,
            footprint: FootprintSpec::AlongSiteEdge {
                edge: "E0_street".into(),
                setback: 8.0,
                along_range: [0.06, 0.72],
                depth: 18.0,
            },
            base_z: 0.0,
            floors: 4,
            floor_height: Some(3.8),
            ground_floor_height: Some(5.0),
            program: vec![
                ProgramShare {
                    use_kind: BuildingUse::Commercial,
                    share: 0.35,
                },
                ProgramShare {
                    use_kind: BuildingUse::Research,
                    share: 0.65,
                },
            ],
            tags: vec!["street_frontage".into(), "lingnan_qilou".into()],
        }),
        SpatialOp::Compose(TierBOp::PlaceMass {
            uid: "mass:nw_court_wing".into(),
            name: Some("西北科研合院退台组团".into()),
            part: MassPart::Terrace,
            footprint: FootprintSpec::UShape {
                origin: [7.0, 39.0],
                angle_deg: 0.0,
                width: 64.0,
                depth: 47.0,
                bar_depth: 15.0,
                open_side: "east".into(),
            },
            base_z: 0.0,
            floors: 7,
            floor_height: Some(3.6),
            ground_floor_height: Some(4.5),
            program: vec![ProgramShare {
                use_kind: BuildingUse::Research,
                share: 1.0,
            }],
            tags: vec!["courtyard_enclosure".into(), "waterfront_stepped".into()],
        }),
        SpatialOp::Compose(TierBOp::PlaceMass {
            uid: "mass:water_pavilion".into(),
            name: Some("滨水文化驿站".into()),
            part: MassPart::Pavilion,
            footprint: FootprintSpec::AlongSiteEdge {
                edge: "E1_water".into(),
                setback: 12.0,
                along_range: [0.66, 0.90],
                depth: 14.0,
            },
            base_z: 0.0,
            floors: 2,
            floor_height: Some(4.2),
            ground_floor_height: Some(4.8),
            program: vec![ProgramShare {
                use_kind: BuildingUse::Culture,
                share: 1.0,
            }],
            tags: vec!["waterfront_landmark".into()],
        }),
        SpatialOp::Compose(TierBOp::StepBack {
            target: "mass:nw_court_wing".into(),
            toward_edge: "E1_water".into(),
            start_floor: 4,
            tier_floors: 2,
            depth: 7.0,
        }),
        SpatialOp::Compose(TierBOp::CarveVoid {
            uid: "void:court_main".into(),
            name: Some("滨水共享主庭院".into()),
            target_mass: None,
            void_kind: VoidKind::Courtyard {
                open_sides: vec!["E1_water".into()],
            },
            footprint: FootprintSpec::AbsolutePolygon {
                outer: vec![[22.0, 54.0], [99.0, 54.0], [99.0, 71.0], [22.0, 71.0]],
                holes: Vec::new(),
            },
            elevation_range: (0.0, None),
        }),
        SpatialOp::Compose(TierBOp::CarveVoid {
            uid: "void:plaza_se".into(),
            name: Some("东南滨水街角广场".into()),
            target_mass: None,
            void_kind: VoidKind::Plaza {
                role: PlazaRole::Corner,
            },
            footprint: FootprintSpec::AbsolutePolygon {
                outer: vec![[82.0, 8.0], [100.0, 8.0], [100.0, 32.0], [82.0, 32.0]],
                holes: Vec::new(),
            },
            elevation_range: (0.0, None),
        }),
        SpatialOp::Compose(TierBOp::CarveVoid {
            uid: "void:south_stilt".into(),
            name: Some("首层岭南架空通廊".into()),
            target_mass: Some("mass:south_bar".into()),
            void_kind: VoidKind::StiltSpace {
                under_mass_uid: "mass:south_bar".into(),
                clearance_height: 5.0,
            },
            footprint: FootprintSpec::AbsolutePolygon {
                outer: vec![[37.0, 8.0], [51.0, 8.0], [51.0, 26.0], [37.0, 26.0]],
                holes: Vec::new(),
            },
            elevation_range: (0.0, Some(5.0)),
        }),
        SpatialOp::Compose(TierBOp::SpanBridge {
            uid: "mass:skybridge_01".into(),
            name: Some("三层空中连廊".into()),
            from_mass: "mass:south_bar".into(),
            to_mass: "mass:nw_court_wing".into(),
            floor: 3,
            width: 6.0,
            height: Some(3.8),
            program: vec![ProgramShare {
                use_kind: BuildingUse::Community,
                share: 1.0,
            }],
        }),
        SpatialOp::Sketch(TierAOp::PushPull {
            target_face: "mass:water_pavilion/top".into(),
            distance: 1.2,
            mode: PushPullMode::MoveFace,
        }),
        SpatialOp::Compose(TierBOp::AnnotateFacade {
            face_selector: "mass:south_bar/facade:facing(edge:E0_street)".into(),
            control: FacadeControl {
                interface_type: FacadeInterface::ActiveStreet,
                wwr_range: Some((0.45, 0.60)),
                ground_transparency: Some(0.75),
                rhythm: Some(FacadeRhythm::Tripartite),
                bay_module_m: Some(8.4),
                arcade_depth_m: Some(4.2),
                palette: vec![
                    "lingnan_grey_brick".into(),
                    "warm_stone".into(),
                    "low_e_glass".into(),
                ],
                origin: SemanticOrigin::UserPinned,
            },
        }),
        SpatialOp::Compose(TierBOp::AnnotateFacade {
            face_selector: "mass:nw_court_wing/facade:facing(edge:E1_water)".into(),
            control: FacadeControl {
                interface_type: FacadeInterface::Waterfront,
                wwr_range: Some((0.50, 0.68)),
                ground_transparency: Some(0.65),
                rhythm: Some(FacadeRhythm::TerracedGreen),
                bay_module_m: Some(8.4),
                arcade_depth_m: Some(3.0),
                palette: vec![
                    "light_concrete".into(),
                    "timber_louver".into(),
                    "vertical_greenery".into(),
                ],
                origin: SemanticOrigin::AiAuthored,
            },
        }),
    ]
}
