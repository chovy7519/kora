use std::collections::HashMap;
use std::fmt::Write as _;

use base64::{engine::general_purpose::STANDARD, Engine as _};
use kora_brep::VertId;
use kora_semantics::{MassPart, SpatialWorld};
use serde::{Deserialize, Serialize};
use serde_json::{json, Value};

use crate::engine::{KoraEngine, OpsError};
use crate::ops::SpatialOp;

/// Open `.kora.json` semantic spatial package format.
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct KoraPackage {
    pub format: String,
    pub version: String,
    pub active_branch: String,
    pub world: SpatialWorld,
    #[serde(default)]
    pub history: Vec<SpatialOp>,
}

pub fn export_kora_json(engine: &KoraEngine) -> Result<String, OpsError> {
    let pkg = KoraPackage {
        format: "kora".into(),
        version: "1.0".into(),
        active_branch: engine.active_branch.clone(),
        world: engine.world().clone(),
        history: engine.active_branch_state().history.clone(),
    };
    serde_json::to_string_pretty(&pkg).map_err(|e| OpsError::InvalidGeometry(e.to_string()))
}

pub fn import_kora_json(raw: &str) -> Result<KoraEngine, OpsError> {
    let pkg: KoraPackage =
        serde_json::from_str(raw).map_err(|e| OpsError::InvalidGeometry(e.to_string()))?;
    let mut eng = KoraEngine::from_world(pkg.world);
    if let Some(b) = eng.branches.get_mut("main") {
        b.history = pkg.history;
    }
    Ok(eng)
}

pub fn export_geojson(world: &SpatialWorld) -> Value {
    let mut features = Vec::new();

    if world.site.outer_ring.len() >= 3 {
        let mut ring: Vec<[f64; 2]> = world.site.outer_ring.iter().map(|p| [p.x, p.y]).collect();
        ring.push(ring[0]);
        features.push(json!({
            "type": "Feature",
            "properties": {
                "entity_type": "site",
                "parcel_id": world.site.parcel_id,
                "area_m2": world.site.area(),
            },
            "geometry": {
                "type": "Polygon",
                "coordinates": [ring],
            }
        }));
    }

    for (nid, node, _, sem) in world.mass_nodes() {
        let fp = world.mass_world_footprint_ring(nid);
        if fp.len() < 3 {
            continue;
        }
        let mut ring: Vec<[f64; 2]> = fp.iter().map(|p| [p.x, p.y]).collect();
        ring.push(ring[0]);
        let mut coords = vec![ring];
        for hole in world.mass_world_hole_rings(nid) {
            if hole.len() >= 3 {
                let mut hr: Vec<[f64; 2]> = hole.iter().map(|p| [p.x, p.y]).collect();
                hr.push(hr[0]);
                coords.push(hr);
            }
        }
        let bounds = world.mass_world_bounds(nid);
        features.push(json!({
            "type": "Feature",
            "properties": {
                "entity_type": "mass",
                "uid": node.uid,
                "name": node.name,
                "part": sem.part,
                "base_z": bounds.map(|b| b.min.z).unwrap_or(0.0),
                "top_z": bounds.map(|b| b.max.z).unwrap_or(0.0),
                "locked": node.locked,
                "program_mix": sem.program_mix,
            },
            "geometry": {
                "type": "Polygon",
                "coordinates": coords,
            }
        }));
    }

    for v in world.voids.values() {
        if v.footprint.outer.len() < 3 {
            continue;
        }
        let mut ring: Vec<[f64; 2]> = v.footprint.outer.iter().map(|p| [p.x, p.y]).collect();
        ring.push(ring[0]);
        features.push(json!({
            "type": "Feature",
            "properties": {
                "entity_type": "void",
                "uid": v.uid,
                "name": v.name,
                "void_kind": v.kind,
                "area_m2": v.metrics.area_m2,
                "enclosure_ratio": v.metrics.enclosure_ratio,
            },
            "geometry": {
                "type": "Polygon",
                "coordinates": [ring],
            }
        }));
    }

    json!({
        "type": "FeatureCollection",
        "features": features,
    })
}

fn part_rgba(part: MassPart) -> [f32; 4] {
    match part {
        MassPart::Podium => [0.85, 0.78, 0.68, 1.0],
        MassPart::Tower => [0.68, 0.77, 0.86, 1.0],
        MassPart::Terrace => [0.76, 0.83, 0.74, 1.0],
        MassPart::Courtyard => [0.88, 0.84, 0.77, 1.0],
        MassPart::Bridge => [0.52, 0.72, 0.82, 1.0],
        MassPart::Pavilion | MassPart::Canopy => [0.89, 0.72, 0.58, 1.0],
        _ => [0.82, 0.82, 0.80, 1.0],
    }
}

/// Export a self-contained embedded glTF 2.0 (`.gltf`) scene with proper Z-up -> Y-up transform
/// `(x, y, z) -> (x, z, -y)` and semantic PBR materials per MassPart.
pub fn export_gltf_embedded(world: &SpatialWorld) -> Result<String, OpsError> {
    let mut bin: Vec<u8> = Vec::new();
    let mut buffer_views: Vec<Value> = Vec::new();
    let mut accessors: Vec<Value> = Vec::new();
    let mut meshes: Vec<Value> = Vec::new();
    let mut nodes: Vec<Value> = Vec::new();
    let mut materials: Vec<Value> = Vec::new();
    let mut root_children: Vec<usize> = Vec::new();

    let push_aligned = |bin: &mut Vec<u8>, data: &[u8]| -> (usize, usize) {
        while !bin.len().is_multiple_of(4) {
            bin.push(0);
        }
        let offset = bin.len();
        bin.extend_from_slice(data);
        (offset, data.len())
    };

    for (nid, node, _, sem) in world.mass_nodes() {
        let Some(brep) = world.brep_for_node(nid) else {
            continue;
        };
        let mesh = brep.triangulate();
        if mesh.indices.is_empty() {
            continue;
        }

        // Convert Z-up local to Y-up glTF: (x, y, z) -> (x, z, -y).
        let mut pos_bytes = Vec::with_capacity(mesh.positions.len() * 12);
        let mut norm_bytes = Vec::with_capacity(mesh.normals.len() * 12);
        let mut idx_bytes = Vec::with_capacity(mesh.indices.len() * 4);

        let mut pmin = [f32::INFINITY; 3];
        let mut pmax = [f32::NEG_INFINITY; 3];

        for p in &mesh.positions {
            let gp = [p[0], p[2], -p[1]];
            for k in 0..3 {
                pmin[k] = pmin[k].min(gp[k]);
                pmax[k] = pmax[k].max(gp[k]);
                pos_bytes.extend_from_slice(&gp[k].to_le_bytes());
            }
        }
        for n in &mesh.normals {
            let gn = [n[0], n[2], -n[1]];
            for comp in &gn {
                norm_bytes.extend_from_slice(&comp.to_le_bytes());
            }
        }
        for &idx in &mesh.indices {
            idx_bytes.extend_from_slice(&idx.to_le_bytes());
        }

        let (po, pl) = push_aligned(&mut bin, &pos_bytes);
        let bv_pos = buffer_views.len();
        buffer_views
            .push(json!({ "buffer": 0, "byteOffset": po, "byteLength": pl, "target": 34962 }));
        let acc_pos = accessors.len();
        accessors.push(json!({
            "bufferView": bv_pos,
            "componentType": 5126,
            "count": mesh.positions.len(),
            "type": "VEC3",
            "min": pmin,
            "max": pmax
        }));

        let (no, nl) = push_aligned(&mut bin, &norm_bytes);
        let bv_norm = buffer_views.len();
        buffer_views
            .push(json!({ "buffer": 0, "byteOffset": no, "byteLength": nl, "target": 34962 }));
        let acc_norm = accessors.len();
        accessors.push(json!({
            "bufferView": bv_norm,
            "componentType": 5126,
            "count": mesh.normals.len(),
            "type": "VEC3"
        }));

        let (io, il) = push_aligned(&mut bin, &idx_bytes);
        let bv_idx = buffer_views.len();
        buffer_views
            .push(json!({ "buffer": 0, "byteOffset": io, "byteLength": il, "target": 34963 }));
        let acc_idx = accessors.len();
        accessors.push(json!({
            "bufferView": bv_idx,
            "componentType": 5125,
            "count": mesh.indices.len(),
            "type": "SCALAR"
        }));

        let mat_idx = materials.len();
        materials.push(json!({
            "name": format!("mat_{}", node.uid),
            "pbrMetallicRoughness": {
                "baseColorFactor": part_rgba(sem.part),
                "metallicFactor": 0.05,
                "roughnessFactor": 0.78
            }
        }));

        let mesh_idx = meshes.len();
        meshes.push(json!({
            "name": node.uid,
            "primitives": [{
                "attributes": { "POSITION": acc_pos, "NORMAL": acc_norm },
                "indices": acc_idx,
                "material": mat_idx
            }]
        }));

        let node_idx = nodes.len();
        nodes.push(json!({
            "name": node.uid,
            "mesh": mesh_idx,
            "extras": {
                "kora_uid": node.uid,
                "part": sem.part,
                "locked": node.locked
            }
        }));
        root_children.push(node_idx);
    }

    let uri = format!(
        "data:application/octet-stream;base64,{}",
        STANDARD.encode(&bin)
    );
    let gltf = json!({
        "asset": {
            "version": "2.0",
            "generator": "Kora Spatial Kernel 0.1.0"
        },
        "scene": 0,
        "scenes": [{ "name": world.site.parcel_id, "nodes": root_children }],
        "nodes": nodes,
        "meshes": meshes,
        "materials": materials,
        "accessors": accessors,
        "bufferViews": buffer_views,
        "buffers": [{ "byteLength": bin.len(), "uri": uri }]
    });

    serde_json::to_string_pretty(&gltf).map_err(|e| OpsError::InvalidGeometry(e.to_string()))
}

/// Export clean diagonal-free N-gon planar faces to Wavefront OBJ for Rhino / SketchUp / Blender.
/// Unlike glTF 2.0 (which mandates GPU triangles), OBJ natively preserves 4-vertex quads and N-gon
/// planar roofs/facades directly from Kora's `PlanarBRep` with welded vertices and zero internal diagonals.
pub fn export_obj_ngon(world: &SpatialWorld, y_up: bool) -> String {
    let mut out = String::new();
    let _ = writeln!(
        out,
        "# Kora Semantic Spatial Kernel - Clean N-gon Planar OBJ"
    );
    let _ = writeln!(
        out,
        "# Parcel: {} | Coordinate system: {}",
        world.site.parcel_id,
        if y_up {
            "Y-up meters (Rhino/SketchUp/Blender default)"
        } else {
            "Z-up meters"
        }
    );

    let mut v_offset: usize = 0;
    let mut vn_offset: usize = 0;

    let conv = |p: glam::DVec3| -> (f64, f64, f64) {
        if y_up {
            (p.x, p.z, -p.y)
        } else {
            (p.x, p.y, p.z)
        }
    };

    for (nid, node, _, sem) in world.mass_nodes() {
        let Some(brep) = world.brep_for_node(nid) else {
            continue;
        };
        let _ = writeln!(out, "\no {}", node.uid);
        let _ = writeln!(out, "g {:?}_{}", sem.part, node.uid);

        // Emit welded BRep vertices for this object.
        let mut vert_map: HashMap<VertId, usize> = HashMap::new();
        for (vid, v) in &brep.verts {
            let wp = node.transform.transform_point3(v.pos);
            let (x, y, z) = conv(wp);
            v_offset += 1;
            vert_map.insert(vid, v_offset);
            let _ = writeln!(out, "v {x:.5} {y:.5} {z:.5}");
        }

        // Emit one clean face normal per planar BRep face + clean N-gon face!
        for (fid, face) in &brep.faces {
            let n_w = node
                .transform
                .transform_vector3(face.plane.normal)
                .normalize_or_zero();
            let (nx, ny, nz) = conv(n_w);
            vn_offset += 1;
            let vn_idx = vn_offset;
            let _ = writeln!(out, "vn {nx:.6} {ny:.6} {nz:.6}");

            if face.holes.is_empty() {
                let vids = brep.loop_vertices(face.outer);
                if vids.len() >= 3 {
                    out.push('f');
                    for vid in vids {
                        if let Some(&idx) = vert_map.get(&vid) {
                            let _ = write!(out, " {idx}//{vn_idx}");
                        }
                    }
                    out.push('\n');
                }
            } else {
                // OBJ does not natively support polygons with interior holes; triangulate ONLY holed faces.
                let mut single_face_brep = kora_brep::PlanarBRep::new();
                let outer = brep.face_outer_points(fid);
                let holes = brep.face_hole_points(fid);
                if single_face_brep
                    .add_face(
                        &outer,
                        &holes,
                        face.provenance.clone(),
                        None,
                        &kora_math::Tolerance::default(),
                    )
                    .is_ok()
                {
                    let mesh = single_face_brep.triangulate();
                    let local_base = v_offset;
                    for p in &mesh.positions {
                        let wp = node.transform.transform_point3(glam::DVec3::new(
                            p[0] as f64,
                            p[1] as f64,
                            p[2] as f64,
                        ));
                        let (x, y, z) = conv(wp);
                        v_offset += 1;
                        let _ = writeln!(out, "v {x:.5} {y:.5} {z:.5}");
                    }
                    for tri in mesh.indices.as_chunks::<3>().0 {
                        let i0 = local_base + tri[0] as usize + 1;
                        let i1 = local_base + tri[1] as usize + 1;
                        let i2 = local_base + tri[2] as usize + 1;
                        let _ = writeln!(out, "f {i0}//{vn_idx} {i1}//{vn_idx} {i2}//{vn_idx}");
                    }
                }
            }
        }
    }

    out
}
