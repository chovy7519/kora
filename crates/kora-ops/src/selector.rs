use glam::{DVec2, DVec3};
use kora_brep::{FaceId, FaceRole};
use kora_math::{
    compute_obb_2d, courtyard_ring_with_hole, ensure_ccw, inset_ring, l_shape_ring,
    rect_along_edge, u_shape_ring, CurveKind, CurveMeta, Polygon2D,
};
use kora_semantics::{NodeId, SpatialWorld};
use serde::{Deserialize, Serialize};

use crate::engine::OpsError;

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Anchor9 {
    Center,
    North,
    South,
    East,
    West,
    NorthEast,
    NorthWest,
    SouthEast,
    SouthWest,
}

/// Declarative relative or absolute 2D footprint specification so AI never has to compute rotated trig manually.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(tag = "kind", rename_all = "snake_case")]
pub enum FootprintSpec {
    /// Align a rectangular bar along a labeled site edge (e.g. "E0_street" or "E1_water").
    AlongSiteEdge {
        edge: String,
        setback: f64,
        along_range: [f64; 2],
        depth: f64,
    },
    /// Place a footprint on top of an existing mass (e.g. a tower atop a podium).
    OnTopOf {
        host_mass: String,
        anchor: Anchor9,
        margin: f64,
        width: f64,
        depth: f64,
    },
    /// Place a rectangle relative to another mass or void in a cardinal direction.
    RelativeTo {
        anchor_entity: String,
        direction: String, // "north" | "south" | "east" | "west"
        gap: f64,
        width: f64,
        depth: f64,
    },
    /// Use the parcel setback envelope (uniform or per-edge default setbacks).
    InsetParcel { uniform_setback: Option<f64> },
    /// L-shaped block in local coordinates.
    LShape {
        origin: [f64; 2],
        #[serde(default)]
        angle_deg: f64,
        width: f64,
        depth: f64,
        wing_u: f64,
        wing_v: f64,
    },
    /// U-shaped courtyard block open toward `open_side` (`"east"|"north"|"west"|"south"` or `0..3`).
    UShape {
        origin: [f64; 2],
        #[serde(default)]
        angle_deg: f64,
        width: f64,
        depth: f64,
        bar_depth: f64,
        open_side: String,
    },
    /// Closed perimeter courtyard ring with an inner hole.
    CourtyardRing {
        outer: Vec<[f64; 2]>,
        ring_depth: f64,
    },
    /// SketchUp-style segmented circular footprint (retains CurveMeta).
    ArcCircle {
        center: [f64; 2],
        radius: f64,
        #[serde(default = "default_segments")]
        segments: u32,
    },
    /// Explicit absolute polygon in local metric coordinates.
    AbsolutePolygon {
        outer: Vec<[f64; 2]>,
        #[serde(default)]
        holes: Vec<Vec<[f64; 2]>>,
    },
}

fn default_segments() -> u32 {
    24
}

pub fn resolve_footprint(
    spec: &FootprintSpec,
    world: &SpatialWorld,
) -> Result<Polygon2D, OpsError> {
    match spec {
        FootprintSpec::AlongSiteEdge {
            edge,
            setback,
            along_range,
            depth,
        } => {
            let se = world
                .site
                .find_edge_by_uid(edge)
                .ok_or_else(|| OpsError::NotFound(format!("site edge `{edge}` not found")))?;
            let (p0, p1) = world
                .site
                .edge_segment(se.index)
                .ok_or_else(|| OpsError::InvalidGeometry("invalid site edge segment".into()))?;
            let inward = world
                .site
                .edge_inward_normal(se.index)
                .ok_or_else(|| OpsError::InvalidGeometry("invalid site edge normal".into()))?;
            let t0 = along_range[0].clamp(0.0, 1.0);
            let t1 = along_range[1].clamp(0.0, 1.0);
            if (t1 - t0).abs() < 1e-4 || *depth <= 0.5 {
                return Err(OpsError::InvalidGeometry(
                    "along_range or depth degenerate".into(),
                ));
            }
            let ring = rect_along_edge(p0, p1, inward, *setback, t0.min(t1), t0.max(t1), *depth);
            Ok(Polygon2D::from_outer(ring))
        }
        FootprintSpec::OnTopOf {
            host_mass,
            anchor,
            margin,
            width,
            depth,
        } => {
            let (nid, _) = world
                .node_by_uid(host_mass)
                .ok_or_else(|| OpsError::NotFound(format!("host mass `{host_mass}` not found")))?;
            let b = world
                .mass_world_bounds(nid)
                .ok_or_else(|| OpsError::InvalidGeometry("host mass has no bounds".into()))?;
            let min_x = b.min.x + *margin;
            let max_x = b.max.x - *margin;
            let min_y = b.min.y + *margin;
            let max_y = b.max.y - *margin;
            let cx = 0.5 * (min_x + max_x);
            let cy = 0.5 * (min_y + max_y);
            let x0 = match anchor {
                Anchor9::West | Anchor9::NorthWest | Anchor9::SouthWest => min_x,
                Anchor9::East | Anchor9::NorthEast | Anchor9::SouthEast => max_x - *width,
                _ => cx - 0.5 * *width,
            };
            let y0 = match anchor {
                Anchor9::South | Anchor9::SouthWest | Anchor9::SouthEast => min_y,
                Anchor9::North | Anchor9::NorthWest | Anchor9::NorthEast => max_y - *depth,
                _ => cy - 0.5 * *depth,
            };
            Ok(Polygon2D::from_outer(vec![
                DVec2::new(x0, y0),
                DVec2::new(x0 + *width, y0),
                DVec2::new(x0 + *width, y0 + *depth),
                DVec2::new(x0, y0 + *depth),
            ]))
        }
        FootprintSpec::RelativeTo {
            anchor_entity,
            direction,
            gap,
            width,
            depth,
        } => {
            let bounds = if let Some((nid, _)) = world.node_by_uid(anchor_entity) {
                world
                    .mass_world_bounds(nid)
                    .map(|b| b.xy())
                    .ok_or_else(|| OpsError::InvalidGeometry("anchor has no bounds".into()))?
            } else if let Some((_, v)) = world.void_by_uid(anchor_entity) {
                kora_math::Aabb2::from_points(&v.footprint.outer)
                    .ok_or_else(|| OpsError::InvalidGeometry("void has no bounds".into()))?
            } else {
                return Err(OpsError::NotFound(format!(
                    "anchor entity `{anchor_entity}` not found"
                )));
            };
            let c = bounds.center();
            let (x0, y0) = match direction.to_ascii_lowercase().as_str() {
                "east" | "e" | "+x" => (bounds.max.x + *gap, c.y - 0.5 * *depth),
                "west" | "w" | "-x" => (bounds.min.x - *gap - *width, c.y - 0.5 * *depth),
                "north" | "n" | "+y" => (c.x - 0.5 * *width, bounds.max.y + *gap),
                "south" | "s" | "-y" => (c.x - 0.5 * *width, bounds.min.y - *gap - *depth),
                _ => {
                    return Err(OpsError::InvalidSelector(format!(
                        "unknown direction `{direction}`"
                    )))
                }
            };
            Ok(Polygon2D::from_outer(vec![
                DVec2::new(x0, y0),
                DVec2::new(x0 + *width, y0),
                DVec2::new(x0 + *width, y0 + *depth),
                DVec2::new(x0, y0 + *depth),
            ]))
        }
        FootprintSpec::InsetParcel { uniform_setback } => {
            let ring = if let Some(sb) = uniform_setback {
                inset_ring(&world.site.outer_ring, &[*sb])
            } else {
                world.site.setback_envelope()
            }
            .ok_or_else(|| OpsError::InvalidGeometry("parcel inset collapsed".into()))?;
            Ok(Polygon2D::from_outer(ring))
        }
        FootprintSpec::LShape {
            origin,
            angle_deg,
            width,
            depth,
            wing_u,
            wing_v,
        } => {
            let rad = angle_deg.to_radians();
            let u = DVec2::new(rad.cos(), rad.sin());
            let v = DVec2::new(-rad.sin(), rad.cos());
            let ring = l_shape_ring(
                DVec2::new(origin[0], origin[1]),
                u,
                v,
                *width,
                *depth,
                *wing_u,
                *wing_v,
            );
            Ok(Polygon2D::from_outer(ring))
        }
        FootprintSpec::UShape {
            origin,
            angle_deg,
            width,
            depth,
            bar_depth,
            open_side,
        } => {
            let rad = angle_deg.to_radians();
            let u = DVec2::new(rad.cos(), rad.sin());
            let v = DVec2::new(-rad.sin(), rad.cos());
            let side_idx = match open_side.to_ascii_lowercase().as_str() {
                "east" | "e" | "0" => 0,
                "north" | "n" | "1" => 1,
                "west" | "w" | "2" => 2,
                "south" | "s" | "3" => 3,
                _ => 0,
            };
            let ring = u_shape_ring(
                DVec2::new(origin[0], origin[1]),
                u,
                v,
                *width,
                *depth,
                *bar_depth,
                side_idx,
            );
            Ok(Polygon2D::from_outer(ring))
        }
        FootprintSpec::CourtyardRing { outer, ring_depth } => {
            let pts: Vec<DVec2> = outer.iter().map(|p| DVec2::new(p[0], p[1])).collect();
            courtyard_ring_with_hole(pts, *ring_depth)
                .ok_or_else(|| OpsError::InvalidGeometry("courtyard ring collapsed".into()))
        }
        FootprintSpec::ArcCircle {
            center,
            radius,
            segments,
        } => {
            let meta = CurveMeta {
                id: 0,
                kind: CurveKind::Circle {
                    center: DVec3::new(center[0], center[1], 0.0),
                    normal: DVec3::Z,
                    radius: *radius,
                    segments: (*segments).max(8),
                },
            };
            Ok(Polygon2D::from_outer(ensure_ccw(
                meta.sample_points_2d_xy(),
            )))
        }
        FootprintSpec::AbsolutePolygon { outer, holes } => {
            let o: Vec<DVec2> = outer.iter().map(|p| DVec2::new(p[0], p[1])).collect();
            let h: Vec<Vec<DVec2>> = holes
                .iter()
                .map(|r| r.iter().map(|p| DVec2::new(p[0], p[1])).collect())
                .collect();
            if o.len() < 3 {
                return Err(OpsError::InvalidGeometry(
                    "polygon needs >= 3 points".into(),
                ));
            }
            Ok(Polygon2D::with_holes(o, h))
        }
    }
}

/// Resolve an entity selector string (`"mass:podium_1"`, `"part:tower"`, `"facing(edge:E1_water)"`, `"all_masses"`).
pub fn resolve_mass_nodes(selector: &str, world: &SpatialWorld) -> Vec<NodeId> {
    let s = selector.trim();
    if s == "all_masses" || s == "*" {
        return world
            .mass_nodes()
            .into_iter()
            .map(|(id, _, _, _)| id)
            .collect();
    }
    if let Some((nid, _)) = world.node_by_uid(s) {
        return vec![nid];
    }
    if let Some(part_name) = s.strip_prefix("part:") {
        return world
            .mass_nodes()
            .into_iter()
            .filter(|(_, _, _, sem)| {
                format!("{:?}", sem.part).eq_ignore_ascii_case(part_name)
                    || sem.part.as_uds_str().eq_ignore_ascii_case(part_name)
            })
            .map(|(id, _, _, _)| id)
            .collect();
    }
    if let Some(inner) = s.strip_prefix("facing(").and_then(|r| r.strip_suffix(')')) {
        let edge_uid = inner.strip_prefix("edge:").unwrap_or(inner);
        let mut out = Vec::new();
        for rel in world.relations.values() {
            if let kora_semantics::RelationKind::FacesSiteEdge {
                mass_uid,
                edge_uid: euid,
                ..
            } = &rel.kind
            {
                if euid.eq_ignore_ascii_case(edge_uid) {
                    if let Some((nid, _)) = world.node_by_uid(mass_uid) {
                        if !out.contains(&nid) {
                            out.push(nid);
                        }
                    }
                }
            }
        }
        return out;
    }
    Vec::new()
}

/// Resolve declarative face selector strings:
/// - `mass:foo/top`
/// - `mass:foo/bottom`
/// - `mass:foo/all_facades`
/// - `mass:foo/name(side:0)`
/// - `mass:foo/facade:facing(edge:E1_water)`
/// - `mass:foo/facade:facing(void:court_main)`
/// - `mass:foo/facade:facing(mass:other)`
/// - `mass:foo/facade:cardinal(north|south|east|west)`
pub fn resolve_faces(
    selector: &str,
    world: &SpatialWorld,
) -> Result<Vec<(NodeId, FaceId)>, OpsError> {
    let Some((entity_part, face_part)) = selector.split_once('/') else {
        return Err(OpsError::InvalidSelector(format!(
            "face selector must have `<entity>/<face_spec>` format, got `{selector}`"
        )));
    };
    let node_ids = resolve_mass_nodes(entity_part, world);
    if node_ids.is_empty() {
        return Err(OpsError::NotFound(format!(
            "no entity matched `{entity_part}`"
        )));
    }

    let mut matches = Vec::new();
    for nid in node_ids {
        let node = &world.nodes[nid];
        let Some(brep) = world.brep_for_node(nid) else {
            continue;
        };

        if face_part == "top" {
            // Pick highest upward-facing face.
            let best = brep
                .faces
                .iter()
                .filter(|(_, f)| f.plane.normal.z > 0.8)
                .max_by(|(a, _), (b, _)| {
                    let za = brep.face_centroid(*a).z;
                    let zb = brep.face_centroid(*b).z;
                    za.partial_cmp(&zb).unwrap_or(std::cmp::Ordering::Equal)
                });
            if let Some((fid, _)) = best {
                matches.push((nid, fid));
            }
            continue;
        }
        if face_part == "bottom" {
            let best = brep
                .faces
                .iter()
                .filter(|(_, f)| f.plane.normal.z < -0.8)
                .min_by(|(a, _), (b, _)| {
                    let za = brep.face_centroid(*a).z;
                    let zb = brep.face_centroid(*b).z;
                    za.partial_cmp(&zb).unwrap_or(std::cmp::Ordering::Equal)
                });
            if let Some((fid, _)) = best {
                matches.push((nid, fid));
            }
            continue;
        }
        if face_part == "all_facades" {
            for (fid, f) in &brep.faces {
                if f.plane.normal.z.abs() < 0.25 {
                    matches.push((nid, fid));
                }
            }
            continue;
        }
        if let Some(name) = face_part
            .strip_prefix("name(")
            .and_then(|r| r.strip_suffix(')'))
        {
            for (fid, f) in &brep.faces {
                if f.provenance.local_name.as_deref() == Some(name) {
                    matches.push((nid, fid));
                }
            }
            continue;
        }
        if let Some(card) = face_part
            .strip_prefix("facade:cardinal(")
            .and_then(|r| r.strip_suffix(')'))
        {
            let target_dir = match card.to_ascii_lowercase().as_str() {
                "north" | "n" => DVec2::Y,
                "south" | "s" => -DVec2::Y,
                "east" | "e" => DVec2::X,
                "west" | "w" => -DVec2::X,
                _ => {
                    return Err(OpsError::InvalidSelector(format!(
                        "invalid cardinal direction `{card}`"
                    )))
                }
            };
            for (fid, f) in &brep.faces {
                let n_w = node
                    .transform
                    .transform_vector3(f.plane.normal)
                    .normalize_or_zero();
                if n_w.z.abs() < 0.25 && DVec2::new(n_w.x, n_w.y).dot(target_dir) > 0.707 {
                    matches.push((nid, fid));
                }
            }
            continue;
        }
        if let Some(target_spec) = face_part
            .strip_prefix("facade:facing(")
            .and_then(|r| r.strip_suffix(')'))
        {
            if let Some(edge_uid) = target_spec.strip_prefix("edge:") {
                let se = world.site.find_edge_by_uid(edge_uid).ok_or_else(|| {
                    OpsError::NotFound(format!("site edge `{edge_uid}` not found"))
                })?;
                let out_n = world
                    .site
                    .edge_outward_normal(se.index)
                    .ok_or_else(|| OpsError::InvalidGeometry("edge has no normal".into()))?;
                for (fid, f) in &brep.faces {
                    let is_tagged = matches!(
                        f.role,
                        Some(FaceRole::Facade {
                            facing_site_edge: Some(idx)
                        }) if idx == se.index
                    );
                    let n_w = node
                        .transform
                        .transform_vector3(f.plane.normal)
                        .normalize_or_zero();
                    let aligned = n_w.z.abs() < 0.25 && DVec2::new(n_w.x, n_w.y).dot(out_n) > 0.75;
                    if is_tagged || aligned {
                        matches.push((nid, fid));
                    }
                }
            } else {
                // Facing a void or another mass: match faces pointing toward target's centroid.
                let target_center = if let Some((_, v)) = world.void_by_uid(target_spec) {
                    v.footprint.centroid()
                } else if let Some((other_nid, _)) = world.node_by_uid(target_spec) {
                    let r = world.mass_world_footprint_ring(other_nid);
                    compute_obb_2d(&r).center
                } else {
                    return Err(OpsError::NotFound(format!(
                        "facing target `{target_spec}` not found"
                    )));
                };
                let mut best: Option<(f64, FaceId)> = None;
                for (fid, f) in &brep.faces {
                    let n_w = node
                        .transform
                        .transform_vector3(f.plane.normal)
                        .normalize_or_zero();
                    if n_w.z.abs() >= 0.25 {
                        continue;
                    }
                    let c_w = node.transform.transform_point3(brep.face_centroid(fid));
                    let to_t = (target_center - DVec2::new(c_w.x, c_w.y)).normalize_or_zero();
                    let score = DVec2::new(n_w.x, n_w.y).dot(to_t);
                    if score > 0.65 && best.is_none_or(|(bs, _)| score > bs) {
                        best = Some((score, fid));
                    }
                }
                if let Some((_, fid)) = best {
                    matches.push((nid, fid));
                }
            }
            continue;
        }
        return Err(OpsError::InvalidSelector(format!(
            "unsupported face selector `{face_part}`"
        )));
    }

    if matches.is_empty() {
        return Err(OpsError::NotFound(format!(
            "no faces matched selector `{selector}`"
        )));
    }
    Ok(matches)
}
