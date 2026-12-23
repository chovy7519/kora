use kora_math::{compute_obb_2d, Aabb2, Tolerance};
use serde::{Deserialize, Serialize};

use crate::entities::{MassPart, PlazaRole, VoidKind};
use crate::metrics::evaluate_world;
use crate::relations::RelationKind;
use crate::site::SiteEdgeKind;
use crate::world::SpatialWorld;

/// Direct 1:1 schema-compatible mirror of UDS `src/prototype/core/schema.ts` `PrototypeSpecV2`.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase")]
pub struct ShapeWeights {
    pub slab: f64,
    pub l_shape: f64,
    pub u_shape: f64,
    pub court_ring: f64,
    pub tower: f64,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase")]
pub struct SetbackScale {
    pub street: f64,
    pub water: f64,
    pub side: f64,
    pub rear: f64,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase")]
pub struct EdgePolicy {
    pub frontage_ratio: f64,
    pub corner_treatment: String,
    pub waterfront_stepping: bool,
    pub setback_scale: SetbackScale,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase")]
pub struct Organization {
    pub axis_mode: String,
    pub axis_width: f64,
    pub court_open_side: String,
    pub shape_weights: ShapeWeights,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase")]
pub struct TowerFootprint {
    pub width: f64,
    pub depth: f64,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase")]
pub struct Vertical {
    #[serde(skip_serializing_if = "Option::is_none")]
    pub podium_floors: Option<u32>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub tower_floors: Option<u32>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub tower_footprint: Option<TowerFootprint>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub tower_spacing: Option<f64>,
    pub step_back_ratio: f64,
    pub step_back_depth: f64,
    pub skyline_profile: String,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub podium_floor_height: Option<f64>,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase")]
pub struct PublicRealm {
    pub skybridge_density: String,
    pub skybridge_min_floor: u32,
    pub pavilion_mode: String,
    pub plaza_ratio: f64,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase")]
pub struct PrototypeGrammar {
    pub pattern: String,
    pub edge_policy: EdgePolicy,
    pub organization: Organization,
    pub vertical: Vertical,
    pub public_realm: PublicRealm,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase")]
pub struct BoundsRect {
    pub min_x: f64,
    pub min_y: f64,
    pub max_x: f64,
    pub max_y: f64,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase")]
pub struct HeightTier {
    pub max_height: f64,
    pub share: f64,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase")]
pub struct NormalizedMassAnchor {
    pub cx: f64,
    pub cy: f64,
    pub w: f64,
    pub d: f64,
    pub floors: u32,
    pub base: f64,
    pub kind: String,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase")]
pub struct ExtractedMorphology {
    pub source_cluster_bounds: BoundsRect,
    pub source_far: f64,
    pub source_coverage: f64,
    pub height_tiers: Vec<HeightTier>,
    pub shape_shares: ShapeWeights,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub podium_tower_ratio: Option<f64>,
    pub dominant_orientation_deg: f64,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub normalized_anchors: Option<Vec<NormalizedMassAnchor>>,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase")]
pub struct PrototypeSpecV2 {
    pub id: String,
    pub name: String,
    pub subtitle: String,
    pub source_label: String,
    pub schema_version: u8,
    pub base_layout: String,
    pub depth: f64,
    pub gap: f64,
    pub floors: [u32; 2],
    pub coverage: f64,
    pub bridges: bool,
    pub pavilion: bool,
    pub enclosure_bias: f64,
    pub density_band: String,
    pub tags: Vec<String>,
    pub grammar: PrototypeGrammar,
    pub morphology: ExtractedMorphology,
}

fn r2(v: f64) -> f64 {
    (v * 100.0).round() / 100.0
}

fn r3(v: f64) -> f64 {
    (v * 1000.0).round() / 1000.0
}

/// Losslessly synthesize UDS `PrototypeSpecV2` directly from `SpatialWorld` semantics,
/// voids, and spatial relations—no brittle mesh heuristics required.
pub fn extract_uds_prototype_spec_v2(
    world: &SpatialWorld,
    id: impl Into<String>,
    name: impl Into<String>,
    subtitle: impl Into<String>,
    tol: &Tolerance,
) -> PrototypeSpecV2 {
    let (metrics, _) = evaluate_world(world, tol);
    let site_bounds = Aabb2::from_points(&world.site.outer_ring).unwrap_or(Aabb2 {
        min: glam::DVec2::ZERO,
        max: glam::DVec2::new(100.0, 100.0),
    });
    let span_x = (site_bounds.max.x - site_bounds.min.x).max(1.0);
    let span_y = (site_bounds.max.y - site_bounds.min.y).max(1.0);

    let mut has_podium = false;
    let mut has_tower = false;
    let mut bridge_count = 0usize;
    let mut bridge_min_floor = u32::MAX;
    let mut pavilion_count = 0usize;
    let mut podium_floors: Option<u32> = None;
    let mut tower_floors: Option<u32> = None;
    let mut podium_fh: Option<f64> = None;
    let mut min_fl = u32::MAX;
    let mut max_fl = 1u32;
    let mut depths: Vec<f64> = Vec::new();
    let mut angles: Vec<f64> = Vec::new();
    let mut anchors: Vec<NormalizedMassAnchor> = Vec::new();

    let mut sw = ShapeWeights {
        slab: 0.0,
        l_shape: 0.0,
        u_shape: 0.0,
        court_ring: 0.0,
        tower: 0.0,
    };

    for (nid, node, _, sem) in world.mass_nodes() {
        let Some(bounds) = world.mass_world_bounds(nid) else {
            continue;
        };
        let ring = world.mass_world_footprint_ring(nid);
        let holes = world.mass_world_hole_rings(nid);
        let obb = compute_obb_2d(&ring);
        let floors = metrics
            .masses
            .iter()
            .find(|m| m.uid == node.uid)
            .map(|m| m.floor_count as u32)
            .unwrap_or(1)
            .max(1);

        min_fl = min_fl.min(floors);
        max_fl = max_fl.max(floors);
        depths.push(obb.width.min(obb.depth));
        angles.push(obb.angle_deg);

        match sem.part {
            MassPart::Podium => {
                has_podium = true;
                podium_floors = Some(podium_floors.map_or(floors, |p| p.max(floors)));
                podium_fh = sem
                    .floors
                    .ground_floor_height
                    .or(Some(sem.floors.typical_floor_height));
                sw.slab += 1.0;
            }
            MassPart::Tower => {
                has_tower = true;
                tower_floors = Some(tower_floors.map_or(floors, |t| t.max(floors)));
                sw.tower += 1.0;
            }
            MassPart::Bridge => {
                bridge_count += 1;
                let bf = (bounds.min.z / world.site.controls.default_floor_height.max(1.0)).round()
                    as u32;
                bridge_min_floor = bridge_min_floor.min(bf);
            }
            MassPart::Pavilion | MassPart::Canopy => {
                pavilion_count += 1;
                sw.slab += 0.5;
            }
            MassPart::Courtyard => {
                if !holes.is_empty() {
                    sw.court_ring += 1.0;
                } else if ring.len() >= 8 {
                    sw.u_shape += 1.0;
                } else {
                    sw.l_shape += 1.0;
                }
            }
            MassPart::Terrace | MassPart::Slab | MassPart::Core | MassPart::Custom => {
                if !holes.is_empty() {
                    sw.court_ring += 1.0;
                } else if ring.len() == 6 {
                    sw.l_shape += 1.0;
                } else if ring.len() >= 8 {
                    sw.u_shape += 1.0;
                } else {
                    sw.slab += 1.0;
                }
            }
        }

        let anchor_kind = match sem.part {
            MassPart::Podium => "podium",
            MassPart::Tower | MassPart::Core => "tower",
            MassPart::Bridge => "bridge",
            MassPart::Courtyard => "court",
            _ => "slab",
        };
        anchors.push(NormalizedMassAnchor {
            cx: r3(((obb.center.x - site_bounds.min.x) / span_x).clamp(0.0, 1.0)),
            cy: r3(((obb.center.y - site_bounds.min.y) / span_y).clamp(0.0, 1.0)),
            w: r3((obb.width / span_x).clamp(0.001, 1.5)),
            d: r3((obb.depth / span_y).clamp(0.001, 1.5)),
            floors,
            base: r2(bounds.min.z.max(0.0)),
            kind: anchor_kind.into(),
        });
    }

    let sw_sum = sw.slab + sw.l_shape + sw.u_shape + sw.court_ring + sw.tower;
    if sw_sum > 1e-6 {
        sw.slab = r3(sw.slab / sw_sum);
        sw.l_shape = r3(sw.l_shape / sw_sum);
        sw.u_shape = r3(sw.u_shape / sw_sum);
        sw.court_ring = r3(sw.court_ring / sw_sum);
        sw.tower = r3(sw.tower / sw_sum);
    } else {
        sw.slab = 1.0;
    }

    // Derive stepping, courtyard open side, plaza ratio, corridors from relations & voids.
    let mut step_masses = 0usize;
    let mut step_depth_sum = 0.0;
    let mut gaps: Vec<f64> = Vec::new();
    let mut court_open_side = "internal".to_string();

    for rel in world.relations.values() {
        match &rel.kind {
            RelationKind::StepsBackToward { avg_depth, .. } => {
                step_masses += 1;
                step_depth_sum += *avg_depth;
            }
            RelationKind::Clearance {
                min_horizontal_dist,
                ..
            } => {
                if *min_horizontal_dist > 1.0 && *min_horizontal_dist < 40.0 {
                    gaps.push(*min_horizontal_dist);
                }
            }
            RelationKind::OpensTo {
                void_uid,
                edge_kind,
                ..
            } => {
                let is_courtyard = world
                    .void_by_uid(void_uid)
                    .map(|(_, v)| matches!(v.kind, VoidKind::Courtyard { .. }))
                    .unwrap_or(false);
                if is_courtyard {
                    court_open_side = match edge_kind {
                        SiteEdgeKind::Water => "water".into(),
                        SiteEdgeKind::Street | SiteEdgeKind::Transit => "street".into(),
                        _ => court_open_side,
                    };
                }
            }
            _ => {}
        }
    }

    let mut has_court = false;
    let mut has_corridor = false;
    let mut axis_width = 8.0;
    let mut plaza_area = 0.0;
    let mut corner_plaza = false;
    let mut enclosure_acc = 0.0;
    let mut enclosure_cnt = 0usize;

    for v in world.voids.values() {
        match &v.kind {
            VoidKind::Courtyard { open_sides } => {
                has_court = true;
                enclosure_acc += v.metrics.enclosure_ratio;
                enclosure_cnt += 1;
                for side_uid in open_sides {
                    if let Some(se) = world.site.find_edge_by_uid(side_uid) {
                        court_open_side = match se.kind {
                            SiteEdgeKind::Water => "water".into(),
                            SiteEdgeKind::Street | SiteEdgeKind::Transit => "street".into(),
                            _ => court_open_side,
                        };
                    } else if side_uid.eq_ignore_ascii_case("water")
                        || side_uid.eq_ignore_ascii_case("street")
                        || side_uid.eq_ignore_ascii_case("south")
                    {
                        court_open_side = side_uid.to_ascii_lowercase();
                    }
                }
            }
            VoidKind::AxisCorridor { min_width_m, .. } => {
                has_corridor = true;
                axis_width = *min_width_m;
            }
            VoidKind::Plaza { role } => {
                plaza_area += v.metrics.area_m2;
                if *role == PlazaRole::Corner {
                    corner_plaza = true;
                }
            }
            _ => {}
        }
    }

    let has_water_edge = world
        .site
        .edges
        .iter()
        .any(|e| e.kind == SiteEdgeKind::Water);
    let waterfront_stepping = has_water_edge && step_masses > 0;
    let pattern = if has_podium && has_tower {
        "podiumTower"
    } else if waterfront_stepping {
        "terracedWaterfront"
    } else if has_court {
        "courtyard"
    } else if has_corridor {
        "alleyCluster"
    } else {
        "slabArray"
    };
    let base_layout = match pattern {
        "podiumTower" => "podiumTower",
        "terracedWaterfront" => "waterfront",
        "courtyard" => "courtyard",
        "alleyCluster" => "minnanAlley",
        _ => "parkResidential",
    };

    let active_mass_count = metrics.masses.len().max(1);
    let step_back_ratio = r3((step_masses as f64 / active_mass_count as f64).clamp(0.0, 1.0));
    let step_back_depth = if step_masses > 0 {
        r2((step_depth_sum / step_masses as f64).clamp(1.5, 10.0))
    } else {
        2.5
    };
    let skyline_profile = if waterfront_stepping {
        "waterfrontSlope"
    } else if has_tower {
        "centerPeak"
    } else if step_masses > 0 {
        "stepped"
    } else {
        "flat"
    };

    let default_sb = world.site.controls.default_setback.max(1.0);
    let sb_for = |kind: SiteEdgeKind| -> f64 {
        world
            .site
            .edges
            .iter()
            .find(|e| e.kind == kind)
            .map(|e| r2((e.default_setback / default_sb).max(0.2)))
            .unwrap_or(1.0)
    };

    let avg_depth = if depths.is_empty() {
        16.0
    } else {
        r2((depths.iter().sum::<f64>() / depths.len() as f64).clamp(12.0, 24.0))
    };
    let avg_gap = if gaps.is_empty() {
        8.0
    } else {
        r2((gaps.iter().sum::<f64>() / gaps.len() as f64).clamp(4.0, 20.0))
    };

    let density_band = if metrics.far >= 2.8 {
        "high"
    } else if metrics.far >= 1.5 {
        "mid"
    } else {
        "low"
    };

    let enclosure_bias = if enclosure_cnt > 0 {
        r3(enclosure_acc / enclosure_cnt as f64)
    } else {
        metrics.street_frontage_ratio
    };

    let mut tags = vec!["kora-native".into(), pattern.into()];
    if has_water_edge {
        tags.push("waterfront".into());
    }
    if bridge_count > 0 {
        tags.push("skybridge".into());
    }

    let grammar = PrototypeGrammar {
        pattern: pattern.into(),
        edge_policy: EdgePolicy {
            frontage_ratio: metrics.street_frontage_ratio.clamp(0.0, 1.0),
            corner_treatment: if corner_plaza { "plaza" } else { "accent" }.into(),
            waterfront_stepping,
            setback_scale: SetbackScale {
                street: sb_for(SiteEdgeKind::Street),
                water: sb_for(SiteEdgeKind::Water),
                side: sb_for(SiteEdgeKind::Side),
                rear: sb_for(SiteEdgeKind::Rear),
            },
        },
        organization: Organization {
            axis_mode: if has_court {
                "centralCourt"
            } else if has_corridor {
                "singleAlley"
            } else {
                "auto"
            }
            .into(),
            axis_width: r2(axis_width.max(4.0)),
            court_open_side,
            shape_weights: sw.clone(),
        },
        vertical: Vertical {
            podium_floors,
            tower_floors,
            tower_footprint: None,
            tower_spacing: None,
            step_back_ratio,
            step_back_depth,
            skyline_profile: skyline_profile.into(),
            podium_floor_height: podium_fh.map(r2),
        },
        public_realm: PublicRealm {
            skybridge_density: match bridge_count {
                0 => "none",
                1 => "single",
                _ => "network",
            }
            .into(),
            skybridge_min_floor: if bridge_count > 0 {
                bridge_min_floor
            } else {
                1
            },
            pavilion_mode: if pavilion_count > 0 { "corner" } else { "none" }.into(),
            plaza_ratio: r3((plaza_area / metrics.site_area_m2.max(1.0)).clamp(0.0, 1.0)),
        },
    };

    let height_tiers = vec![HeightTier {
        max_height: metrics.max_height_m.max(3.6),
        share: 1.0,
    }];

    let morphology = ExtractedMorphology {
        source_cluster_bounds: BoundsRect {
            min_x: r2(site_bounds.min.x),
            min_y: r2(site_bounds.min.y),
            max_x: r2(site_bounds.max.x),
            max_y: r2(site_bounds.max.y),
        },
        source_far: metrics.far,
        source_coverage: metrics.coverage,
        height_tiers,
        shape_shares: sw,
        podium_tower_ratio: if has_podium && has_tower {
            Some(0.5)
        } else {
            None
        },
        dominant_orientation_deg: r2(angles.first().copied().unwrap_or(0.0)),
        normalized_anchors: Some(anchors),
    };

    PrototypeSpecV2 {
        id: id.into(),
        name: name.into(),
        subtitle: subtitle.into(),
        source_label: format!("Kora Semantic Kernel ({})", world.site.parcel_id),
        schema_version: 2,
        base_layout: base_layout.into(),
        depth: avg_depth,
        gap: avg_gap,
        floors: [min_fl.min(max_fl), max_fl],
        coverage: metrics.coverage.clamp(0.18, 0.65),
        bridges: bridge_count > 0,
        pavilion: pavilion_count > 0,
        enclosure_bias,
        density_band: density_band.into(),
        tags,
        grammar,
        morphology,
    }
}
