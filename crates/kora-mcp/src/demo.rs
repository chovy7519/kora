use std::fs;
use std::path::Path;

use kora_brep::{FacadeControl, FacadeInterface, FacadeRhythm, PushPullMode};
use kora_math::{GeoFrame, SemanticOrigin};
use kora_ops::{
    export_geojson, export_gltf_embedded, export_kora_json, export_obj_ngon, Anchor9,
    FootprintSpec, SpatialOp, TierAOp, TierBOp,
};
use kora_render_svg::{render_svg, RenderOptions, RenderView};
use kora_semantics::{
    extract_uds_prototype_spec_v2, BuildingUse, MassPart, PlazaRole, ProgramShare, RoadClass,
    SiteEdge, SiteEdgeKind, VoidKind, ZoningControls,
};
use serde_json::json;

use crate::mcp::KoraMcpServer;

/// Execute a full Qingsheng-style Waterfront Courtyard + Facade Control urban prototype
/// workflow through the MCP Server (validating every layer end-to-end).
pub fn run_qingsheng_demo(out_dir: &Path) -> Result<serde_json::Value, String> {
    fs::create_dir_all(out_dir).map_err(|e| format!("failed to create out_dir: {e}"))?;
    let mut server = KoraMcpServer::new();

    // Turn 1: Initialize Qingsheng Waterfront Parcel (112m x 92m)
    let init_op = TierBOp::InitSite {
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
            world_origin: glam::DVec3::ZERO,
            north_angle_deg: 0.0,
        },
    };
    let r1 = server.engine.apply_ops(
        vec![SpatialOp::Compose(init_op)],
        false,
        Some("Init Qingsheng site".into()),
    );
    if r1.error.is_some() {
        return Err(format!("InitSite failed: {:?}", r1.error));
    }

    // Turn 2: Compose urban spatial skeleton (South Active-Street Bar + NW Courtyard Wing + Waterfront Pavilion + Main Courtyard + Corner Plaza)
    let compose_ops = vec![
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
        // Sculpt waterfront stepping back away from E1_water!
        SpatialOp::Compose(TierBOp::StepBack {
            target: "mass:nw_court_wing".into(),
            toward_edge: "E1_water".into(),
            start_floor: 4,
            tier_floors: 2,
            depth: 7.0,
        }),
        // Declare first-class Courtyard void open to E1_water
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
        // Declare Southeast Corner Plaza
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
        // Physically carve a Lingnan ground-floor StiltSpace through mass:south_bar!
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
        // Span a 3rd-floor skybridge connecting south_bar <-> nw_court_wing!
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
    ];
    let r2 = server.engine.apply_ops(
        compose_ops,
        false,
        Some("Compose waterfront courtyard skeleton".into()),
    );
    if r2.error.is_some() {
        return Err(format!("Compose failed: {:?}", r2.error));
    }

    // Turn 3: Direct SketchUp sculpting + Urban Facade Character Control + Lock guard test
    let refine_ops = vec![
        // SketchUp PushPull roof of mass:water_pavilion up +1.2m for architectural accent
        SpatialOp::Sketch(TierAOp::PushPull {
            target_face: "mass:water_pavilion/top".into(),
            distance: 1.2,
            mode: PushPullMode::MoveFace,
        }),
        // Preserve SU-style segmented arc metadata on waterfront pavilion canopy reference
        SpatialOp::Sketch(TierAOp::AddArc {
            target_mass: "mass:water_pavilion".into(),
            center: [93.0, 72.0, 4.8],
            normal: [0.0, 0.0, 1.0],
            radius: 9.0,
            start_dir: [1.0, 0.0, 0.0],
            sweep_deg: 180.0,
            segments: 16,
        }),
        // Pin explicit ActiveStreet Lingnan Qilou facade guidelines on south_bar street facade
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
        // Pin Waterfront TerracedGreen facade character on nw_court_wing eastern faces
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
        // Lock waterfront pavilion so AI cannot accidentally alter designer-finalized landmark
        SpatialOp::Compose(TierBOp::AnnotateMass {
            target: "mass:water_pavilion".into(),
            part: None,
            program: None,
            tags: None,
            locked: Some(true),
            pin: true,
        }),
    ];
    let r3 = server.engine.apply_ops(
        refine_ops,
        false,
        Some("Refine facades and lock landmark".into()),
    );
    if r3.error.is_some() {
        return Err(format!("Refine failed: {:?}", r3.error));
    }

    // Export Scheme A ("main") deliverables
    let kora_json = export_kora_json(&server.engine).map_err(|e| e.to_string())?;
    let gltf = export_gltf_embedded(server.engine.world()).map_err(|e| e.to_string())?;
    let obj_ngon = export_obj_ngon(server.engine.world(), true);
    let geojson = export_geojson(server.engine.world());
    let uds_v2 = extract_uds_prototype_spec_v2(
        server.engine.world(),
        "custom:qingsheng_waterfront_kora",
        "庆盛滨水退台合院原型",
        "Kora 语义内核直出 · 含岭南架空与风貌导则",
        &server.engine.tol,
    );

    let render_opts = RenderOptions::default();
    let svg_plan = render_svg(server.engine.world(), &RenderView::Plan, &render_opts);
    let svg_iso = render_svg(server.engine.world(), &RenderView::Iso, &render_opts);
    let svg_elev = render_svg(
        server.engine.world(),
        &RenderView::Elevation {
            from_edge: Some("E1_water".into()),
        },
        &render_opts,
    );

    fs::write(out_dir.join("prototype.kora.json"), &kora_json).map_err(|e| e.to_string())?;
    fs::write(out_dir.join("prototype.gltf"), &gltf).map_err(|e| e.to_string())?;
    fs::write(out_dir.join("prototype.obj"), &obj_ngon).map_err(|e| e.to_string())?;
    fs::write(
        out_dir.join("prototype.geojson"),
        serde_json::to_string_pretty(&geojson).unwrap(),
    )
    .map_err(|e| e.to_string())?;
    fs::write(
        out_dir.join("uds_prototype_v2.json"),
        serde_json::to_string_pretty(&uds_v2).unwrap(),
    )
    .map_err(|e| e.to_string())?;
    fs::write(out_dir.join("view_plan.svg"), &svg_plan).map_err(|e| e.to_string())?;
    fs::write(out_dir.join("view_iso.svg"), &svg_iso).map_err(|e| e.to_string())?;
    fs::write(out_dir.join("view_elevation_water.svg"), &svg_elev).map_err(|e| e.to_string())?;

    // Turn 4: Fork Scheme B ("scheme_b_tower_accent") -> Add a 10F NW gateway tower -> Compare A/B Diff!
    server
        .engine
        .fork_branch("scheme_b_tower_accent")
        .map_err(|e| e.to_string())?;
    let r4 = server.engine.apply_ops(
        vec![SpatialOp::Compose(TierBOp::PlaceMass {
            uid: "mass:nw_tower".into(),
            name: Some("西北科研塔楼".into()),
            part: MassPart::Tower,
            footprint: FootprintSpec::OnTopOf {
                host_mass: "mass:south_bar".into(),
                anchor: Anchor9::West,
                margin: 2.0,
                width: 24.0,
                depth: 14.0,
            },
            base_z: 0.0, // auto-snaps onto mass:south_bar top!
            floors: 6,
            floor_height: Some(3.8),
            ground_floor_height: None,
            program: vec![ProgramShare {
                use_kind: BuildingUse::Office,
                share: 1.0,
            }],
            tags: vec!["gateway_tower".into()],
        })],
        false,
        Some("Explore Scheme B tower accent".into()),
    );
    if r4.error.is_some() {
        return Err(format!("Scheme B failed: {:?}", r4.error));
    }

    let svg_iso_b = render_svg(
        server.engine.world(),
        &RenderView::Iso,
        &RenderOptions {
            highlight_uids: vec!["mass:nw_tower".into()],
            ..Default::default()
        },
    );
    fs::write(out_dir.join("scheme_b_iso.svg"), &svg_iso_b).map_err(|e| e.to_string())?;

    let diff = server
        .engine
        .diff_branches("main", "scheme_b_tower_accent")
        .map_err(|e| e.to_string())?;
    fs::write(
        out_dir.join("branch_diff.json"),
        serde_json::to_string_pretty(&diff).unwrap(),
    )
    .map_err(|e| e.to_string())?;

    // Switch back to main for clean inspection summary
    server
        .engine
        .switch_branch("main")
        .map_err(|e| e.to_string())?;
    let inspect_lod0 = server.engine.inspect(0, None, true);

    Ok(json!({
        "out_dir": out_dir.display().to_string(),
        "scheme_a_summary": inspect_lod0["metrics"],
        "scheme_a_relation_count": server.engine.world().relations.len(),
        "uds_v2_pattern": uds_v2.grammar.pattern,
        "uds_v2_skyline": uds_v2.grammar.vertical.skyline_profile,
        "branch_diff": diff,
        "files_written": [
            "prototype.kora.json",
            "prototype.gltf",
            "prototype.obj",
            "prototype.geojson",
            "uds_prototype_v2.json",
            "view_plan.svg",
            "view_iso.svg",
            "view_elevation_water.svg",
            "scheme_b_iso.svg",
            "branch_diff.json"
        ]
    }))
}
