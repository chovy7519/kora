use std::fmt::Write as _;

use glam::{DVec2, DVec3};
use kora_brep::{FacadeInterface, FaceRole};
use kora_math::{Aabb2, Tolerance};
use kora_semantics::{evaluate_world, MassPart, SiteEdgeKind, SpatialWorld, VoidKind};
use serde::{Deserialize, Serialize};

#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(tag = "kind", rename_all = "snake_case")]
pub enum RenderView {
    Plan,
    Iso,
    Elevation {
        #[serde(default)]
        from_edge: Option<String>,
    },
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct RenderOptions {
    pub width: u32,
    pub height: u32,
    pub annotate_ids: bool,
    #[serde(default)]
    pub highlight_uids: Vec<String>,
}

impl Default for RenderOptions {
    fn default() -> Self {
        Self {
            width: 1120,
            height: 800,
            annotate_ids: true,
            highlight_uids: Vec::new(),
        }
    }
}

pub fn render_svg(world: &SpatialWorld, view: &RenderView, opts: &RenderOptions) -> String {
    match view {
        RenderView::Plan => render_plan_svg(world, opts),
        RenderView::Iso => render_iso_svg(world, opts),
        RenderView::Elevation { from_edge } => {
            render_elevation_svg(world, from_edge.as_deref(), opts)
        }
    }
}

fn part_fill_hex(part: MassPart) -> (u8, u8, u8) {
    match part {
        MassPart::Podium => (220, 198, 168),
        MassPart::Tower => (168, 196, 224),
        MassPart::Terrace => (186, 212, 184),
        MassPart::Courtyard => (226, 214, 192),
        MassPart::Bridge => (116, 178, 206),
        MassPart::Pavilion | MassPart::Canopy => (232, 184, 146),
        _ => (208, 208, 204),
    }
}

fn shade_rgb(base: (u8, u8, u8), factor: f64) -> String {
    let f = factor.clamp(0.45, 1.15);
    let r = ((base.0 as f64) * f).clamp(0.0, 255.0) as u8;
    let g = ((base.1 as f64) * f).clamp(0.0, 255.0) as u8;
    let b = ((base.2 as f64) * f).clamp(0.0, 255.0) as u8;
    format!("#{r:02x}{g:02x}{b:02x}")
}

fn edge_color(kind: SiteEdgeKind) -> &'static str {
    match kind {
        SiteEdgeKind::Street | SiteEdgeKind::Transit => "#d97736",
        SiteEdgeKind::Water => "#2589bd",
        SiteEdgeKind::Park => "#4a9d63",
        SiteEdgeKind::Side | SiteEdgeKind::Rear => "#7a828c",
    }
}

fn facade_stroke(iface: FacadeInterface) -> (&'static str, f64) {
    match iface {
        FacadeInterface::ActiveStreet => ("#d95f18", 3.2),
        FacadeInterface::Waterfront => ("#1582b8", 3.2),
        FacadeInterface::Courtyard => ("#3f8c5b", 2.4),
        FacadeInterface::Secondary => ("#525866", 1.6),
        FacadeInterface::BlankWall => ("#8c929c", 1.4),
    }
}

fn svg_header(w: u32, h: u32, title: &str) -> String {
    format!(
        r##"<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {w} {h}" width="{w}" height="{h}">
<title>{title}</title>
<defs>
  <pattern id="courtHatch" width="8" height="8" patternUnits="userSpaceOnUse" patternTransform="rotate(45)">
    <line x1="0" y1="0" x2="0" y2="8" stroke="#4f9d69" stroke-width="1.4" stroke-opacity="0.45"/>
  </pattern>
  <pattern id="stiltHatch" width="6" height="6" patternUnits="userSpaceOnUse" patternTransform="rotate(-45)">
    <line x1="0" y1="0" x2="0" y2="6" stroke="#c87d28" stroke-width="1.3" stroke-opacity="0.55"/>
  </pattern>
  <pattern id="waterHatch" width="12" height="6" patternUnits="userSpaceOnUse">
    <path d="M0 3 Q3 1 6 3 T12 3" fill="none" stroke="#2589bd" stroke-width="1" stroke-opacity="0.35"/>
  </pattern>
  <style>
    .hud-title {{ font-family: 'Segoe UI', system-ui, sans-serif; font-size: 16px; font-weight: 700; fill: #1d222b; }}
    .hud-sub {{ font-family: 'Consolas', monospace; font-size: 12px; fill: #4a5568; }}
    .label-box {{ fill: #ffffff; fill-opacity: 0.90; stroke: #2d3748; stroke-width: 0.9; rx: 4; }}
    .label-txt {{ font-family: 'Consolas', monospace; font-size: 11px; font-weight: 600; fill: #1a202c; }}
    .edge-txt {{ font-family: 'Consolas', monospace; font-size: 11px; font-weight: 700; fill: #ffffff; }}
  </style>
</defs>
<rect width="{w}" height="{h}" fill="#f7f5ef"/>
"##
    )
}

fn hud_bar(world: &SpatialWorld, view_label: &str, w: u32, h: u32) -> String {
    let (m, diags) = evaluate_world(world, &Tolerance::default());
    let warn_count = diags.len();
    let mut s = String::new();
    let _ = writeln!(
        s,
        r##"<rect x="16" y="14" width="{}" height="48" rx="8" fill="#ffffff" fill-opacity="0.92" stroke="#d5d1c7" stroke-width="1"/>"##,
        w - 32
    );
    let _ = writeln!(
        s,
        r##"<text x="30" y="34" class="hud-title">KORA · {} · {}</text>"##,
        escape_xml(&world.site.parcel_id),
        escape_xml(view_label)
    );
    let _ = writeln!(
        s,
        r##"<text x="30" y="52" class="hud-sub">FAR {:.2} | Cov {:.1}% | GFA {:.0}m² | MaxH {:.1}m | StreetFront {:.0}% | FacadeCtrl {:.0}% | Diags {}</text>"##,
        m.far,
        m.coverage * 100.0,
        m.total_gfa_m2,
        m.max_height_m,
        m.street_frontage_ratio * 100.0,
        m.facade_control_ratio * 100.0,
        warn_count
    );

    // Compact legend at bottom-left
    let ly = h - 36;
    let _ = writeln!(
        s,
        r##"<rect x="16" y="{ly}" width="{}" height="24" rx="5" fill="#ffffff" fill-opacity="0.88" stroke="#d5d1c7" stroke-width="1"/>"##,
        w - 32
    );
    let _ = writeln!(
        s,
        r##"<text x="28" y="{}" class="hud-sub">Legend: [Orange] ActiveStreet  [Blue] Waterfront  [Green Hatch] Courtyard/Void  [Amber Hatch] StiltVoid  [Cyan] Skybridge  [Red Dashed] Setback/Limit</text>"##,
        ly + 16
    );
    s
}

fn escape_xml(s: &str) -> String {
    s.replace('&', "&amp;")
        .replace('<', "&lt;")
        .replace('>', "&gt;")
}

fn render_plan_svg(world: &SpatialWorld, opts: &RenderOptions) -> String {
    let w = opts.width as f64;
    let h = opts.height as f64;
    let mut svg = svg_header(opts.width, opts.height, "Kora Plan View");

    let mut all_pts: Vec<DVec2> = world.site.outer_ring.clone();
    for (nid, _, _, _) in world.mass_nodes() {
        all_pts.extend(world.mass_world_footprint_ring(nid));
    }
    let bounds = Aabb2::from_points(&all_pts).unwrap_or(Aabb2 {
        min: DVec2::ZERO,
        max: DVec2::new(100.0, 100.0),
    });
    let pad_top = 86.0;
    let pad_bot = 60.0;
    let pad_x = 64.0;
    let span = bounds.size().max(DVec2::splat(10.0));
    let scale = ((w - pad_x * 2.0) / span.x).min((h - pad_top - pad_bot) / span.y);
    let offset_x = pad_x + ((w - pad_x * 2.0) - span.x * scale) * 0.5;
    let offset_y = pad_top + ((h - pad_top - pad_bot) - span.y * scale) * 0.5;

    let to_svg = |p: DVec2| -> (f64, f64) {
        (
            offset_x + (p.x - bounds.min.x) * scale,
            offset_y + (bounds.max.y - p.y) * scale,
        )
    };

    // Metric 10m background grid
    let gx0 = (bounds.min.x / 10.0).floor() as i32 * 10;
    let gx1 = (bounds.max.x / 10.0).ceil() as i32 * 10;
    let gy0 = (bounds.min.y / 10.0).floor() as i32 * 10;
    let gy1 = (bounds.max.y / 10.0).ceil() as i32 * 10;
    svg.push_str("<g stroke=\"#e5e1d8\" stroke-width=\"0.7\">\n");
    for gx in (gx0..=gx1).step_by(10) {
        let (x, y0) = to_svg(DVec2::new(gx as f64, gy0 as f64));
        let (_, y1) = to_svg(DVec2::new(gx as f64, gy1 as f64));
        let _ = writeln!(
            svg,
            "<line x1=\"{x:.1}\" y1=\"{y0:.1}\" x2=\"{x:.1}\" y2=\"{y1:.1}\"/>"
        );
    }
    for gy in (gy0..=gy1).step_by(10) {
        let (x0, y) = to_svg(DVec2::new(gx0 as f64, gy as f64));
        let (x1, _) = to_svg(DVec2::new(gx1 as f64, gy as f64));
        let _ = writeln!(
            svg,
            "<line x1=\"{x0:.1}\" y1=\"{y:.1}\" x2=\"{x1:.1}\" y2=\"{y:.1}\"/>"
        );
    }
    svg.push_str("</g>\n");

    // Parcel base fill
    if world.site.outer_ring.len() >= 3 {
        let pts_str = world
            .site
            .outer_ring
            .iter()
            .map(|&p| {
                let (x, y) = to_svg(p);
                format!("{x:.1},{y:.1}")
            })
            .collect::<Vec<_>>()
            .join(" ");
        let _ = writeln!(
            svg,
            "<polygon points=\"{pts_str}\" fill=\"#efece3\" stroke=\"#8e959e\" stroke-width=\"1.2\"/>"
        );
    }

    // Setback envelope dashed line
    if let Some(env) = world.site.setback_envelope() {
        let pts_str = env
            .iter()
            .map(|&p| {
                let (x, y) = to_svg(p);
                format!("{x:.1},{y:.1}")
            })
            .collect::<Vec<_>>()
            .join(" ");
        let _ = writeln!(
            svg,
            "<polygon points=\"{pts_str}\" fill=\"none\" stroke=\"#d64545\" stroke-width=\"1.2\" stroke-dasharray=\"6,4\" stroke-opacity=\"0.75\"/>"
        );
    }

    // Typed site edges + water/street bands + edge label pills
    for se in &world.site.edges {
        let Some((a, b)) = world.site.edge_segment(se.index) else {
            continue;
        };
        let (ax, ay) = to_svg(a);
        let (bx, by) = to_svg(b);
        let col = edge_color(se.kind);
        if se.kind == SiteEdgeKind::Water {
            if let Some(out_n) = world.site.edge_outward_normal(se.index) {
                let w_band = [a, b, b + out_n * 10.0, a + out_n * 10.0];
                let bs = w_band
                    .iter()
                    .map(|&p| {
                        let (x, y) = to_svg(p);
                        format!("{x:.1},{y:.1}")
                    })
                    .collect::<Vec<_>>()
                    .join(" ");
                let _ = writeln!(
                    svg,
                    "<polygon points=\"{bs}\" fill=\"#bfe3f5\" fill-opacity=\"0.65\"/>"
                );
                let _ = writeln!(svg, "<polygon points=\"{bs}\" fill=\"url(#waterHatch)\"/>");
            }
        }
        let _ = writeln!(
            svg,
            "<line x1=\"{ax:.1}\" y1=\"{ay:.1}\" x2=\"{bx:.1}\" y2=\"{by:.1}\" stroke=\"{col}\" stroke-width=\"3.5\" stroke-linecap=\"round\"/>"
        );
        if opts.annotate_ids {
            let mid = a.lerp(b, 0.5);
            let out_n = world.site.edge_outward_normal(se.index).unwrap_or(DVec2::Y);
            let (lx, ly) = to_svg(mid + out_n * 4.5);
            let txt = format!("{} ({:.0}m)", se.uid, a.distance(b));
            let bw = (txt.len() as f64) * 6.8 + 12.0;
            let _ = writeln!(
                svg,
                "<rect x=\"{:.1}\" y=\"{:.1}\" width=\"{bw:.1}\" height=\"18\" rx=\"4\" fill=\"{col}\"/>",
                lx - bw * 0.5,
                ly - 9.0
            );
            let _ = writeln!(
                svg,
                "<text x=\"{lx:.1}\" y=\"{:.1}\" text-anchor=\"middle\" class=\"edge-txt\">{}</text>",
                ly + 4.0,
                escape_xml(&txt)
            );
        }
    }

    // Voids (negative spaces as first-class citizens)
    for v in world.voids.values() {
        let pts_str = v
            .footprint
            .outer
            .iter()
            .map(|&p| {
                let (x, y) = to_svg(p);
                format!("{x:.1},{y:.1}")
            })
            .collect::<Vec<_>>()
            .join(" ");
        let (fill, stroke) = match v.kind {
            VoidKind::StiltSpace { .. } => ("url(#stiltHatch)", "#c87d28"),
            _ => ("url(#courtHatch)", "#3f8c5b"),
        };
        let _ = writeln!(
            svg,
            "<polygon points=\"{pts_str}\" fill=\"{fill}\" stroke=\"{stroke}\" stroke-width=\"1.4\" stroke-dasharray=\"4,3\"/>"
        );
    }

    // Masses (draw non-bridges first, then bridges on top)
    let mut mass_list = world.mass_nodes();
    mass_list.sort_by_key(|(_, _, _, sem)| if sem.part == MassPart::Bridge { 1 } else { 0 });

    let (metrics, _) = evaluate_world(world, &Tolerance::default());

    for (nid, node, _, sem) in &mass_list {
        let Some(brep) = world.brep_for_node(*nid) else {
            continue;
        };
        let base_rgb = part_fill_hex(sem.part);
        let highlighted = opts.highlight_uids.iter().any(|h| h == &node.uid);

        // Draw upward-facing horizontal faces sorted bottom-to-top so stepped terraces render cleanly!
        let mut roof_faces: Vec<(f64, kora_brep::FaceId)> = brep
            .faces
            .iter()
            .filter(|(_, f)| f.plane.normal.z > 0.8)
            .map(|(fid, _)| (brep.face_centroid(fid).z, fid))
            .collect();
        roof_faces.sort_by(|a, b| a.0.partial_cmp(&b.0).unwrap_or(std::cmp::Ordering::Equal));

        for (idx, (z, fid)) in roof_faces.iter().enumerate() {
            let outer = brep.face_outer_points(*fid);
            let holes = brep.face_hole_points(*fid);
            let mut path = String::new();
            for (ri, ring) in std::iter::once(&outer).chain(holes.iter()).enumerate() {
                for (pi, &pt) in ring.iter().enumerate() {
                    let wp = node.transform.transform_point3(pt);
                    let (sx, sy) = to_svg(DVec2::new(wp.x, wp.y));
                    if pi == 0 {
                        let _ = write!(path, "M{sx:.1},{sy:.1} ");
                    } else {
                        let _ = write!(path, "L{sx:.1},{sy:.1} ");
                    }
                }
                if !ring.is_empty() {
                    path.push_str("Z ");
                }
                let _ = ri;
            }
            let shade = 0.90 + (idx as f64 * 0.06).min(0.18) + (z / 120.0).min(0.08);
            let fill = shade_rgb(base_rgb, shade);
            let stroke = if highlighted { "#e11d48" } else { "#242933" };
            let sw = if highlighted { 2.4 } else { 1.2 };
            let _ = writeln!(
                svg,
                "<path d=\"{path}\" fill=\"{fill}\" fill-rule=\"evenodd\" stroke=\"{stroke}\" stroke-width=\"{sw}\"/>"
            );
        }

        // Draw facade control interface accents along controlled vertical faces
        for (fid, face) in &brep.faces {
            if let Some(fc) = &face.facade {
                if face.plane.normal.z.abs() < 0.25 {
                    let pts = brep.face_outer_points(fid);
                    // Project bottom horizontal edge of this vertical face
                    let min_z = pts.iter().map(|p| p.z).fold(f64::INFINITY, f64::min);
                    let bottom_pts: Vec<DVec2> = pts
                        .iter()
                        .filter(|p| (p.z - min_z).abs() < 0.3)
                        .map(|&p| {
                            let wp = node.transform.transform_point3(p);
                            DVec2::new(wp.x, wp.y)
                        })
                        .collect();
                    if bottom_pts.len() >= 2 {
                        let (ax, ay) = to_svg(bottom_pts[0]);
                        let (bx, by) = to_svg(bottom_pts[1]);
                        let (col, sw) = facade_stroke(fc.interface_type);
                        let _ = writeln!(
                            svg,
                            "<line x1=\"{ax:.1}\" y1=\"{ay:.1}\" x2=\"{bx:.1}\" y2=\"{by:.1}\" stroke=\"{col}\" stroke-width=\"{sw:.1}\" stroke-linecap=\"round\"/>"
                        );
                    }
                }
            }
        }
    }

    // Set-of-Mark ID labels for masses and voids
    if opts.annotate_ids {
        for (nid, node, _, _) in &mass_list {
            let fp = world.mass_world_footprint_ring(*nid);
            let c = kora_math::ring_centroid(&fp);
            let (cx, cy) = to_svg(c);
            let mm = metrics.masses.iter().find(|m| m.uid == node.uid);
            let lock_tag = if node.locked { " [LOCK]" } else { "" };
            let label = format!(
                "{} ({}F){}",
                node.uid,
                mm.map(|m| m.floor_count).unwrap_or(1),
                lock_tag
            );
            let bw = (label.len() as f64) * 6.5 + 10.0;
            let _ = writeln!(
                svg,
                "<rect x=\"{:.1}\" y=\"{:.1}\" width=\"{bw:.1}\" height=\"18\" class=\"label-box\"/>",
                cx - bw * 0.5,
                cy - 9.0
            );
            let _ = writeln!(
                svg,
                "<text x=\"{cx:.1}\" y=\"{:.1}\" text-anchor=\"middle\" class=\"label-txt\">{}</text>",
                cy + 4.0,
                escape_xml(&label)
            );
        }
        for v in world.voids.values() {
            let c = v.footprint.centroid();
            let (cx, cy) = to_svg(c);
            let label = format!("{} ({:.0}m²)", v.uid, v.metrics.area_m2);
            let bw = (label.len() as f64) * 6.4 + 10.0;
            let _ = writeln!(
                svg,
                "<rect x=\"{:.1}\" y=\"{:.1}\" width=\"{bw:.1}\" height=\"17\" rx=\"4\" fill=\"#ecfdf3\" fill-opacity=\"0.92\" stroke=\"#2f855a\" stroke-width=\"0.9\"/>",
                cx - bw * 0.5,
                cy - 8.5
            );
            let _ = writeln!(
                svg,
                "<text x=\"{cx:.1}\" y=\"{:.1}\" text-anchor=\"middle\" class=\"label-txt\">{}</text>",
                cy + 4.0,
                escape_xml(&label)
            );
        }
    }

    // Scale bar & North arrow (top-right)
    let sb_m = 20.0;
    let sb_px = sb_m * scale;
    let sbx = w - 36.0 - sb_px;
    let sby = 86.0;
    let _ = writeln!(
        svg,
        "<line x1=\"{sbx:.1}\" y1=\"{sby:.1}\" x2=\"{:.1}\" y2=\"{sby:.1}\" stroke=\"#1a202c\" stroke-width=\"2.2\"/>",
        sbx + sb_px
    );
    let _ = writeln!(
        svg,
        "<text x=\"{:.1}\" y=\"{:.1}\" text-anchor=\"middle\" class=\"hud-sub\">{sb_m:.0}m</text>",
        sbx + sb_px * 0.5,
        sby - 5.0
    );
    let nx = w - 42.0;
    let ny = 122.0;
    let _ = writeln!(
        svg,
        "<polygon points=\"{nx:.1},{:.1} {:.1},{:.1} {nx:.1},{:.1} {:.1},{:.1}\" fill=\"#1a202c\"/>",
        ny - 14.0,
        nx - 6.0,
        ny + 6.0,
        ny + 1.0,
        nx + 6.0,
        ny + 6.0
    );
    let _ = writeln!(
        svg,
        "<text x=\"{nx:.1}\" y=\"{:.1}\" text-anchor=\"middle\" class=\"label-txt\">N</text>",
        ny - 18.0
    );

    svg.push_str(&hud_bar(
        world,
        "PLAN VIEW (Set-of-Mark)",
        opts.width,
        opts.height,
    ));
    svg.push_str("</svg>\n");
    svg
}

fn render_iso_svg(world: &SpatialWorld, opts: &RenderOptions) -> String {
    let w = opts.width as f64;
    let h = opts.height as f64;
    let mut svg = svg_header(opts.width, opts.height, "Kora Isometric 3D View");

    // Orthographic SketchUp-style camera looking from South-East above (+X, -Y, +Z)
    let az = (-38.0_f64).to_radians();
    let el = 30.0_f64.to_radians();
    let cam_dir = DVec3::new(el.cos() * az.cos(), el.cos() * az.sin(), el.sin()).normalize();
    let right = DVec3::Z.cross(cam_dir).normalize();
    let up = cam_dir.cross(right).normalize();
    let sun_dir = DVec3::new(0.42, -0.60, 0.72).normalize();

    let project_raw =
        |p: DVec3| -> (DVec2, f64) { (DVec2::new(p.dot(right), p.dot(up)), p.dot(cam_dir)) };

    // Gather all points for auto-framing
    let mut proj_pts: Vec<DVec2> = world
        .site
        .outer_ring
        .iter()
        .map(|p| project_raw(DVec3::new(p.x, p.y, 0.0)).0)
        .collect();
    for (nid, node, _, _) in world.mass_nodes() {
        if let Some(brep) = world.brep_for_node(nid) {
            for v in brep.verts.values() {
                let wp = node.transform.transform_point3(v.pos);
                proj_pts.push(project_raw(wp).0);
            }
        }
    }
    let pb = Aabb2::from_points(&proj_pts).unwrap_or(Aabb2 {
        min: DVec2::ZERO,
        max: DVec2::new(100.0, 100.0),
    });
    let pad_top = 86.0;
    let pad_bot = 60.0;
    let pad_x = 56.0;
    let span = pb.size().max(DVec2::splat(10.0));
    let scale = ((w - pad_x * 2.0) / span.x).min((h - pad_top - pad_bot) / span.y);
    let ox = pad_x + ((w - pad_x * 2.0) - span.x * scale) * 0.5;
    let oy = pad_top + ((h - pad_top - pad_bot) - span.y * scale) * 0.5;

    let to_screen = |p: DVec3| -> (f64, f64, f64) {
        let (uv, depth) = project_raw(p);
        (
            ox + (uv.x - pb.min.x) * scale,
            oy + (pb.max.y - uv.y) * scale,
            depth,
        )
    };

    // Ground parcel base
    if world.site.outer_ring.len() >= 3 {
        let pts = world
            .site
            .outer_ring
            .iter()
            .map(|p| {
                let (x, y, _) = to_screen(DVec3::new(p.x, p.y, 0.0));
                format!("{x:.1},{y:.1}")
            })
            .collect::<Vec<_>>()
            .join(" ");
        let _ = writeln!(
            svg,
            "<polygon points=\"{pts}\" fill=\"#ece8dc\" stroke=\"#8e959e\" stroke-width=\"1.2\"/>"
        );
    }

    // Water band + typed site borders
    for se in &world.site.edges {
        let Some((a, b)) = world.site.edge_segment(se.index) else {
            continue;
        };
        let col = edge_color(se.kind);
        if se.kind == SiteEdgeKind::Water {
            if let Some(out_n) = world.site.edge_outward_normal(se.index) {
                let poly = [a, b, b + out_n * 12.0, a + out_n * 12.0];
                let ps = poly
                    .iter()
                    .map(|p| {
                        let (x, y, _) = to_screen(DVec3::new(p.x, p.y, 0.0));
                        format!("{x:.1},{y:.1}")
                    })
                    .collect::<Vec<_>>()
                    .join(" ");
                let _ = writeln!(
                    svg,
                    "<polygon points=\"{ps}\" fill=\"#b8e1f5\" fill-opacity=\"0.75\"/>"
                );
            }
        }
        let (ax, ay, _) = to_screen(DVec3::new(a.x, a.y, 0.0));
        let (bx, by, _) = to_screen(DVec3::new(b.x, b.y, 0.0));
        let _ = writeln!(
            svg,
            "<line x1=\"{ax:.1}\" y1=\"{ay:.1}\" x2=\"{bx:.1}\" y2=\"{by:.1}\" stroke=\"{col}\" stroke-width=\"3.0\"/>"
        );
    }

    // Setback envelope on ground
    if let Some(env) = world.site.setback_envelope() {
        let pts = env
            .iter()
            .map(|p| {
                let (x, y, _) = to_screen(DVec3::new(p.x, p.y, 0.0));
                format!("{x:.1},{y:.1}")
            })
            .collect::<Vec<_>>()
            .join(" ");
        let _ = writeln!(
            svg,
            "<polygon points=\"{pts}\" fill=\"none\" stroke=\"#d64545\" stroke-width=\"1.0\" stroke-dasharray=\"5,4\" stroke-opacity=\"0.65\"/>"
        );
    }

    // Ground void overlays
    for v in world.voids.values() {
        let z = v.elevation_range.0;
        let pts = v
            .footprint
            .outer
            .iter()
            .map(|p| {
                let (x, y, _) = to_screen(DVec3::new(p.x, p.y, z));
                format!("{x:.1},{y:.1}")
            })
            .collect::<Vec<_>>()
            .join(" ");
        let (fill, stroke) = match v.kind {
            VoidKind::StiltSpace { .. } => ("url(#stiltHatch)", "#c87d28"),
            _ => ("url(#courtHatch)", "#3f8c5b"),
        };
        let _ = writeln!(
            svg,
            "<polygon points=\"{pts}\" fill=\"{fill}\" stroke=\"{stroke}\" stroke-width=\"1.2\" stroke-dasharray=\"4,3\"/>"
        );
    }

    // Collect all visible 3D faces across all masses for exact 3D overlap occlusion sorting (Newell's algorithm)
    struct DrawFace {
        plane_world: kora_math::Plane64,
        poly_uv: Vec<DVec2>,
        aabb_uv: Aabb2,
        avg_depth: f64,
        z_avg: f64,
        path_d: String,
        fill: String,
        stroke: String,
        stroke_w: f64,
    }
    let mut draw_faces: Vec<DrawFace> = Vec::new();
    let mut label_anchors: Vec<(String, DVec3)> = Vec::new();

    for (nid, node, _, sem) in world.mass_nodes() {
        let Some(brep) = world.brep_for_node(nid) else {
            continue;
        };
        let base_rgb = part_fill_hex(sem.part);
        let highlighted = opts.highlight_uids.iter().any(|h| h == &node.uid);
        if let Some(b) = world.mass_world_bounds(nid) {
            label_anchors.push((
                node.uid.clone(),
                DVec3::new(b.center().x, b.center().y, b.max.z + 1.5),
            ));
        }

        for (fid, face) in &brep.faces {
            let n_w = node
                .transform
                .transform_vector3(face.plane.normal)
                .normalize_or_zero();
            // Back-face & grazing-face cull: only keep faces strictly facing the camera.
            if n_w.dot(cam_dir) <= 1e-3 {
                continue;
            }
            let outer: Vec<DVec3> = brep
                .face_outer_points(fid)
                .into_iter()
                .map(|p| node.transform.transform_point3(p))
                .collect();
            let holes: Vec<Vec<DVec3>> = brep
                .face_hole_points(fid)
                .into_iter()
                .map(|ring| {
                    ring.into_iter()
                        .map(|p| node.transform.transform_point3(p))
                        .collect()
                })
                .collect();
            if outer.len() < 3 {
                continue;
            }
            let Some(plane_world) = kora_math::Plane64::from_point_normal(outer[0], n_w) else {
                continue;
            };

            let mut depth_sum = 0.0;
            let mut z_sum = 0.0;
            let mut poly_uv: Vec<DVec2> = Vec::with_capacity(outer.len());
            let mut path_d = String::new();
            for ring in std::iter::once(&outer).chain(holes.iter()) {
                for (i, &p) in ring.iter().enumerate() {
                    let (uv, d) = project_raw(p);
                    let sx = ox + (uv.x - pb.min.x) * scale;
                    let sy = oy + (pb.max.y - uv.y) * scale;
                    if std::ptr::eq(ring, &outer) {
                        poly_uv.push(uv);
                        depth_sum += d;
                        z_sum += p.z;
                    }
                    if i == 0 {
                        let _ = write!(path_d, "M{sx:.1},{sy:.1} ");
                    } else {
                        let _ = write!(path_d, "L{sx:.1},{sy:.1} ");
                    }
                }
                path_d.push_str("Z ");
            }
            let Some(aabb_uv) = Aabb2::from_points(&poly_uv) else {
                continue;
            };
            let avg_depth = depth_sum / outer.len() as f64;
            let z_avg = z_sum / outer.len() as f64;

            let diffuse = n_w.dot(sun_dir).max(0.0);
            let shade = 0.62 + 0.42 * diffuse;
            let rgb = match face.role {
                Some(FaceRole::StepBackRoof) => (166, 206, 162),
                Some(FaceRole::BridgeDeck) => (134, 188, 214),
                _ => base_rgb,
            };
            let fill = shade_rgb(rgb, shade);
            let (stroke, stroke_w) = if highlighted {
                ("#e11d48".to_string(), 1.8)
            } else if let Some(fc) = &face.facade {
                if fc.origin != (kora_math::SemanticOrigin::AutoInferred { confidence: 0.85 }) {
                    let (sc, _) = facade_stroke(fc.interface_type);
                    (sc.to_string(), 1.35)
                } else {
                    ("#232832".to_string(), 0.95)
                }
            } else {
                ("#232832".to_string(), 0.95)
            };

            draw_faces.push(DrawFace {
                plane_world,
                poly_uv: kora_math::ensure_ccw(poly_uv),
                aabb_uv,
                avg_depth,
                z_avg,
                path_d,
                fill,
                stroke,
                stroke_w,
            });
        }
    }

    // Exact pairwise 2D-overlap ray-depth occlusion DAG + Kahn topological sort!
    // Larger `depth` along `cam_dir` means CLOSER to the camera -> drawn LATER.
    let n_faces = draw_faces.len();
    let mut adj: Vec<Vec<usize>> = vec![Vec::new(); n_faces];
    let mut indegree: Vec<usize> = vec![0; n_faces];

    let ray_depth_on_plane = |plane: kora_math::Plane64, uv: DVec2| -> f64 {
        let denom = plane.normal.dot(cam_dir);
        let origin = right * uv.x + up * uv.y;
        -(plane.normal.dot(origin) + plane.d) / denom
    };

    for i in 0..n_faces {
        for j in (i + 1)..n_faces {
            if !draw_faces[i]
                .aabb_uv
                .intersects(draw_faces[j].aabb_uv, -1e-4)
            {
                continue;
            }
            let overlap_pts =
                sample_2d_overlap_points(&draw_faces[i].poly_uv, &draw_faces[j].poly_uv);
            if overlap_pts.is_empty() {
                continue;
            }
            let mut diff_sum = 0.0;
            let mut valid = 0usize;
            for q in &overlap_pts {
                let di = ray_depth_on_plane(draw_faces[i].plane_world, *q);
                let dj = ray_depth_on_plane(draw_faces[j].plane_world, *q);
                let d = dj - di;
                if d.abs() > 1e-3 {
                    diff_sum += d;
                    valid += 1;
                }
            }
            if valid == 0 {
                continue;
            }
            let mean_diff = diff_sum / valid as f64;
            if mean_diff > 1e-3 {
                // j is closer to camera than i => draw i before j
                adj[i].push(j);
                indegree[j] += 1;
            } else if mean_diff < -1e-3 {
                // i is closer to camera than j => draw j before i
                adj[j].push(i);
                indegree[i] += 1;
            }
        }
    }

    let mut placed = vec![false; n_faces];
    let mut order: Vec<usize> = Vec::with_capacity(n_faces);
    for _ in 0..n_faces {
        // Pick unplaced face with indegree == 0 and smallest (avg_depth, z_avg);
        // if a cycle exists, fall back to minimum indegree then smallest avg_depth.
        let next = (0..n_faces)
            .filter(|&k| !placed[k])
            .min_by(|&a, &b| {
                indegree[a]
                    .cmp(&indegree[b])
                    .then_with(|| {
                        draw_faces[a]
                            .avg_depth
                            .partial_cmp(&draw_faces[b].avg_depth)
                            .unwrap_or(std::cmp::Ordering::Equal)
                    })
                    .then_with(|| {
                        draw_faces[a]
                            .z_avg
                            .partial_cmp(&draw_faces[b].z_avg)
                            .unwrap_or(std::cmp::Ordering::Equal)
                    })
            })
            .unwrap();
        placed[next] = true;
        order.push(next);
        for &nbr in &adj[next] {
            if !placed[nbr] && indegree[nbr] > 0 {
                indegree[nbr] -= 1;
            }
        }
    }

    for idx in order {
        let df = &draw_faces[idx];
        let _ = writeln!(
            svg,
            "<path d=\"{}\" fill=\"{}\" fill-rule=\"evenodd\" stroke=\"{}\" stroke-width=\"{:.2}\" stroke-linejoin=\"round\"/>",
            df.path_d, df.fill, df.stroke, df.stroke_w
        );
    }

    // Set-of-Mark entity callouts
    if opts.annotate_ids {
        for (uid, anchor) in label_anchors {
            let (sx, sy, _) = to_screen(anchor);
            let bw = (uid.len() as f64) * 6.5 + 10.0;
            let _ = writeln!(
                svg,
                "<rect x=\"{:.1}\" y=\"{:.1}\" width=\"{bw:.1}\" height=\"17\" class=\"label-box\"/>",
                sx - bw * 0.5,
                sy - 16.0
            );
            let _ = writeln!(
                svg,
                "<text x=\"{sx:.1}\" y=\"{:.1}\" text-anchor=\"middle\" class=\"label-txt\">{}</text>",
                sy - 3.5,
                escape_xml(&uid)
            );
        }
    }

    svg.push_str(&hud_bar(
        world,
        "ISOMETRIC 3D VIEW (SketchUp Linework)",
        opts.width,
        opts.height,
    ));
    svg.push_str("</svg>\n");
    svg
}

fn render_elevation_svg(
    world: &SpatialWorld,
    from_edge: Option<&str>,
    opts: &RenderOptions,
) -> String {
    let w = opts.width as f64;
    let h = opts.height as f64;
    let se = from_edge
        .and_then(|u| world.site.find_edge_by_uid(u))
        .or_else(|| {
            world
                .site
                .edges
                .iter()
                .find(|e| e.kind == SiteEdgeKind::Water)
        })
        .or_else(|| world.site.edges.first());

    let (view_label, horiz_axis, depth_axis) = if let Some(edge) = se {
        let (a, b) = world.site.edge_segment(edge.index).unwrap();
        let u = (b - a).normalize_or(DVec2::X);
        let out_n = world
            .site
            .edge_outward_normal(edge.index)
            .unwrap_or(-DVec2::Y);
        (
            format!("ELEVATION FROM {} ({:?})", edge.uid, edge.kind),
            DVec3::new(u.x, u.y, 0.0),
            DVec3::new(out_n.x, out_n.y, 0.0),
        )
    } else {
        ("SOUTH ELEVATION".into(), DVec3::X, -DVec3::Y)
    };

    let mut svg = svg_header(opts.width, opts.height, &view_label);

    let mut min_u = f64::INFINITY;
    let mut max_u = f64::NEG_INFINITY;
    let mut max_z = world.site.controls.max_height.unwrap_or(30.0).max(20.0);
    for &p in &world.site.outer_ring {
        let u = DVec3::new(p.x, p.y, 0.0).dot(horiz_axis);
        min_u = min_u.min(u);
        max_u = max_u.max(u);
    }
    for (nid, _, _, _) in world.mass_nodes() {
        if let Some(b) = world.mass_world_bounds(nid) {
            max_z = max_z.max(b.max.z + 5.0);
        }
    }
    let span_u = (max_u - min_u).max(20.0);
    let pad_x = 70.0;
    let pad_top = 96.0;
    let pad_bot = 74.0;
    let scale = ((w - pad_x * 2.0) / span_u).min((h - pad_top - pad_bot) / max_z);
    let ox = pad_x + ((w - pad_x * 2.0) - span_u * scale) * 0.5;
    let ground_y = h - pad_bot;

    let to_xy = |p: DVec3| -> (f64, f64) {
        let u = p.dot(horiz_axis);
        (ox + (u - min_u) * scale, ground_y - p.z * scale)
    };

    // Elevation height grid lines (every 10m)
    let mut z_step = 0.0;
    while z_step <= max_z {
        let y = ground_y - z_step * scale;
        let _ = writeln!(
            svg,
            "<line x1=\"{pad_x:.1}\" y1=\"{y:.1}\" x2=\"{:.1}\" y2=\"{y:.1}\" stroke=\"#dedad0\" stroke-width=\"0.9\"/>",
            w - pad_x
        );
        let _ = writeln!(
            svg,
            "<text x=\"{:.1}\" y=\"{:.1}\" text-anchor=\"end\" class=\"hud-sub\">{z_step:.0}m</text>",
            pad_x - 8.0,
            y + 4.0
        );
        z_step += 10.0;
    }

    // Height limit dashed line
    if let Some(hlim) = world.site.controls.max_height {
        let y = ground_y - hlim * scale;
        let _ = writeln!(
            svg,
            "<line x1=\"{pad_x:.1}\" y1=\"{y:.1}\" x2=\"{:.1}\" y2=\"{y:.1}\" stroke=\"#d64545\" stroke-width=\"1.4\" stroke-dasharray=\"7,4\"/>",
            w - pad_x
        );
        let _ = writeln!(
            svg,
            "<text x=\"{:.1}\" y=\"{:.1}\" text-anchor=\"end\" class=\"hud-sub\" fill=\"#d64545\">MAX HEIGHT {hlim:.0}m</text>",
            w - pad_x,
            y - 5.0
        );
    }

    // Project faces back-to-front along depth_axis
    struct ElevFace {
        depth: f64,
        pts: String,
        fill: String,
    }
    let mut efaces = Vec::new();
    let mut labels = Vec::new();

    for (nid, node, _, sem) in world.mass_nodes() {
        let Some(brep) = world.brep_for_node(nid) else {
            continue;
        };
        let base_rgb = part_fill_hex(sem.part);
        if let Some(b) = world.mass_world_bounds(nid) {
            labels.push((
                node.uid.clone(),
                DVec3::new(b.center().x, b.center().y, b.max.z),
            ));
        }
        for (fid, face) in &brep.faces {
            let n_w = node
                .transform
                .transform_vector3(face.plane.normal)
                .normalize_or_zero();
            if n_w.dot(depth_axis) < 0.05 {
                continue;
            }
            let pts3: Vec<DVec3> = brep
                .face_outer_points(fid)
                .into_iter()
                .map(|p| node.transform.transform_point3(p))
                .collect();
            if pts3.len() < 3 {
                continue;
            }
            let depth = pts3.iter().map(|p| p.dot(depth_axis)).sum::<f64>() / pts3.len() as f64;
            let pts_str = pts3
                .iter()
                .map(|&p| {
                    let (sx, sy) = to_xy(p);
                    format!("{sx:.1},{sy:.1}")
                })
                .collect::<Vec<_>>()
                .join(" ");
            let shade = 0.72 + 0.30 * n_w.dot(depth_axis);
            efaces.push(ElevFace {
                depth,
                pts: pts_str,
                fill: shade_rgb(base_rgb, shade),
            });
        }
    }

    efaces.sort_by(|a, b| {
        a.depth
            .partial_cmp(&b.depth)
            .unwrap_or(std::cmp::Ordering::Equal)
    });
    for ef in efaces {
        let _ = writeln!(
            svg,
            "<polygon points=\"{}\" fill=\"{}\" stroke=\"#232832\" stroke-width=\"1.0\"/>",
            ef.pts, ef.fill
        );
    }

    // Ground datum line
    let _ = writeln!(
        svg,
        "<line x1=\"{pad_x:.1}\" y1=\"{ground_y:.1}\" x2=\"{:.1}\" y2=\"{ground_y:.1}\" stroke=\"#1a202c\" stroke-width=\"2.2\"/>",
        w - pad_x
    );

    if opts.annotate_ids {
        for (uid, top_pt) in labels {
            let (sx, sy) = to_xy(top_pt);
            let bw = (uid.len() as f64) * 6.4 + 10.0;
            let _ = writeln!(
                svg,
                "<rect x=\"{:.1}\" y=\"{:.1}\" width=\"{bw:.1}\" height=\"17\" class=\"label-box\"/>",
                sx - bw * 0.5,
                sy - 21.0
            );
            let _ = writeln!(
                svg,
                "<text x=\"{sx:.1}\" y=\"{:.1}\" text-anchor=\"middle\" class=\"label-txt\">{}</text>",
                sy - 8.5,
                escape_xml(&uid)
            );
        }
    }

    svg.push_str(&hud_bar(world, &view_label, opts.width, opts.height));
    svg.push_str("</svg>\n");
    svg
}

/// Sample points lying strictly inside or on the intersection of two 2D polygons `a` and `b`.
fn sample_2d_overlap_points(a: &[DVec2], b: &[DVec2]) -> Vec<DVec2> {
    let mut pts = Vec::new();
    let is_strictly_inside = |p: DVec2, ring: &[DVec2]| -> bool {
        if !kora_math::point_in_ring(p, ring) {
            return false;
        }
        // Reject points lying strictly on a shared boundary edge so adjacent touching faces don't falsely occlude!
        let mut min_d = f64::INFINITY;
        for i in 0..ring.len() {
            let d = kora_math::segment_distance_2d(p, p, ring[i], ring[(i + 1) % ring.len()]);
            if d < min_d {
                min_d = d;
            }
        }
        min_d > 1e-3
    };

    for &p in a {
        if is_strictly_inside(p, b) {
            pts.push(p);
        }
    }
    for &p in b {
        if is_strictly_inside(p, a) {
            pts.push(p);
        }
    }
    // Check edge-edge crossings and edge midpoints
    let mut crossings = Vec::new();
    for i in 0..a.len() {
        let a0 = a[i];
        let a1 = a[(i + 1) % a.len()];
        let mid_a = a0.lerp(a1, 0.5);
        if is_strictly_inside(mid_a, b) {
            pts.push(mid_a);
        }
        for j in 0..b.len() {
            let b0 = b[j];
            let b1 = b[(j + 1) % b.len()];
            if let Some((t, u, hit)) = kora_math::segment_intersection_2d(a0, a1, b0, b1, -1e-4) {
                if t > 1e-3 && t < 1.0 - 1e-3 && u > 1e-3 && u < 1.0 - 1e-3 {
                    crossings.push(hit);
                }
            }
        }
    }
    for j in 0..b.len() {
        let mid_b = b[j].lerp(b[(j + 1) % b.len()], 0.5);
        if is_strictly_inside(mid_b, a) {
            pts.push(mid_b);
        }
    }
    if crossings.len() >= 2 {
        let c = crossings.iter().copied().sum::<DVec2>() / crossings.len() as f64;
        if kora_math::point_in_ring(c, a) && kora_math::point_in_ring(c, b) {
            pts.push(c);
        }
    }
    // Also test centroids directly (covers identical/concentric overlap cases)
    let ca = kora_math::ring_centroid(a);
    if is_strictly_inside(ca, b) {
        pts.push(ca);
    }
    let cb = kora_math::ring_centroid(b);
    if is_strictly_inside(cb, a) {
        pts.push(cb);
    }
    pts
}
