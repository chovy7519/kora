use glam::DVec2;
use robust::{orient2d, Coord};
use serde::{Deserialize, Serialize};

/// 2D polygon with counter-clockwise outer ring and clockwise hole rings.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Polygon2D {
    pub outer: Vec<DVec2>,
    #[serde(default)]
    pub holes: Vec<Vec<DVec2>>,
}

impl Polygon2D {
    pub fn from_outer(outer: Vec<DVec2>) -> Self {
        Self {
            outer: ensure_ccw(outer),
            holes: Vec::new(),
        }
    }

    pub fn with_holes(outer: Vec<DVec2>, holes: Vec<Vec<DVec2>>) -> Self {
        Self {
            outer: ensure_ccw(outer),
            holes: holes.into_iter().map(ensure_cw).collect(),
        }
    }

    pub fn area(&self) -> f64 {
        polygon_area(self)
    }

    pub fn centroid(&self) -> DVec2 {
        polygon_centroid(self)
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct Obb2D {
    pub center: DVec2,
    pub axis_u: DVec2,
    pub axis_v: DVec2,
    pub width: f64,
    pub depth: f64,
    pub angle_deg: f64,
}

#[inline]
fn to_coord(p: DVec2) -> Coord<f64> {
    Coord { x: p.x, y: p.y }
}

/// Positive for CCW rings, negative for CW rings.
pub fn signed_area(ring: &[DVec2]) -> f64 {
    if ring.len() < 3 {
        return 0.0;
    }
    let mut sum = 0.0;
    for i in 0..ring.len() {
        let a = ring[i];
        let b = ring[(i + 1) % ring.len()];
        sum += a.x * b.y - b.x * a.y;
    }
    sum * 0.5
}

pub fn ensure_ccw(mut ring: Vec<DVec2>) -> Vec<DVec2> {
    dedup_ring(&mut ring, 1e-6);
    if signed_area(&ring) < 0.0 {
        ring.reverse();
    }
    ring
}

pub fn ensure_cw(mut ring: Vec<DVec2>) -> Vec<DVec2> {
    dedup_ring(&mut ring, 1e-6);
    if signed_area(&ring) > 0.0 {
        ring.reverse();
    }
    ring
}

fn dedup_ring(ring: &mut Vec<DVec2>, eps: f64) {
    if ring.len() < 2 {
        return;
    }
    let mut cleaned: Vec<DVec2> = Vec::with_capacity(ring.len());
    for &p in ring.iter() {
        if cleaned
            .last()
            .map(|prev| prev.distance(p) > eps)
            .unwrap_or(true)
        {
            cleaned.push(p);
        }
    }
    while cleaned.len() > 1 && cleaned.first().unwrap().distance(*cleaned.last().unwrap()) <= eps {
        cleaned.pop();
    }
    *ring = cleaned;
}

pub fn polygon_area(poly: &Polygon2D) -> f64 {
    let outer = signed_area(&poly.outer).abs();
    let holes: f64 = poly.holes.iter().map(|h| signed_area(h).abs()).sum();
    (outer - holes).max(0.0)
}

pub fn ring_perimeter(ring: &[DVec2]) -> f64 {
    if ring.len() < 2 {
        return 0.0;
    }
    (0..ring.len())
        .map(|i| ring[i].distance(ring[(i + 1) % ring.len()]))
        .sum()
}

pub fn ring_centroid(ring: &[DVec2]) -> DVec2 {
    if ring.is_empty() {
        return DVec2::ZERO;
    }
    let a = signed_area(ring);
    if a.abs() < 1e-9 {
        return ring.iter().copied().sum::<DVec2>() / ring.len() as f64;
    }
    let mut cx = 0.0;
    let mut cy = 0.0;
    for i in 0..ring.len() {
        let p0 = ring[i];
        let p1 = ring[(i + 1) % ring.len()];
        let cross = p0.x * p1.y - p1.x * p0.y;
        cx += (p0.x + p1.x) * cross;
        cy += (p0.y + p1.y) * cross;
    }
    DVec2::new(cx / (6.0 * a), cy / (6.0 * a))
}

pub fn polygon_centroid(poly: &Polygon2D) -> DVec2 {
    let outer_a = signed_area(&poly.outer).abs();
    let mut weighted = ring_centroid(&poly.outer) * outer_a;
    let mut total = outer_a;
    for hole in &poly.holes {
        let ha = signed_area(hole).abs();
        weighted -= ring_centroid(hole) * ha;
        total -= ha;
    }
    if total > 1e-9 {
        weighted / total
    } else {
        ring_centroid(&poly.outer)
    }
}

/// Exact winding-number point-in-ring test using Shewchuk `orient2d`.
pub fn point_in_ring(point: DVec2, ring: &[DVec2]) -> bool {
    if ring.len() < 3 {
        return false;
    }
    let mut wn = 0i32;
    for i in 0..ring.len() {
        let a = ring[i];
        let b = ring[(i + 1) % ring.len()];
        if point_to_segment_dist_sq(point, a, b) <= 1e-12 {
            return true;
        }
        if a.y <= point.y {
            if b.y > point.y && orient2d(to_coord(a), to_coord(b), to_coord(point)) > 0.0 {
                wn += 1;
            }
        } else if b.y <= point.y && orient2d(to_coord(a), to_coord(b), to_coord(point)) < 0.0 {
            wn -= 1;
        }
    }
    wn != 0
}

pub fn point_in_polygon(point: DVec2, poly: &Polygon2D) -> bool {
    if !point_in_ring(point, &poly.outer) {
        return false;
    }
    for hole in &poly.holes {
        if point_in_ring(point, hole) {
            return false;
        }
    }
    true
}

pub fn point_to_segment_dist_sq(p: DVec2, a: DVec2, b: DVec2) -> f64 {
    let ab = b - a;
    let len_sq = ab.length_squared();
    if len_sq <= 1e-18 {
        return p.distance_squared(a);
    }
    let t = (p - a).dot(ab) / len_sq;
    let clamped = t.clamp(0.0, 1.0);
    let proj = a + ab * clamped;
    p.distance_squared(proj)
}

/// Exact segment-segment intersection returning `(t_on_ab, u_on_cd, point)` for non-collinear hits.
pub fn segment_intersection_2d(
    a: DVec2,
    b: DVec2,
    c: DVec2,
    d: DVec2,
    eps: f64,
) -> Option<(f64, f64, DVec2)> {
    let r = b - a;
    let s = d - c;
    let denom = r.perp_dot(s);
    if denom.abs() <= 1e-12 {
        return None;
    }
    let ac = c - a;
    let t = ac.perp_dot(s) / denom;
    let u = ac.perp_dot(r) / denom;
    if t >= -eps && t <= 1.0 + eps && u >= -eps && u <= 1.0 + eps {
        let tc = t.clamp(0.0, 1.0);
        let uc = u.clamp(0.0, 1.0);
        Some((tc, uc, a + r * tc))
    } else {
        None
    }
}

pub fn segment_distance_2d(a: DVec2, b: DVec2, c: DVec2, d: DVec2) -> f64 {
    if segment_intersection_2d(a, b, c, d, 1e-9).is_some() {
        return 0.0;
    }
    let d1 = point_to_segment_dist_sq(a, c, d);
    let d2 = point_to_segment_dist_sq(b, c, d);
    let d3 = point_to_segment_dist_sq(c, a, b);
    let d4 = point_to_segment_dist_sq(d, a, b);
    d1.min(d2).min(d3).min(d4).sqrt()
}

pub fn polygon_min_distance_2d(a: &[DVec2], b: &[DVec2]) -> f64 {
    if a.is_empty() || b.is_empty() {
        return f64::INFINITY;
    }
    if a.iter().any(|&p| point_in_ring(p, b)) || b.iter().any(|&p| point_in_ring(p, a)) {
        return 0.0;
    }
    let mut best = f64::INFINITY;
    for i in 0..a.len() {
        let a0 = a[i];
        let a1 = a[(i + 1) % a.len()];
        for j in 0..b.len() {
            let b0 = b[j];
            let b1 = b[(j + 1) % b.len()];
            let dist = segment_distance_2d(a0, a1, b0, b1);
            if dist < best {
                best = dist;
            }
        }
    }
    best
}

/// Sutherland-Hodgman half-plane clip keeping points with `(p - line_pt).dot(inward_normal) >= 0`.
pub fn clip_polygon_halfplane(ring: &[DVec2], line_pt: DVec2, inward_normal: DVec2) -> Vec<DVec2> {
    if ring.len() < 3 {
        return Vec::new();
    }
    let n = inward_normal.normalize_or(DVec2::Y);
    let mut out = Vec::with_capacity(ring.len() + 1);
    for i in 0..ring.len() {
        let cur = ring[i];
        let next = ring[(i + 1) % ring.len()];
        let dc = (cur - line_pt).dot(n);
        let dn = (next - line_pt).dot(n);
        let cur_in = dc >= -1e-9;
        let next_in = dn >= -1e-9;
        if cur_in {
            out.push(cur);
        }
        if cur_in != next_in {
            let denom = dc - dn;
            if denom.abs() > 1e-12 {
                let t = (dc / denom).clamp(0.0, 1.0);
                out.push(cur.lerp(next, t));
            }
        }
    }
    dedup_ring(&mut out, 1e-6);
    if out.len() >= 3 && signed_area(&out).abs() > 1e-6 {
        ensure_ccw(out)
    } else {
        Vec::new()
    }
}

/// Exact half-plane clip of an arbitrary simple (including concave U/L-shaped) CCW polygon,
/// returning all disconnected simple CCW result components with zero degenerate bridges.
pub fn clip_polygon_halfplane_multi(
    ring: &[DVec2],
    line_pt: DVec2,
    inward_normal: DVec2,
) -> Vec<Vec<DVec2>> {
    let ccw = ensure_ccw(ring.to_vec());
    let m = ccw.len();
    if m < 3 {
        return Vec::new();
    }
    let n = inward_normal.normalize_or(DVec2::Y);
    let eps = 1e-7;
    let dists: Vec<f64> = ccw.iter().map(|&p| (p - line_pt).dot(n)).collect();

    if dists.iter().all(|&d| d >= -eps) {
        return vec![ccw];
    }
    if dists.iter().all(|&d| d <= eps) {
        return Vec::new();
    }

    // Rotate starting index to a strictly outside vertex so every inside chain has a clean entry & exit.
    let Some(start_out) = dists.iter().position(|&d| d < -eps) else {
        return vec![ccw];
    };

    struct Chain {
        pts: Vec<DVec2>, // pts[0] = entry on clip line, pts.last() = exit on clip line
    }
    let mut chains: Vec<Chain> = Vec::new();
    let mut active: Option<Vec<DVec2>> = None;

    for step in 0..m {
        let i = (start_out + step) % m;
        let j = (i + 1) % m;
        let a = ccw[i];
        let b = ccw[j];
        let da = dists[i];
        let db = dists[j];
        let a_in = da >= -eps;
        let b_in = db >= -eps;

        if !a_in && b_in {
            // Entering half-plane
            let t = (da / (da - db)).clamp(0.0, 1.0);
            let entry = a.lerp(b, t);
            let mut ch = vec![entry];
            if entry.distance(b) > 1e-6 {
                ch.push(b);
            }
            active = Some(ch);
        } else if a_in && b_in {
            if let Some(ch) = active.as_mut() {
                if ch.last().map(|p| p.distance(b) > 1e-6).unwrap_or(true) {
                    ch.push(b);
                }
            }
        } else if a_in && !b_in {
            // Exiting half-plane
            let t = (da / (da - db)).clamp(0.0, 1.0);
            let exit = a.lerp(b, t);
            if let Some(mut ch) = active.take() {
                if ch.last().map(|p| p.distance(exit) > 1e-6).unwrap_or(true) {
                    ch.push(exit);
                }
                if ch.len() >= 2 {
                    chains.push(Chain { pts: ch });
                }
            }
        }
    }

    if chains.is_empty() {
        return Vec::new();
    }
    if chains.len() == 1 {
        let mut p = chains.pop().unwrap().pts;
        dedup_ring(&mut p, 1e-6);
        return if p.len() >= 3 && signed_area(&p).abs() > 1e-5 {
            vec![ensure_ccw(p)]
        } else {
            Vec::new()
        };
    }

    // Multiple chains: pair exit -> entry along clip line direction d_line = (n.y, -n.x)
    // (for CCW boundary, half-plane interior lies to the left of d_line).
    let d_line = DVec2::new(n.y, -n.x);
    let mut events: Vec<(f64, bool, usize)> = Vec::with_capacity(chains.len() * 2); // (proj, is_exit, chain_idx)
    for (ci, ch) in chains.iter().enumerate() {
        let entry = *ch.pts.first().unwrap();
        let exit = *ch.pts.last().unwrap();
        events.push((entry.dot(d_line), false, ci));
        events.push((exit.dot(d_line), true, ci));
    }
    events.sort_by(|a, b| a.0.partial_cmp(&b.0).unwrap_or(std::cmp::Ordering::Equal));

    // Map each chain's exit to the immediately following entry along d_line.
    let mut next_chain: Vec<Option<usize>> = vec![None; chains.len()];
    let mut idx = 0;
    while idx + 1 < events.len() {
        let (_, is_exit_0, c0) = events[idx];
        let (_, is_exit_1, c1) = events[idx + 1];
        if is_exit_0 && !is_exit_1 {
            next_chain[c0] = Some(c1);
            idx += 2;
        } else {
            idx += 1;
        }
    }

    let mut used = vec![false; chains.len()];
    let mut polys = Vec::new();
    for start in 0..chains.len() {
        if used[start] {
            continue;
        }
        let mut poly = Vec::new();
        let mut cur = start;
        for _ in 0..=chains.len() {
            if used[cur] {
                break;
            }
            used[cur] = true;
            poly.extend_from_slice(&chains[cur].pts);
            match next_chain[cur] {
                Some(nxt) => {
                    cur = nxt;
                    if cur == start {
                        break;
                    }
                }
                None => break,
            }
        }
        dedup_ring(&mut poly, 1e-6);
        if poly.len() >= 3 && signed_area(&poly).abs() > 1e-4 {
            polys.push(ensure_ccw(poly));
        }
    }
    polys
}

/// Inward offset of a CCW polygon with per-edge inset distances.
/// For convex polygons uses exact halfplane clipping; for general simple polygons uses mitered line intersection.
pub fn inset_ring(ring: &[DVec2], edge_insets: &[f64]) -> Option<Vec<DVec2>> {
    let ccw = ensure_ccw(ring.to_vec());
    let n = ccw.len();
    if n < 3 {
        return None;
    }
    let get_inset = |i: usize| -> f64 {
        if edge_insets.is_empty() {
            0.0
        } else if i < edge_insets.len() {
            edge_insets[i]
        } else {
            edge_insets[0]
        }
    };

    // Check if polygon is convex so we can use exact halfplane intersection.
    let is_convex = (0..n).all(|i| {
        let a = ccw[i];
        let b = ccw[(i + 1) % n];
        let c = ccw[(i + 2) % n];
        orient2d(to_coord(a), to_coord(b), to_coord(c)) >= -1e-9
    });

    if is_convex {
        let mut poly = ccw.clone();
        for i in 0..n {
            let p0 = ccw[i];
            let p1 = ccw[(i + 1) % n];
            let edge = p1 - p0;
            let len = edge.length();
            if len < 1e-9 {
                continue;
            }
            let inward = DVec2::new(-edge.y / len, edge.x / len);
            let shifted = p0 + inward * get_inset(i);
            poly = clip_polygon_halfplane(&poly, shifted, inward);
            if poly.len() < 3 {
                return None;
            }
        }
        return if signed_area(&poly) > 1e-4 {
            Some(poly)
        } else {
            None
        };
    }

    // General simple polygon mitered offset.
    let mut lines: Vec<(DVec2, DVec2)> = Vec::with_capacity(n);
    for i in 0..n {
        let p0 = ccw[i];
        let p1 = ccw[(i + 1) % n];
        let dir = (p1 - p0).normalize_or(DVec2::X);
        let inward = DVec2::new(-dir.y, dir.x);
        lines.push((p0 + inward * get_inset(i), dir));
    }

    let mut out = Vec::with_capacity(n);
    for i in 0..n {
        let (p_prev, d_prev) = lines[(i + n - 1) % n];
        let (p_curr, d_curr) = lines[i];
        let denom = d_prev.perp_dot(d_curr);
        if denom.abs() > 1e-9 {
            let t = (p_curr - p_prev).perp_dot(d_curr) / denom;
            out.push(p_prev + d_prev * t);
        } else {
            out.push(p_curr);
        }
    }
    dedup_ring(&mut out, 1e-5);
    if out.len() >= 3 && signed_area(&out) > 1e-4 {
        Some(ensure_ccw(out))
    } else {
        None
    }
}

/// Construct a rectangle aligned along a site edge `(p0 -> p1)` shifted inward by `setback`.
pub fn rect_along_edge(
    p0: DVec2,
    p1: DVec2,
    inward_normal: DVec2,
    setback: f64,
    t0: f64,
    t1: f64,
    depth: f64,
) -> Vec<DVec2> {
    let dir = p1 - p0;
    let n = inward_normal.normalize_or(DVec2::Y);
    let a = p0 + dir * t0 + n * setback;
    let b = p0 + dir * t1 + n * setback;
    let c = b + n * depth;
    let d = a + n * depth;
    ensure_ccw(vec![a, b, c, d])
}

/// Construct an L-shaped CCW footprint inside a local frame `(origin, u, v)`.
pub fn l_shape_ring(
    origin: DVec2,
    u: DVec2,
    v: DVec2,
    width: f64,
    depth: f64,
    wing_u: f64,
    wing_v: f64,
) -> Vec<DVec2> {
    let pt = |x: f64, y: f64| origin + u * x + v * y;
    ensure_ccw(vec![
        pt(0.0, 0.0),
        pt(width, 0.0),
        pt(width, wing_v),
        pt(wing_u, wing_v),
        pt(wing_u, depth),
        pt(0.0, depth),
    ])
}

/// Construct a U-shaped CCW footprint open toward `open_side` (`0=+u, 1=+v, 2=-u, 3=-v`).
pub fn u_shape_ring(
    origin: DVec2,
    u: DVec2,
    v: DVec2,
    width: f64,
    depth: f64,
    bar_depth: f64,
    open_side: u8,
) -> Vec<DVec2> {
    let pt = |x: f64, y: f64| origin + u * x + v * y;
    let b = bar_depth.min(width * 0.4).min(depth * 0.4);
    let pts = match open_side % 4 {
        // Open toward +u (east)
        0 => vec![
            pt(0.0, 0.0),
            pt(width, 0.0),
            pt(width, b),
            pt(b, b),
            pt(b, depth - b),
            pt(width, depth - b),
            pt(width, depth),
            pt(0.0, depth),
        ],
        // Open toward +v (north)
        1 => vec![
            pt(0.0, 0.0),
            pt(width, 0.0),
            pt(width, depth),
            pt(width - b, depth),
            pt(width - b, b),
            pt(b, b),
            pt(b, depth),
            pt(0.0, depth),
        ],
        // Open toward -u (west)
        2 => vec![
            pt(0.0, 0.0),
            pt(width, 0.0),
            pt(width, depth),
            pt(0.0, depth),
            pt(0.0, depth - b),
            pt(width - b, depth - b),
            pt(width - b, b),
            pt(0.0, b),
        ],
        // Open toward -v (south)
        _ => vec![
            pt(0.0, 0.0),
            pt(b, 0.0),
            pt(b, depth - b),
            pt(width - b, depth - b),
            pt(width - b, 0.0),
            pt(width, 0.0),
            pt(width, depth),
            pt(0.0, depth),
        ],
    };
    ensure_ccw(pts)
}

/// Construct a closed courtyard ring polygon (outer CCW + inner hole CW).
pub fn courtyard_ring_with_hole(outer: Vec<DVec2>, ring_depth: f64) -> Option<Polygon2D> {
    let ccw = ensure_ccw(outer);
    let hole = inset_ring(&ccw, &[ring_depth])?;
    Some(Polygon2D::with_holes(ccw, vec![hole]))
}

/// Minimum-area oriented bounding box from polygon edge directions.
pub fn compute_obb_2d(ring: &[DVec2]) -> Obb2D {
    if ring.len() < 2 {
        return Obb2D {
            center: ring.first().copied().unwrap_or(DVec2::ZERO),
            axis_u: DVec2::X,
            axis_v: DVec2::Y,
            width: 0.0,
            depth: 0.0,
            angle_deg: 0.0,
        };
    }
    let mut best_area = f64::INFINITY;
    let mut best = Obb2D {
        center: DVec2::ZERO,
        axis_u: DVec2::X,
        axis_v: DVec2::Y,
        width: 0.0,
        depth: 0.0,
        angle_deg: 0.0,
    };

    for i in 0..ring.len() {
        let e = ring[(i + 1) % ring.len()] - ring[i];
        if e.length_squared() < 1e-12 {
            continue;
        }
        let u = e.normalize();
        let v = DVec2::new(-u.y, u.x);
        let mut min_u = f64::INFINITY;
        let mut max_u = f64::NEG_INFINITY;
        let mut min_v = f64::INFINITY;
        let mut max_v = f64::NEG_INFINITY;
        for &p in ring {
            let pu = p.dot(u);
            let pv = p.dot(v);
            min_u = min_u.min(pu);
            max_u = max_u.max(pu);
            min_v = min_v.min(pv);
            max_v = max_v.max(pv);
        }
        let w = max_u - min_u;
        let d = max_v - min_v;
        let area = w * d;
        if area < best_area {
            best_area = area;
            let cu = (min_u + max_u) * 0.5;
            let cv = (min_v + max_v) * 0.5;
            best = Obb2D {
                center: u * cu + v * cv,
                axis_u: u,
                axis_v: v,
                width: w,
                depth: d,
                angle_deg: u.y.atan2(u.x).to_degrees(),
            };
        }
    }
    best
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn inset_and_courtyard_area() {
        let sq = vec![
            DVec2::new(0.0, 0.0),
            DVec2::new(100.0, 0.0),
            DVec2::new(100.0, 80.0),
            DVec2::new(0.0, 80.0),
        ];
        let inset = inset_ring(&sq, &[8.0, 12.0, 5.0, 6.0]).unwrap();
        // X spans [6, 88] = 82; Y spans [8, 75] = 67 => 5494
        assert!((signed_area(&inset) - 5494.0).abs() < 1e-3);

        let court = courtyard_ring_with_hole(sq, 15.0).unwrap();
        // 8000 - (70 * 50) = 4500
        assert!((court.area() - 4500.0).abs() < 1e-3);
    }

    #[test]
    fn u_shape_area_matches() {
        let u = u_shape_ring(DVec2::ZERO, DVec2::X, DVec2::Y, 60.0, 50.0, 14.0, 0);
        // 60*50 - (60-14)*(50-28) = 3000 - 46*22 = 1988
        assert!((signed_area(&u) - 1988.0).abs() < 1e-3);
    }
}
