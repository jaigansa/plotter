//! HP-GL (Hewlett-Packard Graphics Language) Generator for Redsail Vinyl Cutters
//! Standard resolution: 1016 DPI (40 units / mm, 0.025 mm per step)

use std::cmp::max;

pub const STEPS_PER_MM: f64 = 40.0;

/// Default max straight-segment length for curve tessellation (mm).
/// 0.3–0.5 mm recommended for smooth vinyl cutting.
#[allow(dead_code)]
pub const DEFAULT_MAX_SEGMENT_MM: f64 = 0.3;

/// Default polyline simplification error bound in mm (1 plotter step = 0.025 mm at 1016 DPI).
pub const DEFAULT_PLOTTER_SIMPLIFY_MM: f64 = 0.025;

/// A point in millimeter space, used for curve tessellation.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CurvePoint {
    pub x: f64,
    pub y: f64,
}

pub struct HpglBuilder {
    buffer: String,
    current_pen_down: bool,
    last_x: Option<i32>,
    last_y: Option<i32>,
}

impl HpglBuilder {
    pub fn new() -> Self {
        let mut builder = Self {
            buffer: String::new(),
            current_pen_down: false,
            last_x: None,
            last_y: None,
        };

        // Redsail Easy Cut Studio 6 dialect (SKILL.md slot 86):
        // Emit only `IN;PA;PU;` — never emit `SP`, `VS`, or `FS` (no-ops / panel-controlled).
        builder.buffer.push_str("IN;PA;PU;");
        builder
    }

    /// Pen Up move (rapid travel without cutting).
    /// Clamps negative coordinates to `0` and deduplicates identical coordinates.
    pub fn pen_up(&mut self, x: i32, y: i32) {
        let x = x.max(0);
        let y = y.max(0);
        let was_down = self.current_pen_down;
        self.current_pen_down = false;
        if was_down || self.last_x != Some(x) || self.last_y != Some(y) {
            self.buffer.push_str(&format!("PU{},{};", x, y));
            self.last_x = Some(x);
            self.last_y = Some(y);
        }
    }

    /// Explicitly raise blade in place without any coordinate motion
    /// Emits `PU<x>,<y>;` using the last known position (contract-compliant form).
    pub fn pen_up_in_place(&mut self) {
        if self.current_pen_down {
            if let (Some(x), Some(y)) = (self.last_x, self.last_y) {
                self.buffer.push_str(&format!("PU{},{};", x, y));
            } else {
                self.buffer.push_str("PU0,0;");
            }
            self.current_pen_down = false;
        }
    }

    /// Pen Down cut (cutting line to destination).
    /// Clamps negative coordinates to `0` and deduplicates zero-delta consecutive points.
    pub fn pen_down(&mut self, x: i32, y: i32) {
        let x = x.max(0);
        let y = y.max(0);
        if self.last_x == Some(x) && self.last_y == Some(y) {
            return;
        }
        self.buffer.push_str(&format!("PD{},{};", x, y));
        self.current_pen_down = true;
        self.last_x = Some(x);
        self.last_y = Some(y);
    }

    /// Complete cut job, return to origin (0,0) with blade up, and issue `PG;` (SKILL.md slot 10).
    pub fn finish(mut self) -> String {
        self.current_pen_down = false;
        self.buffer.push_str("PU0,0;PG;");
        self.last_x = Some(0);
        self.last_y = Some(0);
        self.buffer
    }
}

/// Convert millimeters to Redsail cutter step coordinates (`1016` steps/inch = `40` steps/mm).
/// Clamps negative coordinates to `0` per SKILL.md coordinate contract.
pub fn mm_to_plotter(mm: f64) -> i32 {
    ((mm * STEPS_PER_MM).round() as i32).max(0)
}

// ----------------------------------------------------------------
// Curve tessellation (ported from redsail-curve-cutter skill)
// ----------------------------------------------------------------

/// Approximate a circular arc as a polyline.
/// Angles in radians. `end_angle > start_angle` (CCW).
/// Segment count derived from arc length / `max_segment_mm`.
#[allow(dead_code)]
pub fn tessellate_arc(
    cx: f64,
    cy: f64,
    radius: f64,
    start_angle: f64,
    end_angle: f64,
    max_segment_mm: f64,
) -> Vec<CurvePoint> {
    let sweep = end_angle - start_angle;
    if sweep <= 0.0 || radius <= 0.0 {
        return Vec::new();
    }

    let arc_len = radius * sweep.abs();
    let n_segments = max(2, (arc_len / max_segment_mm).ceil() as usize);
    let step = sweep / n_segments as f64;

    (0..=n_segments)
        .map(|i| {
            let a = start_angle + step * i as f64;
            CurvePoint {
                x: cx + radius * a.cos(),
                y: cy + radius * a.sin(),
            }
        })
        .collect()
}

/// Approximate a cubic Bezier curve using adaptive de Casteljau subdivision.
/// Keeps subdividing until each segment is straight enough (max chord deviation
/// < 25% of `max_segment_mm`), then enforces a uniform segment length cap so no
/// segment exceeds `max_segment_mm`.
#[allow(dead_code)]
pub fn tessellate_bezier_cubic(
    p0: CurvePoint,
    p1: CurvePoint,
    p2: CurvePoint,
    p3: CurvePoint,
    max_segment_mm: f64,
) -> Vec<CurvePoint> {
    fn max_chord_deviation(pts: &[CurvePoint]) -> Option<f64> {
        if pts.len() < 3 {
            return Some(0.0);
        }
        let a = pts[0];
        let b = pts[pts.len() - 1];
        let dx = b.x - a.x;
        let dy = b.y - a.y;
        let length = (dx * dx + dy * dy).sqrt();
        if length <= 1e-9 {
            return None;
        }
        let mut max_d: f64 = 0.0;
        for p in &pts[1..pts.len() - 1] {
            let d = (dx * (a.y - p.y) - dy * (a.x - p.x)).abs() / length;
            max_d = max_d.max(d);
        }
        Some(max_d)
    }

    fn subdivide(
        pts: &[CurvePoint],
        max_segment_mm: f64,
        depth: usize,
    ) -> Vec<CurvePoint> {
        if depth > 20 {
            return pts.to_vec();
        }
        let p0 = pts[0];
        let p1 = pts[1];
        let p2 = pts[2];
        let p3 = pts[3];

        match max_chord_deviation(pts) {
            None => {
                // Endpoints coincide: collapse only if control points also coincide (not a teardrop loop)
                let spread = (p1.x - p0.x).hypot(p1.y - p0.y).max((p2.x - p0.x).hypot(p2.y - p0.y));
                if spread <= 1e-9 {
                    return vec![p0];
                }
            }
            Some(worst) if worst < max_segment_mm * 0.25 => {
                return vec![p0, p3];
            }
            Some(_) => {}
        }

        // de Casteljau split at t=0.5
        let p01 = CurvePoint {
            x: p0.x + (p1.x - p0.x) * 0.5,
            y: p0.y + (p1.y - p0.y) * 0.5,
        };
        let p12 = CurvePoint {
            x: p1.x + (p2.x - p1.x) * 0.5,
            y: p1.y + (p2.y - p1.y) * 0.5,
        };
        let p23 = CurvePoint {
            x: p2.x + (p3.x - p2.x) * 0.5,
            y: p2.y + (p3.y - p2.y) * 0.5,
        };
        let p012 = CurvePoint {
            x: p01.x + (p12.x - p01.x) * 0.5,
            y: p01.y + (p12.y - p01.y) * 0.5,
        };
        let p123 = CurvePoint {
            x: p12.x + (p23.x - p12.x) * 0.5,
            y: p12.y + (p23.y - p12.y) * 0.5,
        };
        let p0123 = CurvePoint {
            x: p012.x + (p123.x - p012.x) * 0.5,
            y: p012.y + (p123.y - p012.y) * 0.5,
        };

        let left = subdivide(&[p0, p01, p012, p0123], max_segment_mm, depth + 1);
        let right = subdivide(&[p0123, p123, p23, p3], max_segment_mm, depth + 1);

        // Avoid duplicate join point
        let mut result = left;
        result.pop();
        result.extend(right);
        result
    }

    let raw = [p0, p1, p2, p3];
    let mut result = subdivide(&raw, max_segment_mm, 0);

    if result.len() < 2 {
        result = vec![p0, p3];
    }

    // Enforce max segment length via uniform resampling
    let mut final_pts = vec![result[0]];
    for &cur in result.iter().skip(1) {
        let prev = final_pts[final_pts.len() - 1];
        let dist = ((cur.x - prev.x).powi(2) + (cur.y - prev.y).powi(2)).sqrt();
        if dist > max_segment_mm {
            let n = (dist / max_segment_mm).ceil() as usize;
            for j in 1..=n {
                let t = j as f64 / n as f64;
                final_pts.push(CurvePoint {
                    x: prev.x + (cur.x - prev.x) * t,
                    y: prev.y + (cur.y - prev.y) * t,
                });
            }
        } else {
            final_pts.push(cur);
        }
    }
    final_pts
}

fn point_to_segment_distance(p: CurvePoint, a: CurvePoint, b: CurvePoint) -> f64 {
    let dx = b.x - a.x;
    let dy = b.y - a.y;
    let len_sq = dx * dx + dy * dy;
    if len_sq <= 1e-12 {
        return (p.x - a.x).hypot(p.y - a.y);
    }
    let t = (((p.x - a.x) * dx + (p.y - a.y) * dy) / len_sq).clamp(0.0, 1.0);
    let proj_x = a.x + t * dx;
    let proj_y = a.y + t * dy;
    (p.x - proj_x).hypot(p.y - proj_y)
}

/// Simplify a polyline using bounded-error Douglas-Peucker so redundant collinear and
/// sub-step micro-segments do not saturate the 9600-baud link while preserving sharp
/// corners and closed loops within `max_error_mm`.
pub fn simplify_curve_points(pts: &[CurvePoint], max_error_mm: f64) -> Vec<CurvePoint> {
    let n = pts.len();
    if n <= 2 || max_error_mm <= 0.0 {
        return pts.to_vec();
    }

    let mut keep = vec![false; n];
    keep[0] = true;
    keep[n - 1] = true;

    let mut stack: Vec<(usize, usize)> = Vec::new();
    let endpoints_closed = (pts[0].x - pts[n - 1].x).hypot(pts[0].y - pts[n - 1].y) < 1e-6;

    if endpoints_closed && n >= 3 {
        let mut far_idx = 1;
        let mut far_dist = 0.0;
        for (i, p) in pts.iter().enumerate().take(n - 1).skip(1) {
            let d = (p.x - pts[0].x).hypot(p.y - pts[0].y);
            if d > far_dist {
                far_dist = d;
                far_idx = i;
            }
        }
        if far_dist > max_error_mm {
            keep[far_idx] = true;
            stack.push((0, far_idx));
            stack.push((far_idx, n - 1));
        }
    } else {
        stack.push((0, n - 1));
    }

    while let Some((start, end)) = stack.pop() {
        if end <= start + 1 {
            continue;
        }
        let a = pts[start];
        let b = pts[end];
        let mut max_idx = start + 1;
        let mut max_d = 0.0;
        for (i, &p) in pts.iter().enumerate().take(end).skip(start + 1) {
            let d = point_to_segment_distance(p, a, b);
            if d > max_d {
                max_d = d;
                max_idx = i;
            }
        }
        if max_d > max_error_mm {
            keep[max_idx] = true;
            stack.push((start, max_idx));
            stack.push((max_idx, end));
        }
    }

    pts.iter()
        .enumerate()
        .filter_map(|(i, &p)| keep[i].then_some(p))
        .collect()
}

/// Order paths greedily by nearest start point from `(0, 0)` to minimize pen-up travel
/// time between separate shapes while keeping each path's internal winding intact.
pub fn order_path_indices(endpoints: &[(CurvePoint, CurvePoint)]) -> Vec<usize> {
    let n = endpoints.len();
    let mut visited = vec![false; n];
    let mut order = Vec::with_capacity(n);
    let mut cur = CurvePoint { x: 0.0, y: 0.0 };

    for _ in 0..n {
        let mut best_idx = None;
        let mut best_dist_sq = f64::MAX;
        for (i, &(start, _)) in endpoints.iter().enumerate() {
            if visited[i] {
                continue;
            }
            let dx = start.x - cur.x;
            let dy = start.y - cur.y;
            let d_sq = dx * dx + dy * dy;
            if d_sq < best_dist_sq {
                best_dist_sq = d_sq;
                best_idx = Some(i);
            }
        }
        if let Some(idx) = best_idx {
            visited[idx] = true;
            order.push(idx);
            cur = endpoints[idx].1;
        }
    }

    order
}

impl HpglBuilder {
    /// Cut through a list of tessellated points as a polyline.
    /// Moves to the first point with pen up (unless already pen-down at that exact plotter step),
    /// then coalesces collinear integer steps before emitting pen-down commands.
    pub fn cut_curve(&mut self, pts: &[CurvePoint]) {
        if pts.is_empty() {
            return;
        }
        let mut qpts: Vec<(i32, i32)> = Vec::with_capacity(pts.len());
        for p in pts {
            let qx = mm_to_plotter(p.x).max(0);
            let qy = mm_to_plotter(p.y).max(0);
            if qpts.last().copied() != Some((qx, qy)) {
                qpts.push((qx, qy));
            }
        }
        if qpts.is_empty() {
            return;
        }

        // Collapse exact same-direction integer collinear segments (0 mm geometric error).
        let mut coalesced: Vec<(i32, i32)> = Vec::with_capacity(qpts.len());
        for pt in qpts {
            while coalesced.len() >= 2 {
                let a = coalesced[coalesced.len() - 2];
                let b = coalesced[coalesced.len() - 1];
                let dx1 = (b.0 - a.0) as i64;
                let dy1 = (b.1 - a.1) as i64;
                let dx2 = (pt.0 - b.0) as i64;
                let dy2 = (pt.1 - b.1) as i64;
                if dx1 * dy2 == dy1 * dx2 && (dx1 * dx2 + dy1 * dy2) > 0 {
                    coalesced.pop();
                } else {
                    break;
                }
            }
            coalesced.push(pt);
        }

        let (start_x, start_y) = coalesced[0];
        if !(self.current_pen_down && self.last_x == Some(start_x) && self.last_y == Some(start_y)) {
            self.pen_up(start_x, start_y);
        }
        for &(x, y) in &coalesced[1..] {
            self.pen_down(x, y);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_blade_lift_in_place_before_travel() {
        let mut builder = HpglBuilder::new();

        builder.pen_up(100, 100);
        builder.pen_down(200, 200);
        builder.pen_up(300, 300);

        let hpgl = builder.finish();
        assert!(hpgl.starts_with("IN;PA;PU;"));
        assert!(hpgl.contains("PD200,200;PU300,300;"));
        assert!(hpgl.ends_with("PU0,0;PG;"));
        assert!(!hpgl.contains("VS"));
        assert!(!hpgl.contains("FS"));
        assert!(!hpgl.contains("SP"));
        assert!(!hpgl.contains('!'));
    }

    #[test]
    fn test_explicit_pen_up_in_place() {
        let mut builder = HpglBuilder::new();

        builder.pen_up(10, 10);
        builder.pen_down(50, 50);
        builder.pen_up_in_place();

        let hpgl = builder.finish();
        assert!(hpgl.contains("PD50,50;PU50,50;"));
        assert!(hpgl.ends_with("PU0,0;PG;"));
        assert!(!hpgl.contains("SP"));
    }

    #[test]
    fn test_duplicate_point_and_negative_clamping() {
        let mut builder = HpglBuilder::new();

        builder.pen_up(-50, 10);
        builder.pen_down(20, -15);
        builder.pen_down(20, 0); // duplicate after clamp
        builder.pen_down(30, 30);

        let hpgl = builder.finish();
        assert!(hpgl.contains("PU0,10;"));
        assert_eq!(hpgl.matches("PD20,0;").count(), 1);
        assert!(hpgl.contains("PD20,0;PD30,30;"));
        assert_eq!(mm_to_plotter(-2.5), 0);
        assert_eq!(mm_to_plotter(25.4), 1016); // exact 1016 steps/inch
    }

    #[test]
    fn test_tessellate_arc_full_circle() {
        let arc = tessellate_arc(50.0, 50.0, 20.0, 0.0, 2.0 * std::f64::consts::PI, 0.3);
        assert!(arc.len() > 4, "circle should tessellate into multiple segments");
        // First and last points should be near each other (full circle closes)
        let first = &arc[0];
        let last = &arc[arc.len() - 1];
        let dist = ((first.x - last.x).powi(2) + (first.y - last.y).powi(2)).sqrt();
        assert!(dist < 1.0, "full circle should close, got gap {} mm", dist);
        // All points should be at radius ~20 from center
        for p in &arc {
            let r = ((p.x - 50.0).powi(2) + (p.y - 50.0).powi(2)).sqrt();
            assert!((r - 20.0).abs() < 0.01, "point not on radius 20: r={}", r);
        }
    }

    #[test]
    fn test_tessellate_arc_quarter() {
        let arc = tessellate_arc(0.0, 0.0, 10.0, 0.0, std::f64::consts::PI / 2.0, 0.5);
        assert_eq!(arc[0].x, 10.0);
        assert_eq!(arc[0].y, 0.0);
        // Last point should be at angle PI/2: (0, 10)
        let last = &arc[arc.len() - 1];
        assert!((last.x).abs() < 0.01, "quarter arc end x should be ~0, got {}", last.x);
        assert!((last.y - 10.0).abs() < 0.01, "quarter arc end y should be ~10, got {}", last.y);
    }

    #[test]
    fn test_tessellate_bezier_cubic_linear() {
        // Collinear control points should produce a straight line
        let pts = tessellate_bezier_cubic(
            CurvePoint { x: 0.0, y: 0.0 },
            CurvePoint { x: 10.0, y: 10.0 },
            CurvePoint { x: 20.0, y: 20.0 },
            CurvePoint { x: 30.0, y: 30.0 },
            5.0,
        );
        assert!(pts.len() >= 2);
        // All points should lie on y=x
        for p in &pts {
            assert!((p.x - p.y).abs() < 0.01, "point not on y=x: ({}, {})", p.x, p.y);
        }
    }

    #[test]
    fn test_tessellate_bezier_cubic_max_segment() {
        // A curved bezier with small max_segment should produce many segments
        let pts_fine = tessellate_bezier_cubic(
            CurvePoint { x: 0.0, y: 0.0 },
            CurvePoint { x: 0.0, y: 30.0 },
            CurvePoint { x: 30.0, y: 30.0 },
            CurvePoint { x: 30.0, y: 0.0 },
            1.0,
        );
        let pts_coarse = tessellate_bezier_cubic(
            CurvePoint { x: 0.0, y: 0.0 },
            CurvePoint { x: 0.0, y: 30.0 },
            CurvePoint { x: 30.0, y: 30.0 },
            CurvePoint { x: 30.0, y: 0.0 },
            10.0,
        );
        assert!(pts_fine.len() > pts_coarse.len(), "smaller max_segment should produce more points");
    }

    #[test]
    fn test_cut_curve_emits_pu_then_pd() {
        let mut builder = HpglBuilder::new();
        let pts = vec![
            CurvePoint { x: 10.0, y: 10.0 },
            CurvePoint { x: 20.0, y: 20.0 },
            CurvePoint { x: 30.0, y: 15.0 },
        ];
        builder.cut_curve(&pts);
        let hpgl = builder.finish();
        assert!(hpgl.starts_with("IN;PA;PU;"));
        assert!(hpgl.contains("PU400,400;"));
        assert!(hpgl.contains("PD800,800;"));
        assert!(hpgl.contains("PD1200,600;"));
        assert!(!hpgl.contains("VS"));
        assert!(!hpgl.contains("FS"));
        assert!(!hpgl.contains("SP"));
    }

    #[test]
    fn test_cut_curve_empty() {
        let mut builder = HpglBuilder::new();
        builder.cut_curve(&[]);
        let hpgl = builder.finish();
        assert_eq!(hpgl, "IN;PA;PU;PU0,0;PG;");
    }

    #[test]
    fn test_simplify_curve_points_reduces_dense_circle_and_keeps_corners() {
        // Dense 500-point circle of radius 20 mm (~0.25 mm raw segments)
        let dense_circle = tessellate_arc(50.0, 50.0, 20.0, 0.0, 2.0 * std::f64::consts::PI, DEFAULT_MAX_SEGMENT_MM);
        assert!(dense_circle.len() > 400);
        let simplified = simplify_curve_points(&dense_circle, DEFAULT_PLOTTER_SIMPLIFY_MM);
        assert!(
            simplified.len() < dense_circle.len() / 4,
            "expected substantial point reduction on 20mm circle ({} -> {})",
            dense_circle.len(),
            simplified.len()
        );
        // Every simplified point stays on the circle
        for p in &simplified {
            let r = (p.x - 50.0).hypot(p.y - 50.0);
            assert!((r - 20.0).abs() < 0.01);
        }

        // Sharp 90 deg corner with 0.1 mm legs is preserved at 0.025 mm tolerance
        let corner = vec![
            CurvePoint { x: 0.0, y: 0.0 },
            CurvePoint { x: 0.1, y: 0.0 },
            CurvePoint { x: 0.1, y: 0.1 },
        ];
        assert_eq!(simplify_curve_points(&corner, DEFAULT_PLOTTER_SIMPLIFY_MM).len(), 3);
    }

    #[test]
    fn test_order_path_indices_minimizes_inter_shape_travel() {
        let far = (
            CurvePoint { x: 150.0, y: 150.0 },
            CurvePoint { x: 160.0, y: 150.0 },
        );
        let near = (
            CurvePoint { x: 10.0, y: 10.0 },
            CurvePoint { x: 20.0, y: 10.0 },
        );
        let mid = (
            CurvePoint { x: 25.0, y: 12.0 },
            CurvePoint { x: 35.0, y: 12.0 },
        );
        assert_eq!(order_path_indices(&[far, mid, near]), vec![2, 1, 0]);
    }

    #[test]
    fn test_cut_curve_coalesces_collinear_steps_and_continues_touching_paths() {
        let mut builder = HpglBuilder::new();
        let seg1 = vec![
            CurvePoint { x: 0.0, y: 0.0 },
            CurvePoint { x: 5.0, y: 0.0 },
            CurvePoint { x: 10.0, y: 0.0 },
        ];
        let seg2 = vec![
            CurvePoint { x: 10.0, y: 0.0 },
            CurvePoint { x: 10.0, y: 5.0 },
        ];
        builder.cut_curve(&seg1);
        builder.cut_curve(&seg2);
        let hpgl = builder.finish();
        // Intermediate (200, 0) collinear point dropped; no extra PU400,0 lift between touching paths
        assert_eq!(hpgl, "IN;PA;PU;PU0,0;PD400,0;PD400,200;PU0,0;PG;");
    }
}
