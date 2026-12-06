use kurbo::Point;
use std::f64::consts::PI;

/// Drag-knife compensation:
/// Adjusts toolpaths to account for the blade offset (caster) of swivel drag knives.
#[derive(Debug, Clone)]
pub struct BladeCompensator {
    pub offset: f64,          // Blade offset in mm (e.g. 0.25 mm)
    pub angle_threshold: f64, // Min angle difference (radians) to trigger corner overcut + swivel arc
}

#[derive(Debug, Clone, Copy)]
struct Seg {
    p0: Point,
    p1: Point,
    len: f64,
    angle: f64,
    dir: (f64, f64),
}

fn signed_angle_diff(from: f64, to: f64) -> f64 {
    let mut diff = to - from;
    while diff > PI {
        diff -= 2.0 * PI;
    }
    while diff <= -PI {
        diff += 2.0 * PI;
    }
    diff
}

fn push_unique(out: &mut Vec<Point>, pt: Point) {
    if let Some(last) = out.last()
        && last.distance(pt) < 1e-6
    {
        return;
    }
    out.push(pt);
}

fn push_swivel_arc(out: &mut Vec<Point>, center: Point, radius: f64, a1: f64, a2: f64) {
    let diff = signed_angle_diff(a1, a2);
    let overcut = Point::new(center.x + radius * a1.cos(), center.y + radius * a1.sin());
    push_unique(out, overcut);

    // ~22.5 deg max step keeps swivel blade tip pinned at the corner vertex without cutting inward.
    let steps = (diff.abs() / (PI / 8.0)).ceil().max(2.0) as usize;
    for k in 1..=steps {
        let phi = a1 + diff * (k as f64 / steps as f64);
        let pt = Point::new(center.x + radius * phi.cos(), center.y + radius * phi.sin());
        push_unique(out, pt);
    }
}

fn tangent_offset_point(corner: Point, seg_in: &Seg, seg_out: &Seg, offset: f64) -> Point {
    let bx = seg_in.dir.0 + seg_out.dir.0;
    let by = seg_in.dir.1 + seg_out.dir.1;
    let blen = bx.hypot(by);
    let (ux, uy) = if blen > 1e-6 {
        (bx / blen, by / blen)
    } else {
        seg_out.dir
    };
    Point::new(corner.x + offset * ux, corner.y + offset * uy)
}

fn push_junction(
    out: &mut Vec<Point>,
    corner: Point,
    seg_in: &Seg,
    seg_out: &Seg,
    offset: f64,
    angle_threshold: f64,
) {
    let diff = signed_angle_diff(seg_in.angle, seg_out.angle);
    if diff.abs() > angle_threshold {
        push_swivel_arc(out, corner, offset, seg_in.angle, seg_out.angle);
    } else {
        push_unique(out, tangent_offset_point(corner, seg_in, seg_out, offset));
    }
}

impl BladeCompensator {
    pub fn new(offset: f64) -> Self {
        Self {
            offset,
            angle_threshold: 0.48, // ~27.5 deg: keeps 20-deg flattened curves silky smooth; triggers swivel on real corners (>=30 deg)
        }
    }

    /// Process a continuous polyline (series of connected points).
    pub fn process_path(&self, points: &[Point]) -> Vec<Point> {
        if points.len() < 2 || self.offset <= 0.005 {
            return points.to_vec();
        }

        // Strip consecutive duplicates first so micro-stubs never zero out edge vectors.
        let mut cleaned: Vec<Point> = Vec::with_capacity(points.len());
        for &pt in points {
            push_unique(&mut cleaned, pt);
        }
        if cleaned.len() < 2 {
            return points.to_vec();
        }

        let is_closed = points.len() >= 3 && cleaned[0].distance(*cleaned.last().unwrap()) < 0.2;
        if is_closed && cleaned.len() >= 3 && cleaned[0].distance(*cleaned.last().unwrap()) < 0.2 {
            // Only drop explicit duplicate/near-duplicate closing point when >= 3 unique edges remain.
            if cleaned.len() >= 4 {
                cleaned.pop();
            }
        }

        let make_seg = |a: Point, b: Point| -> Option<Seg> {
            let dx = b.x - a.x;
            let dy = b.y - a.y;
            let len = dx.hypot(dy);
            if len < 1e-6 {
                return None;
            }
            Some(Seg {
                p0: a,
                p1: b,
                len,
                angle: dy.atan2(dx),
                dir: (dx / len, dy / len),
            })
        };

        let m = cleaned.len();
        let mut segs: Vec<Seg> = Vec::with_capacity(m);
        for i in 0..m - 1 {
            if let Some(s) = make_seg(cleaned[i], cleaned[i + 1]) {
                segs.push(s);
            }
        }
        if is_closed && m >= 3 {
            if let Some(s) = make_seg(cleaned[m - 1], cleaned[0]) {
                segs.push(s);
            }
        }

        if segs.is_empty() {
            return points.to_vec();
        }

        let mut compensated: Vec<Point> = Vec::with_capacity(segs.len() * 2 + 8);
        let k = segs.len();

        if is_closed && k >= 3 {
            let close_diff = signed_angle_diff(segs[k - 1].angle, segs[0].angle);
            let start_pt = if close_diff.abs() > self.angle_threshold {
                // Sharp start corner: enter at P0 so initial swivel happens on the cut line,
                // then loop closure cuts back through P0 and past the alignment zone.
                segs[0].p0
            } else {
                tangent_offset_point(segs[0].p0, &segs[k - 1], &segs[0], self.offset)
            };
            push_unique(&mut compensated, start_pt);

            for i in 0..k - 1 {
                push_junction(
                    &mut compensated,
                    segs[i].p1,
                    &segs[i],
                    &segs[i + 1],
                    self.offset,
                    self.angle_threshold,
                );
            }

            // Close through vertex 0 with swivel arc if sharp, plus slight overlap along seg 0
            // so initial blade alignment never leaves an uncut vinyl tab.
            push_junction(
                &mut compensated,
                segs[0].p0,
                &segs[k - 1],
                &segs[0],
                self.offset,
                self.angle_threshold,
            );
            let lead_overlap = self.offset.min(segs[0].len * 0.5);
            let close_finish = Point::new(
                segs[0].p0.x + (self.offset + lead_overlap) * segs[0].dir.0,
                segs[0].p0.y + (self.offset + lead_overlap) * segs[0].dir.1,
            );
            push_unique(&mut compensated, close_finish);
        } else {
            // Open path: start at p0, compensate every interior junction, finish past final endpoint.
            push_unique(&mut compensated, segs[0].p0);
            for i in 0..k - 1 {
                push_junction(
                    &mut compensated,
                    segs[i].p1,
                    &segs[i],
                    &segs[i + 1],
                    self.offset,
                    self.angle_threshold,
                );
            }
            let last = &segs[k - 1];
            let final_pt = Point::new(
                last.p1.x + self.offset * last.dir.0,
                last.p1.y + self.offset * last.dir.1,
            );
            push_unique(&mut compensated, final_pt);
        }

        compensated
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn dist_to_segment(p: Point, a: Point, b: Point) -> f64 {
        let dx = b.x - a.x;
        let dy = b.y - a.y;
        let len_sq = dx * dx + dy * dy;
        if len_sq <= 1e-12 {
            return p.distance(a);
        }
        let t = (((p.x - a.x) * dx + (p.y - a.y) * dy) / len_sq).clamp(0.0, 1.0);
        p.distance(Point::new(a.x + t * dx, a.y + t * dy))
    }

    #[test]
    fn test_zero_offset_returns_unchanged() {
        let comp = BladeCompensator::new(0.0);
        let sq = vec![
            Point::new(0.0, 0.0),
            Point::new(10.0, 0.0),
            Point::new(10.0, 10.0),
        ];
        assert_eq!(comp.process_path(&sq), sq);
    }

    #[test]
    fn test_closed_square_has_overcuts_and_circular_swivel_arcs() {
        let r = 0.25;
        let comp = BladeCompensator::new(r);
        let sq = vec![
            Point::new(2.0, 2.0),
            Point::new(12.0, 2.0),
            Point::new(12.0, 12.0),
            Point::new(2.0, 12.0),
            Point::new(2.0, 2.0),
        ];
        let out = comp.process_path(&sq);

        // Must emit overcut at (12 + r, 2) and circular swivel arc around (12, 2) staying on radius r.
        assert!(
            out.iter().any(|p| (p.x - (12.0 + r)).abs() < 1e-6 && (p.y - 2.0).abs() < 1e-6),
            "expected +X overcut at (12.25, 2)"
        );
        let corner = Point::new(12.0, 2.0);
        let arc_pts: Vec<Point> = out
            .iter()
            .copied()
            .filter(|p| p.distance(corner) <= r + 1e-6 && p.x > 12.0 - 1e-6 && p.y > 2.0 - 1e-6)
            .collect();
        assert!(
            arc_pts.len() >= 4,
            "expected circular swivel arc with multiple points around corner (got {})",
            arc_pts.len()
        );
        for p in &arc_pts {
            assert!(
                (p.distance(corner) - r).abs() < 1e-6,
                "swivel arc point {:?} drifted off radius {} from {:?}",
                p,
                r,
                corner
            );
        }

        // Final point cuts past (2.0, 2.0) along +X to close the start alignment seam cleanly.
        let last = out.last().unwrap();
        assert!(last.x > 2.0 + r && (last.y - 2.0).abs() < 1e-6);
    }

    #[test]
    fn test_acute_corner_swivel_never_cuts_through_vertex() {
        let r = 0.45;
        let comp = BladeCompensator::new(r);
        // 150-degree hairpin turn (star / 'V' tip at (20, 10))
        let angle_out = 150.0_f64.to_radians();
        let p0 = Point::new(10.0, 10.0);
        let corner = Point::new(20.0, 10.0);
        let p2 = Point::new(20.0 + 10.0 * angle_out.cos(), 10.0 + 10.0 * angle_out.sin());
        let out = comp.process_path(&[p0, corner, p2]);

        // Verify consecutive segments along the swivel region stay near radius r, never slicing through `corner`.
        let near_corner: Vec<Point> = out
            .iter()
            .copied()
            .filter(|p| p.distance(corner) <= r + 1e-4)
            .collect();
        assert!(near_corner.len() >= 6, "expected smooth multi-step swivel around acute tip");
        for win in near_corner.windows(2) {
            let d = dist_to_segment(corner, win[0], win[1]);
            assert!(
                d >= r * 0.90,
                "swivel chord {:?}->{:?} sliced too close to corner {:?} (d={} < 0.9*r)",
                win[0],
                win[1],
                corner,
                d
            );
        }
    }

    #[test]
    fn test_smooth_circle_uses_tangent_offset_with_one_point_per_vertex() {
        let r = 0.30;
        let radius = 20.0;
        let center = Point::new(30.0, 30.0);
        let n = 48usize; // 7.5 deg/step -> well below 25 deg threshold
        let circle: Vec<Point> = (0..=n)
            .map(|i| {
                let a = 2.0 * PI * (i as f64) / (n as f64);
                Point::new(center.x + radius * a.cos(), center.y + radius * a.sin())
            })
            .collect();

        let comp = BladeCompensator::new(r);
        let out = comp.process_path(&circle);

        // Must NOT bloat point count with corner swivel arcs on smooth curves.
        assert!(
            out.len() <= n + 4,
            "smooth curve should stay compact (~1 pt/vertex), got {} pts",
            out.len()
        );

        // Exact drag-knife carriage path for circle R is radius sqrt(R^2 + r^2) (> R).
        let expected_carriage_r = radius.hypot(r);
        for p in &out[..out.len() - 1] {
            let d = p.distance(center);
            assert!(
                (d - expected_carriage_r).abs() < 0.08,
                "circle carriage point radius {} expected ~{} (not uncompensated {})",
                d,
                expected_carriage_r,
                radius
            );
        }
    }

    #[test]
    fn test_duplicate_closing_endpoints_still_compensate_closure() {
        let r = 0.25;
        let comp = BladeCompensator::new(r);
        let tri = vec![
            Point::new(5.0, 5.0),
            Point::new(15.0, 5.0),
            Point::new(10.0, 15.0),
            Point::new(5.0, 5.0),
            Point::new(5.0, 5.0), // duplicate closing endpoint
        ];
        let out = comp.process_path(&tri);
        let close_overcuts = out
            .iter()
            .filter(|p| p.distance(Point::new(5.0, 5.0)) <= r + 0.2)
            .count();
        assert!(
            close_overcuts >= 3,
            "expected closing swivel arc around (5,5) even with duplicate endpoint"
        );
    }

    #[test]
    fn test_thirty_degree_corner_swivels_while_twenty_degree_curve_stays_one_point() {
        let r = 0.30;
        let comp = BladeCompensator::new(r);

        // 30-degree corner (> 27.5 deg threshold) triggers overcut + swivel arc.
        let bend30 = 30.0_f64.to_radians();
        let out30 = comp.process_path(&[
            Point::new(0.0, 0.0),
            Point::new(10.0, 0.0),
            Point::new(10.0 + 10.0 * bend30.cos(), 10.0 * bend30.sin()),
        ]);
        assert!(
            out30.len() >= 5,
            "expected 30-deg corner to emit overcut + swivel arc (>= 5 pts), got {}",
            out30.len()
        );

        // 20-degree flattened Bezier chord (< 27.5 deg threshold) stays 1 tangent-offset point.
        let bend20 = 20.0_f64.to_radians();
        let out20 = comp.process_path(&[
            Point::new(0.0, 0.0),
            Point::new(10.0, 0.0),
            Point::new(10.0 + 10.0 * bend20.cos(), 10.0 * bend20.sin()),
        ]);
        assert_eq!(out20.len(), 3, "20-deg flattened curve bend should emit 1 point per vertex");
    }
}
