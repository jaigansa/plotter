use crate::hpgl::{simplify_curve_points, CurvePoint};
use kurbo::Point;
use std::time::Instant;

/// Rotation constraint applied to a nestable part.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum RotationPolicy {
    #[default]
    Fixed0,
    #[cfg(test)]
    Orthogonal90,
}

impl RotationPolicy {
    pub fn angles_deg(self) -> Vec<f64> {
        match self {
            RotationPolicy::Fixed0 => vec![0.0],
            #[cfg(test)]
            RotationPolicy::Orthogonal90 => vec![0.0, 90.0, 180.0, 270.0],
        }
    }
}

/// Global sheet and packing configuration for multi-sheet 2D nesting.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct NestingConfig {
    pub sheet_width_mm: f64,
    pub sheet_height_mm: f64,
    pub sheet_margin_mm: f64,
    pub part_spacing_mm: f64,
    pub allow_nest_in_holes: bool,
    pub strip_mode: bool,
}

impl Default for NestingConfig {
    fn default() -> Self {
        Self {
            sheet_width_mm: 210.0,
            sheet_height_mm: 297.0,
            sheet_margin_mm: 5.0,
            part_spacing_mm: 2.0,
            allow_nest_in_holes: true,
            strip_mode: false,
        }
    }
}

/// Single vector path belonging to a nestable part.
#[derive(Debug, Clone)]
pub struct NestPath {
    pub points: Vec<Point>,
    pub is_closed: bool,
}

/// Input specification for one unique design/part to pack across sheets.
#[derive(Debug, Clone)]
pub struct NestPartInput {
    pub part_id: usize,
    pub label: String,
    pub paths: Vec<NestPath>,
    pub quantity: usize,
    pub rotation: RotationPolicy,
    pub scale_x: f64,
    pub scale_y: f64,
}

/// One placed instance of a part on a specific sheet.
#[derive(Debug, Clone)]
pub struct PlacedPart {
    pub source_part_id: usize,
    pub instance_index: usize,
    #[cfg_attr(not(test), allow(dead_code))]
    pub rotation_deg: f64,
    pub paths: Vec<Vec<Point>>,
    #[cfg_attr(not(test), allow(dead_code))]
    pub bounds_mm: (f64, f64, f64, f64),
}

/// One physical sheet produced by the nesting pass.
#[derive(Debug, Clone)]
pub struct NestedSheet {
    pub width_mm: f64,
    pub height_mm: f64,
    pub placed_parts: Vec<PlacedPart>,
    pub utilization_pct: f64,
    pub cut_done: bool,
}

/// Full output of `run_nesting`.
#[derive(Debug, Clone, Default)]
pub struct NestingResult {
    pub sheets: Vec<NestedSheet>,
    pub unplaced: Vec<(usize, String, usize)>,
    pub total_utilization_pct: f64,
    pub elapsed_ms: u128,
}

#[derive(Debug, Clone)]
struct PolyWithBbox {
    pts: Vec<Point>,
    bbox: (f64, f64, f64, f64),
}

impl PolyWithBbox {
    fn new(pts: Vec<Point>) -> Self {
        let bbox = points_bbox(&pts);
        Self { pts, bbox }
    }

    fn translated(&self, dx: f64, dy: f64) -> Self {
        let pts = self
            .pts
            .iter()
            .map(|p| Point::new(p.x + dx, p.y + dy))
            .collect();
        Self {
            pts,
            bbox: (
                self.bbox.0 + dx,
                self.bbox.1 + dy,
                self.bbox.2 + dx,
                self.bbox.3 + dy,
            ),
        }
    }
}

#[derive(Debug, Clone)]
struct PartVariant {
    angle_deg: f64,
    width_mm: f64,
    height_mm: f64,
    full_paths: Vec<Vec<Point>>,
    outer_polys: Vec<PolyWithBbox>,
    hole_polys: Vec<PolyWithBbox>,
    outer_area_mm2: f64,
}

#[derive(Debug, Clone)]
struct PlacedCollision {
    bbox: (f64, f64, f64, f64),
    outer_polys: Vec<PolyWithBbox>,
    hole_polys: Vec<PolyWithBbox>,
}

struct SheetWork {
    width_mm: f64,
    height_mm: f64,
    margin_mm: f64,
    used_min_x: f64,
    used_min_y: f64,
    used_area_mm2: f64,
    placed: Vec<PlacedPart>,
    collisions: Vec<PlacedCollision>,
}

/// Run multi-sheet 2D true-shape polygon nesting across the provided parts.
pub fn run_nesting(parts: &[NestPartInput], config: &NestingConfig) -> NestingResult {
    let start = Instant::now();
    let sheet_w = config.sheet_width_mm.max(10.0);
    let sheet_h = if config.strip_mode {
        50_000.0
    } else {
        config.sheet_height_mm.max(10.0)
    };
    let margin = config
        .sheet_margin_mm
        .max(0.0)
        .min((sheet_w.min(sheet_h) - 2.0).max(0.0) * 0.45);
    let spacing = config.part_spacing_mm.max(0.0);

    let printable_w = (sheet_w - 2.0 * margin).max(0.0);
    let printable_h = (sheet_h - 2.0 * margin).max(0.0);

    // Build precomputed rotation variants per unique part.
    struct PreparedPart {
        part_id: usize,
        label: String,
        quantity: usize,
        variants: Vec<PartVariant>,
        sort_area: f64,
    }

    let mut prepared: Vec<PreparedPart> = Vec::new();
    let mut unplaced: Vec<(usize, String, usize)> = Vec::new();

    for input in parts {
        if input.quantity == 0 || input.paths.is_empty() {
            continue;
        }
        let mut variants = Vec::new();
        for angle in input.rotation.angles_deg() {
            if let Some(v) = build_variant(&input.paths, input.scale_x, input.scale_y, angle) {
                variants.push(v);
            }
        }
        if variants.is_empty() {
            continue;
        }
        // Keep only variants that can physically fit inside printable sheet bounds.
        let fitting: Vec<PartVariant> = variants
            .into_iter()
            .filter(|v| v.width_mm <= printable_w + 1e-4 && v.height_mm <= printable_h + 1e-4)
            .collect();
        if fitting.is_empty() {
            unplaced.push((input.part_id, input.label.clone(), input.quantity));
            continue;
        }
        let sort_area = fitting
            .iter()
            .map(|v| v.outer_area_mm2.max(v.width_mm * v.height_mm * 0.5))
            .fold(0.0_f64, f64::max);
        prepared.push(PreparedPart {
            part_id: input.part_id,
            label: input.label.clone(),
            quantity: input.quantity,
            variants: fitting,
            sort_area,
        });
    }

    // Expand instances and sort largest-area-first (Decreasing Area BLF).
    struct InstanceRef {
        prep_idx: usize,
        instance_index: usize,
        sort_area: f64,
    }
    let mut instances = Vec::new();
    for (prep_idx, p) in prepared.iter().enumerate() {
        for inst in 1..=p.quantity {
            instances.push(InstanceRef {
                prep_idx,
                instance_index: inst,
                sort_area: p.sort_area,
            });
        }
    }
    instances.sort_by(|a, b| {
        b.sort_area
            .partial_cmp(&a.sort_area)
            .unwrap_or(std::cmp::Ordering::Equal)
            .then_with(|| a.prep_idx.cmp(&b.prep_idx))
            .then_with(|| a.instance_index.cmp(&b.instance_index))
    });

    let mut sheets: Vec<SheetWork> = Vec::new();

    for inst in instances {
        let part = &prepared[inst.prep_idx];
        let mut placed_ok = false;

        // Try existing sheets first.
        for s_idx in 0..sheets.len() {
            if let Some((variant_idx, pos)) = find_best_placement(
                &sheets[s_idx],
                &part.variants,
                spacing,
                config.allow_nest_in_holes,
            ) {
                commit_placement(
                    &mut sheets[s_idx],
                    part.part_id,
                    inst.instance_index,
                    &part.variants[variant_idx],
                    pos,
                    config.allow_nest_in_holes,
                );
                placed_ok = true;
                break;
            }
        }

        // Allocate a new sheet if needed (unless strip_mode already has sheet 0).
        if !placed_ok && (!config.strip_mode || sheets.is_empty()) {
            let mut new_sheet = SheetWork {
                width_mm: sheet_w,
                height_mm: sheet_h,
                margin_mm: margin,
                used_min_x: sheet_w - margin,
                used_min_y: sheet_h - margin,
                used_area_mm2: 0.0,
                placed: Vec::new(),
                collisions: Vec::new(),
            };
            if let Some((variant_idx, pos)) = find_best_placement(
                &new_sheet,
                &part.variants,
                spacing,
                config.allow_nest_in_holes,
            ) {
                commit_placement(
                    &mut new_sheet,
                    part.part_id,
                    inst.instance_index,
                    &part.variants[variant_idx],
                    pos,
                    config.allow_nest_in_holes,
                );
                sheets.push(new_sheet);
                placed_ok = true;
            }
        }

        if !placed_ok {
            if let Some(entry) = unplaced.iter_mut().find(|(id, _, _)| *id == part.part_id) {
                entry.2 += 1;
            } else {
                unplaced.push((part.part_id, part.label.clone(), 1));
            }
        }
    }

    let mut out_sheets = Vec::with_capacity(sheets.len());
    let mut sum_used_area = 0.0;
    let mut sum_printable_area = 0.0;

    for mut s in sheets.into_iter() {
        let final_h = if config.strip_mode {
            (s.height_mm - s.used_min_y + margin).max(20.0)
        } else {
            s.height_mm
        };
        if config.strip_mode && !s.placed.is_empty() {
            let dy = final_h - s.height_mm;
            for p in &mut s.placed {
                for path in &mut p.paths {
                    for pt in path {
                        pt.y += dy;
                    }
                }
                p.bounds_mm.1 += dy;
                p.bounds_mm.3 += dy;
            }
        }
        let p_area = ((s.width_mm - 2.0 * margin).max(1.0)) * ((final_h - 2.0 * margin).max(1.0));
        let util = ((s.used_area_mm2 / p_area) * 100.0).clamp(0.0, 100.0);
        sum_used_area += s.used_area_mm2;
        sum_printable_area += p_area;
        s.placed.sort_by_key(|p| (p.source_part_id, p.instance_index));
        out_sheets.push(NestedSheet {
            width_mm: s.width_mm,
            height_mm: final_h,
            placed_parts: s.placed,
            utilization_pct: util,
            cut_done: false,
        });
    }

    let total_utilization_pct = if sum_printable_area > 0.0 {
        ((sum_used_area / sum_printable_area) * 100.0).clamp(0.0, 100.0)
    } else {
        0.0
    };

    NestingResult {
        sheets: out_sheets,
        unplaced,
        total_utilization_pct,
        elapsed_ms: start.elapsed().as_millis(),
    }
}

fn build_variant(paths: &[NestPath], scale_x: f64, scale_y: f64, angle_deg: f64) -> Option<PartVariant> {
    let scale_x = if scale_x > 0.0 { scale_x } else { 1.0 };
    let scale_y = if scale_y > 0.0 { scale_y } else { 1.0 };
    let rad = angle_deg.to_radians();
    let (sin_a, cos_a) = rad.sin_cos();

    let mut transformed: Vec<(Vec<Point>, bool)> = Vec::new();
    let mut min_x = f64::MAX;
    let mut min_y = f64::MAX;
    let mut max_x = f64::MIN;
    let mut max_y = f64::MIN;

    for p in paths {
        if p.points.len() < 2 {
            continue;
        }
        let pts: Vec<Point> = p
            .points
            .iter()
            .map(|pt| {
                let sx = pt.x * scale_x;
                let sy = pt.y * scale_y;
                let rx = sx * cos_a - sy * sin_a;
                let ry = sx * sin_a + sy * cos_a;
                if rx < min_x {
                    min_x = rx;
                }
                if rx > max_x {
                    max_x = rx;
                }
                if ry < min_y {
                    min_y = ry;
                }
                if ry > max_y {
                    max_y = ry;
                }
                Point::new(rx, ry)
            })
            .collect();
        transformed.push((pts, p.is_closed));
    }

    if transformed.is_empty() || min_x > max_x || min_y > max_y {
        return None;
    }

    let width_mm = (max_x - min_x).max(0.1);
    let height_mm = (max_y - min_y).max(0.1);

    let full_paths: Vec<Vec<Point>> = transformed
        .iter()
        .map(|(pts, _)| {
            pts.iter()
                .map(|pt| Point::new(pt.x - min_x, pt.y - min_y))
                .collect()
        })
        .collect();

    // Extract simplified closed polygons for collision and hole detection.
    let mut closed_rings: Vec<(Vec<Point>, f64)> = Vec::new();
    for (idx, (_, is_closed)) in transformed.iter().enumerate() {
        if !*is_closed {
            continue;
        }
        let curve: Vec<CurvePoint> = full_paths[idx]
            .iter()
            .map(|p| CurvePoint { x: p.x, y: p.y })
            .collect();
        let simp = simplify_curve_points(&curve, 0.5);
        let mut ring: Vec<Point> = simp.into_iter().map(|p| Point::new(p.x, p.y)).collect();
        if ring.len() >= 2 && ring.first().unwrap().distance(*ring.last().unwrap()) < 1e-4 {
            ring.pop();
        }
        if ring.len() >= 3 {
            let area = polygon_area_abs(&ring);
            if area > 0.05 {
                closed_rings.push((ring, area));
            }
        }
    }

    // Separate outer boundaries from interior holes via containment parity.
    closed_rings.sort_by(|a, b| {
        b.1.partial_cmp(&a.1)
            .unwrap_or(std::cmp::Ordering::Equal)
    });

    let mut outer_polys = Vec::new();
    let mut hole_polys = Vec::new();
    let mut outer_area_mm2 = 0.0;

    for i in 0..closed_rings.len() {
        let sample = closed_rings[i].0[0];
        let mut depth = 0usize;
        for j in 0..i {
            if point_in_polygon(sample, &closed_rings[j].0) {
                depth += 1;
            }
        }
        if depth % 2 == 0 {
            outer_area_mm2 += closed_rings[i].1;
            outer_polys.push(PolyWithBbox::new(closed_rings[i].0.clone()));
        } else {
            outer_area_mm2 = (outer_area_mm2 - closed_rings[i].1).max(0.0);
            hole_polys.push(PolyWithBbox::new(closed_rings[i].0.clone()));
        }
    }

    // Fallback for open-only strokes: build convex hull of all points.
    if outer_polys.is_empty() {
        let all_pts: Vec<Point> = full_paths.iter().flatten().copied().collect();
        let mut hull = convex_hull(&all_pts);
        if hull.len() < 3 {
            hull = vec![
                Point::new(0.0, 0.0),
                Point::new(width_mm, 0.0),
                Point::new(width_mm, height_mm),
                Point::new(0.0, height_mm),
            ];
        }
        outer_area_mm2 = polygon_area_abs(&hull);
        outer_polys.push(PolyWithBbox::new(hull));
    }

    Some(PartVariant {
        angle_deg,
        width_mm,
        height_mm,
        full_paths,
        outer_polys,
        hole_polys,
        outer_area_mm2,
    })
}

fn find_best_placement(
    sheet: &SheetWork,
    variants: &[PartVariant],
    spacing: f64,
    allow_holes: bool,
) -> Option<(usize, Point)> {
    let margin = sheet.margin_mm;
    let max_x_limit = sheet.width_mm - margin;
    let max_y_limit = sheet.height_mm - margin;

    // Score tuple (minimized): (-sheet.used_min_y.min(y), -(y + variant.height_mm), -(x + variant.width_mm))
    // Packs starting from the bottom-right corner of the sheet (max_x_limit, max_y_limit),
    // filling right-to-left along each row and stacking upward while minimizing sheet height.
    let mut best: Option<(usize, Point, (f64, f64, f64))> = None;

    // 1. Collect interesting right-edge X and bottom-edge Y coordinates (bottom-right + neighbor alignment + hole interiors).
    let mut right_xs = vec![max_x_limit];
    let mut bottom_ys = vec![max_y_limit];
    for c in &sheet.collisions {
        right_xs.push(c.bbox.0 - spacing);
        right_xs.push(c.bbox.2);
        bottom_ys.push(c.bbox.1 - spacing);
        bottom_ys.push(c.bbox.3);
        if allow_holes {
            for h in &c.hole_polys {
                right_xs.push(h.bbox.2 - spacing);
                bottom_ys.push(h.bbox.3 - spacing);
            }
        }
    }

    // Add coarse grid scan coordinates over the active/reachable frontier so irregular curves pack into concavities.
    let scan_step = ((sheet.width_mm / 24.0).clamp(2.0, 12.0)).max(spacing.max(1.0));
    let reach_min_x = (sheet.used_min_x - spacing - scan_step).max(margin);
    let reach_min_y = (sheet.used_min_y - spacing - scan_step).max(margin);
    let mut gx = max_x_limit;
    while gx >= reach_min_x {
        right_xs.push(gx);
        gx -= scan_step;
    }
    let mut gy = max_y_limit;
    while gy >= reach_min_y {
        bottom_ys.push(gy);
        gy -= scan_step;
    }

    dedup_sorted(&mut right_xs, 0.25);
    dedup_sorted(&mut bottom_ys, 0.25);

    for (v_idx, variant) in variants.iter().enumerate() {
        let max_x = max_x_limit - variant.width_mm;
        let max_y = max_y_limit - variant.height_mm;
        if max_x < margin - 1e-6 || max_y < margin - 1e-6 {
            continue;
        }

        // Evaluate candidates sorted from bottom of sheet upward, then right-to-left.
        for &bottom_y in bottom_ys.iter().rev() {
            let y = bottom_y - variant.height_mm;
            if y < margin - 1e-6 {
                break;
            }
            if y > max_y + 1e-6 {
                continue;
            }
            let cand_neg_min_y = -sheet.used_min_y.min(y);
            if let Some((_, _, best_score)) = best
                && cand_neg_min_y > best_score.0 + 1e-4
            {
                break;
            }

            for &right_x in right_xs.iter().rev() {
                let x = right_x - variant.width_mm;
                if x < margin - 1e-6 {
                    break;
                }
                if x > max_x + 1e-6 {
                    continue;
                }
                let cand_score = (cand_neg_min_y, -(y + variant.height_mm), -(x + variant.width_mm));
                if let Some((_, _, best_score)) = best
                    && cand_score >= best_score
                {
                    continue;
                }

                if can_place_at(sheet, variant, x, y, spacing, allow_holes) {
                    // Slide down toward bottom of sheet and right locally for tight polygon contact.
                    let (sx, sy) = slide_tight(sheet, variant, x, y, spacing, allow_holes);
                    let score = (
                        -sheet.used_min_y.min(sy),
                        -(sy + variant.height_mm),
                        -(sx + variant.width_mm),
                    );
                    if best.is_none_or(|(_, _, bs)| score < bs) {
                        best = Some((v_idx, Point::new(sx, sy), score));
                    }
                    break;
                }
            }
        }
    }

    best.map(|(v_idx, pt, _)| (v_idx, pt))
}

fn slide_tight(
    sheet: &SheetWork,
    variant: &PartVariant,
    start_x: f64,
    start_y: f64,
    spacing: f64,
    allow_holes: bool,
) -> (f64, f64) {
    let mut x = start_x;
    let mut y = start_y;
    let margin = sheet.margin_mm;
    let max_x = (sheet.width_mm - margin - variant.width_mm).max(margin);
    let max_y = (sheet.height_mm - margin - variant.height_mm).max(margin);

    for step in [4.0, 1.0, 0.25] {
        while y < max_y - 1e-6
            && can_place_at(sheet, variant, x, (y + step).min(max_y), spacing, allow_holes)
        {
            y = (y + step).min(max_y);
        }
        while x < max_x - 1e-6
            && can_place_at(sheet, variant, (x + step).min(max_x), y, spacing, allow_holes)
        {
            x = (x + step).min(max_x);
        }
    }
    (x, y)
}

fn can_place_at(
    sheet: &SheetWork,
    variant: &PartVariant,
    ox: f64,
    oy: f64,
    spacing: f64,
    allow_holes: bool,
) -> bool {
    let cand_bbox = (ox, oy, ox + variant.width_mm, oy + variant.height_mm);
    if cand_bbox.0 < sheet.margin_mm - 1e-6
        || cand_bbox.1 < sheet.margin_mm - 1e-6
        || cand_bbox.2 > sheet.width_mm - sheet.margin_mm + 1e-6
        || cand_bbox.3 > sheet.height_mm - sheet.margin_mm + 1e-6
    {
        return false;
    }

    let cand_outers: Vec<PolyWithBbox> = variant
        .outer_polys
        .iter()
        .map(|p| p.translated(ox, oy))
        .collect();

    for placed in &sheet.collisions {
        if !bboxes_within_gap(cand_bbox, placed.bbox, spacing) {
            continue;
        }

        // Check if candidate fits cleanly inside one of `placed`'s interior holes.
        if allow_holes && !placed.hole_polys.is_empty() && fits_inside_any_hole(&cand_outers, &placed.hole_polys, spacing) {
            continue;
        }

        // Otherwise, verify no intersection and minimum spacing against all outer polygons of `placed`.
        for cp in &cand_outers {
            for pp in &placed.outer_polys {
                if !bboxes_within_gap(cp.bbox, pp.bbox, spacing) {
                    continue;
                }
                if polygons_collide_or_too_close(&cp.pts, &pp.pts, spacing) {
                    return false;
                }
            }
        }
    }

    true
}

fn fits_inside_any_hole(
    cand_outers: &[PolyWithBbox],
    holes: &[PolyWithBbox],
    spacing: f64,
) -> bool {
    'hole_loop: for hole in holes {
        for cp in cand_outers {
            if cp.bbox.0 < hole.bbox.0 + spacing - 1e-6
                || cp.bbox.1 < hole.bbox.1 + spacing - 1e-6
                || cp.bbox.2 > hole.bbox.2 - spacing + 1e-6
                || cp.bbox.3 > hole.bbox.3 - spacing + 1e-6
            {
                continue 'hole_loop;
            }
            for &pt in &cp.pts {
                if !point_in_polygon(pt, &hole.pts) {
                    continue 'hole_loop;
                }
            }
            if polygon_edges_intersect(&cp.pts, &hole.pts) {
                continue 'hole_loop;
            }
            if spacing > 1e-6 && min_polygon_distance(&cp.pts, &hole.pts) < spacing - 1e-6 {
                continue 'hole_loop;
            }
        }
        return true;
    }
    false
}

fn commit_placement(
    sheet: &mut SheetWork,
    part_id: usize,
    instance_index: usize,
    variant: &PartVariant,
    pos: Point,
    allow_holes: bool,
) {
    let placed_paths: Vec<Vec<Point>> = variant
        .full_paths
        .iter()
        .map(|path| {
            path.iter()
                .map(|p| Point::new(p.x + pos.x, p.y + pos.y))
                .collect()
        })
        .collect();
    let bounds = (
        pos.x,
        pos.y,
        pos.x + variant.width_mm,
        pos.y + variant.height_mm,
    );

    sheet.used_min_x = sheet.used_min_x.min(bounds.0);
    sheet.used_min_y = sheet.used_min_y.min(bounds.1);
    sheet.used_area_mm2 += variant.outer_area_mm2;

    let outer_polys: Vec<PolyWithBbox> = variant
        .outer_polys
        .iter()
        .map(|p| p.translated(pos.x, pos.y))
        .collect();
    let hole_polys: Vec<PolyWithBbox> = if allow_holes {
        variant
            .hole_polys
            .iter()
            .map(|p| p.translated(pos.x, pos.y))
            .collect()
    } else {
        Vec::new()
    };

    sheet.collisions.push(PlacedCollision {
        bbox: bounds,
        outer_polys,
        hole_polys,
    });
    sheet.placed.push(PlacedPart {
        source_part_id: part_id,
        instance_index,
        rotation_deg: variant.angle_deg,
        paths: placed_paths,
        bounds_mm: bounds,
    });
}

fn dedup_sorted(vals: &mut Vec<f64>, tol: f64) {
    vals.sort_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));
    let mut out: Vec<f64> = Vec::with_capacity(vals.len());
    for v in vals.iter().copied() {
        if out.last().is_none_or(|prev| (v - prev).abs() > tol) {
            out.push(v);
        }
    }
    *vals = out;
}

fn points_bbox(pts: &[Point]) -> (f64, f64, f64, f64) {
    let mut min_x = f64::MAX;
    let mut min_y = f64::MAX;
    let mut max_x = f64::MIN;
    let mut max_y = f64::MIN;
    for p in pts {
        if p.x < min_x {
            min_x = p.x;
        }
        if p.x > max_x {
            max_x = p.x;
        }
        if p.y < min_y {
            min_y = p.y;
        }
        if p.y > max_y {
            max_y = p.y;
        }
    }
    (min_x, min_y, max_x, max_y)
}

fn bboxes_within_gap(a: (f64, f64, f64, f64), b: (f64, f64, f64, f64), gap: f64) -> bool {
    a.2 + gap > b.0 - 1e-6
        && a.0 - gap < b.2 + 1e-6
        && a.3 + gap > b.1 - 1e-6
        && a.1 - gap < b.3 + 1e-6
}

fn polygon_area_abs(pts: &[Point]) -> f64 {
    if pts.len() < 3 {
        return 0.0;
    }
    let mut sum = 0.0;
    for i in 0..pts.len() {
        let p0 = pts[i];
        let p1 = pts[(i + 1) % pts.len()];
        sum += p0.x * p1.y - p1.x * p0.y;
    }
    (sum * 0.5).abs()
}

pub(crate) fn point_in_polygon(pt: Point, poly: &[Point]) -> bool {
    if poly.len() < 3 {
        return false;
    }
    let mut inside = false;
    let n = poly.len();
    let mut j = n - 1;
    for i in 0..n {
        let pi = poly[i];
        let pj = poly[j];
        if ((pi.y > pt.y) != (pj.y > pt.y))
            && (pt.x < (pj.x - pi.x) * (pt.y - pi.y) / (pj.y - pi.y + 1e-18) + pi.x)
        {
            inside = !inside;
        }
        j = i;
    }
    inside
}

fn segments_intersect(a1: Point, a2: Point, b1: Point, b2: Point) -> bool {
    let ccw = |p1: Point, p2: Point, p3: Point| -> f64 {
        (p2.x - p1.x) * (p3.y - p1.y) - (p2.y - p1.y) * (p3.x - p1.x)
    };
    let d1 = ccw(b1, b2, a1);
    let d2 = ccw(b1, b2, a2);
    let d3 = ccw(a1, a2, b1);
    let d4 = ccw(a1, a2, b2);

    if ((d1 > 1e-9 && d2 < -1e-9) || (d1 < -1e-9 && d2 > 1e-9))
        && ((d3 > 1e-9 && d4 < -1e-9) || (d3 < -1e-9 && d4 > 1e-9))
    {
        return true;
    }
    false
}

fn polygon_edges_intersect(a: &[Point], b: &[Point]) -> bool {
    let na = a.len();
    let nb = b.len();
    for i in 0..na {
        let a1 = a[i];
        let a2 = a[(i + 1) % na];
        for j in 0..nb {
            let b1 = b[j];
            let b2 = b[(j + 1) % nb];
            if segments_intersect(a1, a2, b1, b2) {
                return true;
            }
        }
    }
    false
}

fn point_to_segment_dist_sq(p: Point, a: Point, b: Point) -> f64 {
    let vx = b.x - a.x;
    let vy = b.y - a.y;
    let len_sq = vx * vx + vy * vy;
    if len_sq <= 1e-12 {
        let dx = p.x - a.x;
        let dy = p.y - a.y;
        return dx * dx + dy * dy;
    }
    let t = (((p.x - a.x) * vx + (p.y - a.y) * vy) / len_sq).clamp(0.0, 1.0);
    let proj_x = a.x + t * vx;
    let proj_y = a.y + t * vy;
    let dx = p.x - proj_x;
    let dy = p.y - proj_y;
    dx * dx + dy * dy
}

fn segment_to_segment_dist_sq(a1: Point, a2: Point, b1: Point, b2: Point) -> f64 {
    if segments_intersect(a1, a2, b1, b2) {
        return 0.0;
    }
    point_to_segment_dist_sq(a1, b1, b2)
        .min(point_to_segment_dist_sq(a2, b1, b2))
        .min(point_to_segment_dist_sq(b1, a1, a2))
        .min(point_to_segment_dist_sq(b2, a1, a2))
}

fn min_polygon_distance(a: &[Point], b: &[Point]) -> f64 {
    let na = a.len();
    let nb = b.len();
    let mut best_sq = f64::MAX;
    for i in 0..na {
        let a1 = a[i];
        let a2 = a[(i + 1) % na];
        for j in 0..nb {
            let b1 = b[j];
            let b2 = b[(j + 1) % nb];
            let d2 = segment_to_segment_dist_sq(a1, a2, b1, b2);
            if d2 < best_sq {
                best_sq = d2;
                if best_sq <= 1e-12 {
                    return 0.0;
                }
            }
        }
    }
    best_sq.sqrt()
}

fn has_interior_probe_inside(src: &[Point], target: &[Point]) -> bool {
    let n = src.len();
    for i in 0..n {
        let p0 = src[i];
        let p1 = src[(i + 1) % n];
        let dx = p1.x - p0.x;
        let dy = p1.y - p0.y;
        let len = dx.hypot(dy);
        if len < 1e-6 {
            continue;
        }
        let mx = (p0.x + p1.x) * 0.5;
        let my = (p0.y + p1.y) * 0.5;
        let eps = (len * 0.05).min(1e-3).max(1e-5);
        let nx = -dy / len * eps;
        let ny = dx / len * eps;
        let cands = [Point::new(mx + nx, my + ny), Point::new(mx - nx, my - ny)];
        for probe in cands {
            if point_in_polygon(probe, src) && point_in_polygon(probe, target) {
                return true;
            }
        }
    }
    false
}

fn polygons_collide_or_too_close(a: &[Point], b: &[Point], spacing: f64) -> bool {
    if point_in_polygon(a[0], b) || point_in_polygon(b[0], a) {
        return true;
    }
    if polygon_edges_intersect(a, b) {
        return true;
    }
    if has_interior_probe_inside(a, b) || has_interior_probe_inside(b, a) {
        return true;
    }
    if spacing > 1e-6 && min_polygon_distance(a, b) < spacing - 1e-6 {
        return true;
    }
    false
}

fn convex_hull(points: &[Point]) -> Vec<Point> {
    if points.len() < 3 {
        return points.to_vec();
    }
    let mut pts = points.to_vec();
    pts.sort_by(|a, b| {
        a.x.partial_cmp(&b.x)
            .unwrap_or(std::cmp::Ordering::Equal)
            .then_with(|| a.y.partial_cmp(&b.y).unwrap_or(std::cmp::Ordering::Equal))
    });
    pts.dedup_by(|a, b| a.distance(*b) < 1e-6);
    if pts.len() < 3 {
        return pts;
    }

    let cross = |o: Point, a: Point, b: Point| -> f64 {
        (a.x - o.x) * (b.y - o.y) - (a.y - o.y) * (b.x - o.x)
    };

    let mut lower = Vec::new();
    for &p in &pts {
        while lower.len() >= 2 && cross(lower[lower.len() - 2], lower[lower.len() - 1], p) <= 0.0 {
            lower.pop();
        }
        lower.push(p);
    }

    let mut upper = Vec::new();
    for &p in pts.iter().rev() {
        while upper.len() >= 2 && cross(upper[upper.len() - 2], upper[upper.len() - 1], p) <= 0.0 {
            upper.pop();
        }
        upper.push(p);
    }

    lower.pop();
    upper.pop();
    lower.extend(upper);
    lower
}

#[cfg(test)]
mod tests {
    use super::*;

    fn rect_path(w: f64, h: f64) -> NestPath {
        NestPath {
            points: vec![
                Point::new(0.0, 0.0),
                Point::new(w, 0.0),
                Point::new(w, h),
                Point::new(0.0, h),
                Point::new(0.0, 0.0),
            ],
            is_closed: true,
        }
    }

    #[test]
    fn test_multi_sheet_overflow_and_clearance() {
        let parts = vec![NestPartInput {
            part_id: 0,
            label: "Tile".to_string(),
            paths: vec![rect_path(90.0, 90.0)],
            quantity: 5,
            rotation: RotationPolicy::Fixed0,
            scale_x: 1.0,
            scale_y: 1.0,
        }];
        let cfg = NestingConfig {
            sheet_width_mm: 200.0,
            sheet_height_mm: 200.0,
            sheet_margin_mm: 5.0,
            part_spacing_mm: 4.0,
            allow_nest_in_holes: true,
            strip_mode: false,
        };
        // Printable = 190x190 -> max 2x2 = 4 tiles per sheet -> 5th goes to Sheet 2.
        let res = run_nesting(&parts, &cfg);
        assert!(res.unplaced.is_empty());
        assert_eq!(res.sheets.len(), 2);
        assert_eq!(res.sheets[0].placed_parts.len(), 4);
        assert_eq!(res.sheets[1].placed_parts.len(), 1);

        // Verify spacing >= 4.0 mm between every pair on sheet 0.
        let s0 = &res.sheets[0].placed_parts;
        for i in 0..s0.len() {
            for j in (i + 1)..s0.len() {
                let b0 = s0[i].bounds_mm;
                let b1 = s0[j].bounds_mm;
                let gap_x = (b0.0 - b1.2).max(b1.0 - b0.2);
                let gap_y = (b0.1 - b1.3).max(b1.1 - b0.3);
                assert!(
                    gap_x >= 3.99 || gap_y >= 3.99,
                    "parts {} and {} violated spacing: {:?} vs {:?}",
                    i,
                    j,
                    b0,
                    b1
                );
            }
        }
    }

    #[test]
    fn test_rotation_allows_narrow_slot_fit() {
        // Sheet printable width = 30mm, height = 100mm. Part is 80x20.
        let parts = vec![NestPartInput {
            part_id: 0,
            label: "Strip".to_string(),
            paths: vec![rect_path(80.0, 20.0)],
            quantity: 1,
            rotation: RotationPolicy::Fixed0,
            scale_x: 1.0,
            scale_y: 1.0,
        }];
        let cfg = NestingConfig {
            sheet_width_mm: 40.0,
            sheet_height_mm: 110.0,
            sheet_margin_mm: 5.0,
            part_spacing_mm: 2.0,
            allow_nest_in_holes: true,
            strip_mode: false,
        };
        let fixed_res = run_nesting(&parts, &cfg);
        assert_eq!(fixed_res.sheets.len(), 0);
        assert_eq!(fixed_res.unplaced.len(), 1);

        let mut rot_parts = parts;
        rot_parts[0].rotation = RotationPolicy::Orthogonal90;
        let rot_res = run_nesting(&rot_parts, &cfg);
        assert!(rot_res.unplaced.is_empty());
        assert_eq!(rot_res.sheets.len(), 1);
        assert_eq!(rot_res.sheets[0].placed_parts[0].rotation_deg, 90.0);
    }

    #[test]
    fn test_hole_nesting_places_small_part_inside_frame() {
        let outer = NestPath {
            points: vec![
                Point::new(0.0, 0.0),
                Point::new(80.0, 0.0),
                Point::new(80.0, 80.0),
                Point::new(0.0, 80.0),
                Point::new(0.0, 0.0),
            ],
            is_closed: true,
        };
        let inner_hole = NestPath {
            points: vec![
                Point::new(15.0, 15.0),
                Point::new(65.0, 15.0),
                Point::new(65.0, 65.0),
                Point::new(15.0, 65.0),
                Point::new(15.0, 15.0),
            ],
            is_closed: true,
        };
        let parts = vec![
            NestPartInput {
                part_id: 0,
                label: "Frame".to_string(),
                paths: vec![outer, inner_hole],
                quantity: 1,
                rotation: RotationPolicy::Fixed0,
                scale_x: 1.0,
                scale_y: 1.0,
            },
            NestPartInput {
                part_id: 1,
                label: "Insert".to_string(),
                paths: vec![rect_path(25.0, 25.0)],
                quantity: 1,
                rotation: RotationPolicy::Fixed0,
                scale_x: 1.0,
                scale_y: 1.0,
            },
        ];
        // Sheet 90x90 (printable 80x80): Insert can ONLY fit inside Frame's 50x50 hole!
        let cfg = NestingConfig {
            sheet_width_mm: 90.0,
            sheet_height_mm: 90.0,
            sheet_margin_mm: 5.0,
            part_spacing_mm: 2.0,
            allow_nest_in_holes: true,
            strip_mode: false,
        };
        let res = run_nesting(&parts, &cfg);
        assert!(res.unplaced.is_empty());
        assert_eq!(res.sheets.len(), 1);
        assert_eq!(res.sheets[0].placed_parts.len(), 2);
    }

    #[test]
    fn test_strip_mode_minimizes_sheet_height() {
        let parts = vec![NestPartInput {
            part_id: 0,
            label: "Badge".to_string(),
            paths: vec![rect_path(50.0, 30.0)],
            quantity: 4,
            rotation: RotationPolicy::Fixed0,
            scale_x: 1.0,
            scale_y: 1.0,
        }];
        let cfg = NestingConfig {
            sheet_width_mm: 120.0, // printable 110 -> 2 badges wide (50 + 2 + 50 = 102)
            sheet_height_mm: 297.0,
            sheet_margin_mm: 5.0,
            part_spacing_mm: 2.0,
            allow_nest_in_holes: true,
            strip_mode: true,
        };
        let res = run_nesting(&parts, &cfg);
        assert!(res.unplaced.is_empty());
        assert_eq!(res.sheets.len(), 1);
        // 2 rows of 30mm + 2mm gap + 10mm top/bottom margin = 72mm!
        assert!(
            (res.sheets[0].height_mm - 72.0).abs() < 1.0,
            "expected ~72 mm strip height, got {}",
            res.sheets[0].height_mm
        );
        // Strip parts should still sit anchored at the bottom-right of the trimmed strip.
        assert!(
            (res.sheets[0].placed_parts[0].bounds_mm.2 - (res.sheets[0].width_mm - 5.0)).abs()
                < 1e-3,
            "expected first strip part right at {}, got {:?}",
            res.sheets[0].width_mm - 5.0,
            res.sheets[0].placed_parts[0].bounds_mm
        );
        assert!(
            (res.sheets[0].placed_parts[0].bounds_mm.3 - (res.sheets[0].height_mm - 5.0)).abs()
                < 1e-3,
            "expected first strip part bottom at {}, got {:?}",
            res.sheets[0].height_mm - 5.0,
            res.sheets[0].placed_parts[0].bounds_mm
        );
    }

    #[test]
    fn test_parts_start_at_bottom_right_of_sheet() {
        let parts = vec![NestPartInput {
            part_id: 0,
            label: "Box".to_string(),
            paths: vec![rect_path(40.0, 30.0)],
            quantity: 3,
            rotation: RotationPolicy::Fixed0,
            scale_x: 1.0,
            scale_y: 1.0,
        }];
        let cfg = NestingConfig {
            sheet_width_mm: 100.0, // printable x = 5..95 -> 2 boxes wide in bottom row, 3rd stacks above on right
            sheet_height_mm: 200.0,
            sheet_margin_mm: 5.0,
            part_spacing_mm: 2.0,
            allow_nest_in_holes: true,
            strip_mode: false,
        };
        let res = run_nesting(&parts, &cfg);
        assert!(res.unplaced.is_empty());
        assert_eq!(res.sheets.len(), 1);
        let placed = &res.sheets[0].placed_parts;
        assert_eq!(placed.len(), 3);
        // Box 0 starts at bottom-right (max_x = 95, max_y = 195 -> min_x = 55, min_y = 165).
        assert!((placed[0].bounds_mm.2 - 95.0).abs() < 1e-3);
        assert!((placed[0].bounds_mm.3 - 195.0).abs() < 1e-3);
        // Box 1 sits immediately to its left on the bottom margin (max_x = 55 - 2 = 53, max_y = 195).
        assert!((placed[1].bounds_mm.2 - 53.0).abs() < 1e-3);
        assert!((placed[1].bounds_mm.3 - 195.0).abs() < 1e-3);
        // Box 2 stacks above on the right edge (max_x = 95, max_y = 165 - 2 = 163).
        assert!((placed[2].bounds_mm.2 - 95.0).abs() < 1e-3);
        assert!((placed[2].bounds_mm.3 - 163.0).abs() < 1e-3);
    }

    #[test]
    fn test_zero_spacing_disallows_identical_overlap() {
        let parts = vec![NestPartInput {
            part_id: 0,
            label: "ZeroGap".to_string(),
            paths: vec![rect_path(40.0, 40.0)],
            quantity: 2,
            rotation: RotationPolicy::Fixed0,
            scale_x: 1.0,
            scale_y: 1.0,
        }];
        let cfg = NestingConfig {
            sheet_width_mm: 100.0,
            sheet_height_mm: 100.0,
            sheet_margin_mm: 5.0,
            part_spacing_mm: 0.0,
            allow_nest_in_holes: true,
            strip_mode: false,
        };
        let res = run_nesting(&parts, &cfg);
        assert!(res.unplaced.is_empty());
        assert_eq!(res.sheets.len(), 1);
        let b0 = res.sheets[0].placed_parts[0].bounds_mm;
        let b1 = res.sheets[0].placed_parts[1].bounds_mm;
        let overlap_x = (b0.2 - b1.0).min(b1.2 - b0.0);
        let overlap_y = (b0.3 - b1.1).min(b1.3 - b0.1);
        assert!(
            overlap_x <= 1e-4 || overlap_y <= 1e-4,
            "zero-spacing parts overlapped: {:?} vs {:?}",
            b0,
            b1
        );
    }

    #[test]
    fn test_non_uniform_scale() {
        let parts = vec![NestPartInput {
            part_id: 0,
            label: "Stretched".to_string(),
            paths: vec![rect_path(20.0, 10.0)],
            quantity: 1,
            rotation: RotationPolicy::Fixed0,
            scale_x: 2.0,
            scale_y: 3.0,
        }];
        let cfg = NestingConfig::default();
        let res = run_nesting(&parts, &cfg);
        assert_eq!(res.sheets.len(), 1);
        let b = res.sheets[0].placed_parts[0].bounds_mm;
        assert!((b.2 - b.0 - 40.0).abs() < 1e-3);
        assert!((b.3 - b.1 - 30.0).abs() < 1e-3);
    }
}
