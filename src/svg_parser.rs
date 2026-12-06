use crate::hpgl::{simplify_curve_points, CurvePoint};
use kurbo::{Affine, BezPath, Circle, Ellipse, Line, PathEl, Point, Rect, Shape, Vec2};
use roxmltree::{Document, Node};
use std::collections::HashMap;

/// A single cut path extracted from an SVG shape or path element
#[derive(Debug, Clone, PartialEq)]
pub struct SvgPathItem {
    pub id: String,
    pub name: String,
    pub points: Vec<Point>,
    pub is_closed: bool,
    pub selected: bool,
}

/// A hierarchical group or layer containing sub-groups and paths
#[derive(Debug, Clone, PartialEq, Default)]
pub struct SvgGroupItem {
    pub id: String,
    pub name: String,
    pub is_layer: bool,
    pub groups: Vec<SvgGroupItem>,
    pub paths: Vec<SvgPathItem>,
    pub selected: bool,
    pub expanded: bool,
}

impl SvgGroupItem {
    pub fn new(id: String, name: String, is_layer: bool) -> Self {
        Self {
            id,
            name,
            is_layer,
            groups: Vec::new(),
            paths: Vec::new(),
            selected: true,
            expanded: true,
        }
    }

    /// Recursively collect all points for paths that are selected
    pub fn collect_selected_paths(&self, out: &mut Vec<Vec<Point>>) {
        for path in &self.paths {
            if path.selected && path.points.len() >= 2 {
                out.push(path.points.clone());
            }
        }
        for grp in &self.groups {
            grp.collect_selected_paths(out);
        }
    }

    /// Recursively collect all paths for rendering, tagged with (points, is_active)
    pub fn collect_all_paths(&self, out: &mut Vec<(Vec<Point>, bool)>) {
        for path in &self.paths {
            if path.points.len() >= 2 {
                out.push((path.points.clone(), path.selected));
            }
        }
        for grp in &self.groups {
            grp.collect_all_paths(out);
        }
    }

    /// Recursively collect selected paths paired with `is_closed`.
    pub fn collect_selected_with_closed(&self, out: &mut Vec<(Vec<Point>, bool)>) {
        for path in &self.paths {
            if path.selected && path.points.len() >= 2 {
                out.push((path.points.clone(), path.is_closed));
            }
        }
        for grp in &self.groups {
            grp.collect_selected_with_closed(out);
        }
    }

    /// Recursively select or deselect all children
    pub fn set_selected_recursive(&mut self, sel: bool) {
        self.selected = sel;
        for path in &mut self.paths {
            path.selected = sel;
        }
        for grp in &mut self.groups {
            grp.set_selected_recursive(sel);
        }
    }

    /// Recursively invert selection of all children
    #[cfg(test)]
    pub fn invert_selected_recursive(&mut self) {
        self.selected = !self.selected;
        for path in &mut self.paths {
            path.selected = !path.selected;
        }
        for grp in &mut self.groups {
            grp.invert_selected_recursive();
        }
    }

    pub fn total_paths(&self) -> usize {
        let mut count = self.paths.len();
        for grp in &self.groups {
            count += grp.total_paths();
        }
        count
    }

    pub fn selected_paths(&self) -> usize {
        let mut count = self.paths.iter().filter(|p| p.selected).count();
        for grp in &self.groups {
            count += grp.selected_paths();
        }
        count
    }
}

/// Vector cut document loaded from an SVG file with complete layer/group hierarchy
#[derive(Debug, Clone, PartialEq, Default)]
pub struct SvgDocument {
    pub filename: String,
    pub root_group: SvgGroupItem,
    /// Flattened view of all selected paths for easy iteration
    pub paths: Vec<Vec<Point>>,
    pub selected: bool,
    pub expanded: bool,
}

impl SvgDocument {
    pub fn collect_all_paths(&self, out: &mut Vec<(Vec<Point>, bool)>) {
        if self.selected {
            self.root_group.collect_all_paths(out);
        } else {
            let mut temp = Vec::new();
            self.root_group.collect_all_paths(&mut temp);
            for (pts, _) in temp {
                out.push((pts, false));
            }
        }
    }

    pub fn set_selected_recursive(&mut self, sel: bool) {
        self.selected = sel;
        self.root_group.set_selected_recursive(sel);
    }

    #[cfg(test)]
    pub fn invert_selected_recursive(&mut self) {
        self.root_group.invert_selected_recursive();
        self.selected = self.root_group.selected_paths() > 0;
    }

    pub fn total_paths(&self) -> usize {
        self.root_group.total_paths()
    }

    pub fn selected_paths(&self) -> usize {
        if self.selected {
            self.root_group.selected_paths()
        } else {
            0
        }
    }

    /// Collect selected paths paired with `is_closed`.
    pub fn collect_selected_with_closed(&self, out: &mut Vec<(Vec<Point>, bool)>) {
        if self.selected {
            self.root_group.collect_selected_with_closed(out);
        }
    }
}

/// A self-contained shape cluster extracted from an SVG document (outer path + interior holes).
#[derive(Debug, Clone)]
pub struct ExtractedShapeCluster {
    pub label: String,
    pub paths: Vec<(Vec<Point>, bool)>,
}

/// Partition selected paths into independent shape clusters so interior holes (e.g., letter "O")
/// remain attached to their enclosing outer boundary when splitting an SVG for nesting.
pub fn extract_shape_clusters(
    paths: &[(Vec<Point>, bool)],
    base_label: &str,
) -> Vec<ExtractedShapeCluster> {
    if paths.is_empty() {
        return Vec::new();
    }

    struct BboxInfo {
        idx: usize,
        min_x: f64,
        min_y: f64,
        max_x: f64,
        max_y: f64,
        area: f64,
        is_closed: bool,
    }

    let infos: Vec<BboxInfo> = paths
        .iter()
        .enumerate()
        .filter(|(_, (pts, _))| pts.len() >= 2)
        .map(|(idx, (pts, is_closed))| {
            let mut min_x = f64::MAX;
            let mut min_y = f64::MAX;
            let mut max_x = f64::MIN;
            let mut max_y = f64::MIN;
            for p in pts {
                min_x = min_x.min(p.x);
                min_y = min_y.min(p.y);
                max_x = max_x.max(p.x);
                max_y = max_y.max(p.y);
            }
            let area = (max_x - min_x).max(0.0) * (max_y - min_y).max(0.0);
            BboxInfo {
                idx,
                min_x,
                min_y,
                max_x,
                max_y,
                area,
                is_closed: *is_closed,
            }
        })
        .collect();

    // Sort indices largest-bbox-area first so outer boundaries come before their holes.
    let mut order: Vec<usize> = (0..infos.len()).collect();
    order.sort_by(|&a, &b| {
        infos[b]
            .area
            .partial_cmp(&infos[a].area)
            .unwrap_or(std::cmp::Ordering::Equal)
    });

    let mut clusters: Vec<(BboxInfo, Vec<(Vec<Point>, bool)>)> = Vec::new();
    for info_idx in order {
        let info = &infos[info_idx];
        let (pts, is_closed) = &paths[info.idx];
        let sample = pts[0];

        // Attach strictly contained closed inner loops (or interior details) to their smallest enclosing outer shape.
        let parent = clusters
            .iter()
            .enumerate()
            .filter(|(_, (outer, _))| {
                outer.is_closed
                    && info.area < outer.area
                    && info.min_x >= outer.min_x - 1e-4
                    && info.max_x <= outer.max_x + 1e-4
                    && info.min_y >= outer.min_y - 1e-4
                    && info.max_y <= outer.max_y + 1e-4
            })
            .min_by(|(_, (a, _)), (_, (b, _))| {
                a.area
                    .partial_cmp(&b.area)
                    .unwrap_or(std::cmp::Ordering::Equal)
            })
            .map(|(c_idx, _)| c_idx);

        if let Some(c_idx) = parent
            && crate::nesting::point_in_polygon(sample, &clusters[c_idx].1[0].0)
        {
            clusters[c_idx].1.push((pts.clone(), *is_closed));
            continue;
        }

        clusters.push((
            BboxInfo {
                idx: info.idx,
                min_x: info.min_x,
                min_y: info.min_y,
                max_x: info.max_x,
                max_y: info.max_y,
                area: info.area,
                is_closed: info.is_closed,
            },
            vec![(pts.clone(), *is_closed)],
        ));
    }

    clusters
        .into_iter()
        .enumerate()
        .map(|(i, (_, cluster_paths))| ExtractedShapeCluster {
            label: format!("{} #{}", base_label, i + 1),
            paths: cluster_paths,
        })
        .collect()
}

pub fn parse_svg(svg_content: &str, tolerance_mm: f64) -> Result<SvgDocument, String> {
    let doc = Document::parse(svg_content).map_err(|e| format!("XML parse error: {}", e))?;
    let root = doc.root_element();
    let width_mm = root.attribute("width").and_then(parse_length);
    let height_mm = root.attribute("height").and_then(parse_length);

    // Parse viewBox: "min-x min-y width height" in user units
    let view_box = root.attribute("viewBox").and_then(|vb| {
        let nums: Vec<f64> = vb
            .split(|c: char| c.is_whitespace() || c == ',')
            .filter(|s| !s.is_empty())
            .filter_map(|s| s.parse::<f64>().ok())
            .collect();
        (nums.len() == 4).then(|| (nums[0], nums[1], nums[2], nums[3]))
    });

    // Compute units_per_mm: how many SVG user units equal 1 mm.
    // If viewBox and width/height are both present:
    //   units_per_mm = viewBox_width / width_mm  (user units per mm)
    // If only viewBox: assume 1 user unit = 1 mm (units_per_mm = 1.0)
    // If only width/height: assume viewBox matches width/height in mm
    let units_per_mm = match (view_box, width_mm, height_mm) {
        (Some((_, _, vb_w, vb_h)), Some(w), Some(h)) if w > 0.0 && h > 0.0 && vb_w > 0.0 && vb_h > 0.0 => {
            let scale_x = vb_w / w;
            let scale_y = vb_h / h;
            (scale_x + scale_y) / 2.0
        }
        (Some((_, _, vb_w, _)), Some(w), _) if w > 0.0 && vb_w > 0.0 => vb_w / w,
        (Some((_, _, _, vb_h)), _, Some(h)) if h > 0.0 && vb_h > 0.0 => vb_h / h,
        _ => 1.0, // 1 user unit = 1 mm by default
    };

    let mm_per_unit = if units_per_mm > 0.0 { 1.0 / units_per_mm } else { 1.0 };
    let mut defs = HashMap::new();
    let mut root_group = parse_group_node(root, tolerance_mm, Affine::IDENTITY, mm_per_unit, &mut defs);
    root_group.name = "Document Root".to_string();

    let mut paths = Vec::new();
    root_group.collect_selected_paths(&mut paths);

    Ok(SvgDocument {
        filename: "Design.svg".to_string(),
        root_group,
        paths,
        selected: true,
        expanded: true,
    })
}

fn get_node_attribute<'a>(node: &'a Node<'a, 'a>, attr_name: &str) -> Option<&'a str> {
    if let Some(val) = node.attribute(attr_name) {
        return Some(val);
    }
    let local = if let Some((_, l)) = attr_name.split_once(':') {
        l
    } else {
        attr_name
    };
    node.attributes()
        .find(|a| a.name() == attr_name || a.name() == local)
        .map(|a| a.value())
}

/// Parse an SVG transform string into an Affine transform.
/// Supports: translate, scale, rotate, skewX, skewY, matrix
fn parse_svg_transform(s: &str) -> Affine {
    let mut result = Affine::IDENTITY;
    // Parse each transform function: name(args)
    for func in s.split(')') {
        let func = func.trim();
        if func.is_empty() {
            continue;
        }
        if let Some((name, args_str)) = func.split_once('(') {
            let name = name.trim();
            let args: Vec<f64> = args_str
                .split(|c: char| c.is_whitespace() || c == ',')
                .filter(|s| !s.is_empty())
                .filter_map(|s| s.trim().parse::<f64>().ok())
                .collect();
            let t = match name {
                "translate" => {
                    let tx = args.first().copied().unwrap_or(0.0);
                    let ty = args.get(1).copied().unwrap_or(0.0);
                    Affine::translate(Vec2::new(tx, ty))
                }
                "scale" => {
                    let sx = args.first().copied().unwrap_or(1.0);
                    let sy = args.get(1).copied().unwrap_or(sx);
                    Affine::scale_non_uniform(sx, sy)
                }
                "rotate" => {
                    let angle = args.first().copied().unwrap_or(0.0).to_radians();
                    if args.len() >= 3 {
                        let cx = args[1];
                        let cy = args[2];
                        Affine::translate(Vec2::new(cx, cy))
                            * Affine::rotate(angle)
                            * Affine::translate(Vec2::new(-cx, -cy))
                    } else {
                        Affine::rotate(angle)
                    }
                }
                "skewX" => {
                    let angle = args.first().copied().unwrap_or(0.0).to_radians();
                    Affine::new([1.0, 0.0, angle.tan(), 1.0, 0.0, 0.0])
                }
                "skewY" => {
                    let angle = args.first().copied().unwrap_or(0.0).to_radians();
                    Affine::new([1.0, angle.tan(), 0.0, 1.0, 0.0, 0.0])
                }
                "matrix" => {
                    if args.len() >= 6 {
                        Affine::new([args[0], args[1], args[2], args[3], args[4], args[5]])
                    } else {
                        Affine::IDENTITY
                    }
                }
                _ => Affine::IDENTITY,
            };
            result *= t;
        }
    }
    result
}

/// Check if an element should be skipped due to visibility/display settings.
fn is_element_visible(child: &Node) -> bool {
    if let Some(disp) = get_node_attribute(child, "display")
        && disp == "none"
    {
        return false;
    }
    if let Some(vis) = get_node_attribute(child, "visibility")
        && (vis == "hidden" || vis == "collapse")
    {
        return false;
    }
    true
}

/// Return the largest linear scale factor of an Affine transform.
fn affine_max_scale(t: &Affine) -> f64 {
    let c = t.as_coeffs();
    let sx = c[0].hypot(c[1]);
    let sy = c[2].hypot(c[3]);
    sx.max(sy).max(1e-3)
}

/// Apply a transform and convert SVG user units to millimeters.
fn transform_points(points: &[Point], transform: &Affine, mm_per_unit: f64) -> Vec<Point> {
    let scale = Affine::scale_non_uniform(mm_per_unit, mm_per_unit);
    let combined = scale * *transform;
    points.iter().map(|p| combined * *p).collect()
}

fn simplify_mm_points(points: &[Point], eps_mm: f64) -> Vec<Point> {
    merge_collinear_with_eps(points, eps_mm)
}

fn child_element_transform(parent_transform: &Affine, child: &Node) -> Affine {
    match get_node_attribute(child, "transform") {
        Some(t_str) => *parent_transform * parse_svg_transform(t_str),
        None => *parent_transform,
    }
}

fn local_tolerance_for(transform: &Affine, mm_per_unit: f64, tolerance: f64) -> f64 {
    let scale_mm = (affine_max_scale(transform) * mm_per_unit).max(1e-3);
    (tolerance / scale_mm).clamp(0.0005, 0.5)
}

fn parse_group_node(
    node: Node,
    tolerance: f64,
    parent_transform: Affine,
    mm_per_unit: f64,
    defs: &mut std::collections::HashMap<String, BezPath>,
) -> SvgGroupItem {
    let id = get_node_attribute(&node, "id").unwrap_or("").to_string();
    let is_layer = get_node_attribute(&node, "inkscape:groupmode") == Some("layer")
        || id.to_lowercase().starts_with("layer");

    let raw_name = get_node_attribute(&node, "inkscape:label")
        .or_else(|| get_node_attribute(&node, "id"))
        .unwrap_or(if is_layer { "Layer" } else { "Group" });

    let name = raw_name.to_string();
    let mut group = SvgGroupItem::new(id, name, is_layer);

    // If this group has a transform, combine it with the parent transform
    let mut this_transform = parent_transform;
    if let Some(t_str) = get_node_attribute(&node, "transform") {
        let t = parse_svg_transform(t_str);
        this_transform = parent_transform * t;
    }
    // Flatten Beziers in user units at the target millimeter accuracy (`tolerance`),
    // even when `viewBox` or group `transform` scales geometry up or down.
    let local_tol = local_tolerance_for(&this_transform, mm_per_unit, tolerance);
    let merge_eps = (tolerance * 0.5).clamp(0.015, 0.05);

    for child in node.children() {
        if !child.is_element() {
            continue;
        }

        // Skip hidden elements
        if !is_element_visible(&child) {
            continue;
        }

        match child.tag_name().name() {
            "g" => {
                let sub_grp = parse_group_node(child, tolerance, this_transform, mm_per_unit, defs);
                if sub_grp.total_paths() > 0 || !sub_grp.groups.is_empty() {
                    group.groups.push(sub_grp);
                }
            }
            "defs" => {
                // Collect named definitions for <use> references
                for def_child in child.children() {
                    if !def_child.is_element() {
                        continue;
                    }
                    let def_id = get_node_attribute(&def_child, "id").unwrap_or("").to_string();
                    if def_id.is_empty() {
                        continue;
                    }
                    match def_child.tag_name().name() {
                        "path" => {
                            if let Some(d) = def_child.attribute("d")
                                && let Ok(bez) = BezPath::from_svg(d)
                            {
                                defs.insert(def_id, bez);
                            }
                        }
                        "rect" => {
                            let x: f64 = parse_length_attr(&def_child, "x").unwrap_or(0.0);
                            let y: f64 = parse_length_attr(&def_child, "y").unwrap_or(0.0);
                            let w: f64 = parse_length_attr(&def_child, "width").unwrap_or(0.0);
                            let h: f64 = parse_length_attr(&def_child, "height").unwrap_or(0.0);
                            if w > 0.0 && h > 0.0 {
                                let rect = Rect::new(x, y, x + w, y + h);
                                defs.insert(def_id, rect.to_path(local_tol));
                            }
                        }
                        "circle" => {
                            let cx: f64 = parse_length_attr(&def_child, "cx").unwrap_or(0.0);
                            let cy: f64 = parse_length_attr(&def_child, "cy").unwrap_or(0.0);
                            let r: f64 = parse_length_attr(&def_child, "r").unwrap_or(0.0);
                            if r > 0.0 {
                                defs.insert(def_id, Circle::new(Point::new(cx, cy), r).to_path(local_tol));
                            }
                        }
                        _ => {}
                    }
                }
            }
            "use" => {
                let href = get_node_attribute(&child, "href")
                    .or_else(|| get_node_attribute(&child, "xlink:href"))
                    .unwrap_or("")
                    .trim_start_matches('#');
                if let Some(bez) = defs.get(href) {
                    let x = parse_length_attr(&child, "x").unwrap_or(0.0);
                    let y = parse_length_attr(&child, "y").unwrap_or(0.0);
                    let elem_transform = child_element_transform(&this_transform, &child);
                    let use_transform = elem_transform * Affine::translate(Vec2::new(x, y));
                    let elem_tol = local_tolerance_for(&use_transform, mm_per_unit, tolerance);
                    for pts in extract_bezpath_subpaths(bez, elem_tol) {
                        let transformed = simplify_mm_points(&transform_points(&pts, &use_transform, mm_per_unit), merge_eps);
                        if transformed.len() >= 2 {
                            let is_closed = transformed.len() >= 3 && transformed.first() == transformed.last();
                            group.paths.push(SvgPathItem {
                                id: href.to_string(),
                                name: format!("Use({})", href),
                                points: transformed,
                                is_closed,
                                selected: true,
                            });
                        }
                    }
                }
            }
            "path" => {
                if let Some(d) = child.attribute("d")
                    && let Ok(bez) = BezPath::from_svg(d)
                {
                    let elem_transform = child_element_transform(&this_transform, &child);
                    let elem_tol = local_tolerance_for(&elem_transform, mm_per_unit, tolerance);
                    let child_id = child.attribute("id").unwrap_or("");
                    for (idx, pts) in extract_bezpath_subpaths(&bez, elem_tol).into_iter().enumerate() {
                        let transformed = simplify_mm_points(&transform_points(&pts, &elem_transform, mm_per_unit), merge_eps);
                        if transformed.len() < 2 {
                            continue;
                        }
                        let name = if child_id.is_empty() {
                            format!("Path {}", group.paths.len() + 1)
                        } else if idx == 0 {
                            child_id.to_string()
                        } else {
                            format!("{}-{}", child_id, idx + 1)
                        };
                        let id = if idx == 0 {
                            child_id.to_string()
                        } else {
                            format!("{}-{}", child_id, idx)
                        };
                        let is_closed = transformed.len() >= 3 && transformed.first() == transformed.last();
                        group.paths.push(SvgPathItem {
                            id,
                            name,
                            points: transformed,
                            is_closed,
                            selected: true,
                        });
                    }
                }
            }
            "rect" => {
                let x = parse_length_attr(&child, "x").unwrap_or(0.0);
                let y = parse_length_attr(&child, "y").unwrap_or(0.0);
                let w = parse_length_attr(&child, "width").unwrap_or(0.0);
                let h = parse_length_attr(&child, "height").unwrap_or(0.0);
                if w > 0.0 && h > 0.0 {
                    let elem_transform = child_element_transform(&this_transform, &child);
                    let elem_tol = local_tolerance_for(&elem_transform, mm_per_unit, tolerance);
                    let bez = Rect::new(x, y, x + w, y + h).to_path(elem_tol);
                    push_shape_subpaths(
                        &mut group,
                        &child,
                        &bez,
                        elem_tol,
                        merge_eps,
                        &elem_transform,
                        mm_per_unit,
                        || format!("Rectangle {:.1}×{:.1}mm", w, h),
                        true,
                    );
                }
            }
            "circle" => {
                let cx = parse_length_attr(&child, "cx").unwrap_or(0.0);
                let cy = parse_length_attr(&child, "cy").unwrap_or(0.0);
                let r = parse_length_attr(&child, "r").unwrap_or(0.0);
                if r > 0.0 {
                    let elem_transform = child_element_transform(&this_transform, &child);
                    let elem_tol = local_tolerance_for(&elem_transform, mm_per_unit, tolerance);
                    let bez = Circle::new(Point::new(cx, cy), r).to_path(elem_tol);
                    push_shape_subpaths(
                        &mut group,
                        &child,
                        &bez,
                        elem_tol,
                        merge_eps,
                        &elem_transform,
                        mm_per_unit,
                        || format!("Circle Ø{:.1}mm", r * 2.0),
                        true,
                    );
                }
            }
            "ellipse" => {
                let cx = parse_length_attr(&child, "cx").unwrap_or(0.0);
                let cy = parse_length_attr(&child, "cy").unwrap_or(0.0);
                let rx = parse_length_attr(&child, "rx").unwrap_or(0.0);
                let ry = parse_length_attr(&child, "ry").unwrap_or(0.0);
                if rx > 0.0 && ry > 0.0 {
                    let elem_transform = child_element_transform(&this_transform, &child);
                    let elem_tol = local_tolerance_for(&elem_transform, mm_per_unit, tolerance);
                    let bez = Ellipse::new(Point::new(cx, cy), Vec2::new(rx, ry), 0.0).to_path(elem_tol);
                    push_shape_subpaths(
                        &mut group,
                        &child,
                        &bez,
                        elem_tol,
                        merge_eps,
                        &elem_transform,
                        mm_per_unit,
                        || format!("Ellipse {:.1}×{:.1}mm", rx * 2.0, ry * 2.0),
                        true,
                    );
                }
            }
            "line" => {
                let x1 = parse_length_attr(&child, "x1").unwrap_or(0.0);
                let y1 = parse_length_attr(&child, "y1").unwrap_or(0.0);
                let x2 = parse_length_attr(&child, "x2").unwrap_or(0.0);
                let y2 = parse_length_attr(&child, "y2").unwrap_or(0.0);
                let elem_transform = child_element_transform(&this_transform, &child);
                let elem_tol = local_tolerance_for(&elem_transform, mm_per_unit, tolerance);
                let bez = Line::new(Point::new(x1, y1), Point::new(x2, y2)).to_path(elem_tol);
                push_shape_subpaths(
                    &mut group,
                    &child,
                    &bez,
                    elem_tol,
                    merge_eps,
                    &elem_transform,
                    mm_per_unit,
                    || "Line".to_string(),
                    false,
                );
            }
            "polyline" | "polygon" => {
                let is_polygon = child.tag_name().name() == "polygon";
                if let Some(pts_str) = child.attribute("points") {
                    let coords: Vec<f64> = pts_str
                        .split(|c: char| c.is_whitespace() || c == ',')
                        .filter(|s| !s.is_empty())
                        .filter_map(|s| s.trim().parse::<f64>().ok())
                        .collect();
                    let mut pts = Vec::new();
                    for &[x, y] in coords.as_chunks::<2>().0 {
                        pts.push(Point::new(x, y));
                    }
                    if is_polygon
                        && pts.len() >= 3
                        && let Some(&first) = pts.first()
                        && pts.last() != Some(&first)
                    {
                        pts.push(first);
                    }
                    if pts.len() >= 2 {
                        let elem_transform = child_element_transform(&this_transform, &child);
                        let transformed = simplify_mm_points(&transform_points(&pts, &elem_transform, mm_per_unit), merge_eps);
                        if transformed.len() < 2 {
                            continue;
                        }
                        let child_id = child.attribute("id").unwrap_or("").to_string();
                        group.paths.push(SvgPathItem {
                            id: child_id.clone(),
                            name: if child_id.is_empty() {
                                if is_polygon {
                                    "Polygon".to_string()
                                } else {
                                    "Polyline".to_string()
                                }
                            } else {
                                child_id
                            },
                            points: transformed,
                            is_closed: is_polygon,
                            selected: true,
                        });
                    }
                }
            }
            _ => {}
        }
    }

    group
}

#[allow(clippy::too_many_arguments)]
fn push_shape_subpaths(
    group: &mut SvgGroupItem,
    child: &Node,
    bez: &BezPath,
    tolerance: f64,
    merge_eps: f64,
    transform: &Affine,
    mm_per_unit: f64,
    fallback_name: impl FnOnce() -> String,
    is_closed: bool,
) {
    let child_id = child.attribute("id").unwrap_or("").to_string();
    let default_name = if child_id.is_empty() {
        fallback_name()
    } else {
        child_id.clone()
    };
    for pts in extract_bezpath_subpaths(bez, tolerance) {
        let transformed = simplify_mm_points(&transform_points(&pts, transform, mm_per_unit), merge_eps);
        if transformed.len() < 2 {
            continue;
        }
        group.paths.push(SvgPathItem {
            id: child_id.clone(),
            name: default_name.clone(),
            points: transformed,
            is_closed,
            selected: true,
        });
    }
}

/// Parse a length attribute from an SVG element, supporting units (mm, cm, in, px).
fn parse_length_attr(child: &Node, attr_name: &str) -> Option<f64> {
    child.attribute(attr_name).and_then(parse_length)
}

fn extract_bezpath_subpaths(bez: &BezPath, tolerance: f64) -> Vec<Vec<Point>> {
    let mut out: Vec<Vec<Point>> = Vec::new();
    let mut current_subpath: Vec<Point> = Vec::new();
    let mut start_point: Option<Point> = None;

    kurbo::flatten(bez, tolerance, |el| match el {
        PathEl::MoveTo(p) => {
            if current_subpath.len() >= 2 {
                out.push(std::mem::take(&mut current_subpath));
            } else {
                current_subpath.clear();
            }
            current_subpath.push(p);
            start_point = Some(p);
        }
        PathEl::LineTo(p) => {
            current_subpath.push(p);
        }
        PathEl::ClosePath => {
            if let Some(sp) = start_point
                && current_subpath.last() != Some(&sp)
            {
                current_subpath.push(sp);
            }
            if current_subpath.len() >= 2 {
                out.push(std::mem::take(&mut current_subpath));
            }
        }
        _ => {}
    });

    if current_subpath.len() >= 2 {
        out.push(current_subpath);
    }

    out
}

/// Simplify redundant collinear and sub-tolerance points in millimeter space.
fn merge_collinear_with_eps(points: &[Point], eps: f64) -> Vec<Point> {
    let curve_pts: Vec<CurvePoint> = points.iter().map(|p| CurvePoint { x: p.x, y: p.y }).collect();
    simplify_curve_points(&curve_pts, eps)
        .into_iter()
        .map(|p| Point::new(p.x, p.y))
        .collect()
}

fn parse_length(s: &str) -> Option<f64> {
    let s = s.trim();
    if let Some(val) = s.strip_suffix("mm") {
        val.parse().ok()
    } else if let Some(val) = s.strip_suffix("cm") {
        val.parse::<f64>().ok().map(|v| v * 10.0)
    } else if let Some(val) = s.strip_suffix("in") {
        val.parse::<f64>().ok().map(|v| v * 25.4)
    } else if let Some(val) = s.strip_suffix("px") {
        val.parse::<f64>().ok().map(|v| v * 0.264583) // 96 DPI -> mm
    } else {
        // Unitless: raw SVG user units. Scaled to mm later via units_per_mm.
        s.parse::<f64>().ok()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_hierarchical_layer_and_group_parsing() {
        let svg = r#"<svg xmlns="http://www.w3.org/2000/svg" xmlns:inkscape="http://www.inkscape.org/namespaces/inkscape" width="100mm" height="100mm">
            <g inkscape:groupmode="layer" id="layer_red" inkscape:label="Red Layer">
                <rect id="rect1" x="10" y="10" width="20" height="20" stroke="red"/>
                <g id="subgroup_stars">
                    <circle id="star_center" cx="20" cy="20" r="5" stroke="red"/>
                </g>
            </g>
            <g inkscape:groupmode="layer" id="layer_blue" inkscape:label="Blue Layer">
                <line id="line1" x1="0" y1="0" x2="50" y2="50" stroke="blue"/>
            </g>
        </svg>"#;

        let mut doc = parse_svg(svg, 0.05).expect("SVG should parse successfully");
        assert_eq!(doc.total_paths(), 3);
        assert_eq!(doc.selected_paths(), 3);

        // Check layer detection
        let layers: Vec<&SvgGroupItem> = doc.root_group.groups.iter().filter(|g| g.is_layer).collect();
        assert_eq!(layers.len(), 2);
        assert_eq!(layers[0].name, "Red Layer");
        assert_eq!(layers[1].name, "Blue Layer");

        // Test deselecting Red Layer
        doc.root_group.groups[0].set_selected_recursive(false);
        assert_eq!(doc.selected_paths(), 1); // Only Blue Layer line is active

        let mut active = Vec::new();
        doc.root_group.collect_selected_paths(&mut active);
        assert_eq!(active.len(), 1);

        // Test invert selection
        doc.invert_selected_recursive();
        assert_eq!(doc.selected_paths(), 2); // Now only Red Layer (rect + circle) is active

        let mut active_after_invert = Vec::new();
        doc.root_group.collect_selected_paths(&mut active_after_invert);
        assert_eq!(active_after_invert.len(), 2);
    }

    #[test]
    fn test_merge_collinear_removes_intermediate_points() {
        // Three points on a straight line: middle should be removed
        let pts = vec![
            kurbo::Point::new(0.0, 0.0),
            kurbo::Point::new(1.0, 1.0),
            kurbo::Point::new(2.0, 2.0),
        ];
        let merged = merge_collinear_with_eps(&pts, 0.02);
        assert_eq!(merged.len(), 2);
        assert_eq!(merged[0], kurbo::Point::new(0.0, 0.0));
        assert_eq!(merged[1], kurbo::Point::new(2.0, 2.0));

        // Points on an L-shape: corner should be kept
        let pts = vec![
            kurbo::Point::new(0.0, 0.0),
            kurbo::Point::new(2.0, 0.0),
            kurbo::Point::new(2.0, 3.0),
        ];
        let merged = merge_collinear_with_eps(&pts, 0.02);
        assert_eq!(merged.len(), 3);

        // Sharp 90° corner with short 0.1 mm legs: cross = 0.01 < EPS(0.02),
        // but normalized perp_dist = 0.0707 > EPS, so the corner is KEPT.
        let pts = vec![
            kurbo::Point::new(0.0, 0.0),
            kurbo::Point::new(0.1, 0.0),
            kurbo::Point::new(0.1, 0.1),
        ];
        let merged = merge_collinear_with_eps(&pts, 0.02);
        assert_eq!(merged.len(), 3);

        // 180° fold-back where p0 == p2: dist_p0_p2 == 0, so p1 is kept
        // (the path goes out and back, which is a valid cut).
        let pts = vec![
            kurbo::Point::new(0.0, 0.0),
            kurbo::Point::new(5.0, 0.0),
            kurbo::Point::new(0.0, 0.0),
        ];
        let merged = merge_collinear_with_eps(&pts, 0.02);
        assert_eq!(merged.len(), 3);

        // Two points: unchanged
        let pts = vec![
            kurbo::Point::new(0.0, 0.0),
            kurbo::Point::new(5.0, 5.0),
        ];
        let merged = merge_collinear_with_eps(&pts, 0.02);
        assert_eq!(merged.len(), 2);

        // Single point: unchanged
        let pts = vec![kurbo::Point::new(1.0, 1.0)];
        let merged = merge_collinear_with_eps(&pts, 0.02);
        assert_eq!(merged.len(), 1);

        // Empty: unchanged
        let pts: Vec<kurbo::Point> = vec![];
        let merged = merge_collinear_with_eps(&pts, 0.02);
        assert_eq!(merged.len(), 0);
    }

    #[test]
    fn test_viewbox_width_height_scales_to_physical_mm() {
        let svg = r#"<svg xmlns="http://www.w3.org/2000/svg" width="100mm" height="50mm" viewBox="0 0 1000 500">
            <rect x="0" y="0" width="1000" height="500"/>
        </svg>"#;
        let doc = parse_svg(svg, 0.025).expect("SVG should parse");
        assert_eq!(doc.paths.len(), 1);
        let max_x = doc.paths[0].iter().map(|p| p.x).fold(0.0_f64, f64::max);
        let max_y = doc.paths[0].iter().map(|p| p.y).fold(0.0_f64, f64::max);
        assert!((max_x - 100.0).abs() < 1e-3, "expected 100mm width, got {}", max_x);
        assert!((max_y - 50.0).abs() < 1e-3, "expected 50mm height, got {}", max_y);
    }

    #[test]
    fn test_element_level_transform_is_applied() {
        let svg = r#"<svg xmlns="http://www.w3.org/2000/svg" width="100mm" height="100mm" viewBox="0 0 100 100">
            <path transform="translate(15, 25) scale(2)" d="M 0 0 L 10 0 L 10 10"/>
        </svg>"#;
        let doc = parse_svg(svg, 0.025).expect("SVG should parse");
        assert_eq!(doc.paths.len(), 1);
        assert!((doc.paths[0][0].x - 15.0).abs() < 1e-6);
        assert!((doc.paths[0][0].y - 25.0).abs() < 1e-6);
        assert!((doc.paths[0][2].x - 35.0).abs() < 1e-6);
        assert!((doc.paths[0][2].y - 45.0).abs() < 1e-6);
    }

    #[test]
    fn test_inkscape_compound_text_path_with_group_translate() {
        let svg = include_str!("../samples/jai_ganesh.svg");

        let doc = parse_svg(svg, 0.025).expect("Inkscape compound SVG should parse");
        assert_eq!(doc.paths.len(), 11, "expected 11 glyph/hole subpaths in JAI GANESH");

        let mut min_x = f64::MAX;
        let mut min_y = f64::MAX;
        let mut max_x = f64::MIN;
        let mut max_y = f64::MIN;
        for p in doc.paths.iter().flatten() {
            min_x = min_x.min(p.x);
            min_y = min_y.min(p.y);
            max_x = max_x.max(p.x);
            max_y = max_y.max(p.y);
        }
        assert!(min_x.abs() < 0.05 && min_y.abs() < 0.05, "expected origin near (0,0), got ({}, {})", min_x, min_y);
        assert!((max_x - min_x - 112.11305).abs() < 0.1, "unexpected width {}", max_x - min_x);
        assert!((max_y - min_y - 15.112773).abs() < 0.1, "unexpected height {}", max_y - min_y);

        let endpoints: Vec<(CurvePoint, CurvePoint)> = doc
            .paths
            .iter()
            .map(|p| {
                let s = p.first().unwrap();
                let e = p.last().unwrap();
                (CurvePoint { x: s.x, y: s.y }, CurvePoint { x: e.x, y: e.y })
            })
            .collect();
        let mut builder = crate::hpgl::HpglBuilder::new();
        for idx in crate::hpgl::order_path_indices(&endpoints) {
            let pts: Vec<CurvePoint> = doc.paths[idx]
                .iter()
                .map(|p| CurvePoint { x: p.x, y: p.y })
                .collect();
            builder.cut_curve(&simplify_curve_points(&pts, 0.025));
        }
        let hpgl = builder.finish();
        assert!(hpgl.starts_with("IN;PA;PU;"));
        assert!(hpgl.ends_with("PU0,0;PG;"));
        assert!(!hpgl.contains("VS") && !hpgl.contains("FS") && !hpgl.contains("SP"));
    }

    #[test]
    fn test_extract_shape_clusters_keeps_holes_with_outer_and_splits_disjoint() {
        let svg = r#"<svg xmlns="http://www.w3.org/2000/svg" width="100mm" height="50mm" viewBox="0 0 100 50">
            <rect x="0" y="0" width="30" height="30"/>
            <rect x="8" y="8" width="14" height="14"/>
            <rect x="50" y="0" width="20" height="20"/>
        </svg>"#;
        let doc = parse_svg(svg, 0.025).unwrap();
        let mut selected = Vec::new();
        doc.collect_selected_with_closed(&mut selected);
        assert_eq!(selected.len(), 3);

        let clusters = extract_shape_clusters(&selected, "part");
        assert_eq!(clusters.len(), 2, "inner hole must stay grouped with outer rect");
        assert_eq!(clusters[0].paths.len(), 2);
        assert_eq!(clusters[1].paths.len(), 1);
    }
}
