mod blade_offset;
mod cut_validation;
mod device;
mod gui;
mod hpgl;
mod nesting;
mod svg_parser;

use clap::{Parser, Subcommand, ArgAction};
use std::fs;
use std::path::PathBuf;

use blade_offset::BladeCompensator;
use device::{list_ports, FlowControlMode, RedsailDevice, expand_hpgl_commands};
use hpgl::{order_path_indices, simplify_curve_points, CurvePoint, HpglBuilder, DEFAULT_PLOTTER_SIMPLIFY_MM};
use svg_parser::parse_svg;

#[derive(Parser, Debug)]
#[command(name = "redsail-cutter")]
#[command(about = "Pure Rust Vinyl Cutter Controller & HP-GL Generator for Plotters", long_about = None)]
struct Cli {
    #[command(subcommand)]
    command: Option<Commands>,
}

#[derive(Subcommand, Debug)]
enum Commands {
    /// Launch the interactive GUI
    Gui,

    /// Enumerate and inspect available serial and USB ports
    ListPorts,

    /// Parse an SVG file, apply blade compensation, and cut on the plotter
    Cut {
        /// Path to input SVG file
        #[arg(value_name = "FILE")]
        input: PathBuf,

        /// Serial port path (defaults to /dev/ttyUSB0)
        #[arg(short, long)]
        port: Option<String>,

        /// Baud rate (typically 9600 or 38400 for Redsail)
        #[arg(short, long, default_value_t = 9600)]
        baud: u32,

        /// Cutting speed in cm/s (1 - 60)
        #[arg(short, long, default_value_t = 20)]
        speed: u32,

        /// Cutting force / pressure in grams (10 - 400)
        #[arg(short, long, default_value_t = 80)]
        force: u32,

        /// Drag-knife blade offset in mm (e.g. 0.25)
        #[arg(long, default_value_t = 0.25)]
        blade_offset: f64,

        /// Curve flattening tolerance in mm (lower = smoother curves, more points)
        #[arg(long, default_value_t = 0.025)]
        tolerance: f64,

        /// Scale factor applied to dimensions (1.0 = 100%)
        #[arg(long, default_value_t = 1.0)]
        scale: f64,

        /// Auto-zero origin to minimum X and Y
        #[arg(long, default_value_t = true, action = ArgAction::SetTrue)]
        normalize_origin: bool,

        /// Disable auto-zero origin
        #[arg(long, default_value_t = false, action = ArgAction::SetTrue)]
        no_normalize_origin: bool,

        /// Flip Y axis (SVG down to cutter standard)
        #[arg(long, default_value_t = true, action = ArgAction::SetTrue)]
        flip_y: bool,

        /// Disable flip Y
        #[arg(long, default_value_t = false, action = ArgAction::SetTrue)]
        no_flip_y: bool,

        /// Swap X and Y axes to match Redsail carriage and feed orientation
        #[arg(long, default_value_t = true, action = ArgAction::SetTrue)]
        swap_xy: bool,

        /// Disable swap X/Y
        #[arg(long, default_value_t = false, action = ArgAction::SetTrue)]
        no_swap_xy: bool,

        /// Cut an outer weeding box rectangle around the artwork
        #[arg(long, default_value_t = true, action = ArgAction::SetTrue)]
        weeding_box: bool,

        /// Disable weeding box
        #[arg(long, default_value_t = false, action = ArgAction::SetTrue)]
        no_weeding_box: bool,

        /// Margin around artwork for the weeding box in mm
        #[arg(long, default_value_t = 5.0)]
        weeding_margin: f64,

        /// Maximum cut width in mm (default 600). Cut wider than this is rejected.
        #[arg(long, default_value_t = 600.0)]
        max_cut_width: f64,

        /// Simulate the job without sending commands to hardware
        #[arg(long)]
        dry_run: bool,

        /// Extra per-segment curve dwell in ms (0 = none, helps stepper FIFO through dense curves)
        #[arg(long, default_value_t = 0)]
        curve_delay_ms: u64,

        /// Split long PD/PU/PA chains into chunks of N coordinate pairs per command
        #[arg(long, default_value_t = 1)]
        chord_pairs: usize,
    },

    /// Convert an SVG vector file directly into an HP-GL file (.plt / .hpgl)
    Export {
        /// Path to input SVG file
        #[arg(value_name = "SVG_FILE")]
        input: PathBuf,

        /// Path to output HP-GL file
        #[arg(short, long, value_name = "HPGL_FILE")]
        output: PathBuf,

        /// Cutting speed in cm/s
        #[arg(short, long, default_value_t = 20)]
        speed: u32,

        /// Cutting force in grams
        #[arg(short, long, default_value_t = 80)]
        force: u32,

        /// Drag-knife blade offset in mm
        #[arg(long, default_value_t = 0.25)]
        blade_offset: f64,

        /// Curve flattening tolerance in mm
        #[arg(long, default_value_t = 0.025)]
        tolerance: f64,

        /// Scale factor
        #[arg(long, default_value_t = 1.0)]
        scale: f64,

        /// Auto-zero origin
        #[arg(long, default_value_t = true, action = ArgAction::SetTrue)]
        normalize_origin: bool,

        /// Disable auto-zero origin
        #[arg(long, default_value_t = false, action = ArgAction::SetTrue)]
        no_normalize_origin: bool,

        /// Flip Y axis
        #[arg(long, default_value_t = true, action = ArgAction::SetTrue)]
        flip_y: bool,

        /// Disable flip Y
        #[arg(long, default_value_t = false, action = ArgAction::SetTrue)]
        no_flip_y: bool,

        /// Swap X and Y axes to match Redsail carriage and feed orientation
        #[arg(long, default_value_t = true, action = ArgAction::SetTrue)]
        swap_xy: bool,

        /// Disable swap X/Y
        #[arg(long, default_value_t = false, action = ArgAction::SetTrue)]
        no_swap_xy: bool,

        /// Cut an outer weeding box rectangle
        #[arg(long, default_value_t = true, action = ArgAction::SetTrue)]
        weeding_box: bool,

        /// Disable weeding box
        #[arg(long, default_value_t = false, action = ArgAction::SetTrue)]
        no_weeding_box: bool,

        /// Margin around artwork for the weeding box in mm
        #[arg(long, default_value_t = 5.0)]
        weeding_margin: f64,

        /// Maximum cut width in mm (default 600). Cut wider than this is rejected.
        #[arg(long, default_value_t = 600.0)]
        max_cut_width: f64,

        /// Split long PD/PU/PA chains into chunks of N coordinate pairs per command
        #[arg(long, default_value_t = 1)]
        chord_pairs: usize,
    },

    /// Send a pre-generated HP-GL file directly to the plotter
    Send {
        /// Path to HP-GL file (.hpgl or .plt)
        #[arg(value_name = "HPGL_FILE")]
        input: PathBuf,

        /// Serial port path
        #[arg(short, long, default_value = "/dev/ttyUSB0")]
        port: String,

        /// Baud rate
        #[arg(short, long, default_value_t = 9600)]
        baud: u32,

        /// Send each HP-GL command separately (one serial write per semicolon-terminated command,
        /// keeping the `;` at the end of each line)
        #[arg(long, default_value_t = false)]
        line_by_line: bool,

        /// Split long PD/PU/PA chains into chunks of N coordinate pairs per command
        /// (blade stays down between chunks). 1 = one pair per command (no splitting).
        #[arg(long, default_value_t = 1)]
        chord_pairs: usize,
    },
}

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let cli = Cli::parse();

    match cli.command {
        None | Some(Commands::Gui) => {
            println!("Launching Plotter GUI...");
            gui::run_gui()?;
        }

        Some(Commands::ListPorts) => {
            println!("Scanning for serial / USB devices...\n");
            let ports = list_ports();
            if ports.is_empty() {
                println!("No serial ports detected.");
            } else {
                for p in ports {
                    let marker = if p.is_likely_cutter {
                        "  [Likely Cutter]"
                    } else {
                        ""
                    };
                    println!("- {}{}", p.name, marker);
                    if !p.description.is_empty() {
                        println!("    {}", p.description);
                    }
                }
            }
        }

        Some(Commands::Export {
            input,
            output,
            blade_offset,
            tolerance,
            scale,
            normalize_origin,
            no_normalize_origin,
            flip_y,
            no_flip_y,
            swap_xy,
            no_swap_xy,
            weeding_box,
            no_weeding_box,
            weeding_margin,
            max_cut_width,
            chord_pairs,
            ..
        }) => {
            let hpgl_data = prepare_hpgl_from_cli(
                &input,
                blade_offset,
                tolerance,
                scale,
                normalize_origin && !no_normalize_origin,
                flip_y && !no_flip_y,
                swap_xy && !no_swap_xy,
                max_cut_width,
                weeding_box && !no_weeding_box,
                weeding_margin,
            )?;

            // Apply multi-chord splitting to the exported HP-GL
            let hpgl_data = expand_hpgl_commands(&hpgl_data, chord_pairs);

            fs::write(&output, &hpgl_data)?;
            println!("Exported HP-GL to: {} ({} bytes)", output.display(), hpgl_data.len());
        }

        Some(Commands::Cut {
            input,
            port,
            baud,
            blade_offset,
            tolerance,
            speed,
            scale,
            normalize_origin,
            no_normalize_origin,
            flip_y,
            no_flip_y,
            swap_xy,
            no_swap_xy,
            weeding_box,
            no_weeding_box,
            weeding_margin,
            max_cut_width,
            dry_run,
            curve_delay_ms,
            chord_pairs,
            ..
        }) => {
            let hpgl_data = prepare_hpgl_from_cli(
                &input,
                blade_offset,
                tolerance,
                scale,
                normalize_origin && !no_normalize_origin,
                flip_y && !no_flip_y,
                swap_xy && !no_swap_xy,
                max_cut_width,
                weeding_box && !no_weeding_box,
                weeding_margin,
            )?;

            println!("Generated {} bytes of HP-GL commands.", hpgl_data.len());

            if dry_run {
                println!("[DRY RUN] Simulating cut without sending to hardware.");
                println!("--- HP-GL Preview (first 250 characters) ---");
                let preview = if hpgl_data.len() > 250 {
                    &hpgl_data[..250]
                } else {
                    &hpgl_data
                };
                println!("{}\n...", preview);
                println!("--- Dry run complete ---");
                return Ok(());
            }

            let target_port = match port {
                Some(p) => p,
                None => {
                    let ports = list_ports();
                    let preferred = ports
                        .iter()
                        .find(|p| p.is_likely_cutter)
                        .or_else(|| ports.iter().find(|p| p.name == "/dev/ttyUSB0"));
                    match preferred {
                        Some(p) => {
                            println!("Auto-selected cutter port: {}", p.name);
                            p.name.clone()
                        }
                        None => {
                            println!("Using default serial port: /dev/ttyUSB0");
                            "/dev/ttyUSB0".to_string()
                        }
                    }
                }
            };

            println!("Connecting to {} at {} baud (Paced Flow Control)...", target_port, baud);
            let mut device = RedsailDevice::open(&target_port, baud, FlowControlMode::None)?;

            let panel_speed_mms = (speed as f64) * 10.0; // cm/s → mm/s
            let machine_speed_mms = (panel_speed_mms * 0.50).clamp(25.0, 80.0);
            println!(
                "Note: Set Redsail hardware panel speed to {} mm/s ({} cm/s) and blade force before sending (PC pacing: {:.0} mm/s).",
                panel_speed_mms as u32, speed, machine_speed_mms
            );
            println!("Streaming cut job to cutter (with FIFO pacing)...");
            let completed = device.send_hpgl_cancellable_paced(
                &hpgl_data,
                None,
                None,
                machine_speed_mms,
                curve_delay_ms,
                chord_pairs,
            )?;
            if !completed {
                return Err("Cut job was aborted".into());
            }
            println!("Cut completed successfully!");
        }

        Some(Commands::Send { input, port, baud, line_by_line, chord_pairs }) => {
            println!("Reading HP-GL file: {}", input.display());
            if !input.is_file() {
                return Err(format!("Input file not found or is not a regular file: {}", input.display()).into());
            }
            let hpgl_data = fs::read_to_string(&input)?;

            println!("Connecting to {} at {} baud (Paced Flow Control)...", port, baud);
            let mut device = RedsailDevice::open(&port, baud, FlowControlMode::None)?;

            println!(
                "Note: Set Redsail hardware panel speed (>= 25 mm/s) and blade force before sending."
            );
            println!("Sending {} bytes to cutter...", hpgl_data.len());

            if line_by_line {
                println!("Mode: line-by-line (one command per write, `;` kept at end of each line)");
                let machine_speed_mms = 25.0; // mm/s default pacing speed
                let completed = device.send_hpgl_line_by_line(
                    &hpgl_data,
                    None,
                    None,
                    machine_speed_mms,
                    0,
                    chord_pairs,
                )?;
                if !completed {
                    return Err("Send was aborted".into());
                }
            } else {
                device.send_hpgl(&hpgl_data, chord_pairs)?;
            }
            println!("Transmission complete!");
        }
    }

    Ok(())
}

#[allow(clippy::too_many_arguments)]
fn prepare_hpgl_from_cli(
    input: &PathBuf,
    blade_offset: f64,
    tolerance: f64,
    scale: f64,
    normalize_origin: bool,
    flip_y: bool,
    swap_xy: bool,
    max_cut_width: f64,
    weeding_box: bool,
    weeding_margin: f64,
) -> Result<String, Box<dyn std::error::Error>> {
    println!("Reading SVG: {}", input.display());
    if !input.is_file() {
        return Err(format!("Input file not found or is not a regular file: {}", input.display()).into());
    }
    let svg_content = fs::read_to_string(input)?;
    generate_hpgl(
        &svg_content,
        blade_offset,
        tolerance,
        scale,
        normalize_origin,
        flip_y,
        swap_xy,
        max_cut_width,
        weeding_box,
        weeding_margin,
    )
}

#[allow(clippy::too_many_arguments)]
fn generate_hpgl(
    svg_content: &str,
    blade_offset: f64,
    tolerance: f64,
    scale: f64,
    normalize_origin: bool,
    flip_y: bool,
    swap_xy: bool,
    max_cut_width: f64,
    weeding_box: bool,
    weeding_margin: f64,
) -> Result<String, Box<dyn std::error::Error>> {
    // Validate input parameters
    if tolerance <= 0.0 {
        return Err("Tolerance must be greater than 0".into());
    }
    if scale <= 0.0 {
        return Err("Scale must be greater than 0".into());
    }

    let doc = parse_svg(svg_content, tolerance)?;
    if doc.paths.is_empty() {
        return Err("SVG contains no cuttable paths".into());
    }
    println!("Parsed {} continuous vector paths.", doc.paths.len());

    let mut min_x = f64::MAX;
    let mut min_y = f64::MAX;
    let mut max_x = f64::MIN;
    let mut max_y = f64::MIN;

    for path in &doc.paths {
        for pt in path {
            if pt.x < min_x { min_x = pt.x; }
            if pt.x > max_x { max_x = pt.x; }
            if pt.y < min_y { min_y = pt.y; }
            if pt.y > max_y { max_y = pt.y; }
        }
    }

    if min_x > max_x {
        min_x = 0.0;
        min_y = 0.0;
        max_y = 0.0;
    }

    let margin_mm = (blade_offset * 2.0).max(2.0);
    let extra_offset = if weeding_box { weeding_margin } else { 0.0 };
    let base_offset = margin_mm + extra_offset;

    let mut transformed: Vec<Vec<kurbo::Point>> = Vec::new();
    let mut t_min_x = f64::MAX;
    let mut t_min_y = f64::MAX;
    let mut t_max_x = f64::MIN;
    let mut t_max_y = f64::MIN;

    for path in &doc.paths {
        if path.is_empty() {
            continue;
        }

        let pts: Vec<kurbo::Point> = path
            .iter()
            .map(|pt| {
                let x = if normalize_origin {
                    (pt.x - min_x) + base_offset
                } else {
                    (pt.x + base_offset).max(margin_mm)
                };

                let y = if flip_y {
                    if normalize_origin {
                        (max_y - pt.y) + base_offset
                    } else {
                        (min_y + max_y - pt.y + base_offset).max(margin_mm)
                    }
                } else if normalize_origin {
                    (pt.y - min_y) + base_offset
                } else {
                    (pt.y + base_offset).max(margin_mm)
                };

                // NOTE: swap_xy is NOT applied here. Axis swap is performed at
                // HP-GL emission time (see pen_up/pen_down calls below) to avoid
                // a double swap. Transformed points stay in SVG coordinate
                // orientation (X=width, Y=height).
                let scaled = kurbo::Point::new(x * scale, y * scale);
                if scaled.x < t_min_x { t_min_x = scaled.x; }
                if scaled.x > t_max_x { t_max_x = scaled.x; }
                if scaled.y < t_min_y { t_min_y = scaled.y; }
                if scaled.y > t_max_y { t_max_y = scaled.y; }
                scaled
            })
            .collect();

        transformed.push(pts);
    }

    // Impossible-cut prevention: validate plotter max width and min feature size.
    // Feed length is unlimited (no max_cut_length check).
    let limits = cut_validation::CutLimits {
        max_cut_width_mm: Some(max_cut_width),
        max_cut_length_mm: None,
        swap_xy: false,
    };

    // Build weeding box once for both validation and cutting
    let weeding_box_path = if weeding_box && !transformed.is_empty() {
        let wm = weeding_margin * scale;
        let bx0 = (t_min_x - wm).max(0.0);
        let by0 = (t_min_y - wm).max(0.0);
        let bx1 = t_max_x + wm;
        let by1 = t_max_y + wm;
        Some(vec![
            kurbo::Point::new(bx0, by0),
            kurbo::Point::new(bx1, by0),
            kurbo::Point::new(bx1, by1),
            kurbo::Point::new(bx0, by1),
            kurbo::Point::new(bx0, by0),
        ])
    } else {
        None
    };

    cut_validation::validate_cut_limits(&transformed, weeding_box_path.as_ref(), &limits)?;

    let compensator = BladeCompensator::new(blade_offset);
    let mut builder = HpglBuilder::new();
    let mut total_points = 0;

    let simplify_eps = tolerance.max(DEFAULT_PLOTTER_SIMPLIFY_MM);
    let emit_path = |builder: &mut HpglBuilder, raw_path: &[kurbo::Point]| -> usize {
        let raw_curve: Vec<CurvePoint> = raw_path
            .iter()
            .map(|pt| CurvePoint { x: pt.x, y: pt.y })
            .collect();
        let simplified: Vec<kurbo::Point> = simplify_curve_points(&raw_curve, simplify_eps)
            .into_iter()
            .map(|pt| kurbo::Point::new(pt.x, pt.y))
            .collect();
        let compensated = compensator.process_path(&simplified);
        if compensated.is_empty() {
            return 0;
        }
        let curve_pts: Vec<CurvePoint> = compensated
            .iter()
            .map(|pt| {
                if swap_xy {
                    // HP-GL PU{x},{y}: x=feed (SVG Y), y=carriage (SVG X).
                    CurvePoint { x: pt.y, y: pt.x }
                } else {
                    CurvePoint { x: pt.x, y: pt.y }
                }
            })
            .collect();
        builder.cut_curve(&curve_pts);
        compensated.len()
    };

    // 1. Cut all design paths first in nearest-neighbor order to minimize inter-shape travel
    let non_empty: Vec<&Vec<kurbo::Point>> = transformed.iter().filter(|p| !p.is_empty()).collect();
    let to_plotter_pt = |pt: &kurbo::Point| {
        if swap_xy {
            CurvePoint { x: pt.y, y: pt.x }
        } else {
            CurvePoint { x: pt.x, y: pt.y }
        }
    };
    let endpoints: Vec<(CurvePoint, CurvePoint)> = non_empty
        .iter()
        .map(|p| (to_plotter_pt(p.first().unwrap()), to_plotter_pt(p.last().unwrap())))
        .collect();
    for idx in order_path_indices(&endpoints) {
        total_points += emit_path(&mut builder, non_empty[idx]);
    }

    // 2. Cut weeding box last
    if let Some(wbox) = &weeding_box_path {
        total_points += emit_path(&mut builder, wbox);
    }

    println!("Prepared {} compensated cutter points (including weeding box).", total_points);
    Ok(builder.finish())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_cli_hpgl_keeps_positive_margin_for_blade_offset_overcuts() {
        let svg = r#"<svg xmlns="http://www.w3.org/2000/svg" width="20mm" height="20mm" viewBox="0 0 20 20">
            <rect x="0" y="0" width="10" height="10" fill="none" stroke="black"/>
        </svg>"#;
        let hpgl_off = generate_hpgl(svg, 0.0, 0.025, 1.0, true, true, true, 600.0, false, 5.0).unwrap();
        let hpgl_on = generate_hpgl(svg, 0.25, 0.025, 1.0, true, true, true, 600.0, false, 5.0).unwrap();

        let body = hpgl_on.replace("PU0,0;", "");
        assert!(hpgl_on.len() > hpgl_off.len(), "blade offset should emit corner overcut and swivel points");
        assert!(!body.contains("PD0,"), "blade offset overcut must not clamp X at 0: {}", body);
        assert!(!body.contains(",0;"), "blade offset overcut must not clamp Y at 0: {}", body);
    }
}
