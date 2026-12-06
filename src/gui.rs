use eframe::egui::{self, Color32, Pos2, Stroke, Vec2};
#[cfg(feature = "eguidev")]
use eguidev::DevMcp;
use std::fs;
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicBool, AtomicUsize, Ordering};
use std::sync::mpsc::{Receiver, Sender, channel};
use std::sync::{Arc, OnceLock};
use std::time::Duration;

use crate::blade_offset::BladeCompensator;
use crate::cut_validation;
use crate::device::{DetectedPort, FlowControlMode, RedsailDevice, list_ports};
use crate::hpgl::{
    CurvePoint, DEFAULT_PLOTTER_SIMPLIFY_MM, HpglBuilder, mm_to_plotter, order_path_indices,
    simplify_curve_points,
};
use crate::nesting::{
    NestPartInput, NestPath, NestedSheet, NestingConfig, RotationPolicy, run_nesting,
};
use crate::svg_parser::{
    SvgDocument, SvgGroupItem, SvgPathItem, extract_shape_clusters, parse_svg,
};

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CanvasOriginCorner {
    BottomLeft,  // CAD Standard: 0,0 at bottom-left (+Width Right, +Length Up) (Default)
    BottomRight, // Machine Standard: 0,0 at bottom-right (+Width Left, +Length Up)
    TopLeft,     // Screen Standard: 0,0 at top-left (+Width Right, +Length Down)
}

impl CanvasOriginCorner {
    pub fn name(&self) -> &'static str {
        match self {
            CanvasOriginCorner::BottomLeft => "Origin: Bottom-Left (CAD Standard)",
            CanvasOriginCorner::BottomRight => "Origin: Bottom-Right (Machine Standard)",
            CanvasOriginCorner::TopLeft => "Origin: Top-Left (Screen Standard)",
        }
    }

    pub fn short_name(self) -> &'static str {
        match self {
            CanvasOriginCorner::BottomLeft => "Origin: Bottom-Left",
            CanvasOriginCorner::BottomRight => "Origin: Bottom-Right",
            CanvasOriginCorner::TopLeft => "Origin: Top-Left",
        }
    }
}

/// Interface brightness: four fixed levels that never follow the system.
#[cfg_attr(not(test), allow(dead_code))]
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum Brightness {
    Dark,
    #[default]
    MediumDark,
    MediumLight,
    Light,
}

impl Brightness {
    #[cfg(test)]
    pub const ALL: [Brightness; 4] = [
        Brightness::Dark,
        Brightness::MediumDark,
        Brightness::MediumLight,
        Brightness::Light,
    ];

    pub fn is_dark(self) -> bool {
        matches!(self, Brightness::Dark | Brightness::MediumDark)
    }
}

/// Interface accent color: the one color for what is on, chosen or focused.
#[cfg_attr(not(test), allow(dead_code))]
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum Accent {
    #[default]
    Coral,
    Blue,
    Violet,
    Green,
    Amber,
    Pink,
}

impl Accent {
    #[cfg(test)]
    pub const ALL: [Accent; 6] = [
        Accent::Coral,
        Accent::Blue,
        Accent::Violet,
        Accent::Green,
        Accent::Amber,
        Accent::Pink,
    ];

    /// The accent's seed colour (`0xRRGGBB`) on dark panels.
    fn seed_hex(self) -> u32 {
        match self {
            Accent::Coral => 0xf06a52,
            Accent::Blue => 0x5b96ff,
            Accent::Violet => 0xa98bff,
            Accent::Green => 0x3fcf8e,
            Accent::Amber => 0xf5b544,
            Accent::Pink => 0xf36aa3,
        }
    }

    pub fn color(self) -> Color32 {
        let h = self.seed_hex();
        Color32::from_rgb((h >> 16) as u8, (h >> 8) as u8, h as u8)
    }

    /// Slightly deeper accent for high-contrast rendering on light drafting surfaces.
    pub fn light_surface_color(self) -> Color32 {
        match self {
            Accent::Coral => Color32::from_rgb(194, 52, 30),
            Accent::Blue => Color32::from_rgb(37, 99, 235),
            Accent::Violet => Color32::from_rgb(109, 40, 217),
            Accent::Green => Color32::from_rgb(4, 120, 87),
            Accent::Amber => Color32::from_rgb(168, 72, 6),
            Accent::Pink => Color32::from_rgb(190, 24, 93),
        }
    }
}

/// Screen mode: how much of the chrome shows around the canvas.
#[allow(dead_code)]
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum ScreenMode {
    #[default]
    Normal, // Full chrome: panels, header, status bar
    FullScreenMenu, // Canvas fills screen, menu bar stays
    FullScreen,     // Canvas fills everything
    Presentation,   // Active artboard on whole screen, no chrome
}

impl ScreenMode {
    pub fn label(self) -> &'static str {
        match self {
            ScreenMode::Normal => "Normal",
            ScreenMode::FullScreenMenu => "Full Screen with Menu",
            ScreenMode::FullScreen => "Full Screen",
            ScreenMode::Presentation => "Presentation",
        }
    }
}

/// WYSIWYG design rotation applied identically to both Canvas preview and Machine cut.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
enum DesignRotation {
    #[default]
    Deg0,
    Deg90,
    Deg180,
    Deg270,
}

impl DesignRotation {
    const ALL: [DesignRotation; 4] = [
        DesignRotation::Deg0,
        DesignRotation::Deg90,
        DesignRotation::Deg180,
        DesignRotation::Deg270,
    ];

    fn label(self) -> &'static str {
        match self {
            DesignRotation::Deg0 => "0°",
            DesignRotation::Deg90 => "90°",
            DesignRotation::Deg180 => "180°",
            DesignRotation::Deg270 => "270°",
        }
    }
}

/// Compute WCAG relative luminance (0.0 ..= 1.0) for an sRGB Color32.
fn relative_luminance(c: Color32) -> f32 {
    let lin = |channel: u8| -> f32 {
        let v = channel as f32 / 255.0;
        if v <= 0.03928 {
            v / 12.92
        } else {
            ((v + 0.055) / 1.055).powf(2.4)
        }
    };
    0.2126 * lin(c.r()) + 0.7152 * lin(c.g()) + 0.0722 * lin(c.b())
}

/// Choose crisp high-contrast foreground text (white or deep slate) for any fill color.
fn contrast_text_on(bg: Color32) -> Color32 {
    let l_bg = relative_luminance(bg);
    let contrast_white = (1.0 + 0.05) / (l_bg + 0.05);
    let dark_ink = Color32::from_rgb(15, 23, 42);
    let l_dark = relative_luminance(dark_ink);
    let contrast_dark = (l_bg + 0.05) / (l_dark + 0.05);
    if contrast_dark > contrast_white {
        dark_ink
    } else {
        Color32::WHITE
    }
}

/// Semantic color tokens derived from `(Brightness, Accent)`.
#[derive(Debug, Clone, Copy)]
struct ThemePalette {
    dark: bool,
    panel_bg: Color32,
    window_bg: Color32,
    header_bg: Color32,
    toolbar_bg: Color32,
    card_bg: Color32,
    card_stroke: Color32,
    sub_surface_bg: Color32,
    button_bg: Color32,
    button_hover_bg: Color32,
    divider: Color32,
    text_primary: Color32,
    text_secondary: Color32,
    text_muted: Color32,
    accent: Color32,
    accent_soft: Color32,
    on_accent: Color32,
    success: Color32,
    success_bg: Color32,
    warning: Color32,
    warning_bg: Color32,
    danger: Color32,
    danger_bg: Color32,
    info: Color32,
    canvas_bg: Color32,
    grid_minor: Color32,
    grid_major: Color32,
    path_active: Color32,
    path_inactive: Color32,
    weeding_box: Color32,
    origin_color: Color32,
    axis_x: Color32,
    axis_y: Color32,
    hud_bg: Color32,
    hud_border: Color32,
    scrim: Color32,
    layer_tag: Color32,
    group_tag: Color32,
}

impl ThemePalette {
    fn from(brightness: Brightness, accent_choice: Accent) -> Self {
        let dark = brightness.is_dark();
        let accent = if dark {
            accent_choice.color()
        } else {
            accent_choice.light_surface_color()
        };
        let on_accent = contrast_text_on(accent);
        let accent_soft = Color32::from_rgba_unmultiplied(
            accent.r(),
            accent.g(),
            accent.b(),
            if dark { 38 } else { 28 },
        );

        let weeding_box = if accent_choice == Accent::Amber {
            if dark {
                Color32::from_rgb(192, 132, 252)
            } else {
                Color32::from_rgb(147, 51, 234)
            }
        } else if dark {
            Color32::from_rgb(245, 158, 11)
        } else {
            Color32::from_rgb(217, 119, 6)
        };

        match brightness {
            Brightness::Dark => Self {
                dark: true,
                panel_bg: Color32::from_rgb(15, 17, 23),
                window_bg: Color32::from_rgb(20, 23, 31),
                header_bg: Color32::from_rgb(12, 14, 19),
                toolbar_bg: Color32::from_rgb(17, 20, 27),
                card_bg: Color32::from_rgb(22, 25, 34),
                card_stroke: Color32::from_rgb(38, 43, 58),
                sub_surface_bg: Color32::from_rgb(11, 13, 18),
                button_bg: Color32::from_rgb(32, 37, 50),
                button_hover_bg: Color32::from_rgb(44, 51, 68),
                divider: Color32::from_rgb(34, 39, 52),
                text_primary: Color32::from_rgb(236, 240, 248),
                text_secondary: Color32::from_rgb(168, 178, 198),
                text_muted: Color32::from_rgb(118, 128, 150),
                accent,
                accent_soft,
                on_accent,
                success: Color32::from_rgb(52, 211, 153),
                success_bg: Color32::from_rgb(16, 46, 35),
                warning: Color32::from_rgb(251, 191, 36),
                warning_bg: Color32::from_rgb(50, 38, 16),
                danger: Color32::from_rgb(248, 113, 113),
                danger_bg: Color32::from_rgb(54, 20, 24),
                info: Color32::from_rgb(96, 165, 250),
                canvas_bg: Color32::from_rgb(13, 15, 20),
                grid_minor: Color32::from_rgb(24, 27, 37),
                grid_major: Color32::from_rgb(38, 43, 58),
                path_active: accent,
                path_inactive: Color32::from_rgb(68, 75, 94),
                weeding_box,
                origin_color: Color32::from_rgb(239, 68, 68),
                axis_x: Color32::from_rgb(248, 113, 113),
                axis_y: Color32::from_rgb(74, 222, 128),
                hud_bg: Color32::from_rgba_unmultiplied(16, 19, 27, 228),
                hud_border: Color32::from_rgb(44, 50, 68),
                scrim: Color32::from_rgba_unmultiplied(6, 8, 12, 175),
                layer_tag: Color32::from_rgb(96, 165, 250),
                group_tag: Color32::from_rgb(251, 191, 36),
            },
            Brightness::MediumDark => Self {
                dark: true,
                panel_bg: Color32::from_rgb(26, 29, 38),
                window_bg: Color32::from_rgb(32, 36, 48),
                header_bg: Color32::from_rgb(21, 24, 32),
                toolbar_bg: Color32::from_rgb(28, 32, 42),
                card_bg: Color32::from_rgb(35, 39, 52),
                card_stroke: Color32::from_rgb(54, 60, 78),
                sub_surface_bg: Color32::from_rgb(20, 23, 31),
                button_bg: Color32::from_rgb(46, 52, 69),
                button_hover_bg: Color32::from_rgb(58, 66, 88),
                divider: Color32::from_rgb(48, 54, 70),
                text_primary: Color32::from_rgb(240, 244, 252),
                text_secondary: Color32::from_rgb(180, 190, 210),
                text_muted: Color32::from_rgb(134, 145, 168),
                accent,
                accent_soft,
                on_accent,
                success: Color32::from_rgb(52, 211, 153),
                success_bg: Color32::from_rgb(20, 54, 42),
                warning: Color32::from_rgb(251, 191, 36),
                warning_bg: Color32::from_rgb(58, 44, 20),
                danger: Color32::from_rgb(248, 113, 113),
                danger_bg: Color32::from_rgb(62, 24, 28),
                info: Color32::from_rgb(96, 165, 250),
                canvas_bg: Color32::from_rgb(20, 22, 30),
                grid_minor: Color32::from_rgb(31, 35, 48),
                grid_major: Color32::from_rgb(48, 54, 72),
                path_active: accent,
                path_inactive: Color32::from_rgb(84, 92, 114),
                weeding_box,
                origin_color: Color32::from_rgb(239, 68, 68),
                axis_x: Color32::from_rgb(248, 113, 113),
                axis_y: Color32::from_rgb(74, 222, 128),
                hud_bg: Color32::from_rgba_unmultiplied(24, 27, 36, 228),
                hud_border: Color32::from_rgb(56, 63, 84),
                scrim: Color32::from_rgba_unmultiplied(8, 10, 15, 170),
                layer_tag: Color32::from_rgb(96, 165, 250),
                group_tag: Color32::from_rgb(251, 191, 36),
            },
            Brightness::MediumLight => Self {
                dark: false,
                panel_bg: Color32::from_rgb(236, 239, 246),
                window_bg: Color32::from_rgb(247, 249, 253),
                header_bg: Color32::from_rgb(227, 232, 241),
                toolbar_bg: Color32::from_rgb(241, 244, 250),
                card_bg: Color32::from_rgb(248, 250, 254),
                card_stroke: Color32::from_rgb(203, 211, 225),
                sub_surface_bg: Color32::from_rgb(228, 233, 243),
                button_bg: Color32::from_rgb(230, 235, 245),
                button_hover_bg: Color32::from_rgb(214, 222, 236),
                divider: Color32::from_rgb(210, 217, 230),
                text_primary: Color32::from_rgb(15, 23, 42),
                text_secondary: Color32::from_rgb(51, 65, 85),
                text_muted: Color32::from_rgb(100, 116, 139),
                accent,
                accent_soft,
                on_accent,
                success: Color32::from_rgb(5, 150, 105),
                success_bg: Color32::from_rgb(209, 250, 229),
                warning: Color32::from_rgb(180, 83, 9),
                warning_bg: Color32::from_rgb(254, 243, 199),
                danger: Color32::from_rgb(220, 38, 38),
                danger_bg: Color32::from_rgb(254, 226, 226),
                info: Color32::from_rgb(37, 99, 235),
                canvas_bg: Color32::from_rgb(244, 247, 252),
                grid_minor: Color32::from_rgb(228, 234, 244),
                grid_major: Color32::from_rgb(203, 213, 225),
                path_active: accent,
                path_inactive: Color32::from_rgb(148, 163, 184),
                weeding_box,
                origin_color: Color32::from_rgb(220, 38, 38),
                axis_x: Color32::from_rgb(220, 38, 38),
                axis_y: Color32::from_rgb(22, 163, 74),
                hud_bg: Color32::from_rgba_unmultiplied(255, 255, 255, 235),
                hud_border: Color32::from_rgb(194, 203, 219),
                scrim: Color32::from_rgba_unmultiplied(15, 23, 42, 115),
                layer_tag: Color32::from_rgb(37, 99, 235),
                group_tag: Color32::from_rgb(180, 83, 9),
            },
            Brightness::Light => Self {
                dark: false,
                panel_bg: Color32::from_rgb(247, 248, 252),
                window_bg: Color32::from_rgb(255, 255, 255),
                header_bg: Color32::from_rgb(241, 244, 249),
                toolbar_bg: Color32::from_rgb(248, 250, 253),
                card_bg: Color32::from_rgb(255, 255, 255),
                card_stroke: Color32::from_rgb(220, 226, 236),
                sub_surface_bg: Color32::from_rgb(241, 245, 249),
                button_bg: Color32::from_rgb(238, 242, 249),
                button_hover_bg: Color32::from_rgb(224, 231, 243),
                divider: Color32::from_rgb(226, 232, 240),
                text_primary: Color32::from_rgb(15, 23, 42),
                text_secondary: Color32::from_rgb(71, 85, 105),
                text_muted: Color32::from_rgb(100, 116, 139),
                accent,
                accent_soft,
                on_accent,
                success: Color32::from_rgb(5, 150, 105),
                success_bg: Color32::from_rgb(209, 250, 229),
                warning: Color32::from_rgb(180, 83, 9),
                warning_bg: Color32::from_rgb(254, 243, 199),
                danger: Color32::from_rgb(220, 38, 38),
                danger_bg: Color32::from_rgb(254, 226, 226),
                info: Color32::from_rgb(37, 99, 235),
                canvas_bg: Color32::from_rgb(252, 253, 255),
                grid_minor: Color32::from_rgb(238, 242, 248),
                grid_major: Color32::from_rgb(216, 224, 236),
                path_active: accent,
                path_inactive: Color32::from_rgb(148, 163, 184),
                weeding_box,
                origin_color: Color32::from_rgb(220, 38, 38),
                axis_x: Color32::from_rgb(220, 38, 38),
                axis_y: Color32::from_rgb(22, 163, 74),
                hud_bg: Color32::from_rgba_unmultiplied(255, 255, 255, 240),
                hud_border: Color32::from_rgb(208, 216, 229),
                scrim: Color32::from_rgba_unmultiplied(15, 23, 42, 100),
                layer_tag: Color32::from_rgb(37, 99, 235),
                group_tag: Color32::from_rgb(180, 83, 9),
            },
        }
    }
}

/// Physical media sheet sizes for the workspace. Phase 1 stores the sheet
/// definition in app state; the canvas/nesting integration comes later.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SheetPreset {
    A4,
    Letter,
    A3,
    Square12,
    Wide12x24,
    Custom,
}

impl SheetPreset {
    pub fn all() -> &'static [SheetPreset] {
        &[
            SheetPreset::A4,
            SheetPreset::Letter,
            SheetPreset::A3,
            SheetPreset::Square12,
            SheetPreset::Wide12x24,
            SheetPreset::Custom,
        ]
    }

    pub fn name(&self) -> &'static str {
        match self {
            SheetPreset::A4 => "A4 · 210 × 297 mm",
            SheetPreset::Letter => "US Letter · 8.5 × 11 in",
            SheetPreset::A3 => "A3 · 297 × 420 mm",
            SheetPreset::Square12 => "Square · 12 × 12 in",
            SheetPreset::Wide12x24 => "Wide · 12 × 24 in",
            SheetPreset::Custom => "Custom size",
        }
    }

    /// Sheet dimensions in millimetres, or `None` for a custom size.
    pub fn dims_mm(&self) -> Option<(f64, f64)> {
        match self {
            SheetPreset::A4 => Some((210.0, 297.0)),
            SheetPreset::Letter => Some((215.9, 279.4)),
            SheetPreset::A3 => Some((297.0, 420.0)),
            SheetPreset::Square12 => Some((304.8, 304.8)),
            SheetPreset::Wide12x24 => Some((304.8, 609.6)),
            SheetPreset::Custom => None,
        }
    }
}

const MM_PER_INCH: f64 = 25.4;

#[cfg(test)]
const EMBEDDED_JAI_GANESH_SVG: &str = include_str!("../samples/jai_ganesh.svg");

const EMBEDDED_TEST_CUT_SVG: &str = r#"<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 30 30" width="30mm" height="30mm">
  <!-- Outer calibration square (20mm x 20mm) -->
  <rect x="5" y="5" width="20" height="20" fill="none" stroke="black" stroke-width="0.5"/>
  <!-- Inner calibration circle (14mm diameter) -->
  <circle cx="15" cy="15" r="7" fill="none" stroke="black" stroke-width="0.5"/>
</svg>"#;

const EMBEDDED_AXIS_TEST_SVG: &str = r#"<svg xmlns="http://www.w3.org/2000/svg" width="75mm" height="50mm" viewBox="0 0 75 50">
  <!-- Origin crosshair at (5, 5) -->
  <line x1="2" y1="5" x2="8" y2="5" stroke="black" stroke-width="0.5"/>
  <line x1="5" y1="2" x2="5" y2="8" stroke="black" stroke-width="0.5"/>

  <!-- X Axis (Longer: 50mm, from 5 to 55) -->
  <line x1="5" y1="5" x2="55" y2="5" stroke="black" stroke-width="0.5"/>
  <!-- X Arrowhead -->
  <polyline points="50,8 55,5 50,2" fill="none" stroke="black" stroke-width="0.5"/>
  <!-- Letter X -->
  <line x1="57" y1="2" x2="63" y2="8" stroke="black" stroke-width="0.5"/>
  <line x1="57" y1="8" x2="63" y2="2" stroke="black" stroke-width="0.5"/>

  <!-- Y Axis (Shorter: 30mm, from 5 to 35) -->
  <line x1="5" y1="5" x2="5" y2="35" stroke="black" stroke-width="0.5"/>
  <!-- Y Arrowhead -->
  <polyline points="2,30 5,35 8,30" fill="none" stroke="black" stroke-width="0.5"/>
  <!-- Letter Y -->
  <polyline points="2,42 5,38 8,42" fill="none" stroke="black" stroke-width="0.5"/>
  <line x1="5" y1="38" x2="5" y2="34" stroke="black" stroke-width="0.5"/>

  <!-- Asymmetric orientation test glyph: Letter F -->
  <line x1="20" y1="12" x2="20" y2="26" stroke="black" stroke-width="0.5"/>
  <line x1="20" y1="26" x2="29" y2="26" stroke="black" stroke-width="0.5"/>
  <line x1="20" y1="19" x2="26" y2="19" stroke="black" stroke-width="0.5"/>

  <!-- 10mm calibration reference square -->
  <rect x="35" y="12" width="10" height="10" fill="none" stroke="black" stroke-width="0.5"/>
</svg>"#;

#[derive(Default, Clone)]
pub struct TransformedOutput {
    pub active_paths: Vec<Vec<kurbo::Point>>,
    pub inactive_paths: Vec<Vec<kurbo::Point>>,
    pub weeding_box: Option<Vec<kurbo::Point>>,
}

struct TestBoxPlan {
    hpgl: String,
    width_mm: f64,
    height_mm: f64,
    bounds: (f64, f64, f64, f64),
}

pub enum SerialCommand {
    ExecuteHpgl {
        hpgl: String,
        machine_speed_mms: f64,
        extra_curve_delay_ms: u64,
        mark_sheet_done: bool,
    },
    RawCommand {
        cmd: String,
        description: String,
    },
    EmergencyHalt,
    ConfigurePort {
        port: String,
        baud: u32,
        flow: FlowControlMode,
    },
    /// Force-close the current serial device and reopen it.
    /// Used when the device stops responding or the user clicks Reconnect.
    Reconnect,
}

pub enum SerialResponse {
    Log(String),
    CutProgress { sent: usize, total: usize },
    CutCompleted { success: bool, mark_sheet_done: bool },
    CommandCompleted,
    PortConnected,
    PortDisconnected,
    PortError(String),
}

fn send_serial_response(
    tx: &Sender<SerialResponse>,
    repaint_ctx: &OnceLock<egui::Context>,
    resp: SerialResponse,
) {
    let _ = tx.send(resp);
    if let Some(ctx) = repaint_ctx.get() {
        ctx.request_repaint();
    }
}

fn ensure_device<'a>(
    device: &'a mut Option<RedsailDevice>,
    port: &str,
    baud: u32,
    flow: FlowControlMode,
    resp: &Sender<SerialResponse>,
    repaint_ctx: &OnceLock<egui::Context>,
) -> Option<&'a mut RedsailDevice> {
    if port.is_empty() {
        send_serial_response(
            resp,
            repaint_ctx,
            SerialResponse::PortError("No serial port selected".to_string()),
        );
        return None;
    }
    if device.is_none() {
        match RedsailDevice::open(port, baud, flow) {
            Ok(dev) => {
                *device = Some(dev);
                send_serial_response(resp, repaint_ctx, SerialResponse::PortConnected);
            }
            Err(e) => {
                send_serial_response(resp, repaint_ctx, SerialResponse::PortError(e));
                return None;
            }
        }
    }
    device.as_mut()
}

fn spawn_serial_worker(
    initial_port: String,
    initial_baud: u32,
    initial_flow: FlowControlMode,
    cmd_rx: Receiver<SerialCommand>,
    resp_tx: Sender<SerialResponse>,
    abort_flag: Arc<AtomicBool>,
    repaint_ctx: Arc<OnceLock<egui::Context>>,
) {
    std::thread::spawn(move || {
        let mut active_device: Option<RedsailDevice> = None;
        let mut current_port = initial_port;
        let mut current_baud = initial_baud;
        let mut current_flow = initial_flow;

        while let Ok(cmd) = cmd_rx.recv() {
            match cmd {
                SerialCommand::ConfigurePort { port, baud, flow } => {
                    if port != current_port || baud != current_baud || flow != current_flow {
                        active_device = None;
                        send_serial_response(
                            &resp_tx,
                            &repaint_ctx,
                            SerialResponse::PortDisconnected,
                        );
                        current_port = port;
                        current_baud = baud;
                        current_flow = flow;
                    }
                }
                SerialCommand::Reconnect => {
                    // Force-close the current device so the next operation reopens it.
                    active_device = None;
                    send_serial_response(&resp_tx, &repaint_ctx, SerialResponse::PortDisconnected);
                    if !current_port.is_empty() {
                        // Attempt to reopen immediately.
                        if let Some(dev) = ensure_device(
                            &mut active_device,
                            &current_port,
                            current_baud,
                            current_flow,
                            &resp_tx,
                            &repaint_ctx,
                        ) {
                            let _ = dev; // device is now open; PortConnected already sent by ensure_device
                        }
                    }
                }
                SerialCommand::RawCommand { cmd, description } => {
                    abort_flag.store(false, Ordering::SeqCst);
                    if let Some(dev) = ensure_device(
                        &mut active_device,
                        &current_port,
                        current_baud,
                        current_flow,
                        &resp_tx,
                        &repaint_ctx,
                    ) {
                        match dev.send_hpgl_logged(&cmd, &mut |chunk| {
                            send_serial_response(
                                &resp_tx,
                                &repaint_ctx,
                                SerialResponse::Log(format!("[TX] {}", chunk)),
                            );
                        }) {
                            Ok(_) => {
                                send_serial_response(
                                    &resp_tx,
                                    &repaint_ctx,
                                    SerialResponse::Log(format!("[Machine] {}", description)),
                                );
                                send_serial_response(
                                    &resp_tx,
                                    &repaint_ctx,
                                    SerialResponse::CommandCompleted,
                                );
                            }
                            Err(e) => {
                                active_device = None;
                                send_serial_response(
                                    &resp_tx,
                                    &repaint_ctx,
                                    SerialResponse::PortDisconnected,
                                );
                                send_serial_response(
                                    &resp_tx,
                                    &repaint_ctx,
                                    SerialResponse::PortError(format!("Command failed: {}", e)),
                                );
                            }
                        }
                    }
                }
                SerialCommand::ExecuteHpgl {
                    hpgl,
                    machine_speed_mms,
                    extra_curve_delay_ms,
                    mark_sheet_done,
                } => {
                    abort_flag.store(false, Ordering::SeqCst);
                    let progress = Arc::new(AtomicUsize::new(0));
                    let total_bytes = hpgl.len();

                    if let Some(dev) = ensure_device(
                        &mut active_device,
                        &current_port,
                        current_baud,
                        current_flow,
                        &resp_tx,
                        &repaint_ctx,
                    ) {
                        let prog_clone = progress.clone();
                        let resp_clone = resp_tx.clone();
                        let flag_clone = abort_flag.clone();
                        let done_flag = Arc::new(AtomicBool::new(false));
                        let done_clone = done_flag.clone();
                        let ctx_clone = repaint_ctx.clone();

                        let monitor = std::thread::spawn(move || {
                            let mut last_sent = 0;
                            while !flag_clone.load(Ordering::SeqCst)
                                && !done_clone.load(Ordering::SeqCst)
                            {
                                let current = prog_clone.load(Ordering::SeqCst);
                                if current != last_sent {
                                    last_sent = current;
                                    send_serial_response(
                                        &resp_clone,
                                        &ctx_clone,
                                        SerialResponse::CutProgress {
                                            sent: current,
                                            total: total_bytes,
                                        },
                                    );
                                }
                                if current >= total_bytes {
                                    break;
                                }
                                std::thread::sleep(Duration::from_millis(50));
                            }
                        });

                        let res = dev.send_hpgl_cancellable_paced_logged(
                            &hpgl,
                            Some(&abort_flag),
                            Some(&progress),
                            machine_speed_mms,
                            extra_curve_delay_ms,
                            &mut |chunk| {
                                send_serial_response(
                                    &resp_tx,
                                    &repaint_ctx,
                                    SerialResponse::Log(format!("[TX] {}", chunk)),
                                );
                            },
                        );
                        done_flag.store(true, Ordering::SeqCst);
                        let _ = monitor.join();

                        match res {
                            Ok(true) => {
                                send_serial_response(
                                    &resp_tx,
                                    &repaint_ctx,
                                    SerialResponse::CutProgress {
                                        sent: total_bytes,
                                        total: total_bytes,
                                    },
                                );
                                send_serial_response(
                                    &resp_tx,
                                    &repaint_ctx,
                                    SerialResponse::CutCompleted {
                                        success: true,
                                        mark_sheet_done,
                                    },
                                );
                            }
                            Ok(false) => {
                                send_serial_response(
                                    &resp_tx,
                                    &repaint_ctx,
                                    SerialResponse::CutCompleted {
                                        success: false,
                                        mark_sheet_done,
                                    },
                                );
                            }
                            Err(e) => {
                                active_device = None;
                                send_serial_response(
                                    &resp_tx,
                                    &repaint_ctx,
                                    SerialResponse::PortDisconnected,
                                );
                                send_serial_response(
                                    &resp_tx,
                                    &repaint_ctx,
                                    SerialResponse::PortError(format!("Cut error: {}", e)),
                                );
                                send_serial_response(
                                    &resp_tx,
                                    &repaint_ctx,
                                    SerialResponse::CutCompleted {
                                        success: false,
                                        mark_sheet_done,
                                    },
                                );
                            }
                        }
                    } else {
                        send_serial_response(
                            &resp_tx,
                            &repaint_ctx,
                            SerialResponse::CutCompleted {
                                success: false,
                                mark_sheet_done,
                            },
                        );
                    }
                }
                SerialCommand::EmergencyHalt => {
                    abort_flag.store(true, Ordering::SeqCst);
                    if let Some(dev) = active_device.as_mut() {
                        let _ = dev.emergency_halt();
                    } else if !current_port.is_empty()
                        && let Ok(mut dev) =
                            RedsailDevice::open(&current_port, current_baud, current_flow)
                    {
                        let _ = dev.emergency_halt();
                    }
                    send_serial_response(
                        &resp_tx,
                        &repaint_ctx,
                        SerialResponse::Log(
                            "[EMERGENCY STOP] Cutter stopped immediately. Blade lifted."
                                .to_string(),
                        ),
                    );
                }
            }
        }
    });
}

fn render_path_item(
    ui: &mut egui::Ui,
    path: &mut SvgPathItem,
    depth: usize,
    dirty: &mut bool,
    palette: &ThemePalette,
) {
    ui.horizontal(|ui| {
        ui.add_space((depth as f32) * 14.0);
        if eye_toggle(ui, palette, &mut path.selected).clicked() {
            *dirty = true;
        }
        let badge = if path.is_closed { "Closed" } else { "Open" };
        let path_label = if !path.name.is_empty() {
            path.name.clone()
        } else if !path.id.is_empty() {
            format!("#{}", path.id)
        } else {
            format!("Path ({} pts)", path.points.len())
        };
        let text_color = if path.selected {
            palette.text_primary
        } else {
            palette.text_muted
        };
        ui.label(egui::RichText::new(path_label).size(11.5).color(text_color));
        ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
            ui.label(
                egui::RichText::new(badge)
                    .size(10.0)
                    .color(if path.selected {
                        palette.text_secondary
                    } else {
                        palette.text_muted
                    }),
            );
        });
    });
}

fn render_group_item(
    ui: &mut egui::Ui,
    group: &mut SvgGroupItem,
    depth: usize,
    dirty: &mut bool,
    palette: &ThemePalette,
) {
    let indent = (depth as f32) * 14.0;
    let total = group.total_paths();
    if total == 0 {
        return;
    }
    let sel_count = group.selected_paths();
    let is_all = sel_count == total;
    let is_none = sel_count == 0;

    ui.horizontal(|ui| {
        ui.add_space(indent);
        let arrow = if group.expanded {
            icons::CARET_DOWN
        } else {
            icons::CARET_RIGHT
        };
        if icon_button(ui, palette, arrow, 18.0, 10.0, palette.text_muted).clicked() {
            group.expanded = !group.expanded;
        }

        let mut checked = is_all;
        if eye_toggle(ui, palette, &mut checked).clicked() {
            *dirty = true;
            if is_all {
                group.set_selected_recursive(false);
            } else {
                group.set_selected_recursive(true);
            }
        }

        let tag = if group.is_layer {
            egui::RichText::new("Layer")
                .color(palette.layer_tag)
                .strong()
                .size(10.5)
        } else {
            egui::RichText::new("Group")
                .color(palette.group_tag)
                .size(10.5)
        };
        ui.label(tag);

        let display_name = if !group.name.is_empty() {
            &group.name
        } else if !group.id.is_empty() {
            &group.id
        } else {
            "Group"
        };

        let count_color = if is_all {
            palette.accent
        } else if is_none {
            palette.text_muted
        } else {
            palette.warning
        };

        ui.label(
            egui::RichText::new(display_name)
                .size(11.5)
                .color(if is_none {
                    palette.text_muted
                } else {
                    palette.text_primary
                }),
        );
        ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
            ui.label(
                egui::RichText::new(format!("{}/{}", sel_count, total))
                    .monospace()
                    .size(10.5)
                    .color(count_color),
            );
        });
    });

    if group.expanded {
        for sub_grp in &mut group.groups {
            render_group_item(ui, sub_grp, depth + 1, dirty, palette);
        }
        for path in &mut group.paths {
            render_path_item(ui, path, depth + 1, dirty, palette);
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct DocNestOptions {
    quantity: usize,
    split_shapes: bool,
}

impl Default for DocNestOptions {
    fn default() -> Self {
        Self {
            quantity: 1,
            split_shapes: false,
        }
    }
}

pub struct RedsailGuiApp {
    #[cfg(feature = "eguidev")]
    #[allow(dead_code)]
    devmcp: DevMcp,
    loaded_docs: Vec<SvgDocument>,
    doc_nest_opts: Vec<DocNestOptions>,
    file_picker_tx: Sender<Vec<PathBuf>>,
    file_picker_rx: Receiver<Vec<PathBuf>>,
    blade_offset: f64,
    flatten_tolerance: f64,
    machine_speed_mms: u32,
    auto_speed_by_cut_length: bool,
    curve_delay_ms: u32,
    max_cut_width: f64,
    min_feature: f64,

    // Media sheet definition & 2D nesting state ("SHEET SIZE" section).
    sheet_preset: SheetPreset,
    sheet_width_mm: f64,
    sheet_height_mm: f64,
    nest_spacing_mm: f64,
    nest_margin_mm: f64,
    nest_allow_holes: bool,
    nest_strip_mode: bool,
    nesting_active: bool,
    nested_sheets: Vec<NestedSheet>,
    nest_unplaced: Vec<(usize, String, usize)>,
    nest_total_util_pct: f64,
    last_nest_ms: u128,
    active_sheet_idx: usize,
    show_files_section: bool,
    show_sheet_section: bool,
    show_size_section: bool,
    show_weeding_section: bool,
    show_cut_params_section: bool,
    scale: f64,
    custom_width_mm: f64,
    custom_height_mm: f64,
    orig_width_mm: f64,
    orig_height_mm: f64,
    lock_aspect_ratio: bool,
    normalize_origin: bool,

    // Design orientation (WYSIWYG — affects both Canvas preview and Machine cut)
    design_rotation: DesignRotation,
    design_mirror_h: bool,
    design_mirror_v: bool,

    // Hardware plotter axis calibration (matches physical feed/carriage wiring)
    machine_flip_x: bool,
    machine_flip_y: bool,
    machine_swap_xy: bool,

    add_weeding_box: bool,
    weeding_margin: f64,
    ports: Vec<DetectedPort>,
    selected_port: String,
    device_connected: bool,
    baud: u32,
    flow_mode: FlowControlMode,
    status_log: Vec<String>,
    cutter_x_steps: i32,
    cutter_y_steps: i32,
    show_design_panel: bool,
    show_machine_panel: bool,
    show_console_log: bool,
    show_grid: bool,
    preview_machine_axes: bool,
    developer_mode: bool,
    jog_step_mm: f64,
    est_pos_x: f64,
    est_pos_y: f64,
    is_cutting: bool,
    abort_flag: Arc<AtomicBool>,
    cut_progress_bytes: usize,
    cut_total_bytes: usize,
    cmd_tx: Sender<SerialCommand>,
    resp_rx: Receiver<SerialResponse>,
    repaint_ctx: Arc<OnceLock<egui::Context>>,
    canvas_zoom: f32,
    canvas_pan: Vec2,
    pending_fit_view: bool,
    pub canvas_origin_corner: CanvasOriginCorner,
    pub measure_mode: bool,
    measure_start_mm: Option<Pos2>,
    measure_end_mm: Option<Pos2>,
    is_measuring: bool,
    pub pos_x_mm: f64,
    pub pos_y_mm: f64,
    pub pos_active_only: bool,
    pub target_move_x: f64,
    pub target_move_y: f64,

    // Interface theme — four brightness levels, six accent colors.
    ui_brightness: Brightness,
    ui_accent: Accent,
    applied_theme: Option<(Brightness, Accent)>,
    fonts_loaded: bool,

    // Screen mode — how much chrome shows around the canvas.
    screen_mode: ScreenMode,

    // Pending destructive action awaiting user confirmation.
    confirm_action: Option<ConfirmAction>,

    // Transform cache: separate canvas (display) and machine (cutting) caches
    // since they use different axis controls.
    canvas_cache: Option<TransformedOutput>,
    machine_cache: Option<TransformedOutput>,
    transform_dirty: bool,
}

/// Destructive actions that require explicit user confirmation before executing.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum ConfirmAction {
    EmergencyStop,
}

const DEFAULT_SERIAL_PORT: &str = "/dev/ttyUSB0";

fn find_preferred_port(ports: &[DetectedPort]) -> String {
    ports
        .iter()
        .find(|p| p.is_likely_cutter)
        .or_else(|| ports.iter().find(|p| p.name == DEFAULT_SERIAL_PORT))
        .or_else(|| ports.first())
        .map(|p| p.name.clone())
        .unwrap_or_else(|| DEFAULT_SERIAL_PORT.to_string())
}

/// Consistent card container for studio & machine panels.
fn panel_card<R>(
    ui: &mut egui::Ui,
    palette: &ThemePalette,
    add_contents: impl FnOnce(&mut egui::Ui) -> R,
) -> egui::InnerResponse<R> {
    egui::Frame::NONE
        .fill(palette.card_bg)
        .stroke(Stroke::new(1.0_f32, palette.card_stroke))
        .corner_radius(egui::CornerRadius::same(8))
        .inner_margin(egui::Margin::symmetric(10, 9))
        .show(ui, add_contents)
}

/// Compact directional arrow button for collapsing and expanding side panels.
fn panel_arrow_button(
    ui: &mut egui::Ui,
    palette: &ThemePalette,
    label: &str,
    tooltip: &str,
    min_size: Vec2,
) -> bool {
    let btn = egui::Button::new(
        egui::RichText::new(label)
            .size(11.5)
            .strong()
            .color(palette.text_secondary),
    )
    .fill(palette.button_bg)
    .stroke(Stroke::NONE)
    .corner_radius(egui::CornerRadius::same(6));
    let response = ui.add_sized(min_size, btn).on_hover_text(tooltip);
    response.clicked()
}

/// Compact button with balanced vertical padding matching 22px icon/pill rows.
fn compact_button(ui: &mut egui::Ui, label: impl Into<String>) -> egui::Response {
    ui.scope(|ui| {
        ui.spacing_mut().button_padding = Vec2::new(8.0, 3.0);
        ui.add(
            egui::Button::new(egui::RichText::new(label.into()).size(11.0))
                .min_size(Vec2::new(0.0, 22.0))
                .corner_radius(egui::CornerRadius::same(5)),
        )
    })
    .inner
}

/// Square, fully-rounded (circular) icon-only button.
fn icon_button(
    ui: &mut egui::Ui,
    palette: &ThemePalette,
    icon: &str,
    size: f32,
    icon_size: f32,
    color: Color32,
) -> egui::Response {
    let (rect, response) = ui.allocate_exact_size(Vec2::splat(size), egui::Sense::click());
    let fill = if response.is_pointer_button_down_on() {
        palette.accent
    } else if response.hovered() || response.has_focus() {
        palette.button_hover_bg
    } else {
        palette.button_bg
    };
    let fg = if response.is_pointer_button_down_on() {
        palette.on_accent
    } else {
        color
    };
    ui.painter()
        .rect_filled(rect, egui::CornerRadius::same(255), fill);
    ui.painter().text(
        rect.center(),
        egui::Align2::CENTER_CENTER,
        icon,
        egui::FontId::proportional(icon_size),
        fg,
    );
    response
}

/// Square, fully-rounded (circular) icon-only toggle button.
fn icon_toggle_button(
    ui: &mut egui::Ui,
    palette: &ThemePalette,
    active: &mut bool,
    icon: &str,
    size: f32,
    icon_size: f32,
) -> egui::Response {
    let (rect, mut response) = ui.allocate_exact_size(Vec2::splat(size), egui::Sense::click());
    if response.clicked() {
        *active = !*active;
        response.mark_changed();
    }
    let fill = if *active || response.is_pointer_button_down_on() {
        palette.accent
    } else if response.hovered() || response.has_focus() {
        palette.button_hover_bg
    } else {
        palette.button_bg
    };
    let fg = if *active || response.is_pointer_button_down_on() {
        palette.on_accent
    } else {
        palette.text_primary
    };
    ui.painter()
        .rect_filled(rect, egui::CornerRadius::same(255), fill);
    ui.painter().text(
        rect.center(),
        egui::Align2::CENTER_CENTER,
        icon,
        egui::FontId::proportional(icon_size),
        fg,
    );
    response
}

/// Compact uppercase section header used by the studio sidebar.
struct SectionHeaderAction {
    toggled: bool,
}

fn sidebar_section_header<R>(
    ui: &mut egui::Ui,
    palette: &ThemePalette,
    title: &str,
    count: Option<usize>,
    open: bool,
    trailing: impl FnOnce(&mut egui::Ui) -> R,
) -> SectionHeaderAction {
    let mut action = SectionHeaderAction { toggled: false };
    ui.horizontal(|ui| {
        let chevron = if open {
            icons::CARET_DOWN
        } else {
            icons::CARET_RIGHT
        };
        if icon_button(ui, palette, chevron, 20.0, 10.0, palette.text_muted)
            .on_hover_text(if open {
                "Collapse section"
            } else {
                "Expand section"
            })
            .clicked()
        {
            action.toggled = true;
        }

        ui.label(
            egui::RichText::new(title)
                .strong()
                .size(11.0)
                .color(palette.text_secondary),
        );

        if let Some(n) = count {
            egui::Frame::NONE
                .fill(palette.accent_soft)
                .corner_radius(egui::CornerRadius::same(5))
                .inner_margin(egui::Margin::symmetric(6, 1))
                .show(ui, |ui| {
                    ui.label(
                        egui::RichText::new(n.to_string())
                            .monospace()
                            .size(10.0)
                            .strong()
                            .color(palette.accent),
                    );
                });
        }

        ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
            let _ = trailing(ui);
        });
    });
    action
}

/// Dashed import drop target that mirrors the reference nesting UI.
fn dashed_drop_zone(
    ui: &mut egui::Ui,
    palette: &ThemePalette,
    external_hover: bool,
) -> egui::Response {
    let (rect, response) =
        ui.allocate_exact_size(egui::vec2(ui.available_width(), 74.0), egui::Sense::click());
    let active = response.hovered() || external_hover;
    let painter = ui.painter();

    painter.rect_filled(
        rect,
        egui::CornerRadius::same(8),
        if active {
            palette.accent_soft
        } else {
            palette.sub_surface_bg
        },
    );

    let stroke = Stroke::new(
        if active { 1.4_f32 } else { 1.1_f32 },
        if active {
            palette.accent
        } else {
            palette.card_stroke
        },
    );
    let border = rect.shrink(1.0);
    let corners = [
        border.left_top(),
        border.right_top(),
        border.right_bottom(),
        border.left_bottom(),
        border.left_top(),
    ];
    for pair in corners.windows(2) {
        painter.extend(egui::Shape::dashed_line(pair, stroke, 5.0, 4.0));
    }

    let center = rect.center();
    painter.text(
        center + Vec2::new(0.0, -15.0),
        egui::Align2::CENTER_CENTER,
        icons::FILE_SVG,
        egui::FontId::proportional(17.0),
        if active {
            palette.accent
        } else {
            palette.text_muted
        },
    );
    painter.text(
        center + Vec2::new(0.0, 7.0),
        egui::Align2::CENTER_CENTER,
        "Drop SVG files here",
        egui::FontId::proportional(12.0),
        palette.text_primary,
    );
    painter.text(
        center + Vec2::new(0.0, 23.0),
        egui::Align2::CENTER_CENTER,
        "or click to browse",
        egui::FontId::proportional(10.5),
        palette.text_muted,
    );

    response.on_hover_cursor(egui::CursorIcon::PointingHand)
}

/// Checkbox that paints a crisp accent-filled indicator when checked.
fn dot_checkbox(
    ui: &mut egui::Ui,
    palette: &ThemePalette,
    checked: &mut bool,
    label: &str,
) -> egui::Response {
    let icon_size = (ui.spacing().interact_size.y - 2.0).max(16.0);
    let font_id = ui.style().text_styles[&egui::TextStyle::Body].clone();
    let galley = if label.is_empty() {
        None
    } else {
        Some(ui.fonts(|f| {
            f.layout(
                label.to_string(),
                font_id.clone(),
                palette.text_primary,
                f32::INFINITY,
            )
        }))
    };
    let label_size = galley.as_ref().map(|g| g.size().x).unwrap_or(0.0);
    let gap = if label.is_empty() {
        0.0
    } else {
        ui.spacing().item_spacing.x
    };
    let total_width = icon_size + gap + label_size;

    let (rect, mut response) =
        ui.allocate_exact_size(egui::vec2(total_width, icon_size), egui::Sense::click());

    if response.clicked() {
        *checked = !*checked;
        response.mark_changed();
    }

    let box_rect = egui::Rect::from_min_size(rect.min, egui::vec2(icon_size, icon_size));
    let center = box_rect.center();
    let radius = icon_size * 0.5;
    let hovered = response.hovered() || response.has_focus();

    if *checked {
        ui.painter().circle_filled(center, radius, palette.accent);
        if hovered {
            ui.painter().circle_stroke(
                center,
                radius + 1.5,
                Stroke::new(1.5_f32, palette.accent),
            );
        }
        ui.painter()
            .circle_filled(center, radius * 0.42, palette.on_accent);
    } else {
        let stroke_color = if hovered {
            palette.accent
        } else {
            palette.card_stroke
        };
        ui.painter()
            .circle_filled(center, radius, palette.sub_surface_bg);
        ui.painter().circle_stroke(
            center,
            radius - 0.6,
            Stroke::new(1.2_f32, stroke_color),
        );
    }

    if let Some(galley) = galley {
        let text_color = if hovered {
            palette.text_primary
        } else {
            palette.text_secondary
        };
        let text_pos = egui::pos2(
            box_rect.right() + gap,
            rect.center().y - galley.size().y / 2.0,
        );
        ui.painter().galley(text_pos, galley, text_color);
    }

    response
}

/// Eye-shaped visibility toggle used by the SVG file/layer/path tree.
fn eye_toggle(ui: &mut egui::Ui, palette: &ThemePalette, visible: &mut bool) -> egui::Response {
    let size = (ui.spacing().interact_size.y - 2.0).max(16.0);
    let (rect, mut response) = ui.allocate_exact_size(Vec2::splat(size), egui::Sense::click());
    if response.clicked() {
        *visible = !*visible;
        response.mark_changed();
    }
    let hovered = response.hovered() || response.has_focus();
    let (icon, color) = if *visible {
        (
            icons::EYE,
            if hovered {
                palette.text_primary
            } else {
                palette.accent
            },
        )
    } else {
        (
            icons::EYE_SLASH,
            if hovered {
                palette.accent
            } else {
                palette.text_muted
            },
        )
    };
    ui.painter().text(
        rect.center(),
        egui::Align2::CENTER_CENTER,
        icon,
        egui::FontId::proportional(13.5),
        color,
    );
    response
}

impl Default for RedsailGuiApp {
    fn default() -> Self {
        let ports = list_ports();
        let selected_port = find_preferred_port(&ports);

        let baud = 9600;
        let flow_mode = FlowControlMode::None;
        let abort_flag = Arc::new(AtomicBool::new(false));

        let (cmd_tx, cmd_rx) = channel::<SerialCommand>();
        let (resp_tx, resp_rx) = channel::<SerialResponse>();
        let (file_picker_tx, file_picker_rx) = channel::<Vec<PathBuf>>();
        let repaint_ctx = Arc::new(OnceLock::new());

        spawn_serial_worker(
            selected_port.clone(),
            baud,
            flow_mode,
            cmd_rx,
            resp_tx,
            abort_flag.clone(),
            repaint_ctx.clone(),
        );

        let app = Self {
            #[cfg(feature = "eguidev")]
            devmcp: DevMcp::new(),
            loaded_docs: Vec::new(),
            doc_nest_opts: Vec::new(),
            file_picker_tx,
            file_picker_rx,
            blade_offset: 0.0,
            flatten_tolerance: 0.025,
            machine_speed_mms: 25,
            auto_speed_by_cut_length: true,
            curve_delay_ms: 0,
            max_cut_width: 600.0,
            min_feature: 0.5,
            sheet_preset: SheetPreset::Square12,
            sheet_width_mm: 304.8,
            sheet_height_mm: 304.8,
            nest_spacing_mm: 2.0,
            nest_margin_mm: 5.0,
            nest_allow_holes: true,
            nest_strip_mode: false,
            nesting_active: false,
            nested_sheets: Vec::new(),
            nest_unplaced: Vec::new(),
            nest_total_util_pct: 0.0,
            last_nest_ms: 0,
            active_sheet_idx: 0,
            show_files_section: true,
            show_sheet_section: true,
            show_size_section: true,
            show_weeding_section: true,
            show_cut_params_section: true,
            scale: 1.0,
            custom_width_mm: 30.0,
            custom_height_mm: 30.0,
            orig_width_mm: 30.0,
            orig_height_mm: 30.0,
            lock_aspect_ratio: true,
            normalize_origin: true,

            // Design orientation defaults: 0°, no mirror (WYSIWYG)
            design_rotation: DesignRotation::Deg0,
            design_mirror_h: false,
            design_mirror_v: false,

            // Machine defaults calibrated to Precision Jog:
            //   Plotter X = Feed (+Up), Plotter Y = Carriage (+Left), Origin = Bottom-Right
            //   Swap X/Y + Flip X + Flip Y maps SVG (X=Right, Y=Down) cleanly onto Precision Jog axes.
            machine_flip_x: true,
            machine_flip_y: true,
            machine_swap_xy: true,

            add_weeding_box: false,
            weeding_margin: 5.0,
            ports,
            selected_port,
            device_connected: false,
            baud,
            flow_mode,
            status_log: vec!["Plotter GUI initialized.".to_string()],
            cutter_x_steps: 0,
            cutter_y_steps: 0,
            show_design_panel: true,
            show_machine_panel: true,
            show_console_log: false,
            show_grid: true,
            preview_machine_axes: false,
            developer_mode: false,
            jog_step_mm: 10.0,
            est_pos_x: 0.0,
            est_pos_y: 0.0,
            is_cutting: false,
            abort_flag,
            cut_progress_bytes: 0,
            cut_total_bytes: 0,
            cmd_tx,
            resp_rx,
            repaint_ctx,
            canvas_zoom: 1.0,
            canvas_pan: Vec2::ZERO,
            pending_fit_view: false,
            canvas_origin_corner: CanvasOriginCorner::BottomRight,
            measure_mode: false,
            measure_start_mm: None,
            measure_end_mm: None,
            is_measuring: false,
            pos_x_mm: 0.0,
            pos_y_mm: 0.0,
            pos_active_only: true,
            target_move_x: 0.0,
            target_move_y: 0.0,
            ui_brightness: Brightness::default(),
            ui_accent: Accent::default(),
            applied_theme: None,
            fonts_loaded: false,
            screen_mode: ScreenMode::default(),
            confirm_action: None,
            canvas_cache: None,
            machine_cache: None,
            transform_dirty: true,
        };

        app
    }
}

#[cfg(feature = "eguidev")]
impl RedsailGuiApp {
    /// Create a new app with a pre-attached eguidev DevMcp handle.
    fn new(devmcp: DevMcp) -> Self {
        Self {
            devmcp,
            ..Self::default()
        }
    }
}

impl RedsailGuiApp {
    fn total_cut_length_mm(output: &TransformedOutput) -> f64 {
        let mut total_len = 0.0;
        for path in &output.active_paths {
            for window in path.windows(2) {
                let dx = window[1].x - window[0].x;
                let dy = window[1].y - window[0].y;
                total_len += (dx * dx + dy * dy).sqrt();
            }
        }
        if let Some(wbox) = &output.weeding_box {
            for window in wbox.windows(2) {
                let dx = window[1].x - window[0].x;
                let dy = window[1].y - window[0].y;
                total_len += (dx * dx + dy * dy).sqrt();
            }
        }
        total_len
    }

    fn sync_doc_nest_opts(&mut self) {
        self.doc_nest_opts
            .resize_with(self.loaded_docs.len(), DocNestOptions::default);
    }

    fn clear_nesting(&mut self) {
        self.nesting_active = false;
        self.nested_sheets.clear();
        self.nest_unplaced.clear();
        self.nest_total_util_pct = 0.0;
        self.active_sheet_idx = 0;
        self.transform_dirty = true;
    }

    fn run_auto_nest(&mut self) {
        self.sync_doc_nest_opts();
        if self.loaded_docs.is_empty() {
            self.nested_sheets.clear();
            self.nest_unplaced.clear();
            self.nest_total_util_pct = 0.0;
            self.active_sheet_idx = 0;
            self.transform_dirty = true;
            return;
        }

        let (eff_scale_x, eff_scale_y) = if self.orig_width_mm > 0.0
            && self.orig_height_mm > 0.0
            && self.custom_width_mm > 0.0
            && self.custom_height_mm > 0.0
        {
            (
                self.custom_width_mm / self.orig_width_mm,
                self.custom_height_mm / self.orig_height_mm,
            )
        } else {
            (self.scale, self.scale)
        };

        let mut inputs: Vec<NestPartInput> = Vec::new();
        let mut next_part_id = 0usize;

        for (doc, opts) in self.loaded_docs.iter().zip(self.doc_nest_opts.iter()) {
            if !doc.selected || opts.quantity == 0 {
                continue;
            }
            let mut selected = Vec::new();
            doc.collect_selected_with_closed(&mut selected);
            if selected.is_empty() {
                continue;
            }

            if opts.split_shapes {
                for cluster in extract_shape_clusters(&selected, &doc.filename) {
                    let paths = self.orient_nest_paths(&cluster.paths, eff_scale_x, eff_scale_y);
                    inputs.push(NestPartInput {
                        part_id: next_part_id,
                        label: cluster.label,
                        paths,
                        quantity: opts.quantity,
                        rotation: RotationPolicy::Fixed0,
                        scale_x: 1.0,
                        scale_y: 1.0,
                    });
                    next_part_id += 1;
                }
            } else {
                let paths = self.orient_nest_paths(&selected, eff_scale_x, eff_scale_y);
                inputs.push(NestPartInput {
                    part_id: next_part_id,
                    label: doc.filename.clone(),
                    paths,
                    quantity: opts.quantity,
                    rotation: RotationPolicy::Fixed0,
                    scale_x: 1.0,
                    scale_y: 1.0,
                });
                next_part_id += 1;
            }
        }

        if inputs.is_empty() {
            self.clear_nesting();
            self.log("[Warning] No visible paths selected to nest.".to_string());
            return;
        }

        let cfg = NestingConfig {
            sheet_width_mm: self.sheet_width_mm,
            sheet_height_mm: self.sheet_height_mm,
            sheet_margin_mm: self.nest_margin_mm,
            part_spacing_mm: self.nest_spacing_mm,
            allow_nest_in_holes: self.nest_allow_holes,
            strip_mode: self.nest_strip_mode,
        };
        let result = run_nesting(&inputs, &cfg);
        let placed_count: usize = result.sheets.iter().map(|s| s.placed_parts.len()).sum();
        let unplaced_count: usize = result.unplaced.iter().map(|(_, _, c)| *c).sum();

        self.nested_sheets = result.sheets;
        self.nest_unplaced = result.unplaced;
        self.nest_total_util_pct = result.total_utilization_pct;
        self.last_nest_ms = result.elapsed_ms;
        self.active_sheet_idx = 0;
        self.nesting_active = !self.nested_sheets.is_empty();
        self.transform_dirty = true;
        self.pending_fit_view = true;

        self.log(format!(
            "[Nest] Packed {} part(s) across {} sheet(s) in {} ms ({:.1}% avg used).",
            placed_count,
            self.nested_sheets.len(),
            self.last_nest_ms,
            self.nest_total_util_pct
        ));
        if unplaced_count > 0 {
            self.log(format!(
                "[Warning] {} part(s) exceeded printable sheet bounds ({:.1} × {:.1} mm).",
                unplaced_count,
                (self.sheet_width_mm - 2.0 * self.nest_margin_mm).max(0.0),
                (self.sheet_height_mm - 2.0 * self.nest_margin_mm).max(0.0)
            ));
        }
    }

    fn orient_point_in_bounds(
        &self,
        pt: kurbo::Point,
        min_x: f64,
        min_y: f64,
        width: f64,
        height: f64,
    ) -> kurbo::Point {
        if self.design_rotation == DesignRotation::Deg0
            && !self.design_mirror_h
            && !self.design_mirror_v
        {
            return pt;
        }
        let mut u = pt.x - min_x;
        let mut v = pt.y - min_y;
        if self.design_mirror_h {
            u = width - u;
        }
        if self.design_mirror_v {
            v = height - v;
        }
        let (ru, rv) = match self.design_rotation {
            DesignRotation::Deg0 => (u, v),
            DesignRotation::Deg90 => (height - v, u),
            DesignRotation::Deg180 => (width - u, height - v),
            DesignRotation::Deg270 => (v, width - u),
        };
        kurbo::Point::new(min_x + ru, min_y + rv)
    }

    fn orient_nest_paths(
        &self,
        raw_paths: &[(Vec<kurbo::Point>, bool)],
        scale_x: f64,
        scale_y: f64,
    ) -> Vec<NestPath> {
        let sx = if scale_x > 0.0 { scale_x } else { 1.0 };
        let sy = if scale_y > 0.0 { scale_y } else { 1.0 };
        let mut min_x = f64::MAX;
        let mut min_y = f64::MAX;
        let mut max_x = f64::MIN;
        let mut max_y = f64::MIN;

        let scaled: Vec<(Vec<kurbo::Point>, bool)> = raw_paths
            .iter()
            .filter(|(pts, _)| pts.len() >= 2)
            .map(|(pts, is_closed)| {
                let spts: Vec<kurbo::Point> = pts
                    .iter()
                    .map(|p| {
                        let sp = kurbo::Point::new(p.x * sx, p.y * sy);
                        min_x = min_x.min(sp.x);
                        max_x = max_x.max(sp.x);
                        min_y = min_y.min(sp.y);
                        max_y = max_y.max(sp.y);
                        sp
                    })
                    .collect();
                (spts, *is_closed)
            })
            .collect();

        if scaled.is_empty() || min_x > max_x || min_y > max_y {
            return Vec::new();
        }
        let w = (max_x - min_x).max(0.0);
        let h = (max_y - min_y).max(0.0);

        scaled
            .into_iter()
            .map(|(pts, is_closed)| NestPath {
                points: pts
                    .into_iter()
                    .map(|p| self.orient_point_in_bounds(p, min_x, min_y, w, h))
                    .collect(),
                is_closed,
            })
            .collect()
    }

    /// Compute the full transform with the given axis controls, and store it in the cache.
    /// flip_x/flip_y/swap_xy are applied AFTER normalize/scale/offset, in final output space.
    fn compute_transform(
        &mut self,
        flip_x: bool,
        flip_y: bool,
        swap_xy: bool,
    ) -> TransformedOutput {
        if self.nesting_active && !self.nested_sheets.is_empty() {
            let idx = self.active_sheet_idx.min(self.nested_sheets.len() - 1);
            let sheet = &self.nested_sheets[idx];
            let mut raw_paths: Vec<Vec<kurbo::Point>> = Vec::new();
            let mut min_x = f64::MAX;
            let mut min_y = f64::MAX;
            let mut max_x = f64::MIN;
            let mut max_y = f64::MIN;

            for part in &sheet.placed_parts {
                for path in &part.paths {
                    if path.len() < 2 {
                        continue;
                    }
                    for pt in path {
                        min_x = min_x.min(pt.x);
                        max_x = max_x.max(pt.x);
                        min_y = min_y.min(pt.y);
                        max_y = max_y.max(pt.y);
                    }
                    raw_paths.push(path.clone());
                }
            }

            if raw_paths.is_empty() {
                return TransformedOutput::default();
            }

            let margin_mm = (self.blade_offset * 2.0).max(2.0);
            let extra_offset = if self.add_weeding_box {
                self.weeding_margin
            } else {
                0.0
            };
            let base_offset = margin_mm + extra_offset;
            let any_axis = flip_x || flip_y || swap_xy;
            let shift_x = if any_axis && self.normalize_origin {
                base_offset - min_x
            } else {
                0.0
            };
            let shift_y = if any_axis && self.normalize_origin {
                base_offset - min_y
            } else {
                0.0
            };
            let (bx_min, by_min, bx_max, by_max) = if any_axis && self.normalize_origin {
                (
                    base_offset,
                    base_offset,
                    (max_x - min_x) + base_offset,
                    (max_y - min_y) + base_offset,
                )
            } else {
                (0.0, 0.0, sheet.width_mm, sheet.height_mm)
            };

            let mut active_paths = Vec::with_capacity(raw_paths.len());
            let mut act_min_x = f64::MAX;
            let mut act_min_y = f64::MAX;
            let mut act_max_x = f64::MIN;
            let mut act_max_y = f64::MIN;

            for path in raw_paths {
                let pts: Vec<kurbo::Point> = path
                    .into_iter()
                    .map(|pt| {
                        let mut x = pt.x + shift_x;
                        let mut y = pt.y + shift_y;
                        if flip_x {
                            x = bx_min + bx_max - x;
                        }
                        if flip_y {
                            y = by_min + by_max - y;
                        }
                        if swap_xy {
                            std::mem::swap(&mut x, &mut y);
                        }
                        act_min_x = act_min_x.min(x);
                        act_max_x = act_max_x.max(x);
                        act_min_y = act_min_y.min(y);
                        act_max_y = act_max_y.max(y);
                        kurbo::Point::new(x, y)
                    })
                    .collect();
                active_paths.push(pts);
            }

            let weeding_box =
                if self.add_weeding_box && !active_paths.is_empty() && act_min_x <= act_max_x {
                    let wm = self.weeding_margin;
                    let bx0 = (act_min_x - wm).max(0.0);
                    let by0 = (act_min_y - wm).max(0.0);
                    let bx1 = act_max_x + wm;
                    let by1 = act_max_y + wm;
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

            return TransformedOutput {
                active_paths,
                inactive_paths: Vec::new(),
                weeding_box,
            };
        }

        self.compute_transform_for_docs(&self.loaded_docs, None, flip_x, flip_y, swap_xy)
    }

    fn compute_transform_for_docs(
        &self,
        docs: &[SvgDocument],
        scale_override: Option<(f64, f64)>,
        flip_x: bool,
        flip_y: bool,
        swap_xy: bool,
    ) -> TransformedOutput {
        let mut all_paths: Vec<(Vec<kurbo::Point>, bool)> = Vec::new();
        for doc in docs {
            doc.collect_all_paths(&mut all_paths);
        }

        if all_paths.is_empty() {
            return TransformedOutput::default();
        }

        // ---- Phase 1: raw document bounds ----
        let mut doc_min_x = f64::MAX;
        let mut doc_min_y = f64::MAX;

        let mut act_raw_min_x = f64::MAX;
        let mut act_raw_min_y = f64::MAX;
        let mut has_active = false;

        for (path, is_active) in &all_paths {
            for pt in path {
                if pt.x < doc_min_x {
                    doc_min_x = pt.x;
                }
                if pt.y < doc_min_y {
                    doc_min_y = pt.y;
                }

                if *is_active {
                    has_active = true;
                    if pt.x < act_raw_min_x {
                        act_raw_min_x = pt.x;
                    }
                    if pt.y < act_raw_min_y {
                        act_raw_min_y = pt.y;
                    }
                }
            }
        }
        if !has_active {
            act_raw_min_x = 0.0;
            act_raw_min_y = 0.0;
        }

        let (eff_scale_x, eff_scale_y) = scale_override.unwrap_or_else(|| {
            if self.orig_width_mm > 0.0 && self.orig_height_mm > 0.0 {
                (
                    self.custom_width_mm / self.orig_width_mm,
                    self.custom_height_mm / self.orig_height_mm,
                )
            } else {
                (self.scale, self.scale)
            }
        });

        let margin_mm = (self.blade_offset * 2.0).max(2.0);
        let extra_offset = if self.add_weeding_box {
            self.weeding_margin
        } else {
            0.0
        };
        let base_offset = margin_mm + extra_offset;

        // ---- Phase 2: compute base points (no flip/swap yet) ----
        let mut base_active_paths: Vec<Vec<kurbo::Point>> = Vec::new();
        let mut base_inactive_paths: Vec<Vec<kurbo::Point>> = Vec::new();

        let mut base_act_min_x = f64::MAX;
        let mut base_act_min_y = f64::MAX;
        let mut base_act_max_x = f64::MIN;
        let mut base_act_max_y = f64::MIN;

        for (path, is_active) in all_paths {
            let pts: Vec<kurbo::Point> = path
                .iter()
                .map(|pt| {
                    let (norm_x, norm_y, offset_x, offset_y) = if self.pos_active_only && has_active
                    {
                        if is_active {
                            let nx = if self.normalize_origin {
                                pt.x - act_raw_min_x
                            } else {
                                pt.x
                            };
                            let ny = if self.normalize_origin {
                                pt.y - act_raw_min_y
                            } else {
                                pt.y
                            };
                            (nx, ny, self.pos_x_mm, self.pos_y_mm)
                        } else {
                            let nx = if self.normalize_origin {
                                pt.x - doc_min_x
                            } else {
                                pt.x
                            };
                            let ny = if self.normalize_origin {
                                pt.y - doc_min_y
                            } else {
                                pt.y
                            };
                            (nx, ny, 0.0, 0.0)
                        }
                    } else {
                        let nx = if self.normalize_origin {
                            pt.x - doc_min_x
                        } else {
                            pt.x
                        };
                        let ny = if self.normalize_origin {
                            pt.y - doc_min_y
                        } else {
                            pt.y
                        };
                        (nx, ny, self.pos_x_mm, self.pos_y_mm)
                    };

                    let x = norm_x * eff_scale_x + base_offset + offset_x;
                    let y = norm_y * eff_scale_y + base_offset + offset_y;
                    kurbo::Point::new(x, y)
                })
                .collect();

            if is_active {
                for pt in &pts {
                    if pt.x < base_act_min_x {
                        base_act_min_x = pt.x;
                    }
                    if pt.x > base_act_max_x {
                        base_act_max_x = pt.x;
                    }
                    if pt.y < base_act_min_y {
                        base_act_min_y = pt.y;
                    }
                    if pt.y > base_act_max_y {
                        base_act_max_y = pt.y;
                    }
                }
                base_active_paths.push(pts);
            } else {
                base_inactive_paths.push(pts);
            }
        }

        // ---- Phase 2b: apply WYSIWYG design orientation (mirror + rotate) ----
        let design_w = (base_act_max_x - base_act_min_x).max(0.0);
        let design_h = (base_act_max_y - base_act_min_y).max(0.0);
        let orient_pt = |pt: &kurbo::Point| -> kurbo::Point {
            self.orient_point_in_bounds(*pt, base_act_min_x, base_act_min_y, design_w, design_h)
        };

        let mut oriented_active_paths: Vec<Vec<kurbo::Point>> =
            Vec::with_capacity(base_active_paths.len());
        let mut oriented_inactive_paths: Vec<Vec<kurbo::Point>> =
            Vec::with_capacity(base_inactive_paths.len());
        let mut rot_min_x = f64::MAX;
        let mut rot_min_y = f64::MAX;
        let mut rot_max_x = f64::MIN;
        let mut rot_max_y = f64::MIN;

        for path in &base_active_paths {
            let pts: Vec<kurbo::Point> = path.iter().map(&orient_pt).collect();
            for pt in &pts {
                if pt.x < rot_min_x {
                    rot_min_x = pt.x;
                }
                if pt.x > rot_max_x {
                    rot_max_x = pt.x;
                }
                if pt.y < rot_min_y {
                    rot_min_y = pt.y;
                }
                if pt.y > rot_max_y {
                    rot_max_y = pt.y;
                }
            }
            oriented_active_paths.push(pts);
        }
        for path in &base_inactive_paths {
            oriented_inactive_paths.push(path.iter().map(&orient_pt).collect());
        }

        // ---- Phase 3: apply hardware calibration flip/swap to get final points ----
        // Flip mirrors within the active bounding box: min + max - val.
        // This preserves min so the flipped origin stays anchored (not wiped to 0).
        let apply_axis =
            |pt: &kurbo::Point, min_x: f64, min_y: f64, max_x: f64, max_y: f64| -> kurbo::Point {
                let mut x = pt.x;
                let mut y = pt.y;
                if flip_x {
                    x = min_x + max_x - x;
                }
                if flip_y {
                    y = min_y + max_y - y;
                }
                if swap_xy {
                    std::mem::swap(&mut x, &mut y);
                }
                kurbo::Point::new(x, y)
            };

        let mut active_paths: Vec<Vec<kurbo::Point>> = Vec::new();
        let mut inactive_paths: Vec<Vec<kurbo::Point>> = Vec::new();

        let mut act_min_x = f64::MAX;
        let mut act_min_y = f64::MAX;
        let mut act_max_x = f64::MIN;
        let mut act_max_y = f64::MIN;

        for path in &oriented_active_paths {
            let pts: Vec<kurbo::Point> = path
                .iter()
                .map(|pt| apply_axis(pt, rot_min_x, rot_min_y, rot_max_x, rot_max_y))
                .collect();
            for pt in &pts {
                if pt.x < act_min_x {
                    act_min_x = pt.x;
                }
                if pt.x > act_max_x {
                    act_max_x = pt.x;
                }
                if pt.y < act_min_y {
                    act_min_y = pt.y;
                }
                if pt.y > act_max_y {
                    act_max_y = pt.y;
                }
            }
            active_paths.push(pts);
        }

        for path in &oriented_inactive_paths {
            // Inactive paths use the same active bounds for flip consistency
            // (they were already scaled+offset in Phase 2, so raw doc bounds are wrong).
            let pts: Vec<kurbo::Point> = path
                .iter()
                .map(|pt| apply_axis(pt, rot_min_x, rot_min_y, rot_max_x, rot_max_y))
                .collect();
            inactive_paths.push(pts);
        }

        let weeding_box =
            if self.add_weeding_box && !active_paths.is_empty() && act_min_x <= act_max_x {
                let wm = self.weeding_margin;
                let bx0 = (act_min_x - wm).max(0.0);
                let by0 = (act_min_y - wm).max(0.0);
                let bx1 = act_max_x + wm;
                let by1 = act_max_y + wm;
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

        TransformedOutput {
            active_paths,
            inactive_paths,
            weeding_box,
        }
    }

    const AUTO_PACING_MIN_MMS: u32 = 25;
    const AUTO_PACING_MAX_MMS: u32 = 50;
    const AUTO_PACING_THRESHOLD_MM: f64 = 1000.0;

    /// Select app serial pacing from total cut length:
    /// `<= 1000 mm` uses `25 mm/s`, and `> 1000 mm` uses `50 mm/s`.
    fn auto_app_pacing_for_length(total_cut_length_mm: f64) -> u32 {
        if total_cut_length_mm <= Self::AUTO_PACING_THRESHOLD_MM {
            Self::AUTO_PACING_MIN_MMS
        } else {
            Self::AUTO_PACING_MAX_MMS
        }
    }

    fn effective_app_pacing_mms(&self) -> u32 {
        self.machine_speed_mms
            .clamp(Self::AUTO_PACING_MIN_MMS, Self::AUTO_PACING_MAX_MMS)
    }

    /// Compute both canvas (WYSIWYG) and machine (hardware-calibrated) transforms if dirty.
    fn ensure_transform_computed(&mut self) {
        if self.transform_dirty {
            let canvas = self.compute_transform(false, false, false);
            let machine = self.compute_transform(
                self.machine_flip_x,
                self.machine_flip_y,
                self.machine_swap_xy,
            );
            if self.auto_speed_by_cut_length {
                let len_mm = Self::total_cut_length_mm(&machine);
                self.machine_speed_mms = Self::auto_app_pacing_for_length(len_mm);
            } else {
                self.machine_speed_mms = self.effective_app_pacing_mms();
            }
            self.canvas_cache = Some(canvas);
            self.machine_cache = Some(machine);
            self.transform_dirty = false;
        }
    }

    fn log(&mut self, msg: String) {
        self.status_log.push(msg);
        const MAX_STATUS_LOG_LINES: usize = 1000;
        if self.status_log.len() > MAX_STATUS_LOG_LINES {
            let excess = self.status_log.len() - MAX_STATUS_LOG_LINES;
            self.status_log.drain(..excess);
        }
    }

    fn notify_port_config_changed(&self) {
        let _ = self.cmd_tx.send(SerialCommand::ConfigurePort {
            port: self.selected_port.clone(),
            baud: self.baud,
            flow: self.flow_mode,
        });
    }

    fn refresh_ports(&mut self) {
        self.ports = list_ports();
        if !self.ports.iter().any(|p| p.name == self.selected_port) {
            self.selected_port = find_preferred_port(&self.ports);
        }
        self.notify_port_config_changed();
        self.log(format!(
            "Refreshed ports: found {} device(s).",
            self.ports.len()
        ));
    }

    /// Force-reconnect to the currently selected serial port.
    fn reconnect_device(&mut self) {
        if self.selected_port.is_empty() {
            self.log("[Error] No serial port selected to reconnect to.".to_string());
            return;
        }
        self.device_connected = false;
        let _ = self.cmd_tx.send(SerialCommand::Reconnect);
        self.log(format!("Reconnecting to {}...", self.selected_port));
    }

    fn open_multi_file_dialog(&self) {
        let tx = self.file_picker_tx.clone();
        let repaint_ctx = self.repaint_ctx.clone();
        std::thread::spawn(move || {
            let output = std::process::Command::new("zenity")
                .env("GDK_BACKEND", "x11") // Bypass Wayland portal parent window association deadlock on Hyprland
                .arg("--file-selection")
                .arg("--multiple")
                .arg("--separator=|")
                .arg("--file-filter=SVG Files (*.svg) | *.svg *.SVG")
                .arg("--title=Select SVG Cut Files")
                .output();
            if let Ok(out) = output
                && out.status.success()
            {
                let stdout = String::from_utf8_lossy(&out.stdout);
                let paths: Vec<PathBuf> = stdout
                    .trim()
                    .split('|')
                    .filter(|s| !s.trim().is_empty())
                    .map(|s| PathBuf::from(s.trim()))
                    .collect();
                if !paths.is_empty() {
                    let _ = tx.send(paths);
                    if let Some(ctx) = repaint_ctx.get() {
                        ctx.request_repaint();
                    }
                }
            }
        });
    }

    fn update_dimensions_from_docs(&mut self) {
        let mut min_x = f64::MAX;
        let mut min_y = f64::MAX;
        let mut max_x = f64::MIN;
        let mut max_y = f64::MIN;

        let mut has_pts = false;
        for doc in &self.loaded_docs {
            let mut paths = Vec::new();
            doc.collect_all_paths(&mut paths);
            for (path, _) in paths {
                for pt in path {
                    has_pts = true;
                    if pt.x < min_x {
                        min_x = pt.x;
                    }
                    if pt.x > max_x {
                        max_x = pt.x;
                    }
                    if pt.y < min_y {
                        min_y = pt.y;
                    }
                    if pt.y > max_y {
                        max_y = pt.y;
                    }
                }
            }
        }

        if has_pts && min_x <= max_x && min_y <= max_y {
            let w = (max_x - min_x).max(1.0);
            let h = (max_y - min_y).max(1.0);
            self.orig_width_mm = (w * 10.0).round() / 10.0;
            self.orig_height_mm = (h * 10.0).round() / 10.0;
            self.custom_width_mm = (w * self.scale * 10.0).round() / 10.0;
            self.custom_height_mm = (h * self.scale * 10.0).round() / 10.0;
        } else {
            self.orig_width_mm = 30.0;
            self.orig_height_mm = 30.0;
            self.custom_width_mm = 30.0;
            self.custom_height_mm = 30.0;
        }
        self.transform_dirty = true;
    }

    fn add_svg_content(&mut self, content: &str, label: &str, path: Option<&Path>) {
        // Quick reject: content must look like XML/SVG before we attempt a parse
        let trimmed = content.trim_start();
        if !trimmed.starts_with("<?xml")
            && !trimmed.starts_with("<svg")
            && !trimmed.starts_with("<SVG")
        {
            self.log(format!(
                "Failed to parse file '{}': content does not appear to be an SVG/XML file",
                label
            ));
            return;
        }

        match parse_svg(content, self.flatten_tolerance) {
            Ok(mut doc) => {
                doc.filename = path
                    .and_then(|p| p.file_name())
                    .map(|f| f.to_string_lossy().to_string())
                    .unwrap_or_else(|| label.to_string());
                let p_count = doc.total_paths();
                self.log(format!(
                    "Added file '{}': {} vector paths extracted.",
                    doc.filename, p_count
                ));
                self.loaded_docs.push(doc);
                self.doc_nest_opts.push(DocNestOptions::default());
                self.update_dimensions_from_docs();
                if self.nesting_active {
                    self.run_auto_nest();
                }
            }
            Err(err) => {
                self.log(format!("Failed to parse SVG '{}': {}", label, err));
            }
        }
    }

    fn add_svg_from_path(&mut self, path: &Path) {
        // Reject directories — read_to_string on a directory errors, but check up front for a clearer message
        if let Ok(metadata) = fs::metadata(path)
            && metadata.is_dir()
        {
            self.log(format!(
                "Failed to read file '{}': path is a directory, not a file",
                path.display()
            ));
            return;
        }

        // Sanity-check file size to avoid OOM on accidentally-opened huge files
        if let Ok(metadata) = fs::metadata(path) {
            const MAX_FILE_BYTES: u64 = 50_000_000; // 50 MB cap
            if metadata.len() > MAX_FILE_BYTES {
                self.log(format!(
                    "Failed to read file '{}': file is {:.1} MB, exceeds {:.1} MB limit",
                    path.display(),
                    metadata.len() as f64 / 1_000_000.0,
                    MAX_FILE_BYTES as f64 / 1_000_000.0
                ));
                return;
            }
        }

        match fs::read_to_string(path) {
            Ok(content) => {
                if content.trim().is_empty() {
                    self.log(format!(
                        "Failed to read file '{}': file is empty",
                        path.display()
                    ));
                    return;
                }
                let label = path
                    .file_name()
                    .map(|f| f.to_string_lossy().to_string())
                    .unwrap_or_else(|| path.to_string_lossy().to_string());
                self.add_svg_content(&content, &label, Some(path));
            }
            Err(e) => {
                self.log(format!("Failed to read file '{}': {}", path.display(), e));
            }
        }
    }

    #[cfg(test)]
    fn clear_all_documents(&mut self) {
        self.loaded_docs.clear();
        self.doc_nest_opts.clear();
        self.clear_nesting();
        self.orig_width_mm = 30.0;
        self.orig_height_mm = 30.0;
        self.custom_width_mm = 30.0;
        self.custom_height_mm = 30.0;
        self.transform_dirty = true;
        self.log("Cleared all loaded design files.".to_string());
    }

    fn select_all(&mut self, sel: bool) {
        self.transform_dirty = true;
        for doc in &mut self.loaded_docs {
            doc.set_selected_recursive(sel);
        }
    }

    fn total_paths_count(&self) -> usize {
        self.loaded_docs.iter().map(|d| d.total_paths()).sum()
    }

    fn selected_paths_count(&self) -> usize {
        self.loaded_docs.iter().map(|d| d.selected_paths()).sum()
    }

    fn generate_current_hpgl(&mut self) -> Result<(String, usize), String> {
        self.ensure_transform_computed();
        let output = self.machine_cache.as_ref().unwrap().clone();
        self.generate_hpgl_from_output(
            &output,
            "No vector paths selected to cut. Please check at least one layer or path in the Design Hierarchy tree.",
        )
    }

    fn generate_hpgl_from_output(
        &self,
        output: &TransformedOutput,
        empty_err: &str,
    ) -> Result<(String, usize), String> {
        if output.active_paths.is_empty() {
            return Err(empty_err.to_string());
        }

        // Impossible-cut prevention: validate plotter max width and min feature size.
        let limits = cut_validation::CutLimits {
            max_cut_width_mm: Some(self.max_cut_width),
            max_cut_length_mm: None, // feed length unlimited
        };
        cut_validation::validate_cut_limits(
            &output.active_paths,
            output.weeding_box.as_ref(),
            &limits,
        )?;

        let compensator = BladeCompensator::new(self.blade_offset);
        let mut builder = HpglBuilder::new();
        let mut total_points = 0;

        let simplify_eps = self.flatten_tolerance.max(DEFAULT_PLOTTER_SIMPLIFY_MM);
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
            // Machine axis controls (flip/swap) already applied in compute_transform.
            // Points are in plotter orientation: emit (x, y) directly, no second swap.
            let curve_pts: Vec<CurvePoint> = compensated
                .iter()
                .map(|pt| CurvePoint { x: pt.x, y: pt.y })
                .collect();
            builder.cut_curve(&curve_pts);
            compensated.len()
        };

        // 1. Cut all active/selected design paths first in nearest-neighbor order to minimize inter-shape travel
        let non_empty: Vec<&Vec<kurbo::Point>> = output
            .active_paths
            .iter()
            .filter(|p| !p.is_empty())
            .collect();
        let endpoints: Vec<(CurvePoint, CurvePoint)> = non_empty
            .iter()
            .map(|p| {
                let s = p.first().unwrap();
                let e = p.last().unwrap();
                (CurvePoint { x: s.x, y: s.y }, CurvePoint { x: e.x, y: e.y })
            })
            .collect();
        for idx in order_path_indices(&endpoints) {
            total_points += emit_path(&mut builder, non_empty[idx]);
        }

        // 2. Cut outer weeding border last
        if let Some(wbox) = &output.weeding_box {
            total_points += emit_path(&mut builder, wbox);
        }

        Ok((builder.finish(), total_points))
    }

    fn build_isolated_svg_hpgl(
        &self,
        svg: &str,
        label: &str,
    ) -> Result<(String, usize), String> {
        let mut doc = parse_svg(svg, self.flatten_tolerance)
            .map_err(|e| format!("Failed to parse SVG '{}': {}", label, e))?;
        doc.filename = label.to_string();
        let output = self.compute_transform_for_docs(
            &[doc],
            Some((1.0, 1.0)),
            self.machine_flip_x,
            self.machine_flip_y,
            self.machine_swap_xy,
        );
        self.generate_hpgl_from_output(&output, "Test pattern contains no cuttable paths.")
    }

    fn run_embedded_test_pattern(&mut self, svg: &str, label: &str, message: &str) {
        if self.is_cutting {
            self.log("[Warning] A cut job is already in progress.".to_string());
            return;
        }
        if self.selected_port.is_empty() {
            self.log("[Error] No serial port selected!".to_string());
            return;
        }

        match self.build_isolated_svg_hpgl(svg, label) {
            Ok((hpgl, pts)) => {
                self.log(message.to_string());
                self.log(format!(
                    "Generated test HP-GL: {} bytes, {} cutter points.",
                    hpgl.len(),
                    pts
                ));
                let pacing_mms = self.effective_app_pacing_mms();
                self.dispatch_hpgl_job(hpgl, pacing_mms, false);
            }
            Err(e) => self.log(format!("[Error] {}", e)),
        }
    }

    fn execute_test_pattern(&mut self) {
        self.run_embedded_test_pattern(
            EMBEDDED_TEST_CUT_SVG,
            "test_cut.svg",
            "Cutting Test Pattern (with blade compensation & safe background streaming)...",
        );
    }

    fn build_test_box_hpgl(output: &TransformedOutput) -> Result<TestBoxPlan, String> {
        // Determine outer bounding rectangle in cut coordinates
        let (min_x, min_y, max_x, max_y) = if let Some(wbox) = &output.weeding_box {
            let mut bx0 = f64::MAX;
            let mut by0 = f64::MAX;
            let mut bx1 = f64::MIN;
            let mut by1 = f64::MIN;
            for pt in wbox {
                if pt.x < bx0 {
                    bx0 = pt.x;
                }
                if pt.x > bx1 {
                    bx1 = pt.x;
                }
                if pt.y < by0 {
                    by0 = pt.y;
                }
                if pt.y > by1 {
                    by1 = pt.y;
                }
            }
            (bx0, by0, bx1, by1)
        } else {
            let mut mx0 = f64::MAX;
            let mut my0 = f64::MAX;
            let mut mx1 = f64::MIN;
            let mut my1 = f64::MIN;
            for path in &output.active_paths {
                for pt in path {
                    if pt.x < mx0 {
                        mx0 = pt.x;
                    }
                    if pt.x > mx1 {
                        mx1 = pt.x;
                    }
                    if pt.y < my0 {
                        my0 = pt.y;
                    }
                    if pt.y > my1 {
                        my1 = pt.y;
                    }
                }
            }
            (mx0, my0, mx1, my1)
        };

        if min_x > max_x || min_y > max_y {
            return Err("Invalid geometry bounds for Test Box.".to_string());
        }

        let width_mm = max_x - min_x;
        let height_mm = max_y - min_y;

        let mut builder = HpglBuilder::new();
        builder.pen_up_in_place();

        // `output` comes from `machine_cache`, which already applied `machine_swap_xy`.
        // Emit (x, y) directly without swapping a second time.
        let p0_x = mm_to_plotter(min_x);
        let p0_y = mm_to_plotter(min_y);
        let p1_x = mm_to_plotter(max_x);
        let p1_y = mm_to_plotter(min_y);
        let p2_x = mm_to_plotter(max_x);
        let p2_y = mm_to_plotter(max_y);
        let p3_x = mm_to_plotter(min_x);
        let p3_y = mm_to_plotter(max_y);

        builder.pen_up(p0_x, p0_y);
        builder.pen_up(p1_x, p1_y);
        builder.pen_up(p2_x, p2_y);
        builder.pen_up(p3_x, p3_y);
        builder.pen_up(p0_x, p0_y);

        Ok(TestBoxPlan {
            hpgl: builder.finish(),
            width_mm,
            height_mm,
            bounds: (min_x, min_y, max_x, max_y),
        })
    }

    fn dispatch_hpgl_job(&mut self, hpgl: String, pacing_mms: u32, mark_sheet_done: bool) {
        self.cut_progress_bytes = 0;
        self.cut_total_bytes = hpgl.len();
        self.is_cutting = true;
        self.show_console_log = true;

        let _ = self.cmd_tx.send(SerialCommand::ExecuteHpgl {
            hpgl,
            machine_speed_mms: pacing_mms as f64,
            extra_curve_delay_ms: self.curve_delay_ms as u64,
            mark_sheet_done,
        });
    }

    fn execute_test_box(&mut self) {
        if self.is_cutting {
            self.log("[Warning] A cut job or test is already in progress.".to_string());
            return;
        }

        if self.selected_port.is_empty() {
            self.log("[Error] No serial port selected!".to_string());
            return;
        }

        self.ensure_transform_computed();
        let output = self.machine_cache.as_ref().unwrap().clone();
        if output.active_paths.is_empty() {
            self.log("[Warning] No active vector paths to trace. Please check at least one layer in Layers.".to_string());
            return;
        }

        // Impossible-cut prevention: validate plotter max width and min feature size.
        let limits = cut_validation::CutLimits {
            max_cut_width_mm: Some(self.max_cut_width),
            max_cut_length_mm: None, // feed length unlimited
        };
        if let Err(e) = cut_validation::validate_cut_limits(
            &output.active_paths,
            output.weeding_box.as_ref(),
            &limits,
        ) {
            self.log(format!("[Error] {}", e));
            return;
        }

        let plan = match Self::build_test_box_hpgl(&output) {
            Ok(res) => res,
            Err(msg) => {
                self.log(format!("[Warning] {}", msg));
                return;
            }
        };

        let (min_x, min_y, max_x, max_y) = plan.bounds;
        self.log(format!(
            "Tracing Test Box ({:.1} mm x {:.1} mm) from ({:.1}, {:.1}) to ({:.1}, {:.1}) with blade lifted (PU)...",
            plan.width_mm, plan.height_mm, min_x, min_y, max_x, max_y
        ));

        let pacing_mms = self.effective_app_pacing_mms();
        self.dispatch_hpgl_job(plan.hpgl, pacing_mms, false);
    }

    fn execute_axis_test_pattern(&mut self) {
        self.run_embedded_test_pattern(
            EMBEDDED_AXIS_TEST_SVG,
            "axis_test.svg",
            "Cutting Axis Test Pattern (aligned with visual canvas preview)...",
        );
    }

    fn cancel_cut(&mut self) {
        self.abort_flag.store(true, Ordering::SeqCst);
        let _ = self.cmd_tx.send(SerialCommand::EmergencyHalt);
        self.log("Stopping cut...".to_string());
    }

    fn execute_cut(&mut self, dry_run: bool) {
        if self.is_cutting {
            self.log("[Warning] A cut job is already in progress.".to_string());
            return;
        }

        match self.generate_current_hpgl() {
            Ok((hpgl, pts)) => {
                self.log(format!(
                    "Generated HP-GL (PA mode): {} bytes, {} cutter points.",
                    hpgl.len(),
                    pts
                ));
                if dry_run {
                    self.log("[DRY RUN] Simulation successful. Ready to cut.".to_string());
                    return;
                }

                if self.selected_port.is_empty() {
                    self.log("[Error] No serial port selected!".to_string());
                    return;
                }

                let pacing_mms = self.effective_app_pacing_mms();
                self.log(format!(
                    "Starting cut job on {} at {} baud (Flow: {} · App pacing: {} mm/s [25–50] · Set Redsail panel >= {} mm/s, e.g. 100 mm/s)...",
                    self.selected_port,
                    self.baud,
                    self.flow_mode,
                    pacing_mms,
                    pacing_mms.max(100)
                ));

                self.dispatch_hpgl_job(hpgl, pacing_mms, true);
            }
            Err(e) => self.log(format!("[Error] {}", e)),
        }
    }

    fn send_raw_command(&mut self, cmd: &str, desc: &str) {
        if self.selected_port.is_empty() {
            self.log("[Error] No serial port selected!".to_string());
            return;
        }
        let _ = self.cmd_tx.send(SerialCommand::RawCommand {
            cmd: cmd.to_string(),
            description: desc.to_string(),
        });
    }

    fn jog_carriage(&mut self, d_mm: f64) {
        if self.is_cutting {
            self.log("[Blocked] Cannot jog while a cut job is in progress.".to_string());
            return;
        }

        // On this Redsail plotter the carriage (left/right) is wired to the plotter's Y axis,
        // so carriage jog updates cutter_y_steps and the second HP-GL coordinate.
        let d_steps = (d_mm * 40.0).round() as i32;
        self.cutter_y_steps += d_steps;
        let cmd = format!("PA;PU{},{};", self.cutter_x_steps, self.cutter_y_steps);
        let desc = format!(
            "Carriage move {:+.1} mm (Y={:.1} mm)",
            d_mm,
            self.cutter_y_steps as f64 / 40.0
        );
        self.send_raw_command(&cmd, &desc);
        self.est_pos_y = (self.cutter_y_steps as f64 / 40.0 * 10.0).round() / 10.0;
    }

    fn jog_feed(&mut self, d_mm: f64) {
        if self.is_cutting {
            self.log("[Blocked] Cannot jog while a cut job is in progress.".to_string());
            return;
        }

        // On this Redsail plotter the vinyl feed (forward/back) is wired to the plotter's X axis,
        // so feed jog updates cutter_x_steps and the first HP-GL coordinate.
        let d_steps = (d_mm * 40.0).round() as i32;
        self.cutter_x_steps += d_steps;
        let cmd = format!("PA;PU{},{};", self.cutter_x_steps, self.cutter_y_steps);
        let desc = format!(
            "Feed move {:+.1} mm (X={:.1} mm)",
            d_mm,
            self.cutter_x_steps as f64 / 40.0
        );
        self.send_raw_command(&cmd, &desc);
        self.est_pos_x = (self.cutter_x_steps as f64 / 40.0 * 10.0).round() / 10.0;
    }

    fn go_home(&mut self) {
        if self.is_cutting {
            self.log("[Blocked] Cannot go home while a cut job is in progress.".to_string());
            return;
        }
        self.cutter_x_steps = 0;
        self.cutter_y_steps = 0;
        self.est_pos_x = 0.0;
        self.est_pos_y = 0.0;
        self.send_raw_command("PA;PU0,0;", "Return to Origin (0,0)");
    }

    fn move_to_position(&mut self, x_mm: f64, y_mm: f64) {
        if self.is_cutting {
            self.log("[Blocked] Cannot move while a cut job is in progress.".to_string());
            return;
        }

        // On this Redsail plotter:
        //   X axis = vinyl feed -> first HP-GL coordinate -> cutter_x_steps
        //   Y axis = carriage   -> second HP-GL coordinate -> cutter_y_steps
        let target_x_steps = (x_mm * 40.0).round() as i32;
        let target_y_steps = (y_mm * 40.0).round() as i32;
        self.cutter_x_steps = target_x_steps;
        self.cutter_y_steps = target_y_steps;
        let cmd = format!("PA;PU{},{};", self.cutter_x_steps, self.cutter_y_steps);
        let desc = format!(
            "Rapid move to Feed(X)={:.1} mm, Carriage(Y)={:.1} mm",
            x_mm, y_mm
        );
        self.send_raw_command(&cmd, &desc);
        self.est_pos_x = (x_mm * 10.0).round() / 10.0;
        self.est_pos_y = (y_mm * 10.0).round() / 10.0;
    }

    fn set_origin_here(&mut self) {
        if self.is_cutting {
            self.log("[Blocked] Cannot set origin while a cut job is in progress.".to_string());
            return;
        }
        self.cutter_x_steps = 0;
        self.cutter_y_steps = 0;
        self.est_pos_x = 0.0;
        self.est_pos_y = 0.0;
        // Redsail Easy Cut Studio 6 init (`IN;PA;PU;`) at the current physical position
        self.send_raw_command(
            "IN;PA;PU;",
            "Origin set at current tool position (0.0, 0.0)",
        );
    }

    fn test_connection(&mut self) {
        if self.is_cutting {
            self.log(
                "[Blocked] Cannot test connection while a cut job is in progress.".to_string(),
            );
            return;
        }
        self.cutter_x_steps = 0;
        self.cutter_y_steps = 0;
        self.est_pos_x = 0.0;
        self.est_pos_y = 0.0;
        // SKILL.md Test Connection (`slot 53`): IN;PA;PU; -> PU0,500; -> PU0,0; -> PG;
        self.send_raw_command(
            "IN;PA;PU;PU0,500;PU0,0;PG;",
            "Test Connection (init -> 12.5mm nudge -> origin -> PG)",
        );
    }

    fn pen_drop(&mut self) {
        if self.is_cutting {
            self.log("[Blocked] Cannot drop pen while a cut job is in progress.".to_string());
            return;
        }
        self.send_raw_command("PD;", "Pen/Blade Down");
    }

    fn pen_lift(&mut self) {
        if self.is_cutting {
            self.log("[Blocked] Cannot lift pen while a cut job is in progress.".to_string());
            return;
        }
        self.send_raw_command("PU;", "Pen/Blade Up");
    }

    fn pen_tap(&mut self) {
        if self.is_cutting {
            self.log("[Blocked] Cannot tap pen while a cut job is in progress.".to_string());
            return;
        }
        self.send_raw_command("PD;PU;", "Pen/Blade Tap Test");
    }

    fn machine_reset(&mut self) {
        if self.is_cutting {
            self.log("[Blocked] Cannot reset machine while a cut job is in progress.".to_string());
            return;
        }
        self.cutter_x_steps = 0;
        self.cutter_y_steps = 0;
        self.est_pos_x = 0.0;
        self.est_pos_y = 0.0;
        self.send_raw_command(
            "IN;PA;PU;PU0,0;PG;",
            "Machine Reset / Reinitialize (IN;PA;PU;)",
        );
    }
}

impl RedsailGuiApp {
    fn connection_state(&self, palette: &ThemePalette) -> (Color32, Color32, &'static str) {
        let has_cutter = self.device_connected
            && self
                .ports
                .iter()
                .any(|p| p.name == self.selected_port && p.is_likely_cutter);
        let has_port = self.device_connected && !self.selected_port.is_empty();

        if has_cutter {
            (palette.success_bg, palette.success, "Cutter Ready")
        } else if has_port {
            (palette.warning_bg, palette.warning, "Connected")
        } else if !self.selected_port.is_empty() {
            (palette.danger_bg, palette.danger, "Port Offline")
        } else {
            (palette.card_bg, palette.text_muted, "No Device")
        }
    }

    fn bounds_size(paths: &[Vec<kurbo::Point>]) -> (f64, f64) {
        let mut min_x = f64::MAX;
        let mut min_y = f64::MAX;
        let mut max_x = f64::MIN;
        let mut max_y = f64::MIN;
        for path in paths {
            for pt in path {
                min_x = min_x.min(pt.x);
                max_x = max_x.max(pt.x);
                min_y = min_y.min(pt.y);
                max_y = max_y.max(pt.y);
            }
        }
        if min_x <= max_x && min_y <= max_y {
            ((max_x - min_x).max(0.0), (max_y - min_y).max(0.0))
        } else {
            (0.0, 0.0)
        }
    }

    fn design_canvas_dimensions(&self) -> (f64, f64) {
        if self.loaded_docs.is_empty() {
            return (0.0, 0.0);
        }
        self.canvas_cache
            .as_ref()
            .map(|out| Self::bounds_size(&out.active_paths))
            .unwrap_or((0.0, 0.0))
    }

    fn active_canvas_dimensions(&self) -> (f64, f64) {
        if self.loaded_docs.is_empty() {
            return (0.0, 0.0);
        }
        let cache = if self.preview_machine_axes {
            self.machine_cache.as_ref()
        } else {
            self.canvas_cache.as_ref()
        };
        cache
            .map(|out| Self::bounds_size(&out.active_paths))
            .unwrap_or((0.0, 0.0))
    }

    fn handle_shortcuts(&mut self, ctx: &egui::Context) {
        let wants_kb = ctx.wants_keyboard_input();
        let input = ctx.input(|i| i.clone());

        if input.modifiers.ctrl && input.key_pressed(egui::Key::O) {
            self.open_multi_file_dialog();
        }
        if !wants_kb
            && input.modifiers.ctrl
            && input.modifiers.shift
            && input.key_pressed(egui::Key::A)
        {
            self.select_all(false);
        } else if !wants_kb && input.modifiers.ctrl && input.key_pressed(egui::Key::A) {
            self.select_all(true);
        }
        if input.key_pressed(egui::Key::F11) {
            self.screen_mode = if self.screen_mode == ScreenMode::Normal {
                ScreenMode::FullScreen
            } else {
                ScreenMode::Normal
            };
        }
        if input.key_pressed(egui::Key::Escape) {
            if self.confirm_action.is_some() {
                self.confirm_action = None;
            } else if self.developer_mode {
                self.developer_mode = false;
            } else if self.measure_mode {
                if self.measure_start_mm.is_some() || self.measure_end_mm.is_some() {
                    self.measure_start_mm = None;
                    self.measure_end_mm = None;
                    self.is_measuring = false;
                } else {
                    self.measure_mode = false;
                }
            } else if self.screen_mode != ScreenMode::Normal {
                self.screen_mode = ScreenMode::Normal;
            } else if !wants_kb && self.selected_paths_count() > 0 {
                self.select_all(false);
            }
        }
        if !wants_kb && input.key_pressed(egui::Key::F) {
            self.pending_fit_view = true;
        }
        if !wants_kb && input.key_pressed(egui::Key::Space) && self.is_cutting {
            self.confirm_action = Some(ConfirmAction::EmergencyStop);
        }
    }

    fn render_confirm_modal(&mut self, ctx: &egui::Context, palette: &ThemePalette) {
        let Some(action) = self.confirm_action else {
            return;
        };

        // Dimmed backdrop scrim that blocks background pointer interaction.
        let screen_rect = ctx.screen_rect();
        egui::Area::new(egui::Id::new("confirm_modal_scrim"))
            .fixed_pos(screen_rect.min)
            .order(egui::Order::Middle)
            .interactable(true)
            .show(ctx, |ui| {
                let (rect, _) = ui.allocate_exact_size(screen_rect.size(), egui::Sense::click());
                ui.painter().rect_filled(rect, 0.0, palette.scrim);
            });

        egui::Window::new("Confirm Action")
            .collapsible(false)
            .resizable(false)
            .title_bar(false)
            .anchor(egui::Align2::CENTER_CENTER, Vec2::ZERO)
            .fixed_size([360.0, 172.0])
            .frame(
                egui::Frame::NONE
                    .fill(palette.window_bg)
                    .stroke(Stroke::new(1.2_f32, palette.danger))
                    .corner_radius(egui::CornerRadius::same(10))
                    .inner_margin(egui::Margin::same(18)),
            )
            .show(ctx, |ui| {
                let (title, body, ok_label) = match action {
                    ConfirmAction::EmergencyStop => (
                        "EMERGENCY STOP",
                        "Immediately halt the plotter carriage and lift the blade. The active cut job will be aborted.",
                        "STOP NOW",
                    ),
                };

                ui.horizontal(|ui| {
                    ui.colored_label(palette.danger, egui::RichText::new(icons::WARNING).size(18.0));
                    ui.label(egui::RichText::new(title).strong().size(15.5).color(palette.danger));
                });
                ui.add_space(6.0);
                ui.label(egui::RichText::new(body).size(12.0).color(palette.text_secondary));
                ui.add_space(16.0);

                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                    let ok_btn = egui::Button::new(
                        egui::RichText::new(ok_label).strong().color(Color32::WHITE),
                    )
                    .fill(palette.danger);
                    if ui.add_sized([110.0, 30.0], ok_btn).clicked() {
                        match action {
                            ConfirmAction::EmergencyStop => self.cancel_cut(),
                        }
                        self.confirm_action = None;
                    }
                    ui.add_space(6.0);
                    if ui.add_sized([90.0, 30.0], egui::Button::new("Cancel")).clicked() {
                        self.confirm_action = None;
                    }
                });
            });
    }

    fn render_developer_tools_modal(&mut self, ctx: &egui::Context, palette: &ThemePalette) {
        if !self.developer_mode {
            return;
        }

        let screen_rect = ctx.screen_rect();
        egui::Area::new(egui::Id::new("dev_tools_scrim"))
            .fixed_pos(screen_rect.min)
            .order(egui::Order::Middle)
            .interactable(true)
            .show(ctx, |ui| {
                let (rect, resp) =
                    ui.allocate_exact_size(screen_rect.size(), egui::Sense::click());
                ui.painter().rect_filled(rect, 0.0, palette.scrim);
                if resp.clicked() {
                    self.developer_mode = false;
                }
            });

        let modal_w = (screen_rect.width() - 32.0).clamp(320.0, 460.0);
        let modal_h = (screen_rect.height() - 48.0).clamp(320.0, 560.0);
        egui::Window::new("Developer Tools")
            .collapsible(false)
            .resizable(false)
            .title_bar(false)
            .anchor(egui::Align2::CENTER_CENTER, Vec2::ZERO)
            .fixed_size([modal_w, modal_h])
            .frame(
                egui::Frame::NONE
                    .fill(palette.window_bg)
                    .stroke(Stroke::new(1.0_f32, palette.card_stroke))
                    .corner_radius(egui::CornerRadius::same(10))
                    .inner_margin(egui::Margin::same(16)),
            )
            .show(ctx, |ui| {
                ui.horizontal(|ui| {
                    ui.label(
                        egui::RichText::new(format!("{} Developer Tools", icons::GEAR))
                            .strong()
                            .size(14.5)
                            .color(palette.text_primary),
                    );
                    ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                        if icon_button(ui, palette, icons::X, 24.0, 12.0, palette.text_secondary)
                            .on_hover_text("Close (Esc)")
                            .clicked()
                        {
                            self.developer_mode = false;
                        }
                    });
                });
                ui.add_space(6.0);
                ui.separator();
                ui.add_space(6.0);

                egui::ScrollArea::vertical()
                    .id_salt("developer_tools_scroll")
                    .auto_shrink([false, false])
                    .show(ui, |ui| {
                        // --- Canvas & Origin ---
                        panel_card(ui, palette, |ui| {
                            ui.label(
                                egui::RichText::new("CANVAS & ORIGIN")
                                    .strong()
                                    .size(11.0)
                                    .color(palette.text_secondary),
                            );
                            ui.add_space(6.0);
                            ui.horizontal(|ui| {
                                ui.label(
                                    egui::RichText::new("Origin Corner:")
                                        .size(11.5)
                                        .color(palette.text_secondary),
                                );
                                egui::ComboBox::from_id_salt("dev_canvas_origin_selector")
                                    .selected_text(self.canvas_origin_corner.short_name())
                                    .show_ui(ui, |ui| {
                                        ui.selectable_value(
                                            &mut self.canvas_origin_corner,
                                            CanvasOriginCorner::BottomRight,
                                            "Bottom-Right (Machine Standard)",
                                        );
                                        ui.selectable_value(
                                            &mut self.canvas_origin_corner,
                                            CanvasOriginCorner::BottomLeft,
                                            "Bottom-Left (CAD Standard)",
                                        );
                                        ui.selectable_value(
                                            &mut self.canvas_origin_corner,
                                            CanvasOriginCorner::TopLeft,
                                            "Top-Left (Screen Standard)",
                                        );
                                    })
                                    .response
                                    .on_hover_text(self.canvas_origin_corner.name());
                            });
                            ui.add_space(5.0);
                            dot_checkbox(
                                ui,
                                palette,
                                &mut self.preview_machine_axes,
                                "Preview Raw Machine HP-GL",
                            )
                            .on_hover_text(
                                "Preview exact Machine HP-GL orientation (Flip X / Flip Y / Swap) on the canvas",
                            );
                            ui.add_space(4.0);
                            dot_checkbox(
                                ui,
                                palette,
                                &mut self.pos_active_only,
                                "Active Cut Only",
                            )
                            .on_hover_text(
                                "Position offsets and origin zeroing apply only to selected paths",
                            );
                        });

                        ui.add_space(6.0);

                        // --- Hardware Axis Calibration ---
                        panel_card(ui, palette, |ui| {
                            ui.label(
                                egui::RichText::new("PLOTTER HARDWARE AXIS CALIBRATION")
                                    .strong()
                                    .size(11.0)
                                    .color(palette.text_secondary),
                            );
                            ui.add_space(6.0);

                            let is_redsail_std =
                                self.machine_flip_x && self.machine_flip_y && self.machine_swap_xy;
                            let is_direct =
                                !self.machine_flip_x && !self.machine_flip_y && !self.machine_swap_xy;

                            ui.horizontal(|ui| {
                                let w = ((ui.available_width() - 6.0) / 2.0).max(80.0);
                                let std_btn = egui::Button::new(
                                    egui::RichText::new("Redsail Std").size(11.0).color(
                                        if is_redsail_std {
                                            palette.on_accent
                                        } else {
                                            palette.text_primary
                                        },
                                    ),
                                )
                                .fill(if is_redsail_std {
                                    palette.accent
                                } else {
                                    palette.button_bg
                                });
                                if ui
                                    .add_sized([w, 24.0], std_btn)
                                    .on_hover_text("Match Precision Jog: Feed+=+X, Left=+Y, Origin=Bottom-Right (Swap X/Y + Flip X + Flip Y)")
                                    .clicked()
                                {
                                    self.machine_flip_x = true;
                                    self.machine_flip_y = true;
                                    self.machine_swap_xy = true;
                                    self.transform_dirty = true;
                                }

                                let dir_btn = egui::Button::new(
                                    egui::RichText::new("Direct 1:1").size(11.0).color(
                                        if is_direct {
                                            palette.on_accent
                                        } else {
                                            palette.text_primary
                                        },
                                    ),
                                )
                                .fill(if is_direct {
                                    palette.accent
                                } else {
                                    palette.button_bg
                                });
                                if ui
                                    .add_sized([w, 24.0], dir_btn)
                                    .on_hover_text("No hardware axis swap or flip")
                                    .clicked()
                                {
                                    self.machine_flip_x = false;
                                    self.machine_flip_y = false;
                                    self.machine_swap_xy = false;
                                    self.transform_dirty = true;
                                }
                            });

                            ui.add_space(5.0);
                            ui.horizontal(|ui| {
                                let mf_x =
                                    dot_checkbox(ui, palette, &mut self.machine_flip_x, "Flip X")
                                        .changed();
                                let mf_y =
                                    dot_checkbox(ui, palette, &mut self.machine_flip_y, "Flip Y")
                                        .changed();
                                let mf_s = dot_checkbox(
                                    ui,
                                    palette,
                                    &mut self.machine_swap_xy,
                                    "Swap X/Y",
                                )
                                .changed();
                                if mf_x || mf_y || mf_s {
                                    self.transform_dirty = true;
                                }
                            });

                            ui.add_space(4.0);
                            if dot_checkbox(
                                ui,
                                palette,
                                &mut self.normalize_origin,
                                "Auto-Zero Origin",
                            )
                            .changed()
                            {
                                self.transform_dirty = true;
                            }
                        });

                        ui.add_space(6.0);

                        // --- Serial & Pacing Limits ---
                        panel_card(ui, palette, |ui| {
                            ui.label(
                                egui::RichText::new("SERIAL & PACING LIMITS")
                                    .strong()
                                    .size(11.0)
                                    .color(palette.text_secondary),
                            );
                            ui.add_space(6.0);

                            ui.horizontal(|ui| {
                                ui.label(
                                    egui::RichText::new("Baud:")
                                        .size(11.0)
                                        .color(palette.text_secondary),
                                );
                                let b9600 = ui.radio_value(&mut self.baud, 9600, "9600").changed();
                                let b38400 = ui.radio_value(&mut self.baud, 38400, "38400").changed();
                                if b9600 || b38400 {
                                    self.notify_port_config_changed();
                                }
                                ui.add_space(12.0);
                                ui.label(
                                    egui::RichText::new("Flow:")
                                        .size(11.0)
                                        .color(palette.text_secondary),
                                );
                                let old_flow = self.flow_mode;
                                egui::ComboBox::from_id_salt("dev_flow_ctrl_combo")
                                    .selected_text(self.flow_mode.to_string())
                                    .show_ui(ui, |ui| {
                                        ui.selectable_value(
                                            &mut self.flow_mode,
                                            FlowControlMode::None,
                                            "Paced",
                                        );
                                        ui.selectable_value(
                                            &mut self.flow_mode,
                                            FlowControlMode::Hardware,
                                            "RTS/CTS",
                                        );
                                        ui.selectable_value(
                                            &mut self.flow_mode,
                                            FlowControlMode::Software,
                                            "XON/XOFF",
                                        );
                                    });
                                if self.flow_mode != old_flow {
                                    self.notify_port_config_changed();
                                }
                            });

                            ui.add_space(5.0);
                            ui.add(
                                egui::Slider::new(&mut self.curve_delay_ms, 0..=40)
                                    .text("Curve Buffer (+ms)"),
                            )
                            .on_hover_text(
                                "Extra pause per 64-byte chunk (keep 0 ms for standard 10 ms pacing).",
                            );

                            if ui
                                .add(
                                    egui::Slider::new(&mut self.max_cut_width, 50.0..=2000.0)
                                        .step_by(10.0)
                                        .text("Max Width (mm)"),
                                )
                                .changed()
                            {
                                self.transform_dirty = true;
                            }

                            if ui
                                .add(
                                    egui::Slider::new(&mut self.min_feature, 0.0..=5.0)
                                        .step_by(0.05)
                                        .text("Min Feature (mm)"),
                                )
                                .changed()
                            {
                                self.transform_dirty = true;
                            }
                        });

                        ui.add_space(6.0);

                        // --- Move & Blade Tools ---
                        panel_card(ui, palette, |ui| {
                            ui.label(
                                egui::RichText::new("MOVE & BLADE TOOLS")
                                    .strong()
                                    .size(11.0)
                                    .color(palette.text_secondary),
                            );
                            ui.add_space(6.0);

                            ui.horizontal(|ui| {
                                ui.label(
                                    egui::RichText::new("X:")
                                        .size(11.0)
                                        .color(palette.text_secondary),
                                );
                                ui.add(
                                    egui::DragValue::new(&mut self.target_move_x)
                                        .speed(1.0)
                                        .max_decimals(1)
                                        .suffix(" mm"),
                                );
                                ui.label(
                                    egui::RichText::new("Y:")
                                        .size(11.0)
                                        .color(palette.text_secondary),
                                );
                                ui.add(
                                    egui::DragValue::new(&mut self.target_move_y)
                                        .speed(1.0)
                                        .max_decimals(1)
                                        .suffix(" mm"),
                                );
                                ui.with_layout(
                                    egui::Layout::right_to_left(egui::Align::Center),
                                    |ui| {
                                        if ui
                                            .button("Go")
                                            .on_hover_text(
                                                "Rapidly travel tool head to absolute coordinates (blade lifted)",
                                            )
                                            .clicked()
                                        {
                                            self.move_to_position(
                                                self.target_move_x,
                                                self.target_move_y,
                                            );
                                        }
                                    },
                                );
                            });

                            ui.add_space(5.0);
                            ui.horizontal(|ui| {
                                let w = ((ui.available_width() - 12.0) / 3.0).max(35.0);
                                if ui
                                    .add_sized([w, 26.0], egui::Button::new("Tap"))
                                    .on_hover_text("Quickly touch blade down and lift")
                                    .clicked()
                                {
                                    self.pen_tap();
                                }
                                if ui
                                    .add_sized([w, 26.0], egui::Button::new("Drop"))
                                    .on_hover_text("Lower blade/pen")
                                    .clicked()
                                {
                                    self.pen_drop();
                                }
                                if ui
                                    .add_sized([w, 26.0], egui::Button::new("Lift"))
                                    .on_hover_text("Raise blade/pen")
                                    .clicked()
                                {
                                    self.pen_lift();
                                }
                            });

                            ui.add_space(5.0);
                            ui.horizontal(|ui| {
                                let w = ((ui.available_width() - 6.0) / 2.0).max(60.0);
                                if ui
                                    .add_sized(
                                        [w, 26.0],
                                        egui::Button::new(format!(
                                            "{} Test Pattern",
                                            icons::SCISSORS
                                        )),
                                    )
                                    .on_hover_text("Cut the calibration square & circle test pattern")
                                    .clicked()
                                {
                                    self.execute_test_pattern();
                                }
                                if ui
                                    .add_sized(
                                        [w, 26.0],
                                        egui::Button::new(format!(
                                            "{} Axis Test Pattern",
                                            icons::COMPASS
                                        )),
                                    )
                                    .on_hover_text(
                                        "Cut test pattern with X/Y directional indicators",
                                    )
                                    .clicked()
                                {
                                    self.execute_axis_test_pattern();
                                }
                            });

                            ui.add_space(4.0);
                            if ui
                                .add_sized(
                                    [ui.available_width(), 26.0],
                                    egui::Button::new("Reset Machine (IN;PA;PU;)"),
                                )
                                .clicked()
                            {
                                self.machine_reset();
                            }
                        });
                    });
            });
    }

    fn render_header(&mut self, ctx: &egui::Context, palette: &ThemePalette) {
        egui::TopBottomPanel::top("header_panel")
            .frame(
                egui::Frame::NONE
                    .fill(palette.header_bg)
                    .stroke(Stroke::new(1.0_f32, palette.divider))
                    .inner_margin(egui::Margin::symmetric(14, 7)),
            )
            .show(ctx, |ui| {
                ui.horizontal(|ui| {
                    // Brand wordmark
                    ui.label(egui::RichText::new("PLOTTER").strong().size(15.5).color(palette.accent));
                    ui.label(egui::RichText::new("Studio").size(14.5).color(palette.text_secondary));
                    ui.label(
                        egui::RichText::new(concat!("v", env!("CARGO_PKG_VERSION")))
                            .monospace()
                            .size(10.5)
                            .color(palette.text_muted),
                    );

                    // Right-aligned status, emergency stop, and workspace controls
                    ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                        // Emergency Stop Button
                        let halt_btn = egui::Button::new(
                            egui::RichText::new(format!("{} STOP", icons::STOP))
                                .color(Color32::WHITE)
                                .strong()
                                .size(11.5),
                        )
                        .fill(Color32::from_rgb(220, 38, 38));
                        if ui
                            .add(halt_btn)
                            .on_hover_text("Emergency halt: immediately stops cutter and lifts blade (Space while cutting)")
                            .clicked()
                        {
                            self.confirm_action = Some(ConfirmAction::EmergencyStop);
                        }

                        ui.separator();

                        icon_toggle_button(
                            ui,
                            palette,
                            &mut self.developer_mode,
                            icons::GEAR,
                            24.0,
                            13.0,
                        )
                        .on_hover_text("Developer tools");
                    });
                });
            });
    }

    fn render_status_bar(&mut self, ctx: &egui::Context, palette: &ThemePalette) {
        egui::TopBottomPanel::bottom("bottom_status_bar")
            .frame(
                egui::Frame::NONE
                    .fill(palette.header_bg)
                    .stroke(Stroke::new(1.0_f32, palette.divider))
                    .inner_margin(egui::Margin::symmetric(14, 6)),
            )
            .show(ctx, |ui| {
                if self.show_console_log {
                    ui.horizontal(|ui| {
                        ui.label(
                            egui::RichText::new(format!(
                                "{} Serial Console",
                                icons::TERMINAL_WINDOW
                            ))
                            .strong()
                            .size(11.5)
                            .color(palette.text_primary),
                        );
                        ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                            if icon_button(ui, palette, icons::X, 22.0, 11.5, palette.text_secondary)
                                .on_hover_text("Close Console")
                                .clicked()
                            {
                                self.show_console_log = false;
                            }
                            if compact_button(ui, "Clear").clicked() {
                                self.status_log.clear();
                            }
                        });
                    });
                    egui::ScrollArea::vertical()
                        .max_height(145.0)
                        .stick_to_bottom(true)
                        .show(ui, |ui| {
                            for line in &self.status_log {
                                let color = if line.starts_with("[Error]")
                                    || line.starts_with("[Blocked]")
                                {
                                    palette.danger
                                } else if line.starts_with("[Success]")
                                    || line.starts_with("[Machine] Connected")
                                {
                                    palette.success
                                } else if line.starts_with("[TX]") {
                                    palette.text_primary
                                } else if line.starts_with("[Machine]")
                                    || line.starts_with("[DRY RUN]")
                                {
                                    palette.info
                                } else if line.starts_with("[Warning]") {
                                    palette.warning
                                } else {
                                    palette.text_secondary
                                };
                                ui.label(
                                    egui::RichText::new(line)
                                        .monospace()
                                        .size(11.0)
                                        .color(color),
                                );
                            }
                        });
                    ui.separator();
                }

                ui.horizontal(|ui| {
                    let last_log = self
                        .status_log
                        .last()
                        .map(|s| s.as_str())
                        .unwrap_or("Ready.");
                    let dot_color =
                        if last_log.starts_with("[Error]") || last_log.starts_with("[Blocked]") {
                            palette.danger
                        } else if last_log.starts_with("[Success]")
                            || last_log.starts_with("[Machine] Connected")
                        {
                            palette.success
                        } else if last_log.starts_with("[Warning]") {
                            palette.warning
                        } else {
                            palette.info
                        };
                    let (dot_rect, _) =
                        ui.allocate_exact_size(Vec2::splat(8.0), egui::Sense::hover());
                    ui.painter()
                        .circle_filled(dot_rect.center(), 3.5, dot_color);
                    ui.label(
                        egui::RichText::new(last_log)
                            .size(11.5)
                            .color(palette.text_primary),
                    );

                    ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                        icon_toggle_button(
                            ui,
                            palette,
                            &mut self.show_console_log,
                            icons::TERMINAL_WINDOW,
                            24.0,
                            12.5,
                        )
                        .on_hover_text("Toggle serial console log");
                        ui.separator();
                        ui.label(
                            egui::RichText::new(format!("{} baud · {}", self.baud, self.flow_mode))
                                .monospace()
                                .size(10.5)
                                .color(palette.text_muted),
                        );
                        ui.separator();
                        let cut_dist = {
                            self.ensure_transform_computed();
                            RedsailGuiApp::total_cut_length_mm(self.machine_cache.as_ref().unwrap())
                        };
                        ui.label(
                            egui::RichText::new(format!("Cut Length: {:.1} mm", cut_dist))
                                .monospace()
                                .size(11.0)
                                .color(palette.accent),
                        );
                    });
                });
            });
    }

    fn render_design_panel(&mut self, ctx: &egui::Context, palette: &ThemePalette) {
        egui::SidePanel::left("control_panel")
            .default_width(325.0)
            .min_width(295.0)
            .max_width(480.0)
            .frame(
                egui::Frame::NONE
                    .fill(palette.panel_bg)
                    .stroke(Stroke::new(1.0_f32, palette.divider))
                    .inner_margin(egui::Margin::symmetric(10, 8)),
            )
            .show(ctx, |ui| {
                // Left sidebar is the software workspace. Hardware lives in the
                // right-hand Machine Pendant panel.
                ui.horizontal(|ui| {
                    ui.label(
                        egui::RichText::new(format!("{} Design & Layout", icons::STACK))
                            .strong()
                            .size(13.0)
                            .color(palette.text_primary),
                    );
                    ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                        if icon_button(
                            ui,
                            palette,
                            icons::ARROW_LEFT,
                            24.0,
                            12.0,
                            palette.text_secondary,
                        )
                        .on_hover_text("Collapse Design panel")
                        .clicked()
                        {
                            self.show_design_panel = false;
                        }
                    });
                });

                ui.add_space(6.0);

                // Scrollable studio body
                egui::ScrollArea::vertical()
                    .auto_shrink([false, false])
                    .show(ui, |ui| {
                        self.render_design_tab(ui, palette);
                        ui.add_space(4.0);
                    });
            });
    }

    fn render_sheet_size_card(&mut self, ui: &mut egui::Ui, palette: &ThemePalette) {
        panel_card(ui, palette, |ui| {
            let header = sidebar_section_header(
                ui,
                palette,
                "SHEET SIZE",
                None,
                self.show_sheet_section,
                |_| {},
            );
            if header.toggled {
                self.show_sheet_section = !self.show_sheet_section;
            }
            if !self.show_sheet_section {
                return;
            }

            ui.add_space(8.0);
            let mut sheet_or_nest_changed = false;

            egui::ComboBox::from_id_salt("sheet_preset_combo")
                .selected_text(self.sheet_preset.name())
                .width(ui.available_width() - 4.0)
                .show_ui(ui, |ui| {
                    for preset in SheetPreset::all() {
                        if ui
                            .selectable_value(&mut self.sheet_preset, *preset, preset.name())
                            .clicked()
                            && let Some((w, h)) = preset.dims_mm()
                        {
                            self.sheet_width_mm = w;
                            self.sheet_height_mm = h;
                            sheet_or_nest_changed = true;
                        }
                    }
                });

            ui.add_space(6.0);

            egui::Grid::new("sheet_size_grid")
                .num_columns(2)
                .spacing([8.0, 6.0])
                .show(ui, |ui| {
                    ui.label(
                        egui::RichText::new("Width")
                            .size(11.5)
                            .color(palette.text_secondary),
                    )
                    .on_hover_text("Sheet width in millimetres");
                    if ui
                        .add(
                            egui::DragValue::new(&mut self.sheet_width_mm)
                                .speed(0.5)
                                .range(10.0..=5000.0)
                                .max_decimals(1)
                                .suffix(" mm"),
                        )
                        .changed()
                    {
                        self.sheet_preset = SheetPreset::Custom;
                        sheet_or_nest_changed = true;
                    }
                    ui.end_row();

                    ui.label(
                        egui::RichText::new("Height")
                            .size(11.5)
                            .color(palette.text_secondary),
                    )
                    .on_hover_text("Sheet height in millimetres");
                    if ui
                        .add(
                            egui::DragValue::new(&mut self.sheet_height_mm)
                                .speed(0.5)
                                .range(10.0..=5000.0)
                                .max_decimals(1)
                                .suffix(" mm"),
                        )
                        .changed()
                    {
                        self.sheet_preset = SheetPreset::Custom;
                        sheet_or_nest_changed = true;
                    }
                    ui.end_row();
                });

            ui.label(
                egui::RichText::new(format!(
                    "{:.1} × {:.1} in",
                    self.sheet_width_mm / MM_PER_INCH,
                    self.sheet_height_mm / MM_PER_INCH
                ))
                .monospace()
                .size(10.0)
                .color(palette.text_muted),
            );

            ui.add_space(6.0);
            ui.horizontal(|ui| {
                ui.label(
                    egui::RichText::new("Orientation")
                        .size(11.5)
                        .color(palette.text_secondary),
                );
                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                    let landscape = self.sheet_width_mm >= self.sheet_height_mm;

                    let orientation_button = |ui: &mut egui::Ui, label: &str, active: bool| {
                        let btn = egui::Button::new(egui::RichText::new(label).size(10.5).color(
                            if active {
                                palette.on_accent
                            } else {
                                palette.text_primary
                            },
                        ))
                        .fill(if active {
                            palette.accent
                        } else {
                            palette.button_bg
                        })
                        .corner_radius(egui::CornerRadius::same(5));
                        ui.add_sized([34.0, 22.0], btn).clicked()
                    };

                    if orientation_button(ui, "L", landscape) && !landscape {
                        std::mem::swap(&mut self.sheet_width_mm, &mut self.sheet_height_mm);
                        self.sheet_preset = SheetPreset::Custom;
                        sheet_or_nest_changed = true;
                    }
                    if orientation_button(ui, "P", !landscape) && landscape {
                        std::mem::swap(&mut self.sheet_width_mm, &mut self.sheet_height_mm);
                        self.sheet_preset = SheetPreset::Custom;
                        sheet_or_nest_changed = true;
                    }
                    if compact_button(ui, format!("{} Swap", icons::ARROW_CLOCKWISE))
                        .on_hover_text("Swap width and height")
                        .clicked()
                    {
                        std::mem::swap(&mut self.sheet_width_mm, &mut self.sheet_height_mm);
                        self.sheet_preset = SheetPreset::Custom;
                        sheet_or_nest_changed = true;
                    }
                });
            });

            ui.add_space(7.0);

            egui::Frame::NONE
                .fill(palette.sub_surface_bg)
                .stroke(Stroke::new(1.0_f32, palette.card_stroke))
                .corner_radius(egui::CornerRadius::same(7))
                .inner_margin(egui::Margin::symmetric(8, 7))
                .show(ui, |ui| {
                    ui.horizontal(|ui| {
                        let (icon_rect, _) =
                            ui.allocate_exact_size(Vec2::splat(28.0), egui::Sense::hover());
                        ui.painter().rect_filled(
                            icon_rect,
                            egui::CornerRadius::same(6),
                            palette.accent_soft,
                        );
                        ui.painter().text(
                            icon_rect.center(),
                            egui::Align2::CENTER_CENTER,
                            icons::SQUARE,
                            egui::FontId::proportional(14.0),
                            palette.accent,
                        );

                        ui.vertical(|ui| {
                            ui.label(
                                egui::RichText::new(format!(
                                    "{:.1} × {:.1} mm",
                                    self.sheet_width_mm, self.sheet_height_mm
                                ))
                                .strong()
                                .size(11.5)
                                .color(palette.text_primary),
                            );
                            ui.label(
                                egui::RichText::new(if self.nest_strip_mode {
                                    "Media · continuous strip"
                                } else {
                                    "Media · fixed size"
                                })
                                .size(9.5)
                                .color(palette.text_muted),
                            );
                        });

                        ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                            egui::Frame::NONE
                                .fill(palette.accent_soft)
                                .corner_radius(egui::CornerRadius::same(5))
                                .inner_margin(egui::Margin::symmetric(5, 1))
                                .show(ui, |ui| {
                                    ui.label(
                                        egui::RichText::new(if self.nest_strip_mode {
                                            "STRIP"
                                        } else {
                                            "FIXED"
                                        })
                                        .monospace()
                                        .size(8.5)
                                        .strong()
                                        .color(palette.accent),
                                    );
                                });
                        });
                    });
                });

            ui.add_space(6.0);
            ui.separator();
            ui.add_space(4.0);

            // --- Nesting Settings & Multi-Sheet Layout ---
            ui.horizontal(|ui| {
                ui.label(
                    egui::RichText::new("2D NESTING")
                        .strong()
                        .size(10.5)
                        .color(palette.text_secondary),
                );
                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                    let mut nest_enabled = self.nesting_active;
                    if dot_checkbox(ui, palette, &mut nest_enabled, "Auto Nest")
                        .on_hover_text("Enable/disable multi-sheet 2D polygon nesting")
                        .changed()
                    {
                        if nest_enabled {
                            self.nesting_active = true;
                            self.run_auto_nest();
                        } else {
                            self.clear_nesting();
                        }
                    }
                });
            });
            ui.add_space(4.0);

            egui::Grid::new("nest_settings_grid")
                .num_columns(4)
                .spacing([6.0, 5.0])
                .show(ui, |ui| {
                    ui.label(
                        egui::RichText::new("Gap")
                            .size(11.0)
                            .color(palette.text_secondary),
                    )
                    .on_hover_text("Minimum spacing between nested parts (mm)");
                    if ui
                        .add(
                            egui::DragValue::new(&mut self.nest_spacing_mm)
                                .speed(0.25)
                                .range(0.0..=50.0)
                                .max_decimals(1)
                                .suffix(" mm"),
                        )
                        .changed()
                    {
                        sheet_or_nest_changed = true;
                    }

                    ui.label(
                        egui::RichText::new("Margin")
                            .size(11.0)
                            .color(palette.text_secondary),
                    )
                    .on_hover_text("Inset margin from sheet edges (mm)");
                    if ui
                        .add(
                            egui::DragValue::new(&mut self.nest_margin_mm)
                                .speed(0.25)
                                .range(0.0..=50.0)
                                .max_decimals(1)
                                .suffix(" mm"),
                        )
                        .changed()
                    {
                        sheet_or_nest_changed = true;
                    }
                    ui.end_row();
                });

            ui.add_space(4.0);
            ui.horizontal(|ui| {
                if dot_checkbox(ui, palette, &mut self.nest_allow_holes, "Nest in Holes")
                    .on_hover_text("Pack small parts inside hollow cutouts of larger parts")
                    .changed()
                {
                    sheet_or_nest_changed = true;
                }
                if dot_checkbox(ui, palette, &mut self.nest_strip_mode, "Roll Strip")
                    .on_hover_text("Continuous vinyl roll: single sheet with minimized length")
                    .changed()
                {
                    sheet_or_nest_changed = true;
                }
            });

            if sheet_or_nest_changed && self.nesting_active {
                self.run_auto_nest();
            }

            if self.nesting_active && !self.nested_sheets.is_empty() {
                ui.add_space(6.0);
                let placed_total: usize =
                    self.nested_sheets.iter().map(|s| s.placed_parts.len()).sum();
                ui.label(
                    egui::RichText::new(format!(
                        "{} sheet(s) · {} part(s) · {:.1}% avg ({} ms)",
                        self.nested_sheets.len(),
                        placed_total,
                        self.nest_total_util_pct,
                        self.last_nest_ms
                    ))
                    .monospace()
                    .size(10.0)
                    .color(palette.text_secondary),
                );

                ui.add_space(4.0);
                ui.horizontal_wrapped(|ui| {
                    let mut clicked_sheet = None;
                    for (idx, sheet) in self.nested_sheets.iter().enumerate() {
                        let active = idx == self.active_sheet_idx;
                        let tag = if sheet.cut_done {
                            format!("S{} ✓ {:.0}%", idx + 1, sheet.utilization_pct)
                        } else {
                            format!("S{} · {:.0}%", idx + 1, sheet.utilization_pct)
                        };
                        let btn = egui::Button::new(
                            egui::RichText::new(tag)
                                .size(10.5)
                                .color(if active {
                                    palette.on_accent
                                } else if sheet.cut_done {
                                    palette.success
                                } else {
                                    palette.text_primary
                                }),
                        )
                        .fill(if active {
                            palette.accent
                        } else {
                            palette.button_bg
                        })
                        .corner_radius(egui::CornerRadius::same(5));
                        if ui
                            .add_sized([0.0, 22.0], btn)
                            .on_hover_text(format!(
                                "Select Sheet {} ({:.1} × {:.1} mm, {} parts)",
                                idx + 1,
                                sheet.width_mm,
                                sheet.height_mm,
                                sheet.placed_parts.len()
                            ))
                            .clicked()
                        {
                            clicked_sheet = Some(idx);
                        }
                    }
                    if let Some(idx) = clicked_sheet {
                        self.active_sheet_idx = idx;
                        self.transform_dirty = true;
                    }
                });

                if !self.nest_unplaced.is_empty() {
                    let unplaced_total: usize = self.nest_unplaced.iter().map(|(_, _, c)| *c).sum();
                    ui.add_space(4.0);
                    ui.horizontal(|ui| {
                        ui.label(
                            egui::RichText::new(icons::WARNING)
                                .size(10.5)
                                .color(palette.warning),
                        );
                        ui.label(
                            egui::RichText::new(format!(
                                "{} part(s) too large for sheet",
                                unplaced_total
                            ))
                            .size(10.0)
                            .color(palette.warning),
                        );
                    });
                }
            } else if !self.loaded_docs.is_empty() {
                let (art_w, art_h) = self.design_canvas_dimensions();
                if art_w > 0.0 && art_h > 0.0 {
                    ui.add_space(5.0);
                    let too_wide = art_w > self.sheet_width_mm + 0.05;
                    let too_tall = art_h > self.sheet_height_mm + 0.05;
                    let over = too_wide || too_tall;
                    let color = if over {
                        palette.warning
                    } else {
                        palette.success
                    };
                    let icon = if over { icons::WARNING } else { icons::CHECK };
                    let message = if over {
                        format!("Artwork {:.1} × {:.1} mm exceeds sheet", art_w, art_h)
                    } else {
                        format!("Artwork {:.1} × {:.1} mm fits sheet", art_w, art_h)
                    };
                    ui.horizontal(|ui| {
                        ui.label(egui::RichText::new(icon).size(10.5).color(color));
                        ui.label(egui::RichText::new(message).size(10.0).color(color));
                    });
                }
            }

            if self.sheet_width_mm > self.max_cut_width + 0.05 {
                ui.add_space(4.0);
                ui.horizontal(|ui| {
                    ui.label(
                        egui::RichText::new(icons::WARNING)
                            .size(10.5)
                            .color(palette.warning),
                    );
                    ui.label(
                        egui::RichText::new(format!(
                            "Sheet is wider than the {:.0} mm machine limit",
                            self.max_cut_width
                        ))
                        .size(10.0)
                        .color(palette.warning),
                    );
                });
            }
        });
    }

    fn render_design_tab(&mut self, ui: &mut egui::Ui, palette: &ThemePalette) {
        // --- Card 1: Files (import) ---
        panel_card(ui, palette, |ui| {
            let header = sidebar_section_header(
                ui,
                palette,
                "FILES",
                Some(self.loaded_docs.len()),
                self.show_files_section,
                |_| {},
            );
            if header.toggled {
                self.show_files_section = !self.show_files_section;
            }

            if !self.show_files_section {
                return;
            }

            ui.add_space(8.0);

            let external_hover = ui.ctx().input(|i| !i.raw.hovered_files.is_empty());
            if dashed_drop_zone(ui, palette, external_hover).clicked() {
                self.open_multi_file_dialog();
            }

            ui.add_space(5.0);

            if self.loaded_docs.is_empty() {
                ui.vertical_centered(|ui| {
                    ui.add_space(6.0);
                    ui.label(
                        egui::RichText::new("No SVG files yet")
                            .size(11.5)
                            .color(palette.text_secondary),
                    );
                    ui.label(
                        egui::RichText::new("Drop files above or press Ctrl+O")
                            .size(10.5)
                            .color(palette.text_muted),
                    );
                    ui.add_space(6.0);
                });
            } else {
                self.sync_doc_nest_opts();
                let nesting_active = self.nesting_active;
                let mut remove_idx = None;
                let mut tree_dirty = false;
                let mut nest_opts_changed = false;

                egui::ScrollArea::vertical()
                    .id_salt("files_card_scroll")
                    .max_height(300.0)
                    .auto_shrink([false, true])
                    .show(ui, |ui| {
                        for (idx, doc) in self.loaded_docs.iter_mut().enumerate() {
                            let d_total = doc.total_paths();
                            let d_sel = doc.selected_paths();
                            let is_all = d_sel == d_total && d_total > 0;
                            let is_none = d_sel == 0;
                            let nest_opt = &mut self.doc_nest_opts[idx];

                            egui::Frame::NONE
                                .fill(palette.sub_surface_bg)
                                .stroke(Stroke::new(1.0_f32, palette.card_stroke))
                                .corner_radius(egui::CornerRadius::same(7))
                                .inner_margin(egui::Margin::symmetric(7, 6))
                                .show(ui, |ui| {
                                    ui.horizontal(|ui| {
                                        let arrow = if doc.expanded {
                                            icons::CARET_DOWN
                                        } else {
                                            icons::CARET_RIGHT
                                        };
                                        if icon_button(
                                            ui,
                                            palette,
                                            arrow,
                                            20.0,
                                            10.5,
                                            palette.text_muted,
                                        )
                                        .clicked()
                                        {
                                            doc.expanded = !doc.expanded;
                                        }

                                        let (icon_rect, _) = ui.allocate_exact_size(
                                            Vec2::splat(26.0),
                                            egui::Sense::hover(),
                                        );
                                        ui.painter().rect_filled(
                                            icon_rect,
                                            egui::CornerRadius::same(6),
                                            palette.accent_soft,
                                        );
                                        ui.painter().text(
                                            icon_rect.center(),
                                            egui::Align2::CENTER_CENTER,
                                            icons::FILE_SVG,
                                            egui::FontId::proportional(14.0),
                                            palette.accent,
                                        );

                                        ui.vertical(|ui| {
                                            ui.add(
                                                egui::Label::new(
                                                    egui::RichText::new(&doc.filename)
                                                        .strong()
                                                        .size(11.5)
                                                        .color(if is_none {
                                                            palette.text_muted
                                                        } else {
                                                            palette.text_primary
                                                        }),
                                                )
                                                .truncate(),
                                            )
                                            .on_hover_text(&doc.filename);
                                            ui.label(
                                                egui::RichText::new(format!(
                                                    "{} paths · {}/{} selected",
                                                    d_total, d_sel, d_total
                                                ))
                                                .size(10.0)
                                                .color(if is_none {
                                                    palette.text_muted
                                                } else {
                                                    palette.text_secondary
                                                }),
                                            );
                                        });

                                        ui.with_layout(
                                            egui::Layout::right_to_left(egui::Align::Center),
                                            |ui| {
                                                if icon_button(
                                                    ui,
                                                    palette,
                                                    icons::TRASH,
                                                    22.0,
                                                    12.0,
                                                    palette.text_secondary,
                                                )
                                                .on_hover_text("Remove this file")
                                                .clicked()
                                                {
                                                    remove_idx = Some(idx);
                                                }
                                                let mut checked = is_all;
                                                if eye_toggle(ui, palette, &mut checked)
                                                    .clicked()
                                                {
                                                    doc.set_selected_recursive(!is_all);
                                                    tree_dirty = true;
                                                }
                                            },
                                        );
                                    });

                                    if nesting_active {
                                        ui.add_space(5.0);
                                        ui.horizontal(|ui| {
                                            ui.label(
                                                egui::RichText::new("Qty")
                                                    .size(10.5)
                                                    .color(palette.text_secondary),
                                            );
                                            ui.scope(|ui| {
                                                ui.spacing_mut().item_spacing.x = 3.0;
                                                ui.spacing_mut().button_padding = Vec2::ZERO;
                                                let dec_btn = egui::Button::new(
                                                    egui::RichText::new("-")
                                                        .size(12.0)
                                                        .strong()
                                                        .color(palette.text_primary),
                                                )
                                                .corner_radius(egui::CornerRadius::same(5));
                                                if ui
                                                    .add_sized([22.0, 22.0], dec_btn)
                                                    .on_hover_text("Decrease copies")
                                                    .clicked()
                                                    && nest_opt.quantity > 1
                                                {
                                                    nest_opt.quantity -= 1;
                                                    nest_opts_changed = true;
                                                }
                                                if ui
                                                    .add_sized(
                                                        [36.0, 22.0],
                                                        egui::DragValue::new(&mut nest_opt.quantity)
                                                            .speed(0.2)
                                                            .range(1..=999),
                                                    )
                                                    .on_hover_text("Number of copies to nest across sheets")
                                                    .changed()
                                                {
                                                    nest_opts_changed = true;
                                                }
                                                let inc_btn = egui::Button::new(
                                                    egui::RichText::new("+")
                                                        .size(12.0)
                                                        .strong()
                                                        .color(palette.text_primary),
                                                )
                                                .corner_radius(egui::CornerRadius::same(5));
                                                if ui
                                                    .add_sized([22.0, 22.0], inc_btn)
                                                    .on_hover_text("Increase copies")
                                                    .clicked()
                                                    && nest_opt.quantity < 999
                                                {
                                                    nest_opt.quantity += 1;
                                                    nest_opts_changed = true;
                                                }
                                            });

                                            ui.with_layout(
                                                egui::Layout::right_to_left(egui::Align::Center),
                                                |ui| {
                                                    if dot_checkbox(
                                                        ui,
                                                        palette,
                                                        &mut nest_opt.split_shapes,
                                                        "Split",
                                                    )
                                                    .on_hover_text(
                                                        "Split independent shapes in this SVG into separate nestable parts",
                                                    )
                                                    .changed()
                                                    {
                                                        nest_opts_changed = true;
                                                    }
                                                },
                                            );
                                        });
                                    }

                                    if doc.expanded {
                                        ui.add_space(3.0);
                                        ui.separator();
                                        for sub_grp in &mut doc.root_group.groups {
                                            render_group_item(
                                                ui,
                                                sub_grp,
                                                0,
                                                &mut tree_dirty,
                                                palette,
                                            );
                                        }
                                        for path in &mut doc.root_group.paths {
                                            render_path_item(ui, path, 0, &mut tree_dirty, palette);
                                        }
                                    }
                                });
                            ui.add_space(5.0);
                        }
                    });

                if tree_dirty {
                    self.transform_dirty = true;
                }
                if (nest_opts_changed || tree_dirty) && self.nesting_active {
                    self.run_auto_nest();
                }
                if let Some(i) = remove_idx {
                    self.loaded_docs.remove(i);
                    if i < self.doc_nest_opts.len() {
                        self.doc_nest_opts.remove(i);
                    }
                    self.update_dimensions_from_docs();
                    if self.nesting_active {
                        self.run_auto_nest();
                    }
                    self.log("Removed file from project.".to_string());
                }
            }
        });

        ui.add_space(6.0);

        // --- Card 2: Sheet Size ---
        self.render_sheet_size_card(ui, palette);

        ui.add_space(6.0);
        // --- Card 3: Size & Placement ---
        panel_card(ui, palette, |ui| {
            let header = sidebar_section_header(
                ui,
                palette,
                "SIZE & PLACEMENT",
                None,
                self.show_size_section,
                |ui| {
                    let lock_label = if self.lock_aspect_ratio {
                        format!("{} Lock", icons::LOCK)
                    } else {
                        format!("{} Free", icons::LOCK_OPEN)
                    };
                    if ui
                        .selectable_label(self.lock_aspect_ratio, lock_label)
                        .on_hover_text("Lock width/height aspect ratio")
                        .clicked()
                    {
                        self.lock_aspect_ratio = !self.lock_aspect_ratio;
                        self.transform_dirty = true;
                    }
                },
            );
            if header.toggled {
                self.show_size_section = !self.show_size_section;
            }
            if !self.show_size_section {
                return;
            }

            ui.add_space(6.0);

            egui::Grid::new("size_position_grid")
                .num_columns(4)
                .spacing([8.0, 6.0])
                .show(ui, |ui| {
                    ui.label(
                        egui::RichText::new("Width")
                            .size(11.5)
                            .color(palette.text_secondary),
                    )
                    .on_hover_text("Artwork width in millimetres");
                    let w_resp = ui.add(
                        egui::DragValue::new(&mut self.custom_width_mm)
                            .speed(0.5)
                            .range(1.0..=2000.0)
                            .max_decimals(1)
                            .suffix(" mm"),
                    );
                    if w_resp.changed() {
                        self.transform_dirty = true;
                        if self.lock_aspect_ratio && self.orig_width_mm > 0.0 {
                            let ratio = self.custom_width_mm / self.orig_width_mm;
                            self.custom_height_mm =
                                (self.orig_height_mm * ratio * 10.0).round() / 10.0;
                            self.scale = ratio;
                        }
                    }

                    ui.label(
                        egui::RichText::new("Height")
                            .size(11.5)
                            .color(palette.text_secondary),
                    )
                    .on_hover_text("Artwork height in millimetres");
                    let h_resp = ui.add(
                        egui::DragValue::new(&mut self.custom_height_mm)
                            .speed(0.5)
                            .range(1.0..=2000.0)
                            .max_decimals(1)
                            .suffix(" mm"),
                    );
                    if h_resp.changed() {
                        self.transform_dirty = true;
                        if self.lock_aspect_ratio && self.orig_height_mm > 0.0 {
                            let ratio = self.custom_height_mm / self.orig_height_mm;
                            self.custom_width_mm =
                                (self.orig_width_mm * ratio * 10.0).round() / 10.0;
                            self.scale = ratio;
                        }
                    }
                    if (w_resp.changed() || h_resp.changed()) && self.nesting_active {
                        self.run_auto_nest();
                    }
                    ui.end_row();

                    ui.label(
                        egui::RichText::new("Offset X")
                            .size(11.5)
                            .color(palette.text_secondary),
                    )
                    .on_hover_text("Horizontal offset from plotter origin");
                    let px_resp = ui.add(
                        egui::DragValue::new(&mut self.pos_x_mm)
                            .speed(0.5)
                            .range(0.0..=2000.0)
                            .max_decimals(1)
                            .suffix(" mm"),
                    );

                    ui.label(
                        egui::RichText::new("Offset Y")
                            .size(11.5)
                            .color(palette.text_secondary),
                    )
                    .on_hover_text("Vertical offset from plotter origin");
                    let py_resp = ui.add(
                        egui::DragValue::new(&mut self.pos_y_mm)
                            .speed(0.5)
                            .range(0.0..=5000.0)
                            .max_decimals(1)
                            .suffix(" mm"),
                    );

                    if px_resp.changed() || py_resp.changed() {
                        self.transform_dirty = true;
                    }
                    ui.end_row();
                });

            if self.pos_x_mm != 0.0 || self.pos_y_mm != 0.0 {
                ui.add_space(6.0);
                ui.horizontal(|ui| {
                    ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                        if compact_button(ui, "Reset 0,0")
                            .on_hover_text("Reset position offsets to 0,0")
                            .clicked()
                        {
                            self.pos_x_mm = 0.0;
                            self.pos_y_mm = 0.0;
                            self.transform_dirty = true;
                        }
                    });
                });
            }
        });

        ui.add_space(6.0);

        // --- Card 4: Weeding & Orientation ---
        panel_card(ui, palette, |ui| {
            let header = sidebar_section_header(
                ui,
                palette,
                "WEEDING & ORIENTATION",
                None,
                self.show_weeding_section,
                |_| {},
            );
            if header.toggled {
                self.show_weeding_section = !self.show_weeding_section;
            }
            if !self.show_weeding_section {
                return;
            }

            ui.add_space(2.0);
            ui.horizontal(|ui| {
                let weeding_changed =
                    dot_checkbox(ui, palette, &mut self.add_weeding_box, "Weeding Border")
                        .changed();
                if weeding_changed {
                    self.transform_dirty = true;
                }
                if self.add_weeding_box {
                    ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                        ui.label(
                            egui::RichText::new(format!("{:.1} mm margin", self.weeding_margin))
                                .monospace()
                                .size(10.5)
                                .color(palette.weeding_box),
                        );
                    });
                }
            });

            if self.add_weeding_box {
                ui.add_space(4.0);
                if ui
                    .add(
                        egui::Slider::new(&mut self.weeding_margin, 1.0..=25.0)
                            .step_by(0.5)
                            .text("Margin (mm)"),
                    )
                    .changed()
                {
                    self.transform_dirty = true;
                }
            }

            ui.add_space(4.0);
            ui.separator();
            ui.add_space(4.0);

            // WYSIWYG Design Orientation (updates both Canvas preview and Machine cut)
            let mut orientation_changed = false;
            ui.horizontal(|ui| {
                ui.label(
                    egui::RichText::new("Rotate")
                        .size(11.5)
                        .strong()
                        .color(palette.text_secondary),
                );
                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                    let btn_w = 42.0;
                    for rot in DesignRotation::ALL.into_iter().rev() {
                        let active = self.design_rotation == rot;
                        let btn =
                            egui::Button::new(egui::RichText::new(rot.label()).size(11.0).color(
                                if active {
                                    palette.on_accent
                                } else {
                                    palette.text_primary
                                },
                            ))
                            .fill(if active {
                                palette.accent
                            } else {
                                palette.button_bg
                            })
                            .corner_radius(egui::CornerRadius::same(5));
                        if ui.add_sized([btn_w, 24.0], btn).clicked() {
                            self.design_rotation = rot;
                            self.transform_dirty = true;
                            orientation_changed = true;
                        }
                    }
                });
            });

            ui.add_space(4.0);
            ui.horizontal(|ui| {
                ui.label(
                    egui::RichText::new("Mirror")
                        .size(11.5)
                        .strong()
                        .color(palette.text_secondary),
                );
                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                    let v_btn = egui::Button::new(
                        egui::RichText::new("Vertical")
                            .size(11.0)
                            .color(if self.design_mirror_v { palette.on_accent } else { palette.text_primary }),
                    )
                    .fill(if self.design_mirror_v { palette.accent } else { palette.button_bg })
                    .corner_radius(egui::CornerRadius::same(5));
                    if ui
                        .add_sized([74.0, 24.0], v_btn)
                        .on_hover_text("Flip design vertically on both canvas and cut")
                        .clicked()
                    {
                        self.design_mirror_v = !self.design_mirror_v;
                        self.transform_dirty = true;
                        orientation_changed = true;
                    }

                    let h_btn = egui::Button::new(
                        egui::RichText::new("Horizontal")
                            .size(11.0)
                            .color(if self.design_mirror_h { palette.on_accent } else { palette.text_primary }),
                    )
                    .fill(if self.design_mirror_h { palette.accent } else { palette.button_bg })
                    .corner_radius(egui::CornerRadius::same(5));
                    if ui
                        .add_sized([82.0, 24.0], h_btn)
                        .on_hover_text("Mirror horizontally for HTV / heat-transfer vinyl (updates canvas & cut)")
                        .clicked()
                    {
                        self.design_mirror_h = !self.design_mirror_h;
                        self.transform_dirty = true;
                        orientation_changed = true;
                    }
                });
            });
            if orientation_changed && self.nesting_active {
                self.run_auto_nest();
            }
        });
    }

    /// Hardware output controls: run, dry-run, trace, test, and live progress.
    /// Lives in the right-hand Machine Pendant panel.
    fn render_hardware_output_card(&mut self, ui: &mut egui::Ui, palette: &ThemePalette) {
        panel_card(ui, palette, |ui| {
            ui.horizontal(|ui| {
                ui.label(
                    egui::RichText::new(format!("{} Job Output", icons::PLAY))
                        .strong()
                        .size(12.0)
                        .color(palette.text_primary),
                );
                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                    let cut_len = self
                        .machine_cache
                        .as_ref()
                        .map(Self::total_cut_length_mm)
                        .unwrap_or(0.0);
                    ui.label(
                        egui::RichText::new(format!("{:.0} mm path", cut_len))
                            .monospace()
                            .size(9.5)
                            .color(palette.text_muted),
                    );
                });
            });
            ui.add_space(5.0);

            if self.is_cutting {
                let sent = self.cut_progress_bytes;
                let total = self.cut_total_bytes.max(1);
                let progress = (sent as f32 / total as f32).clamp(0.0, 1.0);

                ui.add(
                    egui::ProgressBar::new(progress)
                        .desired_width(ui.available_width())
                        .text(format!("{:.0}% · {}/{} B", progress * 100.0, sent, total)),
                );
                ui.add_space(6.0);
                let cancel_btn = egui::Button::new(
                    egui::RichText::new(format!("{} Cancel Job", icons::STOP))
                        .color(Color32::WHITE)
                        .strong()
                        .size(11.5),
                )
                .fill(palette.danger)
                .corner_radius(egui::CornerRadius::same(6));
                if ui
                    .add_sized([ui.available_width(), 30.0], cancel_btn)
                    .on_hover_text("Stop streaming and lift the blade")
                    .clicked()
                {
                    self.cancel_cut();
                }
                return;
            }

            let cut_label = if self.nesting_active && self.nested_sheets.len() > 1 {
                format!(
                    "{} CUT SHEET {}/{}",
                    icons::PLAY,
                    self.active_sheet_idx + 1,
                    self.nested_sheets.len()
                )
            } else {
                format!("{} CUT NOW", icons::PLAY)
            };
            let cut_btn = egui::Button::new(
                egui::RichText::new(cut_label)
                    .color(Color32::WHITE)
                    .strong()
                    .size(12.5),
            )
            .fill(Color32::from_rgb(22, 163, 74))
            .corner_radius(egui::CornerRadius::same(7));
            if ui
                .add_sized([ui.available_width(), 34.0], cut_btn)
                .on_hover_text("Send the active sheet / selected paths to the cutter")
                .clicked()
            {
                self.execute_cut(false);
            }

            if self.nesting_active && self.nested_sheets.len() > 1 {
                ui.add_space(5.0);
                ui.horizontal(|ui| {
                    ui.label(
                        egui::RichText::new(format!(
                            "Sheet {} of {}",
                            self.active_sheet_idx + 1,
                            self.nested_sheets.len()
                        ))
                        .size(10.5)
                        .color(palette.text_secondary),
                    );
                    ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                        if compact_button(
                            ui,
                            format!("Next Sheet {}", icons::ARROW_RIGHT),
                        )
                        .on_hover_text("Advance to the next nested sheet")
                        .clicked()
                        {
                            self.active_sheet_idx =
                                (self.active_sheet_idx + 1) % self.nested_sheets.len();
                            self.transform_dirty = true;
                        }
                    });
                });
            }

            ui.add_space(6.0);
            ui.horizontal(|ui| {
                let w = ((ui.available_width() - 6.0) / 2.0).max(60.0);
                if ui
                    .add_sized(
                        [w, 27.0],
                        egui::Button::new(format!("{} Dry Run", icons::EYE)),
                    )
                    .on_hover_text("Simulate the cut without sending to hardware")
                    .clicked()
                {
                    self.execute_cut(true);
                }
                if ui
                    .add_sized(
                        [w, 27.0],
                        egui::Button::new(format!("{} Trace", icons::SQUARE)),
                    )
                    .on_hover_text("Trace the outer rectangle with the blade lifted")
                    .clicked()
                {
                    self.execute_test_box();
                }
            });

            ui.add_space(5.0);
            ui.label(
                egui::RichText::new(format!(
                    "Pacing {} mm/s · blade {:.2} mm · tol {:.3} mm",
                    self.machine_speed_mms, self.blade_offset, self.flatten_tolerance
                ))
                .monospace()
                .size(9.5)
                .color(palette.text_muted),
            );
        });
    }

    /// Hardware cut settings: blade caster, curve tolerances, and serial pacing.
    fn render_cut_parameters_card(&mut self, ui: &mut egui::Ui, palette: &ThemePalette) {
        panel_card(ui, palette, |ui| {
            let header = sidebar_section_header(
                ui,
                palette,
                "CUT PARAMETERS",
                None,
                self.show_cut_params_section,
                |_| {},
            );
            if header.toggled {
                self.show_cut_params_section = !self.show_cut_params_section;
            }
            if !self.show_cut_params_section {
                return;
            }
            ui.add_space(5.0);

            if ui
                .add(
                    egui::Slider::new(&mut self.blade_offset, 0.0..=1.0)
                        .step_by(0.05)
                        .text("Blade Offset (mm)"),
                )
                .changed()
            {
                self.transform_dirty = true;
            }

            if ui
                .add(
                    egui::Slider::new(&mut self.flatten_tolerance, 0.005..=0.20)
                        .step_by(0.005)
                        .text("Curve Tol (mm)"),
                )
                .on_hover_text("Lower = smoother curves with more points (0.025 mm = 1 plotter step). Re-load SVGs to apply.")
                .changed()
            {
                self.transform_dirty = true;
                self.log(format!(
                    "Curve tolerance set to {:.3} mm — re-load SVGs to apply.",
                    self.flatten_tolerance
                ));
            }

            if dot_checkbox(
                ui,
                palette,
                &mut self.auto_speed_by_cut_length,
                "Auto Pacing by Cut Length (25–50 mm/s)",
            )
            .on_hover_text("Sets app pacing to 25 mm/s when total cut length <= 1000 mm, and 50 mm/s when > 1000 mm.")
            .changed()
                && self.auto_speed_by_cut_length
            {
                let len_mm = self
                    .machine_cache
                    .as_ref()
                    .map(Self::total_cut_length_mm)
                    .unwrap_or(0.0);
                self.machine_speed_mms = Self::auto_app_pacing_for_length(len_mm);
            }

            if ui
                .add(
                    egui::Slider::new(
                        &mut self.machine_speed_mms,
                        Self::AUTO_PACING_MIN_MMS..=Self::AUTO_PACING_MAX_MMS,
                    )
                    .text("App Pacing (mm/s)"),
                )
                .on_hover_text("PC serial pacing speed strictly bounded to 25–50 mm/s. Dragging disables Auto mode.")
                .changed()
            {
                self.auto_speed_by_cut_length = false;
                self.machine_speed_mms = self.effective_app_pacing_mms();
            }

            ui.add_space(4.0);
            let cut_len_mm = self
                .machine_cache
                .as_ref()
                .map(Self::total_cut_length_mm)
                .unwrap_or(0.0);
            let speed_notice = if self.auto_speed_by_cut_length {
                format!(
                    "Auto pacing: {} mm/s for {:.1} mm cut length (min 25, max 50). Set Redsail panel to 100 mm/s before sending.",
                    self.machine_speed_mms, cut_len_mm
                )
            } else {
                format!(
                    "Manual app pacing: {} mm/s (limit 25–50). Set Redsail panel to 100 mm/s before CUT NOW / Send.",
                    self.machine_speed_mms
                )
            };
            ui.label(
                egui::RichText::new(speed_notice)
                    .size(10.0)
                    .color(palette.warning),
            );
        });
    }

    fn render_machine_panel(&mut self, ctx: &egui::Context, palette: &ThemePalette) {
        egui::SidePanel::right("machine_control_panel")
            .default_width(275.0)
            .min_width(255.0)
            .max_width(360.0)
            .frame(
                egui::Frame::NONE
                    .fill(palette.panel_bg)
                    .stroke(Stroke::new(1.0_f32, palette.divider))
                    .inner_margin(egui::Margin::symmetric(10, 8)),
            )
            .show(ctx, |ui| {
                ui.horizontal(|ui| {
                    if icon_button(
                        ui,
                        palette,
                        icons::ARROW_RIGHT,
                        24.0,
                        12.0,
                        palette.text_secondary,
                    )
                    .on_hover_text("Collapse Machine panel")
                    .clicked()
                    {
                        self.show_machine_panel = false;
                    }
                    ui.add_space(4.0);
                    ui.label(
                        egui::RichText::new("Machine Pendant")
                            .strong()
                            .size(13.5)
                            .color(palette.text_primary),
                    );
                    let (_, dot_color, status_text) = self.connection_state(palette);
                    ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                        ui.label(egui::RichText::new(status_text).size(10.5).strong().color(dot_color));
                    });
                });
                ui.add_space(6.0);

                egui::ScrollArea::vertical()
                    .auto_shrink([false, false])
                    .show(ui, |ui| {
                        // --- Hardware: Job Output ---
                        self.render_hardware_output_card(ui, palette);
                        ui.add_space(6.0);

                        // --- 1. Serial Device ---
                        panel_card(ui, palette, |ui| {
                            ui.horizontal(|ui| {
                                ui.label(
                                    egui::RichText::new(format!("{} Serial Device", icons::PLUG))
                                        .strong()
                                        .size(12.0)
                                        .color(palette.text_primary),
                                );
                                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                                    if icon_button(
                                        ui,
                                        palette,
                                        icons::ARROW_CLOCKWISE,
                                        22.0,
                                        12.0,
                                        palette.text_secondary,
                                    )
                                    .on_hover_text("Refresh serial devices")
                                    .clicked()
                                    {
                                        self.refresh_ports();
                                    }
                                    if !self.selected_port.is_empty()
                                        && compact_button(ui, "Test")
                                            .on_hover_text("Run Redsail Test Connection (IN;PA;PU;PU0,500;PU0,0;PG;)")
                                            .clicked()
                                    {
                                        self.test_connection();
                                    }
                                    if !self.selected_port.is_empty()
                                        && !self.device_connected
                                        && compact_button(ui, "Reconnect")
                                            .on_hover_text("Force-close and reopen the serial port")
                                            .clicked()
                                    {
                                        self.reconnect_device();
                                    }
                                });
                            });

                            ui.add_space(4.0);
                            let old_port = self.selected_port.clone();
                            let selected_label = if self.selected_port.is_empty() {
                                "Select Device…".to_string()
                            } else {
                                self.selected_port.clone()
                            };
                            egui::ComboBox::from_id_salt("right_panel_port_combo")
                                .selected_text(selected_label)
                                .width(ui.available_width() - 4.0)
                                .show_ui(ui, |ui| {
                                    if self.ports.is_empty() {
                                        ui.label(
                                            egui::RichText::new("No serial devices detected")
                                                .italics()
                                                .color(palette.text_muted),
                                        );
                                    } else {
                                        for p in &self.ports {
                                            let label = if p.is_likely_cutter {
                                                format!("{} (Cutter)", p.name)
                                            } else {
                                                p.name.clone()
                                            };
                                            let resp = ui.selectable_value(&mut self.selected_port, p.name.clone(), label);
                                            if !p.description.is_empty() {
                                                resp.on_hover_text(&p.description);
                                            }
                                        }
                                    }
                                });
                            if self.selected_port != old_port {
                                self.notify_port_config_changed();
                            }
                        });

                        ui.add_space(6.0);

                        // --- 2. Digital Readout (DRO) & Positioning ---
                        panel_card(ui, palette, |ui| {
                            ui.label(
                                egui::RichText::new(format!("{} Head Coordinates (DRO)", icons::CROSSHAIR))
                                    .strong()
                                    .size(12.0)
                                    .color(palette.text_primary),
                            );
                            ui.add_space(5.0);

                            // Recessed LCD Readout
                            egui::Frame::NONE
                                .fill(palette.sub_surface_bg)
                                .corner_radius(egui::CornerRadius::same(6))
                                .stroke(Stroke::new(1.0_f32, palette.card_stroke))
                                .inner_margin(egui::Margin::symmetric(10, 8))
                                .show(ui, |ui| {
                                    ui.horizontal(|ui| {
                                        ui.label(egui::RichText::new("X").monospace().strong().color(palette.axis_x));
                                        ui.label(
                                            egui::RichText::new(format!("{:>+6.1} mm", self.est_pos_x))
                                                .monospace()
                                                .strong()
                                                .size(14.0)
                                                .color(palette.text_primary),
                                        );
                                        ui.separator();
                                        ui.label(egui::RichText::new("Y").monospace().strong().color(palette.axis_y));
                                        ui.label(
                                            egui::RichText::new(format!("{:>+6.1} mm", self.est_pos_y))
                                                .monospace()
                                                .strong()
                                                .size(14.0)
                                                .color(palette.text_primary),
                                        );
                                    });
                                });

                            ui.add_space(6.0);

                            ui.horizontal(|ui| {
                                let w = ((ui.available_width() - 6.0) / 2.0).max(60.0);
                                if ui
                                    .add_sized([w, 26.0], egui::Button::new(format!("{} Set Origin", icons::CROSSHAIR)))
                                    .on_hover_text("Zero coordinates at current blade position without moving motors")
                                    .clicked()
                                {
                                    self.set_origin_here();
                                }
                                if ui
                                    .add_sized([w, 26.0], egui::Button::new(format!("{} Go Home", icons::HOUSE)))
                                    .on_hover_text("Rapid travel carriage and feed back to (0,0)")
                                    .clicked()
                                {
                                    self.go_home();
                                }
                            });
                        });

                        ui.add_space(6.0);

                        // --- 3. Precision Jog D-Pad ---
                        panel_card(ui, palette, |ui| {
                            ui.label(
                                egui::RichText::new("Precision Jog")
                                    .strong()
                                    .size(12.0)
                                    .color(palette.text_primary),
                            );
                            ui.add_space(4.0);

                            ui.horizontal(|ui| {
                                let pill_w = ((ui.available_width() - 16.0) / 5.0).max(34.0);
                                for &s in &[1.0, 5.0, 10.0, 50.0, 100.0] {
                                    let active = (self.jog_step_mm - s).abs() < 0.1;
                                    let btn = egui::Button::new(
                                        egui::RichText::new(format!("{}mm", s as i32))
                                            .size(10.5)
                                            .color(if active { palette.on_accent } else { palette.text_secondary }),
                                    )
                                    .fill(if active { palette.accent } else { palette.button_bg })
                                    .corner_radius(egui::CornerRadius::same(5));
                                    if ui.add_sized([pill_w, 22.0], btn).clicked() {
                                        self.jog_step_mm = s;
                                    }
                                }
                            });

                            ui.add_space(8.0);

                            // Centered 3x3 D-pad grid
                            let pad_btn_w = ((ui.available_width() - 12.0) / 3.0).clamp(56.0, 78.0);
                            let pad_h = 30.0;
                            let pad_total_w = pad_btn_w * 3.0 + 12.0;
                            let left_pad = ((ui.available_width() - pad_total_w) / 2.0).max(0.0);

                            ui.horizontal(|ui| {
                                ui.add_space(left_pad);
                                egui::Grid::new("jog_dpad_grid")
                                    .num_columns(3)
                                    .spacing([6.0, 6.0])
                                    .show(ui, |ui| {
                                        // Row 1: Feed+
                                        ui.allocate_exact_size(Vec2::new(pad_btn_w, pad_h), egui::Sense::hover());
                                        if ui
                                            .add_sized([pad_btn_w, pad_h], egui::Button::new(format!("{} Feed+", icons::ARROW_UP)))
                                            .on_hover_text("Feed vinyl forward")
                                            .clicked()
                                        {
                                            self.jog_feed(self.jog_step_mm);
                                        }
                                        ui.allocate_exact_size(Vec2::new(pad_btn_w, pad_h), egui::Sense::hover());
                                        ui.end_row();

                                        // Row 2: Left / Home / Right
                                        if ui
                                            .add_sized([pad_btn_w, pad_h], egui::Button::new(format!("{} Left", icons::ARROW_LEFT)))
                                            .on_hover_text("Move carriage left")
                                            .clicked()
                                        {
                                            self.jog_carriage(self.jog_step_mm);
                                        }
                                        if ui
                                            .add_sized([pad_btn_w, pad_h], egui::Button::new(format!("{} Home", icons::HOUSE)))
                                            .on_hover_text("Return to Origin (0,0)")
                                            .clicked()
                                        {
                                            self.go_home();
                                        }
                                        if ui
                                            .add_sized([pad_btn_w, pad_h], egui::Button::new(format!("Right {}", icons::ARROW_RIGHT)))
                                            .on_hover_text("Move carriage right")
                                            .clicked()
                                        {
                                            self.jog_carriage(-self.jog_step_mm);
                                        }
                                        ui.end_row();

                                        // Row 3: Retract-
                                        ui.allocate_exact_size(Vec2::new(pad_btn_w, pad_h), egui::Sense::hover());
                                        if ui
                                            .add_sized([pad_btn_w, pad_h], egui::Button::new(format!("{} Retr-", icons::ARROW_DOWN)))
                                            .on_hover_text("Retract vinyl backward")
                                            .clicked()
                                        {
                                            self.jog_feed(-self.jog_step_mm);
                                        }
                                        ui.allocate_exact_size(Vec2::new(pad_btn_w, pad_h), egui::Sense::hover());
                                        ui.end_row();
                                    });
                            });
                        });

                        ui.add_space(6.0);

                        // --- 4. Media Feed & Blade Tools ---
                        panel_card(ui, palette, |ui| {
                            ui.label(
                                egui::RichText::new("Media Feed & Tool")
                                    .strong()
                                    .size(12.0)
                                    .color(palette.text_primary),
                            );
                            ui.add_space(4.0);

                            ui.horizontal(|ui| {
                                let w = ((ui.available_width() - 6.0) / 2.0).max(40.0);
                                if ui
                                    .add_sized([w, 26.0], egui::Button::new("-100 mm Retract"))
                                    .on_hover_text("Pull vinyl 100 mm back")
                                    .clicked()
                                {
                                    self.jog_feed(-100.0);
                                }
                                if ui
                                    .add_sized([w, 26.0], egui::Button::new("+100 mm Feed"))
                                    .on_hover_text("Advance vinyl 100 mm forward")
                                    .clicked()
                                {
                                    self.jog_feed(100.0);
                                }
                            });
                        });

                        ui.add_space(6.0);
                        self.render_cut_parameters_card(ui, palette);
                        ui.add_space(4.0);
                    });
            });
    }
}

impl eframe::App for RedsailGuiApp {
    fn update(&mut self, ctx: &egui::Context, _frame: &mut eframe::Frame) {
        let _ = self.repaint_ctx.set(ctx.clone());

        // Load fonts once, and only update egui Visuals when theme changes.
        if !self.fonts_loaded {
            install_fonts(ctx);
            self.fonts_loaded = true;
        }
        if self.applied_theme != Some((self.ui_brightness, self.ui_accent)) {
            setup_custom_theme(ctx, self.ui_brightness, self.ui_accent);
            self.applied_theme = Some((self.ui_brightness, self.ui_accent));
        }

        let palette = ThemePalette::from(self.ui_brightness, self.ui_accent);

        self.handle_shortcuts(ctx);

        // Screen mode: Normal shows all chrome; FullScreenMenu keeps header/status bar; FullScreen/Presentation hide chrome.
        let show_bars = matches!(
            self.screen_mode,
            ScreenMode::Normal | ScreenMode::FullScreenMenu
        );
        let show_side_panels = self.screen_mode == ScreenMode::Normal;

        // Handle drag-and-drop of multiple SVG files onto the window
        ctx.input(|i| {
            for dropped in &i.raw.dropped_files {
                if let Some(path) = &dropped.path {
                    self.add_svg_from_path(path);
                }
            }
        });

        // Poll file picker responses from background zenity thread
        while let Ok(paths) = self.file_picker_rx.try_recv() {
            for p in paths {
                self.add_svg_from_path(&p);
            }
        }

        // Poll background serial worker responses
        let mut needs_repaint = false;
        while let Ok(resp) = self.resp_rx.try_recv() {
            if self.handle_serial_response(resp) {
                needs_repaint = true;
            }
        }
        if needs_repaint {
            ctx.request_repaint();
        }

        self.render_developer_tools_modal(ctx, &palette);
        self.render_confirm_modal(ctx, &palette);

        // Ensure transform cache is computed before UI reads dimensions
        self.ensure_transform_computed();

        if show_bars {
            self.render_header(ctx, &palette);
            self.render_status_bar(ctx, &palette);
        }

        if show_side_panels && self.show_design_panel {
            self.render_design_panel(ctx, &palette);
        }

        if show_side_panels && self.show_machine_panel {
            self.render_machine_panel(ctx, &palette);
        }

        self.render_canvas_panel(ctx, &palette);
    }
}

impl RedsailGuiApp {
    fn handle_serial_response(&mut self, resp: SerialResponse) -> bool {
        match resp {
            SerialResponse::Log(text) => {
                self.log(text);
                false
            }
            SerialResponse::CutProgress { sent, total } => {
                self.cut_progress_bytes = sent;
                self.cut_total_bytes = total;
                true
            }
            SerialResponse::CutCompleted {
                success,
                mark_sheet_done,
            } => {
                self.is_cutting = false;
                if success {
                    if mark_sheet_done
                        && self.nesting_active
                        && let Some(sheet) = self.nested_sheets.get_mut(self.active_sheet_idx)
                    {
                        sheet.cut_done = true;
                        self.log(format!(
                            "[Success] Sheet {} of {} completed!",
                            self.active_sheet_idx + 1,
                            self.nested_sheets.len()
                        ));
                    } else {
                        self.log("[Success] Job completed successfully!".to_string());
                    }
                    self.cutter_x_steps = 0;
                    self.cutter_y_steps = 0;
                    self.est_pos_x = 0.0;
                    self.est_pos_y = 0.0;
                } else {
                    self.log("Cut job stopped. Blade lifted.".to_string());
                }
                true
            }
            SerialResponse::CommandCompleted => true,
            SerialResponse::PortError(err) => {
                self.is_cutting = false;
                self.device_connected = false;
                self.log(format!("[Error] {}", err));
                true
            }
            SerialResponse::PortConnected => {
                self.device_connected = true;
                self.log("[Machine] Connected to cutter.".to_string());
                true
            }
            SerialResponse::PortDisconnected => {
                self.device_connected = false;
                self.is_cutting = false;
                self.log("[Machine] Disconnected from cutter.".to_string());
                true
            }
        }
    }

    fn render_canvas_panel(&mut self, ctx: &egui::Context, palette: &ThemePalette) {
        let presentation = self.screen_mode == ScreenMode::Presentation;
        egui::CentralPanel::default()
            .frame(egui::Frame::NONE.fill(palette.canvas_bg))
            .show(ctx, |ui| {
                if !presentation {
                    self.render_canvas_toolbar(ui, palette);
                }

                let (response, painter) =
                    ui.allocate_painter(ui.available_size(), egui::Sense::click_and_drag());
                let canvas_rect = response.rect;

                // Pan with primary drag (unless measuring), middle/right drag, or double-click to fit view
                if !self.measure_mode && response.double_clicked() {
                    self.pending_fit_view = true;
                }
                if (!self.measure_mode && response.dragged_by(egui::PointerButton::Primary))
                    || response.dragged_by(egui::PointerButton::Secondary)
                    || response.dragged_by(egui::PointerButton::Middle)
                {
                    self.canvas_pan += response.drag_delta();
                }

                // Zoom with scroll wheel
                let scroll = ctx.input(|i| i.raw_scroll_delta.y);
                if canvas_rect.contains(ctx.input(|i| i.pointer.hover_pos().unwrap_or_default()))
                    && scroll.abs() > 0.1
                {
                    let zoom_factor = if scroll > 0.0 { 1.08 } else { 0.92 };
                    self.canvas_zoom = (self.canvas_zoom * zoom_factor).clamp(0.2, 8.0);
                }

                painter.rect_filled(canvas_rect, 0.0, palette.canvas_bg);

                let base_origin = match self.canvas_origin_corner {
                    CanvasOriginCorner::BottomLeft => {
                        canvas_rect.left_bottom() + Vec2::new(52.0, -52.0)
                    }
                    CanvasOriginCorner::BottomRight => {
                        canvas_rect.right_bottom() - Vec2::new(52.0, 52.0)
                    }
                    CanvasOriginCorner::TopLeft => canvas_rect.left_top() + Vec2::new(52.0, 52.0),
                };
                let origin = base_origin + self.canvas_pan;

                self.ensure_transform_computed();
                let output = if self.preview_machine_axes {
                    self.machine_cache.as_ref().unwrap().clone()
                } else {
                    self.canvas_cache.as_ref().unwrap().clone()
                };
                let has_paths =
                    !output.active_paths.is_empty() || !output.inactive_paths.is_empty();

                let multi_sheet = self.nesting_active && !self.nested_sheets.is_empty();
                const SHEET_GAP_MM: f64 = 24.0;

                let (out_min_x, out_min_y, out_max_x, out_max_y) = if multi_sheet && !self.preview_machine_axes {
                    let mut total_w = 0.0;
                    let mut max_h = 0.0_f64;
                    for (i, s) in self.nested_sheets.iter().enumerate() {
                        if i > 0 {
                            total_w += SHEET_GAP_MM;
                        }
                        total_w += s.width_mm;
                        max_h = max_h.max(s.height_mm);
                    }
                    (0.0, 0.0, total_w.max(10.0), max_h.max(10.0))
                } else {
                    let mut min_x = f64::MAX;
                    let mut min_y = f64::MAX;
                    let mut max_x = f64::MIN;
                    let mut max_y = f64::MIN;
                    for path in &output.active_paths {
                        for pt in path {
                            if pt.x < min_x {
                                min_x = pt.x;
                            }
                            if pt.x > max_x {
                                max_x = pt.x;
                            }
                            if pt.y < min_y {
                                min_y = pt.y;
                            }
                            if pt.y > max_y {
                                max_y = pt.y;
                            }
                        }
                    }
                    if let Some(wbox) = &output.weeding_box {
                        for pt in wbox {
                            if pt.x < min_x {
                                min_x = pt.x;
                            }
                            if pt.x > max_x {
                                max_x = pt.x;
                            }
                            if pt.y < min_y {
                                min_y = pt.y;
                            }
                            if pt.y > max_y {
                                max_y = pt.y;
                            }
                        }
                    }
                    if min_x <= max_x && min_y <= max_y {
                        (min_x, min_y, max_x, max_y)
                    } else {
                        (0.0, 0.0, 0.0, 0.0)
                    }
                };

                let max_w = ((out_max_x - out_min_x).max(0.0)
                    + if multi_sheet { 20.0 } else { self.weeding_margin * 2.0 })
                .max(10.0);
                let max_h = ((out_max_y - out_min_y).max(0.0)
                    + if multi_sheet { 20.0 } else { self.weeding_margin * 2.0 })
                .max(10.0);
                let avail_w = (canvas_rect.width() - 120.0).max(50.0);
                let avail_h = (canvas_rect.height() - 120.0).max(50.0);
                let auto_fit_zoom = ((avail_w as f64 / max_w).min(avail_h as f64 / max_h) as f32)
                    .clamp(0.2, 10.0);

                if self.pending_fit_view && (has_paths || multi_sheet) {
                    self.canvas_zoom = 0.92;
                    self.canvas_pan = Vec2::ZERO;
                    self.pending_fit_view = false;
                }

                let effective_zoom = auto_fit_zoom * self.canvas_zoom;
                let origin_corner = self.canvas_origin_corner;

                let out_min_xf = out_min_x as f32;
                let out_max_xf = out_max_x as f32;
                let out_min_yf = out_min_y as f32;
                let out_max_yf = out_max_y as f32;
                let preview_machine = self.preview_machine_axes;
                let machine_swap_xy = self.machine_swap_xy;

                let to_screen = |pt: kurbo::Point| -> Pos2 {
                    let px = pt.x as f32;
                    let py = pt.y as f32;
                    let (ux, uy) = if preview_machine {
                        // Raw machine coordinates (hpgl_x, hpgl_y); map to screen (Carriage_H, Feed_V)
                        if machine_swap_xy { (py, px) } else { (px, py) }
                    } else {
                        // Design view (SVG X=Left->Right, Y=Top->Bottom); keep SVG upright on screen
                        let vx = match origin_corner {
                            CanvasOriginCorner::BottomRight => out_min_xf + out_max_xf - px,
                            CanvasOriginCorner::BottomLeft | CanvasOriginCorner::TopLeft => px,
                        };
                        let vy = match origin_corner {
                            CanvasOriginCorner::BottomRight | CanvasOriginCorner::BottomLeft => {
                                out_min_yf + out_max_yf - py
                            }
                            CanvasOriginCorner::TopLeft => py,
                        };
                        (vx, vy)
                    };
                    match origin_corner {
                        CanvasOriginCorner::BottomRight => Pos2::new(
                            origin.x - (ux * effective_zoom),
                            origin.y - (uy * effective_zoom),
                        ),
                        CanvasOriginCorner::BottomLeft => Pos2::new(
                            origin.x + (ux * effective_zoom),
                            origin.y - (uy * effective_zoom),
                        ),
                        CanvasOriginCorner::TopLeft => Pos2::new(
                            origin.x + (ux * effective_zoom),
                            origin.y + (uy * effective_zoom),
                        ),
                    }
                };

                if self.show_grid && !presentation {
                    self.render_canvas_grid(&painter, canvas_rect, origin, effective_zoom, palette);
                }

                self.render_canvas_origin_guides(&painter, origin, effective_zoom, palette);

                let inactive_stroke = Stroke::new(1.0_f32, palette.path_inactive);
                let active_stroke = Stroke::new(1.9_f32, palette.path_active);
                let box_stroke = Stroke::new(1.8_f32, palette.weeding_box);

                let mut snap_polylines: Vec<Vec<Pos2>> = Vec::new();

                if multi_sheet && !preview_machine {
                    let mut sheet_rects: Vec<(usize, egui::Rect)> = Vec::new();
                    let mut x_cursor = 0.0_f64;

                    for (s_idx, sheet) in self.nested_sheets.iter().enumerate() {
                        let is_active = s_idx == self.active_sheet_idx;
                        let s_p0 = to_screen(kurbo::Point::new(x_cursor, 0.0));
                        let s_p1 = to_screen(kurbo::Point::new(
                            x_cursor + sheet.width_mm,
                            sheet.height_mm,
                        ));
                        let sheet_rect = egui::Rect::from_two_pos(s_p0, s_p1);
                        sheet_rects.push((s_idx, sheet_rect));

                        painter.rect_filled(sheet_rect, 0.0, palette.sub_surface_bg);

                        // Inner printable margin guide
                        let m = self.nest_margin_mm.min(sheet.width_mm * 0.45).min(sheet.height_mm * 0.45);
                        let m_p0 = to_screen(kurbo::Point::new(x_cursor + m, m));
                        let m_p1 = to_screen(kurbo::Point::new(
                            x_cursor + sheet.width_mm - m,
                            sheet.height_mm - m,
                        ));
                        let margin_rect = egui::Rect::from_two_pos(m_p0, m_p1);
                        painter.rect_stroke(
                            margin_rect,
                            0.0,
                            Stroke::new(0.8_f32, palette.divider),
                            egui::StrokeKind::Inside,
                        );

                        // Outer sheet frame (highlighted on active sheet)
                        painter.rect_stroke(
                            sheet_rect,
                            0.0,
                            if is_active {
                                Stroke::new(2.0_f32, palette.accent)
                            } else {
                                Stroke::new(1.0_f32, palette.card_stroke)
                            },
                            egui::StrokeKind::Outside,
                        );

                        // Sheet header pill above sheet
                        let badge_text = if sheet.cut_done {
                            format!(
                                "Sheet {} · {:.0}% · {} parts · CUT",
                                s_idx + 1,
                                sheet.utilization_pct,
                                sheet.placed_parts.len()
                            )
                        } else {
                            format!(
                                "Sheet {} · {:.0}% · {} parts",
                                s_idx + 1,
                                sheet.utilization_pct,
                                sheet.placed_parts.len()
                            )
                        };
                        painter.text(
                            Pos2::new(sheet_rect.min.x + 4.0, sheet_rect.min.y - 6.0),
                            egui::Align2::LEFT_BOTTOM,
                            badge_text,
                            egui::FontId::monospace(10.0),
                            if is_active {
                                palette.accent
                            } else if sheet.cut_done {
                                palette.success
                            } else {
                                palette.text_secondary
                            },
                        );

                        // Sheet corners for snapping
                        snap_polylines.push(vec![
                            sheet_rect.left_top(),
                            sheet_rect.right_top(),
                            sheet_rect.right_bottom(),
                            sheet_rect.left_bottom(),
                            sheet_rect.left_top(),
                        ]);

                        let part_stroke = if is_active {
                            active_stroke
                        } else {
                            inactive_stroke
                        };
                        for part in &sheet.placed_parts {
                            for path in &part.paths {
                                let screen_pts: Vec<Pos2> = path
                                    .iter()
                                    .map(|pt| {
                                        to_screen(kurbo::Point::new(x_cursor + pt.x, pt.y))
                                    })
                                    .collect();
                                for pair in screen_pts.windows(2) {
                                    if canvas_rect.contains(pair[0]) || canvas_rect.contains(pair[1])
                                    {
                                        painter.line_segment([pair[0], pair[1]], part_stroke);
                                    }
                                }
                                if self.measure_mode {
                                    snap_polylines.push(screen_pts);
                                }
                            }
                        }

                        if is_active && let Some(wbox) = &output.weeding_box {
                            for pair in wbox.windows(2) {
                                let p0 = to_screen(kurbo::Point::new(
                                    x_cursor + pair[0].x,
                                    pair[0].y,
                                ));
                                let p1 = to_screen(kurbo::Point::new(
                                    x_cursor + pair[1].x,
                                    pair[1].y,
                                ));
                                painter.line_segment([p0, p1], box_stroke);
                            }
                        }

                        x_cursor += sheet.width_mm + SHEET_GAP_MM;
                    }

                    if !self.measure_mode
                        && response.clicked()
                        && let Some(click_pos) = response.interact_pointer_pos()
                    {
                        for (s_idx, rect) in sheet_rects {
                            if rect.contains(click_pos) && self.active_sheet_idx != s_idx {
                                self.active_sheet_idx = s_idx;
                                self.transform_dirty = true;
                                break;
                            }
                        }
                    }
                } else if has_paths {
                    for path in &output.inactive_paths {
                        let screen_pts: Vec<Pos2> = path.iter().map(|&pt| to_screen(pt)).collect();
                        for pair in screen_pts.windows(2) {
                            if canvas_rect.contains(pair[0]) || canvas_rect.contains(pair[1]) {
                                painter.line_segment([pair[0], pair[1]], inactive_stroke);
                            }
                        }
                        if self.measure_mode {
                            snap_polylines.push(screen_pts);
                        }
                    }

                    for path in &output.active_paths {
                        let screen_pts: Vec<Pos2> = path.iter().map(|&pt| to_screen(pt)).collect();
                        for pair in screen_pts.windows(2) {
                            if canvas_rect.contains(pair[0]) || canvas_rect.contains(pair[1]) {
                                painter.line_segment([pair[0], pair[1]], active_stroke);
                            }
                        }
                        if self.measure_mode {
                            snap_polylines.push(screen_pts);
                        }
                    }

                    if let Some(wbox) = &output.weeding_box {
                        let screen_pts: Vec<Pos2> = wbox.iter().map(|&pt| to_screen(pt)).collect();
                        for pair in screen_pts.windows(2) {
                            painter.line_segment([pair[0], pair[1]], box_stroke);
                        }
                        if self.measure_mode {
                            snap_polylines.push(screen_pts);
                        }
                        let p_wbox_label = to_screen(wbox[0]);
                        let (wbox_offset, wbox_align) = match origin_corner {
                            CanvasOriginCorner::BottomLeft | CanvasOriginCorner::BottomRight => {
                                (Vec2::new(4.0, -4.0), egui::Align2::LEFT_BOTTOM)
                            }
                            CanvasOriginCorner::TopLeft => {
                                (Vec2::new(4.0, 4.0), egui::Align2::LEFT_TOP)
                            }
                        };
                        painter.text(
                            p_wbox_label + wbox_offset,
                            wbox_align,
                            "Weeding Border",
                            egui::FontId::monospace(10.0),
                            palette.weeding_box,
                        );
                    }
                } else {
                    painter.text(
                        canvas_rect.center() + Vec2::new(0.0, -26.0),
                        egui::Align2::CENTER_CENTER,
                        icons::FILE_SVG,
                        egui::FontId::proportional(34.0),
                        palette.text_muted,
                    );
                    painter.text(
                        canvas_rect.center() + Vec2::new(0.0, 6.0),
                        egui::Align2::CENTER_CENTER,
                        "No SVG files loaded",
                        egui::FontId::proportional(17.0),
                        palette.text_secondary,
                    );
                    painter.text(
                        canvas_rect.center() + Vec2::new(0.0, 28.0),
                        egui::Align2::CENTER_CENTER,
                        "Drop SVG files here or press Ctrl+O to open",
                        egui::FontId::proportional(12.5),
                        palette.text_muted,
                    );
                }

                if self.measure_mode && !presentation {
                    let primary_down = ctx.input(|i| i.pointer.primary_down());
                    let hover_pos = ctx.input(|i| i.pointer.hover_pos());
                    if response.hovered() {
                        ctx.set_cursor_icon(egui::CursorIcon::Crosshair);
                    }
                    let snapped_screen = hover_pos
                        .filter(|p| canvas_rect.contains(*p))
                        .and_then(|pos| snap_to_screen_polylines(pos, origin, &snap_polylines));
                    let active_pos = snapped_screen.or(hover_pos);

                    if let Some(pos) = active_pos {
                        if (response.is_pointer_button_down_on() || self.is_measuring)
                            && primary_down
                        {
                            let pt_mm =
                                screen_to_canvas_mm(origin, effective_zoom, origin_corner, pos);
                            if !self.is_measuring {
                                self.measure_start_mm = Some(pt_mm);
                                self.is_measuring = true;
                            }
                            self.measure_end_mm = Some(pt_mm);
                        } else if !primary_down {
                            self.is_measuring = false;
                        }
                    } else if !primary_down {
                        self.is_measuring = false;
                    }

                    self.render_canvas_measurement(
                        &painter,
                        canvas_rect,
                        origin,
                        effective_zoom,
                        snapped_screen,
                        palette,
                    );
                }

                if !presentation {
                    let weeding_dims = output
                        .weeding_box
                        .as_ref()
                        .map(|wb| Self::bounds_size(std::slice::from_ref(wb)));
                    self.render_canvas_huds(
                        &painter,
                        canvas_rect,
                        weeding_dims,
                        palette,
                    );
                }

                // Drag-and-drop hover highlight
                let is_hovering_files = ctx.input(|i| !i.raw.hovered_files.is_empty());
                if is_hovering_files {
                    let drop_rect = canvas_rect.shrink(12.0);
                    painter.rect_filled(
                        drop_rect,
                        egui::CornerRadius::same(10),
                        Color32::from_rgba_unmultiplied(
                            palette.accent.r(),
                            palette.accent.g(),
                            palette.accent.b(),
                            36,
                        ),
                    );
                    painter.rect_stroke(
                        drop_rect,
                        egui::CornerRadius::same(10),
                        Stroke::new(2.0_f32, palette.accent),
                        egui::StrokeKind::Inside,
                    );
                    painter.text(
                        drop_rect.center(),
                        egui::Align2::CENTER_CENTER,
                        format!("{} Drop SVG file(s) to load", icons::FOLDER_OPEN),
                        egui::FontId::proportional(16.0),
                        palette.text_primary,
                    );
                }

                // Floating exit pill when full-screen or presentation mode hides chrome
                if matches!(
                    self.screen_mode,
                    ScreenMode::FullScreen | ScreenMode::Presentation
                ) {
                    egui::Area::new(egui::Id::new("exit_fullscreen_pill"))
                        .anchor(egui::Align2::RIGHT_TOP, Vec2::new(-16.0, 14.0))
                        .order(egui::Order::Foreground)
                        .show(ctx, |ui| {
                            let exit_btn = egui::Button::new(
                                egui::RichText::new(format!(
                                    "{} Exit {} (Esc)",
                                    icons::ARROWS_IN,
                                    self.screen_mode.label()
                                ))
                                .size(11.5)
                                .strong()
                                .color(palette.text_primary),
                            )
                            .fill(palette.hud_bg)
                            .stroke(Stroke::new(1.0_f32, palette.hud_border))
                            .corner_radius(egui::CornerRadius::same(8));
                            if ui.add(exit_btn).clicked() {
                                self.screen_mode = ScreenMode::Normal;
                            }
                        });
                }
            });
    }

    fn render_canvas_toolbar(&mut self, ui: &mut egui::Ui, palette: &ThemePalette) {
        egui::Frame::NONE
            .fill(palette.toolbar_bg)
            .stroke(Stroke::new(1.0_f32, palette.divider))
            .inner_margin(egui::Margin::symmetric(12, 5))
            .show(ui, |ui| {
                ui.horizontal(|ui| {
                    let show_side_panels = self.screen_mode == ScreenMode::Normal;
                    if show_side_panels && !self.show_design_panel {
                        if panel_arrow_button(
                            ui,
                            palette,
                            &format!("{} Design", icons::ARROW_RIGHT),
                            "Show Design panel",
                            Vec2::new(0.0, 22.0),
                        ) {
                            self.show_design_panel = true;
                        }
                        ui.separator();
                    }

                    if icon_toggle_button(
                        ui,
                        palette,
                        &mut self.measure_mode,
                        icons::RULER,
                        22.0,
                        12.5,
                    )
                    .on_hover_text("Measure tool: drag on canvas to measure distance (mm)")
                    .clicked()
                        && !self.measure_mode
                    {
                        self.measure_start_mm = None;
                        self.measure_end_mm = None;
                        self.is_measuring = false;
                    }
                    icon_toggle_button(
                        ui,
                        palette,
                        &mut self.show_grid,
                        icons::GRID_FOUR,
                        22.0,
                        12.5,
                    )
                    .on_hover_text("Toggle 10mm / 50mm CAD grid");

                    // Right-aligned zoom controls + collapsed Machine expand arrow (always fits cleanly)
                    ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                        if show_side_panels && !self.show_machine_panel {
                            if panel_arrow_button(
                                ui,
                                palette,
                                &format!("Machine {}", icons::ARROW_LEFT),
                                "Show Machine panel",
                                Vec2::new(0.0, 22.0),
                            ) {
                                self.show_machine_panel = true;
                            }
                            ui.separator();
                        }
                        if compact_button(ui, "1:1")
                            .on_hover_text("Reset zoom to 100% and center")
                            .clicked()
                        {
                            self.canvas_zoom = 1.0;
                            self.canvas_pan = Vec2::ZERO;
                        }
                        if icon_button(
                            ui,
                            palette,
                            icons::MAGNIFYING_GLASS_PLUS,
                            22.0,
                            12.0,
                            palette.text_primary,
                        )
                        .on_hover_text("Zoom In")
                        .clicked()
                        {
                            self.canvas_zoom = (self.canvas_zoom * 1.15).min(8.0);
                        }
                        ui.label(
                            egui::RichText::new(format!("{:.0}%", self.canvas_zoom * 100.0))
                                .size(11.0)
                                .monospace()
                                .color(palette.text_secondary),
                        );
                        if icon_button(
                            ui,
                            palette,
                            icons::MAGNIFYING_GLASS_MINUS,
                            22.0,
                            12.0,
                            palette.text_primary,
                        )
                        .on_hover_text("Zoom Out")
                        .clicked()
                        {
                            self.canvas_zoom = (self.canvas_zoom * 0.85).max(0.2);
                        }
                    });
                });
            });
    }

    fn render_canvas_grid(
        &self,
        painter: &egui::Painter,
        canvas_rect: egui::Rect,
        origin: Pos2,
        effective_zoom: f32,
        palette: &ThemePalette,
    ) {
        if effective_zoom <= 0.001 || !effective_zoom.is_finite() {
            return;
        }

        let (major_mm, minor_mm): (f64, f64) = if effective_zoom >= 12.0 {
            (10.0, 1.0)
        } else if effective_zoom >= 5.0 {
            (10.0, 2.0)
        } else if effective_zoom >= 2.2 {
            (25.0, 5.0)
        } else if effective_zoom >= 1.0 {
            (50.0, 10.0)
        } else if effective_zoom >= 0.45 {
            (100.0, 20.0)
        } else if effective_zoom >= 0.18 {
            (250.0, 50.0)
        } else if effective_zoom >= 0.08 {
            (500.0, 100.0)
        } else {
            (1000.0, 200.0)
        };

        let minor_stroke = Stroke::new(0.5_f32, palette.grid_minor);
        let major_stroke = Stroke::new(0.9_f32, palette.grid_major);
        let major_i = major_mm.round() as i64;

        // Infinite vertical grid lines spanning the entire visible canvas
        let (x_raw_a, x_raw_b) = match self.canvas_origin_corner {
            CanvasOriginCorner::BottomLeft | CanvasOriginCorner::TopLeft => (
                ((canvas_rect.min.x - origin.x) / effective_zoom) as f64,
                ((canvas_rect.max.x - origin.x) / effective_zoom) as f64,
            ),
            CanvasOriginCorner::BottomRight => (
                ((origin.x - canvas_rect.max.x) / effective_zoom) as f64,
                ((origin.x - canvas_rect.min.x) / effective_zoom) as f64,
            ),
        };
        if x_raw_a.is_finite() && x_raw_b.is_finite() {
            let (x_min_mm, x_max_mm) = if x_raw_a < x_raw_b {
                (x_raw_a, x_raw_b)
            } else {
                (x_raw_b, x_raw_a)
            };
            let start_ix = (x_min_mm / minor_mm).floor() as i64;
            let end_ix = ((x_max_mm / minor_mm).ceil() as i64).min(start_ix.saturating_add(400));
            for ix in start_ix..=end_ix {
                let gx = (ix as f64) * minor_mm;
                let screen_x = match self.canvas_origin_corner {
                    CanvasOriginCorner::BottomLeft | CanvasOriginCorner::TopLeft => {
                        origin.x + (gx as f32 * effective_zoom)
                    }
                    CanvasOriginCorner::BottomRight => origin.x - (gx as f32 * effective_zoom),
                };
                if screen_x >= canvas_rect.min.x && screen_x <= canvas_rect.max.x {
                    let is_major = (gx.round() as i64).rem_euclid(major_i) == 0;
                    painter.line_segment(
                        [
                            Pos2::new(screen_x, canvas_rect.min.y),
                            Pos2::new(screen_x, canvas_rect.max.y),
                        ],
                        if is_major { major_stroke } else { minor_stroke },
                    );
                }
            }
        }

        // Infinite horizontal grid lines spanning the entire visible canvas
        let (y_raw_a, y_raw_b) = match self.canvas_origin_corner {
            CanvasOriginCorner::BottomLeft | CanvasOriginCorner::BottomRight => (
                ((origin.y - canvas_rect.max.y) / effective_zoom) as f64,
                ((origin.y - canvas_rect.min.y) / effective_zoom) as f64,
            ),
            CanvasOriginCorner::TopLeft => (
                ((canvas_rect.min.y - origin.y) / effective_zoom) as f64,
                ((canvas_rect.max.y - origin.y) / effective_zoom) as f64,
            ),
        };
        if y_raw_a.is_finite() && y_raw_b.is_finite() {
            let (y_min_mm, y_max_mm) = if y_raw_a < y_raw_b {
                (y_raw_a, y_raw_b)
            } else {
                (y_raw_b, y_raw_a)
            };
            let start_iy = (y_min_mm / minor_mm).floor() as i64;
            let end_iy = ((y_max_mm / minor_mm).ceil() as i64).min(start_iy.saturating_add(400));
            for iy in start_iy..=end_iy {
                let gy = (iy as f64) * minor_mm;
                let screen_y = match self.canvas_origin_corner {
                    CanvasOriginCorner::BottomLeft | CanvasOriginCorner::BottomRight => {
                        origin.y - (gy as f32 * effective_zoom)
                    }
                    CanvasOriginCorner::TopLeft => origin.y + (gy as f32 * effective_zoom),
                };
                if screen_y >= canvas_rect.min.y && screen_y <= canvas_rect.max.y {
                    let is_major = (gy.round() as i64).rem_euclid(major_i) == 0;
                    painter.line_segment(
                        [
                            Pos2::new(canvas_rect.min.x, screen_y),
                            Pos2::new(canvas_rect.max.x, screen_y),
                        ],
                        if is_major { major_stroke } else { minor_stroke },
                    );
                }
            }
        }
    }

    fn render_canvas_origin_guides(
        &self,
        painter: &egui::Painter,
        origin: Pos2,
        effective_zoom: f32,
        palette: &ThemePalette,
    ) {
        painter.circle_filled(origin, 4.5, palette.origin_color);
        painter.circle_stroke(origin, 7.5, Stroke::new(1.0_f32, palette.origin_color));

        let axis_len = 56.0 * effective_zoom.clamp(0.65, 1.2);
        let (label_offset, label_align, x_vec, x_align, y_vec, y_align) =
            match self.canvas_origin_corner {
                CanvasOriginCorner::BottomLeft => (
                    Vec2::new(10.0, 10.0),
                    egui::Align2::LEFT_TOP,
                    Vec2::new(axis_len, 0.0),
                    egui::Align2::LEFT_CENTER,
                    Vec2::new(0.0, -axis_len),
                    egui::Align2::CENTER_BOTTOM,
                ),
                CanvasOriginCorner::BottomRight => (
                    Vec2::new(-10.0, 10.0),
                    egui::Align2::RIGHT_TOP,
                    Vec2::new(-axis_len, 0.0),
                    egui::Align2::RIGHT_CENTER,
                    Vec2::new(0.0, -axis_len),
                    egui::Align2::CENTER_BOTTOM,
                ),
                CanvasOriginCorner::TopLeft => (
                    Vec2::new(10.0, -10.0),
                    egui::Align2::LEFT_BOTTOM,
                    Vec2::new(axis_len, 0.0),
                    egui::Align2::LEFT_CENTER,
                    Vec2::new(0.0, axis_len),
                    egui::Align2::CENTER_TOP,
                ),
            };

        painter.text(
            origin + label_offset,
            label_align,
            "Origin (0,0)",
            egui::FontId::monospace(10.5),
            palette.text_primary,
        );
        painter.line_segment(
            [origin, origin + x_vec],
            Stroke::new(1.5_f32, palette.axis_x),
        );
        let x_pad = Vec2::new(if x_vec.x < 0.0 { -4.0 } else { 4.0 }, 0.0);
        painter.text(
            origin + x_vec + x_pad,
            x_align,
            "+Width (Carriage)",
            egui::FontId::monospace(10.0),
            palette.axis_x,
        );

        painter.line_segment(
            [origin, origin + y_vec],
            Stroke::new(1.5_f32, palette.axis_y),
        );
        let y_pad = Vec2::new(0.0, if y_vec.y < 0.0 { -4.0 } else { 4.0 });
        painter.text(
            origin + y_vec + y_pad,
            y_align,
            "+Length (Feed)",
            egui::FontId::monospace(10.0),
            palette.axis_y,
        );
    }

    fn render_canvas_huds(
        &self,
        painter: &egui::Painter,
        canvas_rect: egui::Rect,
        weeding_dims: Option<(f64, f64)>,
        palette: &ThemePalette,
    ) {
        let sel_p = self.selected_paths_count();
        let tot_p = self.total_paths_count();
        if tot_p == 0 {
            return;
        }
        let (w_mm, h_mm) = self.active_canvas_dimensions();

        let mode_tag = if self.preview_machine_axes {
            "Machine HP-GL"
        } else {
            "Design"
        };
        let info_text = if self.nesting_active && !self.nested_sheets.is_empty() {
            let s_idx = self.active_sheet_idx.min(self.nested_sheets.len() - 1);
            let sheet = &self.nested_sheets[s_idx];
            format!(
                "[{}]  Sheet {}/{} ({:.0}%)  ·  Cut: {:.1} × {:.1} mm  ·  {} parts",
                mode_tag,
                s_idx + 1,
                self.nested_sheets.len(),
                sheet.utilization_pct,
                w_mm,
                h_mm,
                sheet.placed_parts.len()
            )
        } else if let Some((wb_w, wb_h)) = weeding_dims {
            format!(
                "[{}]  Cut: {:.1} × {:.1} mm  ·  Paths: {}/{}  ·  Weeding: {:.1} × {:.1} mm",
                mode_tag, w_mm, h_mm, sel_p, tot_p, wb_w, wb_h,
            )
        } else {
            format!(
                "[{}]  Cut: {:.1} × {:.1} mm  ·  Paths: {}/{}",
                mode_tag, w_mm, h_mm, sel_p, tot_p
            )
        };

        let info_galley = painter.layout_no_wrap(
            info_text,
            egui::FontId::monospace(10.5),
            palette.text_primary,
        );
        let info_w = info_galley.size().x + 20.0;
        let info_rect = match self.canvas_origin_corner {
            CanvasOriginCorner::BottomLeft | CanvasOriginCorner::BottomRight => {
                egui::Rect::from_min_size(
                    Pos2::new(canvas_rect.min.x + 12.0, canvas_rect.min.y + 12.0),
                    Vec2::new(info_w, 24.0),
                )
            }
            CanvasOriginCorner::TopLeft => egui::Rect::from_min_size(
                Pos2::new(canvas_rect.min.x + 12.0, canvas_rect.max.y - 36.0),
                Vec2::new(info_w, 24.0),
            ),
        };
        painter.rect(
            info_rect,
            egui::CornerRadius::same(6),
            palette.hud_bg,
            Stroke::new(1.0_f32, palette.hud_border),
            egui::StrokeKind::Outside,
        );
        painter.galley(
            Pos2::new(
                info_rect.min.x + 10.0,
                info_rect.center().y - info_galley.size().y / 2.0,
            ),
            info_galley,
            palette.text_primary,
        );
    }

    fn render_canvas_measurement(
        &self,
        painter: &egui::Painter,
        canvas_rect: egui::Rect,
        origin: Pos2,
        effective_zoom: f32,
        snapped_screen: Option<Pos2>,
        palette: &ThemePalette,
    ) {
        let origin_corner = self.canvas_origin_corner;
        let measure_red = palette.origin_color;

        if let Some(snap_pt) = snapped_screen {
            painter.circle_stroke(snap_pt, 6.0, Stroke::new(1.5_f32, measure_red));
        }

        let (Some(start_mm), Some(end_mm)) = (self.measure_start_mm, self.measure_end_mm) else {
            return;
        };

        let p0 = canvas_mm_to_screen(origin, effective_zoom, origin_corner, start_mm);
        let p1 = canvas_mm_to_screen(origin, effective_zoom, origin_corner, end_mm);

        // Red measurement line and endpoints
        painter.line_segment([p0, p1], Stroke::new(1.8_f32, measure_red));
        for pt in [p0, p1] {
            painter.circle_filled(pt, 4.0, measure_red);
            painter.circle_stroke(pt, 5.5, Stroke::new(1.0_f32, Color32::WHITE));
        }

        let dx = end_mm.x - start_mm.x;
        let dy = end_mm.y - start_mm.y;
        let dist = (dx * dx + dy * dy).sqrt();

        let label = format!("{:.2} mm", dist);
        let galley = painter.layout_no_wrap(
            label,
            egui::FontId::monospace(10.5),
            palette.text_primary,
        );
        let pill_w = galley.size().x + 16.0;
        let pill_h = 22.0;
        let mid = Pos2::new((p0.x + p1.x) * 0.5, (p0.y + p1.y) * 0.5 - 18.0);
        let pill_x = (mid.x - pill_w * 0.5).clamp(
            canvas_rect.min.x + 8.0,
            (canvas_rect.max.x - pill_w - 8.0).max(canvas_rect.min.x + 8.0),
        );
        let pill_y = (mid.y - pill_h * 0.5).clamp(
            canvas_rect.min.y + 8.0,
            (canvas_rect.max.y - pill_h - 8.0).max(canvas_rect.min.y + 8.0),
        );
        let pill_rect =
            egui::Rect::from_min_size(Pos2::new(pill_x, pill_y), Vec2::new(pill_w, pill_h));

        painter.rect(
            pill_rect,
            egui::CornerRadius::same(6),
            palette.hud_bg,
            Stroke::new(1.0_f32, measure_red),
            egui::StrokeKind::Outside,
        );
        painter.galley(
            Pos2::new(
                pill_rect.min.x + 8.0,
                pill_rect.center().y - galley.size().y / 2.0,
            ),
            galley,
            palette.text_primary,
        );
    }
}

fn closest_point_on_segment(a: Pos2, b: Pos2, p: Pos2) -> Pos2 {
    let ab = b - a;
    let len_sq = ab.length_sq();
    if len_sq <= 1e-6 {
        return a;
    }
    let t = ((p - a).dot(ab) / len_sq).clamp(0.0, 1.0);
    a + ab * t
}

fn snap_to_screen_polylines(
    cursor: Pos2,
    origin: Pos2,
    polylines: &[Vec<Pos2>],
) -> Option<Pos2> {
    const SNAP_RADIUS_SQ: f32 = 12.0 * 12.0;

    let mut best_vertex: Option<(f32, Pos2)> = None;
    let mut best_edge: Option<(f32, Pos2)> = None;

    let origin_d2 = cursor.distance_sq(origin);
    if origin_d2 <= SNAP_RADIUS_SQ {
        best_vertex = Some((origin_d2, origin));
    }

    for path in polylines {
        for &sp in path {
            let d2 = cursor.distance_sq(sp);
            if d2 <= SNAP_RADIUS_SQ && best_vertex.is_none_or(|(best_d2, _)| d2 < best_d2) {
                best_vertex = Some((d2, sp));
            }
        }
        for pair in path.windows(2) {
            let cp = closest_point_on_segment(pair[0], pair[1], cursor);
            let d2 = cursor.distance_sq(cp);
            if d2 <= SNAP_RADIUS_SQ && best_edge.is_none_or(|(best_d2, _)| d2 < best_d2) {
                best_edge = Some((d2, cp));
            }
        }
    }

    best_vertex.or(best_edge).map(|(_, p)| p)
}

fn screen_to_canvas_mm(
    origin: Pos2,
    effective_zoom: f32,
    corner: CanvasOriginCorner,
    pos: Pos2,
) -> Pos2 {
    let x_mm = match corner {
        CanvasOriginCorner::BottomLeft | CanvasOriginCorner::TopLeft => {
            (pos.x - origin.x) / effective_zoom
        }
        CanvasOriginCorner::BottomRight => (origin.x - pos.x) / effective_zoom,
    };
    let y_mm = match corner {
        CanvasOriginCorner::BottomLeft | CanvasOriginCorner::BottomRight => {
            (origin.y - pos.y) / effective_zoom
        }
        CanvasOriginCorner::TopLeft => (pos.y - origin.y) / effective_zoom,
    };
    Pos2::new(x_mm, y_mm)
}

fn canvas_mm_to_screen(
    origin: Pos2,
    effective_zoom: f32,
    corner: CanvasOriginCorner,
    mm: Pos2,
) -> Pos2 {
    let x = match corner {
        CanvasOriginCorner::BottomLeft | CanvasOriginCorner::TopLeft => {
            origin.x + mm.x * effective_zoom
        }
        CanvasOriginCorner::BottomRight => origin.x - mm.x * effective_zoom,
    };
    let y = match corner {
        CanvasOriginCorner::BottomLeft | CanvasOriginCorner::BottomRight => {
            origin.y - mm.y * effective_zoom
        }
        CanvasOriginCorner::TopLeft => origin.y + mm.y * effective_zoom,
    };
    Pos2::new(x, y)
}

pub mod icons {
    pub const ARROW_CLOCKWISE: &str = "\u{e036}";
    pub const ARROW_DOWN: &str = "\u{e03e}";
    pub const ARROW_LEFT: &str = "\u{e058}";
    pub const ARROW_RIGHT: &str = "\u{e06c}";
    pub const ARROW_UP: &str = "\u{e08e}";
    pub const ARROWS_IN: &str = "\u{e0a0}";
    pub const CARET_DOWN: &str = "\u{e136}";
    pub const CARET_RIGHT: &str = "\u{e13a}";
    pub const CHECK: &str = "\u{e182}";
    pub const COMPASS: &str = "\u{e1c8}";
    pub const CROSSHAIR: &str = "\u{e1d6}";
    pub const EYE: &str = "\u{e220}";
    pub const EYE_SLASH: &str = "\u{e224}";
    pub const FILE_SVG: &str = "\u{ed08}";
    pub const FOLDER_OPEN: &str = "\u{e256}";
    pub const GEAR: &str = "\u{e270}";
    pub const GRID_FOUR: &str = "\u{e28a}";
    pub const HOUSE: &str = "\u{e2c2}";
    pub const LOCK: &str = "\u{e2fa}";
    pub const LOCK_OPEN: &str = "\u{e306}";
    pub const MAGNIFYING_GLASS_MINUS: &str = "\u{e30e}";
    pub const MAGNIFYING_GLASS_PLUS: &str = "\u{e310}";
    pub const PLAY: &str = "\u{e3d0}";
    pub const PLUG: &str = "\u{e946}";
    pub const RULER: &str = "\u{e6b8}";
    pub const SCISSORS: &str = "\u{eae0}";
    pub const SQUARE: &str = "\u{e45e}";
    pub const STACK: &str = "\u{e466}";
    pub const STOP: &str = "\u{e46c}";
    pub const TERMINAL_WINDOW: &str = "\u{eae8}";
    pub const TRASH: &str = "\u{e4a6}";
    pub const WARNING: &str = "\u{e4e0}";
    pub const X: &str = "\u{e4f6}";
}

fn install_fonts(ctx: &egui::Context) {
    let mut fonts = egui::FontDefinitions::default();
    fonts.font_data.insert(
        "Phosphor".to_owned(),
        std::sync::Arc::new(egui::FontData::from_static(include_bytes!(
            "../assets/fonts/Phosphor.ttf"
        ))),
    );
    fonts
        .families
        .entry(egui::FontFamily::Proportional)
        .or_default()
        .push("Phosphor".to_owned());
    fonts
        .families
        .entry(egui::FontFamily::Monospace)
        .or_default()
        .push("Phosphor".to_owned());
    ctx.set_fonts(fonts);
}

fn setup_custom_theme(ctx: &egui::Context, brightness: Brightness, accent: Accent) {
    let palette = ThemePalette::from(brightness, accent);
    let mut visuals = if palette.dark {
        egui::Visuals::dark()
    } else {
        egui::Visuals::light()
    };

    visuals.panel_fill = palette.panel_bg;
    visuals.window_fill = palette.window_bg;
    visuals.extreme_bg_color = palette.sub_surface_bg;
    visuals.faint_bg_color = palette.card_bg;
    visuals.override_text_color = Some(palette.text_primary);
    visuals.selection.bg_fill = palette.accent;
    visuals.selection.stroke = Stroke::new(1.0_f32, palette.on_accent);

    let radius = egui::CornerRadius::same(6);

    // Noninteractive
    visuals.widgets.noninteractive.bg_fill = palette.card_bg;
    visuals.widgets.noninteractive.fg_stroke = Stroke::new(1.0_f32, palette.text_secondary);
    visuals.widgets.noninteractive.bg_stroke = Stroke::new(1.0_f32, palette.divider);
    visuals.widgets.noninteractive.corner_radius = radius;

    // Inactive
    visuals.widgets.inactive.weak_bg_fill = palette.button_bg;
    visuals.widgets.inactive.bg_fill = palette.button_bg;
    visuals.widgets.inactive.fg_stroke = Stroke::new(1.0_f32, palette.text_primary);
    visuals.widgets.inactive.bg_stroke = Stroke::NONE;
    visuals.widgets.inactive.corner_radius = radius;

    // Hovered
    visuals.widgets.hovered.weak_bg_fill = palette.button_hover_bg;
    visuals.widgets.hovered.bg_fill = palette.button_hover_bg;
    visuals.widgets.hovered.fg_stroke = Stroke::new(1.2_f32, palette.text_primary);
    visuals.widgets.hovered.bg_stroke = Stroke::NONE;
    visuals.widgets.hovered.corner_radius = radius;

    // Active
    visuals.widgets.active.weak_bg_fill = palette.accent;
    visuals.widgets.active.bg_fill = palette.accent;
    visuals.widgets.active.fg_stroke = Stroke::new(1.5_f32, palette.on_accent);
    visuals.widgets.active.bg_stroke = Stroke::NONE;
    visuals.widgets.active.corner_radius = radius;

    // Open
    visuals.widgets.open.weak_bg_fill = palette.button_hover_bg;
    visuals.widgets.open.bg_fill = palette.button_hover_bg;
    visuals.widgets.open.fg_stroke = Stroke::new(1.0_f32, palette.text_primary);
    visuals.widgets.open.bg_stroke = Stroke::NONE;
    visuals.widgets.open.corner_radius = radius;

    ctx.set_visuals(visuals);

    let mut style = (*ctx.style()).clone();
    style.spacing.item_spacing = Vec2::new(7.0, 5.0);
    style.spacing.button_padding = Vec2::new(10.0, 5.0);
    ctx.set_style(style);
}

/// Create the GUI app, with eguidev runtime attached when the feature is enabled.
#[cfg(feature = "eguidev")]
fn create_app(ctx: &egui::Context) -> Box<dyn eframe::App> {
    let devmcp = eguidev_runtime::attach(DevMcp::new());
    let app = RedsailGuiApp::new(devmcp);
    let _ = app.repaint_ctx.set(ctx.clone());
    Box::new(app)
}

/// Create the GUI app without eguidev (default build).
#[cfg(not(feature = "eguidev"))]
fn create_app(ctx: &egui::Context) -> Box<dyn eframe::App> {
    let app = RedsailGuiApp::default();
    let _ = app.repaint_ctx.set(ctx.clone());
    Box::new(app)
}

pub fn run_gui() -> Result<(), eframe::Error> {
    let options = eframe::NativeOptions {
        // Wayland compositors stop sending frame callbacks to hidden/off-workspace
        // windows; SwapInterval::Wait causes eglSwapBuffers to block and trigger ANR.
        vsync: false,
        viewport: egui::ViewportBuilder::default()
            .with_inner_size([1240.0, 780.0])
            .with_min_inner_size([760.0, 520.0])
            .with_title("Plotter - Vinyl Cutter Controller")
            .with_app_id("redsail-cutter")
            .with_resizable(true),
        ..Default::default()
    };

    eframe::run_native(
        "redsail-cutter",
        options,
        Box::new(move |cc| {
            install_fonts(&cc.egui_ctx);
            setup_custom_theme(&cc.egui_ctx, Brightness::default(), Accent::default());

            let app: Box<dyn eframe::App> = create_app(&cc.egui_ctx);
            Ok(app)
        }),
    )
}

#[cfg(test)]
mod tests {
    use super::*;

    fn contrast_ratio(a: Color32, b: Color32) -> f32 {
        let la = relative_luminance(a);
        let lb = relative_luminance(b);
        let (hi, lo) = if la > lb { (la, lb) } else { (lb, la) };
        (hi + 0.05) / (lo + 0.05)
    }

    #[test]
    fn test_palette_text_contrast_across_all_brightness_and_accents() {
        for brightness in Brightness::ALL {
            for accent in Accent::ALL {
                let p = ThemePalette::from(brightness, accent);
                assert!(
                    contrast_ratio(p.text_primary, p.panel_bg) >= 4.5,
                    "text_primary contrast too low for {:?}/{:?}",
                    brightness,
                    accent
                );
                assert!(
                    contrast_ratio(p.text_primary, p.card_bg) >= 4.5,
                    "card text_primary contrast too low for {:?}/{:?}",
                    brightness,
                    accent
                );
                assert!(
                    contrast_ratio(p.on_accent, p.accent) >= 4.5,
                    "on_accent contrast too low for {:?}/{:?}",
                    brightness,
                    accent
                );
            }
        }
    }

    #[test]
    fn test_weeding_box_distinct_from_active_path() {
        for brightness in Brightness::ALL {
            for accent in Accent::ALL {
                let p = ThemePalette::from(brightness, accent);
                assert_ne!(
                    p.weeding_box, p.path_active,
                    "weeding_box must remain visually distinct from path_active"
                );
            }
        }
    }

    #[test]
    fn test_origin_corner_short_names() {
        assert_eq!(
            CanvasOriginCorner::BottomRight.short_name(),
            "Origin: Bottom-Right"
        );
        assert_eq!(
            CanvasOriginCorner::BottomLeft.short_name(),
            "Origin: Bottom-Left"
        );
        assert_eq!(CanvasOriginCorner::TopLeft.short_name(), "Origin: Top-Left");
    }

    fn bounds_of(paths: &[Vec<kurbo::Point>]) -> (f64, f64, f64, f64) {
        let mut min_x = f64::MAX;
        let mut min_y = f64::MAX;
        let mut max_x = f64::MIN;
        let mut max_y = f64::MIN;
        for path in paths {
            for pt in path {
                if pt.x < min_x {
                    min_x = pt.x;
                }
                if pt.x > max_x {
                    max_x = pt.x;
                }
                if pt.y < min_y {
                    min_y = pt.y;
                }
                if pt.y > max_y {
                    max_y = pt.y;
                }
            }
        }
        (min_x, min_y, max_x, max_y)
    }

    #[test]
    fn test_machine_axis_options_change_hpgl_and_test_box() {
        let mut app = RedsailGuiApp::default();
        app.add_svg_content(EMBEDDED_AXIS_TEST_SVG, "axis_test.svg", None);

        let (base_hpgl, _) = app.generate_current_hpgl().unwrap();

        app.machine_flip_x = !app.machine_flip_x;
        app.transform_dirty = true;
        let (flip_x_hpgl, _) = app.generate_current_hpgl().unwrap();
        assert_ne!(
            base_hpgl, flip_x_hpgl,
            "machine_flip_x must change HP-GL output"
        );

        app.machine_flip_y = !app.machine_flip_y;
        app.transform_dirty = true;
        let (flip_xy_hpgl, _) = app.generate_current_hpgl().unwrap();
        assert_ne!(
            flip_x_hpgl, flip_xy_hpgl,
            "machine_flip_y must change HP-GL output"
        );

        app.machine_swap_xy = false;
        app.transform_dirty = true;
        app.ensure_transform_computed();
        let unswapped_out = app.machine_cache.as_ref().unwrap().clone();
        let plan = RedsailGuiApp::build_test_box_hpgl(&unswapped_out).unwrap();
        // axis_test.svg is wider (61mm) than tall (40mm) when swap_xy is false
        assert!(
            plan.width_mm > plan.height_mm,
            "unswapped axis_test.svg should have w ({}) > h ({})",
            plan.width_mm,
            plan.height_mm
        );
        // First PU corner after PU; should use (min_x, min_y), not swapped (min_y, min_x)
        let (bx0, by0, bx1, by1) = bounds_of(&unswapped_out.active_paths);
        let expected_corner = format!("PU{},{};", mm_to_plotter(bx1), mm_to_plotter(by0));
        assert!(
            plan.hpgl.contains(&expected_corner),
            "test box {} missing expected corner {} (bounds {:?})",
            plan.hpgl,
            expected_corner,
            (bx0, by0, bx1, by1)
        );
    }

    #[test]
    fn test_design_rotation_and_mirror_affect_both_canvas_and_machine() {
        let mut app = RedsailGuiApp::default();
        app.add_svg_content(EMBEDDED_AXIS_TEST_SVG, "axis_test.svg", None);
        app.ensure_transform_computed();

        let c0 = bounds_of(&app.canvas_cache.as_ref().unwrap().active_paths);
        let m0 = bounds_of(&app.machine_cache.as_ref().unwrap().active_paths);
        let w0 = c0.2 - c0.0;
        let h0 = c0.3 - c0.1;
        assert!(w0 > h0);

        // 90° rotation swaps width and height on both canvas and machine
        app.design_rotation = DesignRotation::Deg90;
        app.transform_dirty = true;
        app.ensure_transform_computed();
        let c90 = bounds_of(&app.canvas_cache.as_ref().unwrap().active_paths);
        let m90 = bounds_of(&app.machine_cache.as_ref().unwrap().active_paths);
        assert!((c90.2 - c90.0 - h0).abs() < 1e-6);
        assert!((c90.3 - c90.1 - w0).abs() < 1e-6);
        assert_ne!(m0, m90, "design_rotation must also rotate machine output");

        // Horizontal mirror preserves bounds and changes HP-GL coordinates
        let (hpgl_before_mirror, _) = app.generate_current_hpgl().unwrap();
        app.design_mirror_h = true;
        app.transform_dirty = true;
        let (hpgl_after_mirror, _) = app.generate_current_hpgl().unwrap();
        assert_ne!(hpgl_before_mirror, hpgl_after_mirror);
    }

    #[test]
    fn test_default_hardware_axes_match_precision_jog() {
        // Precision Jog convention:
        //   Feed+ -> +hpgl_x, Retr- -> -hpgl_x
        //   Left  -> +hpgl_y, Right -> -hpgl_y
        //   Origin (0,0) -> Bottom-Right
        let mut app = RedsailGuiApp::default();
        assert!(app.machine_flip_x && app.machine_flip_y && app.machine_swap_xy);

        // Asymmetric SVG: vertical bar near Left edge (x=0, y=0..40) and horizontal bar near Top edge (x=0..80, y=0)
        let l_svg = r#"<svg xmlns="http://www.w3.org/2000/svg" width="80mm" height="40mm" viewBox="0 0 80 40"><path d="M 0 0 L 80 0 L 0 40 Z"/></svg>"#;
        app.add_svg_content(l_svg, "jog_align.svg", None);
        app.ensure_transform_computed();

        let mach = app.machine_cache.as_ref().unwrap();
        let pts = &mach.active_paths[0];
        // SVG Top-Left (0, 0) -> max Feed (+hpgl_x) and max Left (+hpgl_y)
        let top_left_mach = pts[0];
        // SVG Top-Right (80, 0) -> max Feed (+hpgl_x) and min Left/origin Right (0)
        let top_right_mach = pts[1];
        // SVG Bottom-Left (0, 40) -> min Feed/origin Bottom (0) and max Left (+hpgl_y)
        let bot_left_mach = pts[2];

        assert!(
            top_left_mach.x > bot_left_mach.x,
            "SVG top should have larger Feed (+hpgl_x) than SVG bottom"
        );
        assert!(
            top_left_mach.y > top_right_mach.y,
            "SVG left should have larger Carriage (+hpgl_y) than SVG right"
        );
        assert!(
            (top_left_mach.x - top_right_mach.x).abs() < 1e-6,
            "SVG top edge should keep constant Feed"
        );
        assert!(
            (top_left_mach.y - bot_left_mach.y).abs() < 1e-6,
            "SVG left edge should keep constant Carriage"
        );

        // Verify DesignRotation::Deg90 rotates clockwise: SVG Top-Left moves to new Top-Right
        let c0 = bounds_of(&app.canvas_cache.as_ref().unwrap().active_paths);
        let orig_h = c0.3 - c0.1;
        app.design_rotation = DesignRotation::Deg90;
        app.transform_dirty = true;
        app.ensure_transform_computed();
        let rot_pts = &app.canvas_cache.as_ref().unwrap().active_paths[0];
        assert!((rot_pts[0].x - (c0.0 + orig_h)).abs() < 1e-6);
        assert!((rot_pts[0].y - c0.1).abs() < 1e-6);
    }

    #[test]
    fn test_find_preferred_port_defaults_to_ttyusb0() {
        assert_eq!(find_preferred_port(&[]), "/dev/ttyUSB0");

        let ports = vec![
            DetectedPort {
                name: "/dev/ttyS0".to_string(),
                description: "Standard Serial Port".to_string(),
                is_likely_cutter: false,
            },
            DetectedPort {
                name: "/dev/ttyUSB0".to_string(),
                description: "USB Serial".to_string(),
                is_likely_cutter: false,
            },
        ];
        assert_eq!(find_preferred_port(&ports), "/dev/ttyUSB0");
    }

    #[test]
    fn test_auto_app_pacing_scales_with_cut_length_and_clamps_25_to_50() {
        assert_eq!(RedsailGuiApp::auto_app_pacing_for_length(0.0), 25);
        assert_eq!(RedsailGuiApp::auto_app_pacing_for_length(500.0), 25);
        assert_eq!(RedsailGuiApp::auto_app_pacing_for_length(1000.0), 25);
        assert_eq!(RedsailGuiApp::auto_app_pacing_for_length(1000.1), 50);
        assert_eq!(RedsailGuiApp::auto_app_pacing_for_length(5000.0), 50);

        let mut app = RedsailGuiApp::default();
        assert!(app.auto_speed_by_cut_length);

        app.add_svg_content(EMBEDDED_TEST_CUT_SVG, "test_cut.svg", None);
        app.ensure_transform_computed();
        assert_eq!(
            app.effective_app_pacing_mms(),
            25,
            "cut length <= 1000 mm should use 25 mm/s"
        );

        app.clear_all_documents();
        app.add_svg_content(EMBEDDED_JAI_GANESH_SVG, "jai_ganesh.svg", None);
        app.custom_width_mm = app.orig_width_mm * 3.0;
        app.custom_height_mm = app.orig_height_mm * 3.0;
        app.transform_dirty = true;
        app.ensure_transform_computed();
        assert_eq!(
            app.effective_app_pacing_mms(),
            50,
            "scaled JAI GANESH (> 1000 mm cut length) should switch to 50 mm/s"
        );
    }

    #[test]
    fn test_multi_sheet_nesting_switches_sheets_and_generates_hpgl() {
        let mut app = RedsailGuiApp::default();
        app.add_svg_content(EMBEDDED_TEST_CUT_SVG, "test_cut.svg", None);
        app.sheet_width_mm = 80.0;
        app.sheet_height_mm = 80.0;
        app.nest_margin_mm = 5.0;
        app.nest_spacing_mm = 2.0;
        app.doc_nest_opts[0].quantity = 5;

        // Printable = 70x70, each test_cut.svg is 20x20 -> 3x3 would fit if 3*20+2*2 = 64 <= 70 -> try 10 copies so it overflows to Sheet 2.
        app.doc_nest_opts[0].quantity = 10;
        app.run_auto_nest();

        assert!(app.nesting_active);
        assert_eq!(app.nested_sheets.len(), 2);
        assert_eq!(app.nested_sheets[0].placed_parts.len(), 9);
        assert_eq!(app.nested_sheets[1].placed_parts.len(), 1);

        app.active_sheet_idx = 0;
        app.transform_dirty = true;
        let (hpgl_s0, pts_s0) = app.generate_current_hpgl().unwrap();

        app.active_sheet_idx = 1;
        app.transform_dirty = true;
        let (hpgl_s1, pts_s1) = app.generate_current_hpgl().unwrap();

        assert!(pts_s0 > pts_s1, "Sheet 1 (9 parts) must have more points than Sheet 2 (1 part)");
        assert_ne!(hpgl_s0, hpgl_s1);
    }

    #[test]
    fn test_trace_box_does_not_mark_sheet_done() {
        let mut app = RedsailGuiApp::default();
        app.add_svg_content(EMBEDDED_TEST_CUT_SVG, "test_cut.svg", None);
        app.sheet_width_mm = 100.0;
        app.sheet_height_mm = 100.0;
        app.doc_nest_opts[0].quantity = 2;
        app.run_auto_nest();

        assert!(app.nesting_active);
        assert!(!app.nested_sheets[0].cut_done);

        // Simulated completion of a non-cut job (Trace / Test Pattern) leaves cut_done = false.
        app.handle_serial_response(SerialResponse::CutCompleted {
            success: true,
            mark_sheet_done: false,
        });
        assert!(!app.nested_sheets[0].cut_done);

        // Simulated completion of a real cut marks active sheet done.
        app.handle_serial_response(SerialResponse::CutCompleted {
            success: true,
            mark_sheet_done: true,
        });
        assert!(app.nested_sheets[0].cut_done);
    }

    #[test]
    fn test_isolated_test_pattern_preserves_docs_and_nesting() {
        let mut app = RedsailGuiApp::default();
        app.add_svg_content(EMBEDDED_JAI_GANESH_SVG, "jai_ganesh.svg", None);
        let orig_w = app.orig_width_mm;
        let orig_h = app.orig_height_mm;
        app.sheet_width_mm = 200.0;
        app.sheet_height_mm = 200.0;
        app.doc_nest_opts[0].quantity = 2;
        app.run_auto_nest();

        let (hpgl, pts) = app
            .build_isolated_svg_hpgl(EMBEDDED_TEST_CUT_SVG, "test_cut.svg")
            .unwrap();
        assert!(!hpgl.is_empty() && pts > 0);
        assert_eq!(app.loaded_docs.len(), 1);
        assert_eq!(app.doc_nest_opts.len(), 1);
        assert!(app.nesting_active);
        assert_eq!(app.orig_width_mm, orig_w);
        assert_eq!(app.orig_height_mm, orig_h);
    }

    #[test]
    fn test_auto_nest_uses_fixed_0_and_applies_design_orientation() {
        let mut app = RedsailGuiApp::default();
        let rect_svg = r#"<svg xmlns="http://www.w3.org/2000/svg" width="40mm" height="10mm" viewBox="0 0 40 10"><path d="M 0 0 L 40 0 L 40 10 L 0 10 Z"/></svg>"#;
        app.add_svg_content(rect_svg, "bar.svg", None);
        app.sheet_width_mm = 100.0;
        app.sheet_height_mm = 100.0;
        app.run_auto_nest();

        let p0 = &app.nested_sheets[0].placed_parts[0];
        assert_eq!(p0.rotation_deg, 0.0);
        assert!((p0.bounds_mm.2 - p0.bounds_mm.0 - 40.0).abs() < 1e-3);
        assert!((p0.bounds_mm.3 - p0.bounds_mm.1 - 10.0).abs() < 1e-3);

        // Rotate 90 deg before nesting swaps dimensions to 10x40 while nesting stays Fixed 0.
        app.design_rotation = DesignRotation::Deg90;
        app.run_auto_nest();
        let p90 = &app.nested_sheets[0].placed_parts[0];
        assert_eq!(p90.rotation_deg, 0.0);
        assert!((p90.bounds_mm.2 - p90.bounds_mm.0 - 10.0).abs() < 1e-3);
        assert!((p90.bounds_mm.3 - p90.bounds_mm.1 - 40.0).abs() < 1e-3);
    }
}
