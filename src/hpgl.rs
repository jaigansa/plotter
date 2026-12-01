//! HP-GL (Hewlett-Packard Graphics Language) Generator for Redsail Vinyl Cutters
//! Standard resolution: 1016 DPI (40 units / mm, 0.025 mm per step)

pub const STEPS_PER_MM: f64 = 40.0;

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
        self.current_pen_down = false;
        if self.last_x != Some(x) || self.last_y != Some(y) {
            self.buffer.push_str(&format!("PU{},{};", x, y));
            self.last_x = Some(x);
            self.last_y = Some(y);
        }
    }

    /// Explicitly raise blade in place without any coordinate motion
    pub fn pen_up_in_place(&mut self) {
        if self.current_pen_down || !self.buffer.ends_with("PU;") {
            self.buffer.push_str("PU;");
        }
        self.current_pen_down = false;
    }

    /// Pen Down cut (cutting line to destination).
    /// Clamps negative coordinates to `0` and deduplicates zero-delta consecutive points.
    pub fn pen_down(&mut self, x: i32, y: i32) {
        let x = x.max(0);
        let y = y.max(0);
        if self.current_pen_down && self.last_x == Some(x) && self.last_y == Some(y) {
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
        assert!(hpgl.contains("PD50,50;PU;"));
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
}
