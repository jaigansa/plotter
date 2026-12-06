use std::collections::VecDeque;
use std::io::{self, Write};
use std::sync::atomic::{AtomicBool, AtomicUsize, Ordering};
use std::time::{Duration, Instant};
use serialport::{ClearBuffer, DataBits, FlowControl, Parity, SerialPort, SerialPortType, StopBits};

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum FlowControlMode {
    #[default]
    None,     // Paced software timing (universal standard, works with all 3-wire and USB cables)
    Hardware, // RTS/CTS (requires hardware handshake pins connected)
    Software, // XON/XOFF
}

impl std::fmt::Display for FlowControlMode {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            FlowControlMode::None => write!(f, "Paced Only (Universal)"),
            FlowControlMode::Hardware => write!(f, "RTS/CTS (Hardware)"),
            FlowControlMode::Software => write!(f, "XON/XOFF (Software)"),
        }
    }
}

pub struct RedsailDevice {
    port: Box<dyn SerialPort>,
    baud_rate: u32,
    flow_mode: FlowControlMode,
}

impl RedsailDevice {
    /// Open a connection to the cutter with proper flow control and timings
    pub fn open(port_name: &str, baud_rate: u32, flow_mode: FlowControlMode) -> Result<Self, String> {
        let flow_ctrl = match flow_mode {
            FlowControlMode::Hardware => FlowControl::Hardware,
            FlowControlMode::Software => FlowControl::Software,
            FlowControlMode::None => FlowControl::None,
        };

        let port = serialport::new(port_name, baud_rate)
            .data_bits(DataBits::Eight)
            .parity(Parity::None)
            .stop_bits(StopBits::One)
            .flow_control(flow_ctrl)
            .timeout(Duration::from_millis(200)) // SKILL.md: FTDI 200 ms timeout
            .open()
            .map_err(|e| {
                let err_str = e.to_string();
                if err_str.contains("Permission denied") {
                    format!(
                        "Permission denied on '{}'. Fix with:\n  sudo chmod 666 {}\nor install udev rules:\n  sudo install -m 644 assets/99-redsail.rules /etc/udev/rules.d/ && sudo udevadm control --reload-rules && sudo udevadm trigger",
                        port_name, port_name
                    )
                } else {
                    format!("Failed to open serial port '{}': {}", port_name, err_str)
                }
            })?;

        Ok(Self {
            port,
            baud_rate,
            flow_mode,
        })
    }

    /// Immediately lift blade, stop cutter motion, and clear hardware FIFO.
    /// Clears queued output first so `PU;` reaches the wire immediately (no `SP0;`, no escape codes, per SKILL.md).
    pub fn emergency_halt(&mut self) -> io::Result<()> {
        let _ = self.port.clear(ClearBuffer::All);
        let _ = self.port.write_all(b"PU;");
        let _ = self.port.flush();
        Ok(())
    }

    /// Stream HP-GL commands safely in 64-byte buffered chunks (`10 ms` chunk delay per SKILL.md
    /// and `redsail-curve-cutter`), bounded by a leaky-bucket in-flight RX buffer window when
    /// running without hardware flow control so curves never starve and the cutter's RX buffer
    /// never overflows.
    pub fn send_hpgl_cancellable_paced(
        &mut self,
        commands: &str,
        abort_flag: Option<&AtomicBool>,
        progress: Option<&AtomicUsize>,
        machine_speed_mms: f64,
        extra_curve_delay_ms: u64,
        max_pairs_per_cmd: usize,
    ) -> io::Result<bool> {
        self.send_hpgl_cancellable_paced_inner(
            commands,
            abort_flag,
            progress,
            machine_speed_mms,
            extra_curve_delay_ms,
            max_pairs_per_cmd,
            None,
        )
    }

    /// Like [`Self::send_hpgl_cancellable_paced`], invoking `on_tx` with each transmitted
    /// HP-GL chunk immediately after it is written and flushed to the serial wire.
    pub fn send_hpgl_cancellable_paced_logged(
        &mut self,
        commands: &str,
        abort_flag: Option<&AtomicBool>,
        progress: Option<&AtomicUsize>,
        machine_speed_mms: f64,
        extra_curve_delay_ms: u64,
        max_pairs_per_cmd: usize,
        on_tx: &mut dyn FnMut(&str),
    ) -> io::Result<bool> {
        self.send_hpgl_cancellable_paced_inner(
            commands,
            abort_flag,
            progress,
            machine_speed_mms,
            extra_curve_delay_ms,
            max_pairs_per_cmd,
            Some(on_tx),
        )
    }

    fn send_hpgl_cancellable_paced_inner(
        &mut self,
        commands: &str,
        abort_flag: Option<&AtomicBool>,
        progress: Option<&AtomicUsize>,
        machine_speed_mms: f64,
        extra_curve_delay_ms: u64,
        max_pairs_per_cmd: usize,
        on_tx: Option<&mut dyn FnMut(&str)>,
    ) -> io::Result<bool> {
        let throttle_rx_buffer = self.flow_mode != FlowControlMode::Hardware;
        let completed = stream_hpgl_to_writer_with_log(
            &mut *self.port,
            commands,
            self.baud_rate,
            abort_flag,
            progress,
            machine_speed_mms,
            extra_curve_delay_ms,
            throttle_rx_buffer,
            max_pairs_per_cmd,
            on_tx,
        )?;
        if !completed {
            self.emergency_halt()?;
        }
        Ok(completed)
    }
}

const REDSAIL_TX_BATCH_MAX_BYTES: usize = 14;
const REDSAIL_CHUNK_DELAY_MS: u64 = 10;
const REDSAIL_PG_SETTLE_MS: u64 = 2000;
const REDSAIL_MAX_SHORT_WRITES: usize = 10;
/// Strictly below Redsail's internal 64-byte RX serial RAM buffer (leaving a 36-byte cushion)
/// so stepper corner/acceleration jitter never overflows the buffer and stalls a job mid-cut.
const REDSAIL_MAX_IN_FLIGHT_BYTES: usize = 28;
const DEFAULT_PACER_SPEED_MMS: f64 = 25.0;
/// Sustained MCU/serial cut ceiling for small open-loop jobs (<= 1500 B).
const MAX_PACER_CUT_SPEED_MMS: f64 = 90.0;
/// Sustained MCU/serial cut ceiling for long straight segments on big jobs (> 1500 B);
/// short chords on big jobs are further bounded to <= 40 mm/s (>= 12 ms) inside `update_coords`.
const MAX_BIG_JOB_CUT_SPEED_MMS: f64 = 75.0;
const BIG_JOB_THRESHOLD_BYTES: usize = 1500;
const PU_SYNC_BYTES_INTERVAL: usize = 512;

fn is_aborted(abort_flag: Option<&AtomicBool>) -> bool {
    abort_flag.map(|f| f.load(Ordering::SeqCst)).unwrap_or(false)
}

#[derive(Debug, Clone, Copy)]
struct StagedCmd {
    bytes: usize,
    exec_us: u64,
}

#[derive(Debug, Clone, Copy)]
struct InFlightSlice {
    bytes: usize,
    finish_at: Instant,
}

/// Estimates plotter motion execution times and serial wire arrival times, tracking
/// unexecuted bytes in the plotter's RX buffer using wall-clock time (`Instant`).
/// Keeps 2–4 complete lookahead commands ahead during curves while capping total in-flight
/// backlog strictly below Redsail's 64-byte receive RAM buffer so long or curved jobs never
/// overflow and never starve.
struct RxBufferTracker {
    machine_speed_mms: f64,
    baud_rate: u32,
    big_job: bool,
    last_x_mm: f64,
    last_y_mm: f64,
    last_cut_dir: Option<(f64, f64)>,
    pen_is_down: bool,
    staged: VecDeque<StagedCmd>,
    in_flight: VecDeque<InFlightSlice>,
    in_flight_bytes: usize,
    bytes_since_sync: usize,
    max_in_flight_bytes_seen: usize,
    wire_cursor: Instant,
    exec_cursor: Instant,
}

impl RxBufferTracker {
    fn new(machine_speed_mms: f64, baud_rate: u32, total_job_bytes: usize) -> Self {
        let now = Instant::now();
        Self {
            machine_speed_mms: machine_speed_mms.clamp(5.0, 400.0),
            baud_rate: baud_rate.max(1200),
            big_job: total_job_bytes > BIG_JOB_THRESHOLD_BYTES,
            last_x_mm: 0.0,
            last_y_mm: 0.0,
            last_cut_dir: None,
            pen_is_down: false,
            staged: VecDeque::new(),
            in_flight: VecDeque::new(),
            in_flight_bytes: 0,
            bytes_since_sync: 0,
            max_in_flight_bytes_seen: 0,
            wire_cursor: now,
            exec_cursor: now,
        }
    }

    fn wire_duration(&self, bytes: usize) -> Duration {
        // Standard 8N1 framing = 10 bits per byte.
        let ns = ((bytes as f64) * 10_000_000_000.0 / (self.baud_rate as f64)).round() as u64;
        Duration::from_nanos(ns)
    }

    fn stage_command(&mut self, cmd: &str, cmd_bytes: usize) {
        // Cap sustained cut pacing safely below MCU/stepper bottlenecks (100 small / 80 big),
        // and add MCU/corner overhead + direction-change decel so Redsail's 64-byte RX buffer
        // never overflows and hangs mid-job.
        let (cut_cap, travel_cap, cmd_overhead_us) = if self.big_job {
            (MAX_BIG_JOB_CUT_SPEED_MMS, 130.0, 3_500)
        } else {
            (MAX_PACER_CUT_SPEED_MMS, 150.0, 2_500)
        };
        let cut_speed_mms = self.machine_speed_mms.clamp(5.0, cut_cap);
        let travel_speed_mms = (self.machine_speed_mms * 4.0).clamp(20.0, travel_cap);
        let exec_us = if cmd == "IN" {
            self.pen_is_down = false;
            self.last_x_mm = 0.0;
            self.last_y_mm = 0.0;
            self.last_cut_dir = None;
            80_000
        } else if cmd == "PG" {
            self.pen_is_down = false;
            self.last_cut_dir = None;
            50_000
        } else if cmd == "PU" {
            let lift_us = if self.pen_is_down { 15_000 } else { 0 };
            self.pen_is_down = false;
            self.last_cut_dir = None;
            lift_us + 5_000
        } else if cmd == "PD" {
            let drop_us = if !self.pen_is_down { 15_000 } else { 0 };
            self.pen_is_down = true;
            drop_us + 5_000
        } else if cmd == "PA" {
            5_000
        } else if let Some(coords) = cmd.strip_prefix("PU") {
            let lift_us = if self.pen_is_down { 15_000 } else { 0 };
            self.pen_is_down = false;
            let (move_us, _) = self.measure_motion_us(coords, travel_speed_mms, false);
            lift_us + move_us.max(2_000)
        } else if let Some(coords) = cmd.strip_prefix("PD") {
            let drop_us = if !self.pen_is_down { 15_000 } else { 0 };
            self.pen_is_down = true;
            let (move_us, corner_us) = self.measure_motion_us(coords, cut_speed_mms, true);
            drop_us + move_us + corner_us + cmd_overhead_us
        } else if let Some(coords) = cmd.strip_prefix("PA") {
            let is_cut = self.pen_is_down;
            let speed = if is_cut { cut_speed_mms } else { travel_speed_mms };
            let (move_us, corner_us) = self.measure_motion_us(coords, speed, is_cut);
            move_us + corner_us + cmd_overhead_us
        } else {
            5_000
        };

        self.staged.push_back(StagedCmd {
            bytes: cmd_bytes,
            exec_us,
        });
    }

    /// Estimate physical motion time (in microseconds) plus corner deceleration penalty across
    /// every `(x, y)` pair. On big jobs (> 1500 B), short chords (`<= 3 mm`) are velocity-capped
    /// at 40 mm/s with a 12 ms stepper floor so dense curves never overrun the 64-byte RX buffer,
    /// while long straight moves (`> 15 mm`) flow up to `base_speed_mms`.
    fn measure_motion_us(
        &mut self,
        coords: &str,
        base_speed_mms: f64,
        track_cut_dir: bool,
    ) -> (u64, u64) {
        if !track_cut_dir {
            self.last_cut_dir = None;
        }
        let parts: Vec<&str> = coords.split(',').collect();
        if parts.len() >= 2 && parts.len().is_multiple_of(2) {
            let mut total_move_us = 0u64;
            let mut corner_us = 0u64;
            for pair in parts.as_chunks::<2>().0 {
                if let (Ok(x), Ok(y)) = (pair[0].trim().parse::<f64>(), pair[1].trim().parse::<f64>()) {
                    let target_x = x / 40.0;
                    let target_y = y / 40.0;
                    let dx = target_x - self.last_x_mm;
                    let dy = target_y - self.last_y_mm;
                    let seg_dist = dx.hypot(dy);
                    let seg_us = if track_cut_dir && self.big_job && seg_dist > 0.0 {
                        let seg_speed = if seg_dist <= 3.0 {
                            base_speed_mms.min(40.0)
                        } else if seg_dist <= 15.0 {
                            let t = (seg_dist - 3.0) / 12.0;
                            base_speed_mms.min(40.0 + t * 30.0)
                        } else {
                            base_speed_mms
                        };
                        let raw_us = ((seg_dist / seg_speed) * 1_000_000.0).round() as u64;
                        if seg_dist <= 3.0 {
                            raw_us.max(12_000)
                        } else {
                            raw_us
                        }
                    } else {
                        ((seg_dist / base_speed_mms) * 1_000_000.0).round() as u64
                    };
                    if track_cut_dir && seg_dist > 1e-6 {
                        let ux = dx / seg_dist;
                        let uy = dy / seg_dist;
                        if let Some((px, py)) = self.last_cut_dir {
                            let dot = (px * ux + py * uy).clamp(-1.0, 1.0);
                            if dot < 0.50 {
                                // Sharp corner (>60 deg): stepper brakes to rest and re-accelerates.
                                corner_us += 15_000;
                            } else if dot < 0.94 {
                                // Moderate bend (20-60 deg): partial corner slowdown.
                                corner_us += 6_000;
                            }
                        }
                        self.last_cut_dir = Some((ux, uy));
                    }
                    total_move_us += seg_us;
                    self.last_x_mm = target_x;
                    self.last_y_mm = target_y;
                } else {
                    return (0, 0);
                }
            }
            return (total_move_us, corner_us);
        }
        (0, 0)
    }

    fn prune_completed(&mut self, now: Instant) {
        while let Some(front) = self.in_flight.front() {
            if front.finish_at <= now {
                self.in_flight_bytes = self.in_flight_bytes.saturating_sub(front.bytes);
                self.in_flight.pop_front();
            } else {
                break;
            }
        }
    }

    /// Sleep until `in_flight_bytes + next_batch_bytes <= REDSAIL_MAX_IN_FLIGHT_BYTES` (48 bytes),
    /// ensuring the Redsail's internal 64-byte RX RAM buffer never overflows.
    fn wait_for_headroom(
        &mut self,
        next_batch_bytes: usize,
        abort_flag: Option<&AtomicBool>,
    ) -> io::Result<bool> {
        let resume_ceiling = REDSAIL_MAX_IN_FLIGHT_BYTES.saturating_sub(next_batch_bytes);
        loop {
            if is_aborted(abort_flag) {
                return Ok(false);
            }
            let now = Instant::now();
            self.prune_completed(now);
            if self.in_flight_bytes <= resume_ceiling {
                return Ok(true);
            }

            let mut bytes_if_popped = self.in_flight_bytes;
            let mut target_time = now;
            for slice in &self.in_flight {
                bytes_if_popped = bytes_if_popped.saturating_sub(slice.bytes);
                target_time = slice.finish_at;
                if bytes_if_popped <= resume_ceiling {
                    break;
                }
            }
            let wait = target_time.saturating_duration_since(now);
            if wait.is_zero() {
                continue;
            }
            abortible_sleep(wait, abort_flag)?;
        }
    }

    /// Drain in-flight RX backlog down to zero at shape boundaries (`PU`) or before `PG;`
    /// so any accumulated open-loop clock drift clears completely before the next shape or home settle.
    fn drain_for_sync(&mut self, abort_flag: Option<&AtomicBool>) -> io::Result<bool> {
        let ok = self.wait_for_headroom(REDSAIL_MAX_IN_FLIGHT_BYTES, abort_flag)?;
        if ok {
            self.bytes_since_sync = 0;
        }
        Ok(ok)
    }

    fn commit_sent_bytes(&mut self, mut sent_len: usize) {
        self.bytes_since_sync += sent_len;
        let now = Instant::now();
        self.prune_completed(now);

        while sent_len > 0 {
            let Some(mut front) = self.staged.pop_front() else {
                break;
            };
            if front.bytes <= sent_len {
                sent_len -= front.bytes;
                let wire_dur = self.wire_duration(front.bytes);
                self.wire_cursor = self.wire_cursor.max(now) + wire_dur;
                self.exec_cursor =
                    self.exec_cursor.max(self.wire_cursor) + Duration::from_micros(front.exec_us);
                self.in_flight.push_back(InFlightSlice {
                    bytes: front.bytes,
                    finish_at: self.exec_cursor,
                });
                self.in_flight_bytes += front.bytes;
            } else {
                let prefix_bytes = sent_len;
                front.bytes -= prefix_bytes;
                self.staged.push_front(front);
                let wire_dur = self.wire_duration(prefix_bytes);
                self.wire_cursor = self.wire_cursor.max(now) + wire_dur;
                self.in_flight.push_back(InFlightSlice {
                    bytes: prefix_bytes,
                    finish_at: self.exec_cursor.max(self.wire_cursor),
                });
                self.in_flight_bytes += prefix_bytes;
                sent_len = 0;
            }
        }
        self.max_in_flight_bytes_seen = self.max_in_flight_bytes_seen.max(self.in_flight_bytes);
    }

    fn remaining_exec_time(&mut self) -> Duration {
        let now = Instant::now();
        self.prune_completed(now);
        self.exec_cursor.saturating_duration_since(now)
    }
}

/// Write a slice cleanly with short-write accounting (matches slot 82 write loop).
fn write_chunk_with_retry<W: Write + ?Sized>(
    writer: &mut W,
    data: &[u8],
    short_write_count: &mut usize,
) -> io::Result<()> {
    let mut remaining = data.len();
    let mut offset = 0;
    while remaining > 0 {
        let written = writer.write(&data[offset..offset + remaining])?;
        if written == 0 {
            return Err(io::Error::new(io::ErrorKind::WriteZero, "serial write returned zero bytes"));
        }
        if written < remaining {
            *short_write_count += 1;
            eprintln!("Write Err: {} -> {}", remaining, written);
            if *short_write_count > REDSAIL_MAX_SHORT_WRITES {
                return Err(io::Error::new(
                    io::ErrorKind::BrokenPipe,
                    format!("too many short writes ({} > {})", *short_write_count, REDSAIL_MAX_SHORT_WRITES),
                ));
            }
        }
        offset += written;
        remaining -= written;
    }
    Ok(())
}

/// Expand and regroup HP-GL motion commands into chunks of coordinate pairs.
///
/// Two-phase logic:
/// 1. Split any multi-coord commands into individual pairs
///    `PD412,435,431,468;` → `PD412,435;PD431,468;`
/// 2. Regroup consecutive same-type pairs into chunks of N pairs
///    `PD412,435;PD431,468;PD458,497;` with N=2 → `PD412,435,431,468;PD458,497;`
///
/// The blade stays down between chunks (no `PU` inserted), so long curves
/// can be split safely without pausing.
/// Works for `PD`, `PU`, and `PA` commands.
/// Non-motion commands (`IN`, `PG`, `PA;` without coords) pass through unchanged
/// and break the chunking chain.
pub fn expand_hpgl_commands(commands: &str, max_pairs_per_cmd: usize) -> String {
    let pairs_per_chunk = max_pairs_per_cmd.max(1);
    let mut result = String::with_capacity(commands.len());

    let mut acc_prefix: Option<&str> = None;
    let mut acc_pairs: Vec<(&str, &str)> = Vec::new();

    for raw_cmd in commands.split(';') {
        let cmd = raw_cmd.trim();
        if cmd.is_empty() {
            continue;
        }

        // Try to parse as PD/PU/PA with coordinate pairs
        let parsed: Option<(&str, Vec<(&str, &str)>)> =
            if let Some(rest) = cmd.strip_prefix("PD") {
                parse_motion_pairs("PD", rest)
            } else if let Some(rest) = cmd.strip_prefix("PU") {
                parse_motion_pairs("PU", rest)
            } else if let Some(rest) = cmd.strip_prefix("PA") {
                parse_motion_pairs("PA", rest)
            } else {
                None
            };

        match parsed {
            Some((prefix, pairs)) => {
                if acc_prefix.as_ref() == Some(&prefix) {
                    acc_pairs.extend_from_slice(&pairs);
                } else {
                    // Different prefix: flush accumulated chunks first
                    flush_acc(&mut result, acc_prefix.take(), &mut acc_pairs, pairs_per_chunk);
                    acc_prefix = Some(prefix);
                    acc_pairs = pairs;
                }
                // Flush any full chunks we've accumulated
                while acc_pairs.len() >= pairs_per_chunk {
                    let chunk: Vec<(&str, &str)> = acc_pairs.drain(..pairs_per_chunk).collect();
                    emit_chunk(&mut result, acc_prefix.unwrap(), &chunk);
                }
            }
            None => {
                // Non-motion command: flush accumulator, then pass through
                flush_acc(&mut result, acc_prefix.take(), &mut acc_pairs, pairs_per_chunk);
                result.push_str(cmd);
                result.push(';');
            }
        }
    }

    // Flush any remaining accumulated pairs
    flush_acc(&mut result, acc_prefix.take(), &mut acc_pairs, pairs_per_chunk);

    result
}

/// Parse a motion command's coordinate string into individual (x, y) pairs.
/// Returns `None` if the format is invalid (odd count, non-numeric, empty).
fn parse_motion_pairs<'a>(prefix: &'a str, rest: &'a str) -> Option<(&'a str, Vec<(&'a str, &'a str)>)> {
    let parts: Vec<&str> = rest.split(',').collect();
    if parts.len() >= 2 && parts.len() % 2 == 0 {
        let all_valid = parts
            .iter()
            .all(|p| !p.trim().is_empty() && p.trim().parse::<f64>().is_ok());
        if all_valid {
            let pairs: Vec<(&str, &str)> =
                parts.chunks(2).map(|c| (c[0].trim(), c[1].trim())).collect();
            return Some((prefix, pairs));
        }
    }
    None
}

/// Emit accumulated pairs as chunks of up to `pairs_per_chunk` pairs each.
fn flush_acc(
    result: &mut String,
    prefix: Option<&str>,
    pairs: &mut Vec<(&str, &str)>,
    pairs_per_chunk: usize,
) {
    let Some(prefix) = prefix else {
        return;
    };
    if pairs.is_empty() {
        return;
    }
    let all_pairs: Vec<(&str, &str)> = pairs.drain(..).collect();
    for chunk in all_pairs.chunks(pairs_per_chunk) {
        emit_chunk(result, prefix, chunk);
    }
}

/// Emit a single chunk: `PREFIX,x1,y1,x2,y2,...;`
fn emit_chunk(result: &mut String, prefix: &str, chunk: &[(&str, &str)]) {
    result.push_str(prefix);
    for (pi, (x, y)) in chunk.iter().enumerate() {
        if pi > 0 {
            result.push(',');
        }
        result.push_str(x);
        result.push(',');
        result.push_str(y);
    }
    result.push(';');
}

fn stream_hpgl_to_writer_with_log<W: Write + ?Sized>(
    writer: &mut W,
    commands: &str,
    baud_rate: u32,
    abort_flag: Option<&AtomicBool>,
    progress: Option<&AtomicUsize>,
    machine_speed_mms: f64,
    extra_curve_delay_ms: u64,
    throttle_rx_buffer: bool,
    max_pairs_per_cmd: usize,
    mut on_tx: Option<&mut dyn FnMut(&str)>,
) -> io::Result<bool> {
    // Expand multi-coordinate commands into chords of up to max_pairs_per_cmd pairs before processing.
    let commands = expand_hpgl_commands(commands, max_pairs_per_cmd);
    let total_bytes = commands.len();
    let mut sent_bytes = 0;
    let mut tx_buf: Vec<u8> = Vec::with_capacity(REDSAIL_TX_BATCH_MAX_BYTES * 2);
    let mut saw_pg = false;
    let mut short_write_count: usize = 0;
    // When RX-buffer + wire pacing is active and extra_curve_delay_ms == 0, let RxBufferTracker
    // govern inter-write timing continuously so curves never stall behind an arbitrary 10 ms floor.
    let chunk_pause = if extra_curve_delay_ms > 0 || !throttle_rx_buffer {
        Duration::from_millis(REDSAIL_CHUNK_DELAY_MS + extra_curve_delay_ms)
    } else {
        Duration::ZERO
    };
    let mut tracker = RxBufferTracker::new(machine_speed_mms, baud_rate, total_bytes);

    let flush_batch = |writer: &mut W,
                       tx_buf: &mut Vec<u8>,
                       tracker: &mut RxBufferTracker,
                       sent_bytes: &mut usize,
                       short_write_count: &mut usize,
                       on_tx: &mut Option<&mut dyn FnMut(&str)>,
                       pause: Duration|
     -> io::Result<bool> {
        if tx_buf.is_empty() {
            return Ok(true);
        }
        if throttle_rx_buffer && !tracker.wait_for_headroom(tx_buf.len(), abort_flag)? {
            return Ok(false);
        }
        if is_aborted(abort_flag) {
            return Ok(false);
        }

        let batch_len = tx_buf.len();
        write_chunk_with_retry(writer, tx_buf, short_write_count)?;
        if let Some(cb) = on_tx.as_deref_mut() {
            let chunk_text = String::from_utf8_lossy(tx_buf);
            cb(&chunk_text);
        }
        tx_buf.clear();
        tracker.commit_sent_bytes(batch_len);
        // Drain kernel/USB TX buffer on each 14-byte batch so USB bulk coalescing cannot
        // burst multiple batches back-to-back into Redsail's 64-byte RX RAM.
        let _ = writer.flush();

        *sent_bytes += batch_len;
        if let Some(prog) = progress {
            prog.store((*sent_bytes).min(total_bytes), Ordering::SeqCst);
        }

        if !pause.is_zero() {
            abortible_sleep(pause, abort_flag)?;
        }
        Ok(!is_aborted(abort_flag))
    };

    for raw_cmd in commands.split(';') {
        let cmd = raw_cmd.trim();
        if cmd.is_empty() {
            continue;
        }
        if is_aborted(abort_flag) {
            return Ok(false);
        }
        if cmd == "PG" {
            saw_pg = true;
            // Flush any queued home return (e.g. PU0,0;) and let the carriage finish moving
            // back to Origin before sending PG; so PG; cannot cut off the home return.
            if throttle_rx_buffer {
                if !flush_batch(
                    writer,
                    &mut tx_buf,
                    &mut tracker,
                    &mut sent_bytes,
                    &mut short_write_count,
                    &mut on_tx,
                    Duration::ZERO,
                )? {
                    return Ok(false);
                }
                if !tracker.drain_for_sync(abort_flag)? {
                    return Ok(false);
                }
            }
        }

        // On big jobs, sync the RX buffer back to zero when lifting the blade (PU) between
        // large shapes so open-loop clock drift can never accumulate across the job.
        if throttle_rx_buffer
            && tracker.big_job
            && cmd.starts_with("PU")
            && tracker.bytes_since_sync >= PU_SYNC_BYTES_INTERVAL
        {
            if !flush_batch(
                writer,
                &mut tx_buf,
                &mut tracker,
                &mut sent_bytes,
                &mut short_write_count,
                &mut on_tx,
                Duration::ZERO,
            )? {
                return Ok(false);
            }
            if !tracker.drain_for_sync(abort_flag)? {
                return Ok(false);
            }
        }

        let cmd_len = cmd.len() + 1;
        // Never split an HP-GL command across write boundaries or exceed the batch target.
        if !tx_buf.is_empty() && tx_buf.len() + cmd_len > REDSAIL_TX_BATCH_MAX_BYTES {
            if !flush_batch(
                writer,
                &mut tx_buf,
                &mut tracker,
                &mut sent_bytes,
                &mut short_write_count,
                &mut on_tx,
                chunk_pause,
            )? {
                return Ok(false);
            }
        }

        tx_buf.extend_from_slice(cmd.as_bytes());
        tx_buf.push(b';');
        tracker.stage_command(cmd, cmd_len);

        if tx_buf.len() >= REDSAIL_TX_BATCH_MAX_BYTES {
            if !flush_batch(
                writer,
                &mut tx_buf,
                &mut tracker,
                &mut sent_bytes,
                &mut short_write_count,
                &mut on_tx,
                chunk_pause,
            )? {
                return Ok(false);
            }
        }
    }

    // Explicit end-of-job force flush for any remaining complete commands
    if !flush_batch(
        writer,
        &mut tx_buf,
        &mut tracker,
        &mut sent_bytes,
        &mut short_write_count,
        &mut on_tx,
        Duration::ZERO,
    )? {
        return Ok(false);
    }
    let _ = writer.flush();

    let remaining_exec = if throttle_rx_buffer {
        tracker.remaining_exec_time()
    } else {
        Duration::ZERO
    };
    let tail_wait = if saw_pg {
        remaining_exec.max(Duration::from_millis(REDSAIL_PG_SETTLE_MS))
    } else {
        remaining_exec + Duration::from_millis(100)
    };
    abortible_sleep(tail_wait, abort_flag)?;
    Ok(!is_aborted(abort_flag))
}

/// Sleep for `duration`, but wake up periodically to check `abort_flag`.
/// If the flag is set, returns early (caller should handle emergency halt).
fn abortible_sleep(
    duration: Duration,
    abort_flag: Option<&AtomicBool>,
) -> io::Result<()> {
    let default_abort = AtomicBool::new(false);
    let abort_flag = abort_flag.unwrap_or(&default_abort);
    let chunk = Duration::from_millis(20); // check every 20 ms
    let mut elapsed = Duration::ZERO;
    while elapsed < duration {
        if abort_flag.load(Ordering::SeqCst) {
            return Ok(());
        }
        let remaining = duration - elapsed;
        let step = remaining.min(chunk);
        std::thread::sleep(step);
        elapsed += step;
    }
    Ok(())
}

impl RedsailDevice {

    /// Stream HP-GL commands safely with buffer pacing.
    /// `max_pairs_per_cmd` controls how many coordinate pairs per PD/PU/PA command (1 = single pairs).
    pub fn send_hpgl(
        &mut self,
        commands: &str,
        max_pairs_per_cmd: usize,
    ) -> io::Result<()> {
        let _ = self.send_hpgl_cancellable_paced(
            commands,
            None,
            None,
            DEFAULT_PACER_SPEED_MMS,
            0,
            max_pairs_per_cmd,
        )?;
        Ok(())
    }

    /// Stream HP-GL commands safely with buffer pacing, invoking `on_tx` for each flushed chunk.
    /// `max_pairs_per_cmd` controls how many coordinate pairs per PD/PU/PA command (1 = single pairs).
    pub fn send_hpgl_logged(
        &mut self,
        commands: &str,
        max_pairs_per_cmd: usize,
        on_tx: &mut dyn FnMut(&str),
    ) -> io::Result<()> {
        let _ = self.send_hpgl_cancellable_paced_logged(
            commands,
            None,
            None,
            DEFAULT_PACER_SPEED_MMS,
            0,
            max_pairs_per_cmd,
            on_tx,
        )?;
        Ok(())
    }

    /// Send HP-GL commands **one command per serial write**, splitting on `;`
    /// and **keeping the semicolon** at the end of each command.
    ///
    /// Each semicolon-terminated command is written and flushed individually.
    /// Uses the same [`RxBufferTracker`] pacing as the batched sender so the
    /// plotter's 64-byte RX buffer never overflows: each command's estimated
    /// execution time is tracked and the sender waits for buffer headroom
    /// before writing. Returns `false` if aborted.
    /// `max_pairs_per_cmd` controls how many coordinate pairs per PD/PU/PA command (1 = single pairs).
    pub fn send_hpgl_line_by_line(
        &mut self,
        commands: &str,
        abort_flag: Option<&AtomicBool>,
        progress: Option<&AtomicUsize>,
        machine_speed_mms: f64,
        extra_curve_delay_ms: u64,
        max_pairs_per_cmd: usize,
    ) -> io::Result<bool> {
        let completed = self.send_hpgl_line_by_line_logged(
            commands,
            abort_flag,
            progress,
            machine_speed_mms,
            extra_curve_delay_ms,
            max_pairs_per_cmd,
            &mut |_| {},
        )?;
        Ok(completed)
    }

    /// Like [`Self::send_hpgl_line_by_line`], invoking `on_tx` with each transmitted
    /// HP-GL command immediately after it is written and flushed to the serial wire.
    pub fn send_hpgl_line_by_line_logged(
        &mut self,
        commands: &str,
        abort_flag: Option<&AtomicBool>,
        progress: Option<&AtomicUsize>,
        machine_speed_mms: f64,
        extra_curve_delay_ms: u64,
        max_pairs_per_cmd: usize,
        on_tx: &mut dyn FnMut(&str),
    ) -> io::Result<bool> {
        let throttle_rx_buffer = self.flow_mode != FlowControlMode::Hardware;
        let completed = stream_single_commands_to_writer(
            &mut *self.port,
            commands,
            self.baud_rate,
            abort_flag,
            progress,
            machine_speed_mms,
            extra_curve_delay_ms,
            throttle_rx_buffer,
            max_pairs_per_cmd,
            Some(on_tx),
        )?;
        if !completed {
            self.emergency_halt()?;
        }
        Ok(completed)
    }
}

/// Send HP-GL commands one `;`-terminated command per serial write, using
/// [`RxBufferTracker`] for wire-aware, coordinate-timed RX-buffer lookahead pacing.
fn stream_single_commands_to_writer<W: Write + ?Sized>(
    writer: &mut W,
    commands: &str,
    baud_rate: u32,
    abort_flag: Option<&AtomicBool>,
    progress: Option<&AtomicUsize>,
    machine_speed_mms: f64,
    extra_curve_delay_ms: u64,
    throttle_rx_buffer: bool,
    max_pairs_per_cmd: usize,
    mut on_tx: Option<&mut dyn FnMut(&str)>,
) -> io::Result<bool> {
    // Expand multi-coordinate commands before processing.
    let commands = expand_hpgl_commands(commands, max_pairs_per_cmd);
    let total_bytes = commands.len();
    let mut sent_bytes = 0;
    let mut saw_pg = false;
    let mut short_write_count: usize = 0;
    let extra_pause = Duration::from_millis(extra_curve_delay_ms);
    let mut tracker = RxBufferTracker::new(machine_speed_mms, baud_rate, total_bytes);

    for raw_cmd in commands.split(';') {
        let cmd = raw_cmd.trim();
        if cmd.is_empty() {
            continue;
        }
        if is_aborted(abort_flag) {
            return Ok(false);
        }
        if cmd == "PG" {
            saw_pg = true;
            if throttle_rx_buffer && !tracker.drain_for_sync(abort_flag)? {
                return Ok(false);
            }
        }

        if throttle_rx_buffer
            && tracker.big_job
            && cmd.starts_with("PU")
            && tracker.bytes_since_sync >= PU_SYNC_BYTES_INTERVAL
            && !tracker.drain_for_sync(abort_flag)?
        {
            return Ok(false);
        }

        // Re-append the semicolon that `split(';')` removed, keeping `;` at end of line.
        let mut cmd_with_semi = String::with_capacity(cmd.len() + 1);
        cmd_with_semi.push_str(cmd);
        cmd_with_semi.push(';');
        let cmd_len = cmd_with_semi.len();

        // Wait for RX buffer headroom before sending this command.
        if throttle_rx_buffer && !tracker.wait_for_headroom(cmd_len, abort_flag)? {
            return Ok(false);
        }
        if is_aborted(abort_flag) {
            return Ok(false);
        }

        write_chunk_with_retry(writer, cmd_with_semi.as_bytes(), &mut short_write_count)?;

        if let Some(cb) = on_tx.as_deref_mut() {
            cb(&cmd_with_semi);
        }

        tracker.stage_command(cmd, cmd_len);
        tracker.commit_sent_bytes(cmd_len);

        sent_bytes += cmd_len;
        if let Some(prog) = progress {
            prog.store(sent_bytes.min(total_bytes), Ordering::SeqCst);
        }

        if !extra_pause.is_zero() {
            abortible_sleep(extra_pause, abort_flag)?;
        }
    }

    let _ = writer.flush();

    let remaining_exec = if throttle_rx_buffer {
        tracker.remaining_exec_time()
    } else {
        Duration::ZERO
    };
    let tail_wait = if saw_pg {
        remaining_exec.max(Duration::from_millis(REDSAIL_PG_SETTLE_MS))
    } else {
        remaining_exec + Duration::from_millis(100)
    };
    abortible_sleep(tail_wait, abort_flag)?;

    Ok(!is_aborted(abort_flag))
}

/// Information about a detected serial or USB port
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct DetectedPort {
    pub name: String,
    pub description: String,
    pub is_likely_cutter: bool,
}

/// Enumerate all available serial ports on the system (deduplicated and prioritized)
pub fn list_ports() -> Vec<DetectedPort> {
    let mut results = Vec::new();
    if let Ok(ports) = serialport::available_ports() {
        for p in ports {
            let (desc, likely) = match p.port_type {
                SerialPortType::UsbPort(usb) => {
                    let vid = usb.vid;
                    let pid = usb.pid;
                    let mfg = usb.manufacturer.unwrap_or_default();
                    let prod = usb.product.unwrap_or_default();
                    let desc = format!("USB [VID:{:04x} PID:{:04x}] {} {}", vid, pid, mfg, prod).trim().to_string();
                    // SKILL.md: Redsail uses FTDI USB-Serial VID=0x0403, PID=0x6001 (never CH375)
                    let is_cutter = vid == 0x0403 && pid == 0x6001;
                    (desc, is_cutter)
                }
                SerialPortType::PciPort => ("PCI Serial Port".to_string(), false),
                SerialPortType::BluetoothPort => ("Bluetooth Port".to_string(), false),
                SerialPortType::Unknown => ("Standard Serial Port".to_string(), false),
            };

            // Deduplicate by port_name to avoid repeated device entries
            if !results.iter().any(|existing: &DetectedPort| existing.name == p.port_name) {
                results.push(DetectedPort {
                    name: p.port_name,
                    description: desc,
                    is_likely_cutter: likely,
                });
            }
        }
    }

    // Sort so likely cutters appear first, followed alphabetically by device name
    results.sort_by(|a, b| {
        b.is_likely_cutter
            .cmp(&a.is_likely_cutter)
            .then_with(|| a.name.cmp(&b.name))
    });

    results
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::time::Instant;

    struct ChunkRecorder {
        writes: Vec<Vec<u8>>,
        flushes: usize,
    }

    impl Write for ChunkRecorder {
        fn write(&mut self, buf: &[u8]) -> io::Result<usize> {
            self.writes.push(buf.to_vec());
            Ok(buf.len())
        }
        fn flush(&mut self) -> io::Result<()> {
            self.flushes += 1;
            Ok(())
        }
    }

    #[test]
    fn test_stream_hpgl_preserves_command_boundaries_within_rx_limit() {
        let mut hpgl = String::from("IN;PA;PU;");
        for i in 0..20 {
            hpgl.push_str(&format!("PD{},100;", 100 + i * 20));
        }
        hpgl.push_str("PU0,0;");

        let mut rec = ChunkRecorder { writes: Vec::new(), flushes: 0 };
        let ok = stream_hpgl_to_writer_with_log(&mut rec, &hpgl, 38400, None, None, 200.0, 0, true, 1, None).unwrap();
        assert!(ok);
        assert!(rec.writes.len() >= 4);
        for w in &rec.writes {
            assert!(
                w.len() <= REDSAIL_TX_BATCH_MAX_BYTES,
                "batch exceeded 32-byte limit: {} bytes",
                w.len()
            );
            assert_eq!(w.last().copied(), Some(b';'), "batch must never split a command");
        }
        assert!(rec.flushes >= 1);
        let combined: Vec<u8> = rec.writes.into_iter().flatten().collect();
        assert_eq!(String::from_utf8(combined).unwrap(), hpgl);
    }

    #[test]
    fn test_rx_buffer_tracker_never_exceeds_48_bytes_in_flight() {
        let mut tracker = RxBufferTracker::new(35.0, 9600, 500);
        for i in 0..40 {
            let cmd = format!("PD{},100", 100 + i * 12);
            let cmd_len = cmd.len() + 1;
            assert!(tracker.wait_for_headroom(cmd_len, None).unwrap());
            tracker.stage_command(&cmd, cmd_len);
            tracker.commit_sent_bytes(cmd_len);
        }
        assert!(
            tracker.max_in_flight_bytes_seen <= REDSAIL_MAX_IN_FLIGHT_BYTES,
            "in-flight RX buffer exceeded safe ceiling ({} > {})",
            tracker.max_in_flight_bytes_seen,
            REDSAIL_MAX_IN_FLIGHT_BYTES
        );
    }

    #[test]
    fn test_stream_hpgl_curve_uses_constant_10ms_chunk_pacing_without_motion_stalls() {
        let mut hpgl = String::from("IN;PA;PU;PU400,400;");
        for i in 1..=30 {
            hpgl.push_str(&format!("PD{},400;", 400 + i * 40));
        }
        // Omit PG; so tail_wait only waits remaining_exec + 100 ms
        let mut rec = ChunkRecorder { writes: Vec::new(), flushes: 0 };
        let t0 = Instant::now();
        let ok = stream_hpgl_to_writer_with_log(&mut rec, &hpgl, 9600, None, None, 200.0, 0, true, 1, None).unwrap();
        let elapsed = t0.elapsed();
        assert!(ok);
        assert!(rec.writes.len() >= 5);
        // Physical execution at conservative curve speed (30 mm/s) + IN + tail (~1.4s);
        // must finish without multi-second per-segment stalls.
        assert!(
            elapsed < Duration::from_millis(2400),
            "curve streaming took too long ({:?}) — mid-curve stalls detected",
            elapsed
        );
    }

    #[test]
    fn test_stream_hpgl_extra_curve_delay_applies_per_chunk() {
        let mut hpgl = String::from("IN;PA;PU;");
        for i in 0..25 {
            hpgl.push_str(&format!("PD{},100;", 100 + i * 20));
        }
        let mut rec = ChunkRecorder { writes: Vec::new(), flushes: 0 };
        let t0 = Instant::now();
        let ok = stream_hpgl_to_writer_with_log(&mut rec, &hpgl, 38400, None, None, 200.0, 15, true, 1, None).unwrap();
        let elapsed = t0.elapsed();
        assert!(ok);
        let full_chunks = rec.writes.len().saturating_sub(1) as u64;
        assert!(full_chunks >= 3);
        let min_expected = Duration::from_millis(full_chunks * (REDSAIL_CHUNK_DELAY_MS + 15) + 80);
        assert!(
            elapsed >= min_expected,
            "expected at least {:?} with extra delay, got {:?}",
            min_expected,
            elapsed
        );
    }

    #[test]
    fn test_stream_hpgl_aborts_promptly() {
        let mut hpgl = String::from("IN;PA;PU;");
        for i in 0..50 {
            hpgl.push_str(&format!("PD{},100;", 100 + i * 20));
        }
        hpgl.push_str("PU0,0;PG;");
        let abort = AtomicBool::new(true);
        let mut rec = ChunkRecorder { writes: Vec::new(), flushes: 0 };
        let ok = stream_hpgl_to_writer_with_log(&mut rec, &hpgl, 9600, Some(&abort), None, 25.0, 0, true, 1, None).unwrap();
        assert!(!ok);
        assert!(rec.writes.is_empty());
    }

    #[test]
    fn test_rx_buffer_tracker_caps_in_flight_bytes_and_waits_at_end() {
        // Long cuts at slow speed (50 mm/s) must never exceed ~128 bytes in flight nor return before cutting finishes
        let mut hpgl = String::from("IN;PA;PU;PU0,0;");
        for i in 1..=20 {
            // 2.5 mm per segment = 50 ms per segment at 50 mm/s (~200 bytes total)
            hpgl.push_str(&format!("PD{},0;", i * 100));
        }
        let mut rec = ChunkRecorder { writes: Vec::new(), flushes: 0 };
        let t0 = Instant::now();
        let ok = stream_hpgl_to_writer_with_log(&mut rec, &hpgl, 9600, None, None, 50.0, 0, true, 1, None).unwrap();
        let elapsed = t0.elapsed();
        assert!(ok);
        // 50 mm at 50 mm/s = 1000 ms + 80 ms IN + 15 ms drop + 100 ms tail >= 1100 ms
        assert!(
            elapsed >= Duration::from_millis(1100),
            "expected paced completion wait for slow cuts, finished too early in {:?}",
            elapsed
        );
    }

    #[test]
    fn test_rx_buffer_tracker_inter_shape_pu_uses_rapid_travel_without_multi_second_wait() {
        // Shape 1 at (10,10), long 100mm PU jump to Shape 2 at (110,10) at slow cut speed (25 mm/s).
        // With rapid PU travel (>=100 mm/s) and tight dwells, the jump takes <= ~1s, not 4+ seconds.
        let mut hpgl = String::from("IN;PA;PU;PU400,400;PD600,400;");
        // Jump 100mm to Shape 2 + several short segments (> 128 bytes total so wait_for_headroom triggers)
        hpgl.push_str("PU4600,400;");
        for i in 1..=12 {
            hpgl.push_str(&format!("PD{},400;", 4600 + i * 20));
        }
        let mut rec = ChunkRecorder { writes: Vec::new(), flushes: 0 };
        let t0 = Instant::now();
        let ok = stream_hpgl_to_writer_with_log(&mut rec, &hpgl, 9600, None, None, 25.0, 0, true, 1, None).unwrap();
        let elapsed = t0.elapsed();
        assert!(ok);
        assert!(
            elapsed < Duration::from_millis(2400),
            "inter-shape PU transition waited too long ({:?})",
            elapsed
        );
    }

    #[test]
    fn test_stream_hpgl_logged_emits_every_transmitted_chunk() {
        let hpgl = "IN;PA;PU;PU400,400;PD600,400;PD600,600;PD400,600;PD400,400;PU0,0;PG;";
        let mut rec = ChunkRecorder { writes: Vec::new(), flushes: 0 };
        let mut chunks: Vec<String> = Vec::new();
        let ok = stream_hpgl_to_writer_with_log(
            &mut rec,
            hpgl,
            9600,
            None,
            None,
            25.0,
            0,
            false,
            1,
            Some(&mut |chunk| chunks.push(chunk.to_string())),
        )
        .unwrap();
        assert!(ok);
        assert_eq!(chunks.len(), rec.writes.len());
        assert_eq!(chunks.concat(), hpgl);
    }

    #[test]
    fn test_rx_buffer_tracker_scales_pu_travel_at_low_speed_and_caps_high_speed_cuts() {
        let mut low = RxBufferTracker::new(10.0, 9600, 500);
        low.stage_command("PU4000,0", 9); // 100 mm jump at 10 mm/s -> travel = 40 mm/s -> 2_500_000 us
        let low_pu_us = low.staged.back().unwrap().exec_us;
        assert!(
            low_pu_us >= 1_900_000,
            "expected low-speed 100mm PU travel to pace conservatively (>= 1.9s), got {} us",
            low_pu_us
        );

        let mut paced = RxBufferTracker::new(75.0, 38400, 500);
        paced.stage_command("PU0,0", 6);
        paced.stage_command("PD3000,0", 9); // 75 mm cut at 75 mm/s -> 1_000_000 us + drop + overhead
        let paced_pd_us = paced.staged.back().unwrap().exec_us;
        assert!(
            (1_010_000..1_040_000).contains(&paced_pd_us),
            "expected 75 mm/s 75mm PD cut to pace around ~1.017 s, got {} us",
            paced_pd_us
        );

        let mut extreme = RxBufferTracker::new(500.0, 38400, 500);
        extreme.stage_command("PU0,0", 6);
        extreme.stage_command("PD3600,0", 9); // 90 mm cut at 500 -> capped at 90 mm/s (~1.017 s)
        let extreme_pd_us = extreme.staged.back().unwrap().exec_us;
        assert!(
            (1_010_000..1_050_000).contains(&extreme_pd_us),
            "expected extreme 500 mm/s PD cut to cap safely at 90 mm/s (~1.017 s), got {} us",
            extreme_pd_us
        );
    }

    #[test]
    fn test_rx_buffer_tracker_honors_app_pacing_and_smooth_dense_curves() {
        // 80 mm/s must pace 40 mm cut at ~500 ms (not throttled to 30 mm/s = 1333 ms).
        let mut fast = RxBufferTracker::new(80.0, 38400, 500);
        fast.stage_command("PU0,0", 6);
        fast.stage_command("PD1600,0", 9); // 40 mm at 80 mm/s = 500_000 us + 15_000 drop + 2_500
        let fast_us = fast.staged.back().unwrap().exec_us;
        assert!(
            (510_000..=525_000).contains(&fast_us),
            "expected 40mm at 80 mm/s to pace around ~517 ms, got {} us",
            fast_us
        );

        // Dense 0.2 mm curve segments at 60 mm/s: 3.33 ms + 2.5 ms overhead (never floored to 10 ms).
        let mut curve = RxBufferTracker::new(60.0, 38400, 500);
        curve.stage_command("PU0,0", 6);
        curve.stage_command("PD8,0", 6); // first drop + 0.2 mm
        curve.stage_command("PD16,0", 7); // steady-state 0.2 mm cut
        let seg_us = curve.staged.back().unwrap().exec_us;
        assert!(
            seg_us < 7_000,
            "dense 0.2mm segment at 60 mm/s was artificially floored ({} us >= 7000 us)",
            seg_us
        );

        // Multi-chord U-turn back to origin must sum all chord segments, not zero out.
        let mut chord = RxBufferTracker::new(50.0, 38400, 500);
        chord.stage_command("PU0,0", 6);
        chord.stage_command("PD400,0,400,400,0,400,0,0", 26); // 4 * 10mm = 40mm square loop -> ~800ms
        let loop_us = chord.staged.back().unwrap().exec_us;
        assert!(
            loop_us >= 800_000,
            "multi-chord closed loop should sum all segment distances (>= 800ms), got {} us",
            loop_us
        );
    }

    #[test]
    fn test_rx_buffer_tracker_caps_big_jobs_and_syncs_at_pu() {
        // Big jobs (>1500 bytes) cap sustained cut pacing at MAX_BIG_JOB_CUT_SPEED_MMS (80 mm/s)
        // and add corner decel overhead so multi-kilobyte jobs never overflow RX and stall mid-cut.
        let mut big = RxBufferTracker::new(75.0, 38400, 4000);
        big.stage_command("PU0,0", 6);
        big.stage_command("PD3000,0", 9); // 75 mm at 75 mm/s (1_000_000 + drop + 3500 overhead)
        let big_pd_us = big.staged.back().unwrap().exec_us;
        assert!(
            (1_010_000..1_040_000).contains(&big_pd_us),
            "big job must honor 75 mm/s pacing (~1.018s for 75mm), got {} us",
            big_pd_us
        );

        let mut extreme_big = RxBufferTracker::new(500.0, 38400, 4000);
        extreme_big.stage_command("PU0,0", 6);
        extreme_big.stage_command("PD3000,0", 9); // 75 mm at 500 -> capped at 75 mm/s (~1.018s)
        let extreme_pd_us = extreme_big.staged.back().unwrap().exec_us;
        assert!(
            (1_010_000..1_050_000).contains(&extreme_pd_us),
            "big job must cap extreme speeds safely at 75 mm/s (~1.018s for 75mm), got {} us",
            extreme_pd_us
        );

        // Short 1 mm chords on big jobs must stay capped at <= 40 mm/s (>= 25 ms + overhead).
        let mut big_chord = RxBufferTracker::new(75.0, 38400, 4000);
        big_chord.stage_command("PU0,0", 6);
        big_chord.stage_command("PD40,0", 7); // first drop + 1 mm
        big_chord.stage_command("PD80,0", 7); // steady 1 mm chord -> 25 ms + 3.5 ms
        let chord_us = big_chord.staged.back().unwrap().exec_us;
        assert!(
            chord_us >= 28_000,
            "short 1 mm big-job chord must cap <= 40 mm/s (>= 28 ms), got {} us",
            chord_us
        );

        // PU sync resets bytes_since_sync without dropping commands across big multi-shape jobs.
        let mut hpgl = String::from("IN;PA;PU;PU0,0;");
        for i in 1..=120 {
            hpgl.push_str(&format!("PD{},100;", i * 10)); // ~1080 B (>1024)
        }
        hpgl.push_str("PU1500,200;");
        for i in 1..=80 {
            hpgl.push_str(&format!("PD{},200;", 1500 + i * 10));
        }
        hpgl.push_str("PU0,0;PG;");
        assert!(hpgl.len() > BIG_JOB_THRESHOLD_BYTES);
        let mut rec = ChunkRecorder { writes: Vec::new(), flushes: 0 };
        let t0 = Instant::now();
        let ok = stream_hpgl_to_writer_with_log(&mut rec, &hpgl, 38400, None, None, 80.0, 0, true, 1, None).unwrap();
        assert!(ok);
        assert!(t0.elapsed() >= Duration::from_millis(2000));
        let combined: Vec<u8> = rec.writes.into_iter().flatten().collect();
        assert_eq!(String::from_utf8(combined).unwrap(), hpgl);
    }

    #[test]
    fn test_rx_buffer_tracker_adds_corner_decel_on_sharp_turns_only_and_isolates_pg() {
        let mut tracker = RxBufferTracker::new(75.0, 38400, 4000);
        tracker.stage_command("PU0,0", 6);
        tracker.stage_command("PD400,0", 8); // 10 mm +X (first move)
        tracker.stage_command("PD800,0", 8); // 10 mm collinear +X (smooth, dot = 1.0)
        let straight_us = tracker.staged.back().unwrap().exec_us;
        tracker.stage_command("PD800,400", 10); // 10 mm 90-deg +Y corner (dot = 0.0 -> +15 ms)
        let corner_us = tracker.staged.back().unwrap().exec_us;
        assert!(
            corner_us >= straight_us + 15_000,
            "expected 90-deg turn to include >= 15 ms corner decel (straight {} us vs corner {} us)",
            straight_us,
            corner_us
        );

        // PG; must flush and wait for PU0,0; to complete before arriving on the wire.
        let hpgl = "IN;PA;PU;PU400,0;PD800,0;PU0,0;PG;";
        let mut rec = ChunkRecorder { writes: Vec::new(), flushes: 0 };
        let ok = stream_hpgl_to_writer_with_log(&mut rec, hpgl, 38400, None, None, 75.0, 0, true, 1, None).unwrap();
        assert!(ok);
        assert_eq!(rec.writes.last().unwrap(), b"PG;");
        let combined: Vec<u8> = rec.writes.into_iter().flatten().collect();
        assert_eq!(String::from_utf8(combined).unwrap(), hpgl);
    }

    #[test]
    fn test_dense_curve_streams_smoothly_at_high_app_pacing_without_10ms_stalls() {
        // 60 segments x 0.25 mm = 15 mm total at 60 mm/s (~250 ms cut + ~80 ms IN + ~100 ms tail ~ 450 ms).
        // With the old 10 ms/segment floor + 10 ms chunk delay, this would take > 900 ms.
        let mut hpgl = String::from("IN;PA;PU;PU0,0;");
        for i in 1..=60 {
            hpgl.push_str(&format!("PD{},0;", i * 10));
        }
        let mut rec = ChunkRecorder { writes: Vec::new(), flushes: 0 };
        let t0 = Instant::now();
        let ok = stream_hpgl_to_writer_with_log(&mut rec, &hpgl, 38400, None, None, 60.0, 0, true, 1, None).unwrap();
        let elapsed = t0.elapsed();
        assert!(ok);
        assert!(
            elapsed < Duration::from_millis(750),
            "60-segment dense curve at 60 mm/s stalled ({:?} >= 750 ms)",
            elapsed
        );
    }

    #[test]
    fn test_send_hpgl_line_by_line_keeps_semicolon_and_splits_each_command() {
        struct LineRecorder {
            writes: Vec<Vec<u8>>,
        }
        impl Write for LineRecorder {
            fn write(&mut self, buf: &[u8]) -> io::Result<usize> {
                self.writes.push(buf.to_vec());
                Ok(buf.len())
            }
            fn flush(&mut self) -> io::Result<()> {
                Ok(())
            }
        }

        let hpgl = "IN;PA;PU;PD100,200;PU0,0;PG;";
        let mut rec = LineRecorder { writes: Vec::new() };
        let ok = stream_single_commands_to_writer(&mut rec, hpgl, 9600, None, None, 25.0, 0, true, 1, None).unwrap();
        assert!(ok, "line-by-line send should complete");

        // Each command must be a separate write, ending with `;`
        assert_eq!(rec.writes.len(), 6, "expected 6 separate writes (one per command)");
        for w in &rec.writes {
            assert_eq!(w.last(), Some(&b';'), "every write must end with `;`");
        }

        // Combined output must equal the original HP-GL (semicolons preserved)
        let combined: Vec<u8> = rec.writes.into_iter().flatten().collect();
        assert_eq!(
            String::from_utf8(combined).unwrap(),
            hpgl,
            "combined output must match original HP-GL exactly"
        );
    }

    #[test]
    fn test_send_hpgl_line_by_line_skips_empty_segments() {
        struct LineRecorder {
            writes: Vec<Vec<u8>>,
        }
        impl Write for LineRecorder {
            fn write(&mut self, buf: &[u8]) -> io::Result<usize> {
                self.writes.push(buf.to_vec());
                Ok(buf.len())
            }
            fn flush(&mut self) -> io::Result<()> {
                Ok(())
            }
        }

        // Leading/trailing/double semicolons produce empty segments that must be skipped.
        let hpgl = ";;IN;PA;;PU;";
        let mut rec = LineRecorder { writes: Vec::new() };
        let ok = stream_single_commands_to_writer(&mut rec, hpgl, 9600, None, None, 25.0, 0, true, 1, None).unwrap();
        assert!(ok);

        assert_eq!(rec.writes.len(), 3, "expected 3 writes for 3 non-empty commands");
        for w in &rec.writes {
            assert_eq!(w.last(), Some(&b';'), "every write must end with `;`");
        }
        let combined_bytes: Vec<u8> = rec.writes.into_iter().flatten().collect();
        let combined = String::from_utf8(combined_bytes).unwrap();
        assert_eq!(combined, "IN;PA;PU;");
    }

    #[test]
    fn test_expand_hpgl_commands_multi_coord_pd() {
        let input = "PD412,435,431,468,458,497,492,521,531,538,574,547;";
        let expanded = expand_hpgl_commands(input, 1);
        assert_eq!(
            expanded,
            "PD412,435;PD431,468;PD458,497;PD492,521;PD531,538;PD574,547;"
        );
    }

    #[test]
    fn test_expand_hpgl_commands_multi_coord_pu() {
        let input = "PU100,200,300,400;";
        let expanded = expand_hpgl_commands(input, 1);
        assert_eq!(expanded, "PU100,200;PU300,400;");
    }

    #[test]
    fn test_expand_hpgl_commands_single_coord_passes_through() {
        let input = "IN;PA;PU;PD100,200;PG;";
        let expanded = expand_hpgl_commands(input, 1);
        assert_eq!(expanded, "IN;PA;PU;PD100,200;PG;");
    }

    #[test]
    fn test_expand_hpgl_commands_mixed() {
        let input = "IN;PD412,435,431,468;PG;";
        let expanded = expand_hpgl_commands(input, 1);
        assert_eq!(expanded, "IN;PD412,435;PD431,468;PG;");
    }

    #[test]
    fn test_expand_hpgl_commands_invalid_numbers_passes_through() {
        let input = "PDabc,def;";
        let expanded = expand_hpgl_commands(input, 1);
        assert_eq!(expanded, "PDabc,def;");
    }

    #[test]
    fn test_expand_hpgl_commands_odd_count_passes_through() {
        let input = "PD100,200,300;";
        let expanded = expand_hpgl_commands(input, 1);
        assert_eq!(expanded, "PD100,200,300;");
    }

    #[test]
    fn test_expand_hpgl_commands_multi_chord_pairs_of_2() {
        let input = "PD412,435,431,468,458,497,492,521;";
        let expanded = expand_hpgl_commands(input, 2);
        assert_eq!(
            expanded,
            "PD412,435,431,468;PD458,497,492,521;"
        );
    }

    #[test]
    fn test_expand_hpgl_commands_multi_chord_pairs_of_3() {
        let input = "PD412,435,431,468,458,497,492,521,531,538;";
        let expanded = expand_hpgl_commands(input, 3);
        assert_eq!(
            expanded,
            "PD412,435,431,468,458,497;PD492,521,531,538;"
        );
    }

    #[test]
    fn test_expand_hpgl_commands_multi_chord_pairs_of_6() {
        // Exactly 6 pairs = 1 chunk, no split needed
        let input = "PD412,435,431,468,458,497,492,521,531,538,574,547;";
        let expanded = expand_hpgl_commands(input, 6);
        assert_eq!(expanded, input);
    }

    #[test]
    fn test_expand_hpgl_commands_multi_chord_pairs_of_6_splits_7_pairs() {
        // 7 pairs with chunk size 6 → 6 pairs + 1 pair
        let input = "PD412,435,431,468,458,497,492,521,531,538,574,547,600,610;";
        let expanded = expand_hpgl_commands(input, 6);
        assert_eq!(
            expanded,
            "PD412,435,431,468,458,497,492,521,531,538,574,547;PD600,610;"
        );
    }

    #[test]
    fn test_expand_hpgl_commands_multi_chord_remainder() {
        // 5 pairs with chunk size 2 → 2 + 2 + 1
        let input = "PD1,2,3,4,5,6,7,8,9,10;";
        let expanded = expand_hpgl_commands(input, 2);
        assert_eq!(expanded, "PD1,2,3,4;PD5,6,7,8;PD9,10;");
    }

    #[test]
    fn test_expand_hpgl_commands_multi_chord_single_pair_passes_through() {
        let input = "PD100,200;";
        let expanded = expand_hpgl_commands(input, 3);
        assert_eq!(expanded, "PD100,200;");
    }

    #[test]
    fn test_expand_hpgl_commands_multi_chord_non_motion_passes_through() {
        let input = "IN;PG;";
        let expanded = expand_hpgl_commands(input, 3);
        assert_eq!(expanded, "IN;PG;");
    }

    #[test]
    fn test_expand_hpgl_commands_combine_consecutive_singles() {
        // SVG export produces single pairs; combine them into chunks
        let input = "PD412,435;PD431,468;PD458,497;PD492,521;";
        let expanded = expand_hpgl_commands(input, 2);
        assert_eq!(
            expanded,
            "PD412,435,431,468;PD458,497,492,521;"
        );
    }

    #[test]
    fn test_expand_hpgl_commands_combine_svg_style() {
        // SVG-style single pairs combined into chunks of 3
        let input = "PD412,435;PD431,468;PD458,497;PD492,521;PD531,538;PD574,547;";
        let expanded = expand_hpgl_commands(input, 3);
        assert_eq!(
            expanded,
            "PD412,435,431,468,458,497;PD492,521,531,538,574,547;"
        );
    }

    #[test]
    fn test_expand_hpgl_commands_combine_non_motion_breaks_chain() {
        // Non-motion command between motion commands breaks the chain
        let input = "IN;PD412,435;PD431,468;PG;PD492,521;";
        let expanded = expand_hpgl_commands(input, 2);
        assert_eq!(
            expanded,
            "IN;PD412,435,431,468;PG;PD492,521;"
        );
    }

    #[test]
    fn test_expand_hpgl_commands_combine_different_prefixes_dont_merge() {
        // PD and PU don't merge even if adjacent
        let input = "PD100,200;PU300,400;";
        let expanded = expand_hpgl_commands(input, 2);
        assert_eq!(expanded, "PD100,200;PU300,400;");
    }
}
