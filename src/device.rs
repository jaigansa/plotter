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
    ) -> io::Result<bool> {
        self.send_hpgl_cancellable_paced_inner(
            commands,
            abort_flag,
            progress,
            machine_speed_mms,
            extra_curve_delay_ms,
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
        on_tx: &mut dyn FnMut(&str),
    ) -> io::Result<bool> {
        self.send_hpgl_cancellable_paced_inner(
            commands,
            abort_flag,
            progress,
            machine_speed_mms,
            extra_curve_delay_ms,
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
            on_tx,
        )?;
        if !completed {
            self.emergency_halt()?;
        }
        Ok(completed)
    }
}

const REDSAIL_TX_CHUNK_BYTES: usize = 64;
const REDSAIL_CHUNK_DELAY_MS: u64 = 10;
const REDSAIL_PG_SETTLE_MS: u64 = 2000;
const REDSAIL_MAX_SHORT_WRITES: usize = 10;
/// Keep 64–128 bytes (~6–12 commands) buffered in the plotter so curves never pause,
/// while preventing small RX buffers from overflowing when FlowControl::None is used.
const REDSAIL_RESUME_IN_FLIGHT_BYTES: usize = 64;
const DEFAULT_PACER_SPEED_MMS: f64 = 25.0;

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

/// Estimates plotter motion execution times and tracks unexecuted bytes in the plotter's
/// RX buffer using wall-clock time (`Instant`). Unlike per-command pre-sleeps, this keeps
/// `~96–160` bytes ahead during curves (zero stalls) while capping buffer backlog so long or
/// slow jobs never overflow the plotter's receive buffer.
struct RxBufferTracker {
    machine_speed_mms: f64,
    last_x_mm: f64,
    last_y_mm: f64,
    pen_is_down: bool,
    staged: VecDeque<StagedCmd>,
    in_flight: VecDeque<InFlightSlice>,
    in_flight_bytes: usize,
    cursor_time: Instant,
}

impl RxBufferTracker {
    fn new(machine_speed_mms: f64) -> Self {
        Self {
            machine_speed_mms: machine_speed_mms.clamp(5.0, 400.0),
            last_x_mm: 0.0,
            last_y_mm: 0.0,
            pen_is_down: false,
            staged: VecDeque::new(),
            in_flight: VecDeque::new(),
            in_flight_bytes: 0,
            cursor_time: Instant::now(),
        }
    }

    fn stage_command(&mut self, cmd: &str, cmd_bytes: usize) {
        // Redsail stepper planner decelerates on corners/curves and cannot sustain >45 mm/s
        // effective throughput without overflowing its RX buffer when FlowControl::None is used.
        // Pen-up rapid travel scales with panel speed so low speeds never overrun multi-shape jumps.
        let cut_speed_mms = self.machine_speed_mms.min(45.0);
        let travel_speed_mms = (self.machine_speed_mms * 5.0).clamp(20.0, 140.0);
        let exec_us = if cmd == "IN" {
            self.pen_is_down = false;
            self.last_x_mm = 0.0;
            self.last_y_mm = 0.0;
            50_000
        } else if cmd == "PG" {
            self.pen_is_down = false;
            20_000
        } else if cmd == "PU" {
            let lift_us = if self.pen_is_down { 15_000 } else { 0 };
            self.pen_is_down = false;
            lift_us + 10_000
        } else if cmd == "PD" {
            let drop_us = if !self.pen_is_down { 15_000 } else { 0 };
            self.pen_is_down = true;
            drop_us + 10_000
        } else if let Some(coords) = cmd.strip_prefix("PU") {
            let lift_us = if self.pen_is_down { 15_000 } else { 0 };
            self.pen_is_down = false;
            let dist = self.update_coords(coords);
            let move_us = ((dist / travel_speed_mms) * 1_000_000.0).round() as u64;
            lift_us + move_us
        } else if let Some(coords) = cmd.strip_prefix("PD") {
            let drop_us = if !self.pen_is_down { 15_000 } else { 0 };
            self.pen_is_down = true;
            let dist = self.update_coords(coords);
            let move_us = ((dist / cut_speed_mms) * 1_000_000.0).round() as u64;
            drop_us + move_us
        } else {
            10_000
        };

        self.staged.push_back(StagedCmd {
            bytes: cmd_bytes,
            exec_us,
        });
    }

    fn update_coords(&mut self, coords: &str) -> f64 {
        if let Some((xs, ys)) = coords.split_once(',')
            && let (Ok(x), Ok(y)) = (xs.parse::<f64>(), ys.parse::<f64>())
        {
            let target_x = x / 40.0;
            let target_y = y / 40.0;
            let dist = (target_x - self.last_x_mm).hypot(target_y - self.last_y_mm);
            self.last_x_mm = target_x;
            self.last_y_mm = target_y;
            dist
        } else {
            0.0
        }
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

    /// Sleep only if more than `REDSAIL_RESUME_IN_FLIGHT_BYTES` (96 bytes) are still
    /// queued inside the plotter, ensuring `<= 160` bytes max in flight and `>= 96` bytes
    /// remaining in the plotter when throttled.
    fn wait_for_headroom(&mut self, abort_flag: Option<&AtomicBool>) -> io::Result<bool> {
        loop {
            if is_aborted(abort_flag) {
                return Ok(false);
            }
            let now = Instant::now();
            self.prune_completed(now);
            if self.in_flight_bytes <= REDSAIL_RESUME_IN_FLIGHT_BYTES {
                return Ok(true);
            }

            let mut bytes_if_popped = self.in_flight_bytes;
            let mut target_time = now;
            for slice in &self.in_flight {
                bytes_if_popped = bytes_if_popped.saturating_sub(slice.bytes);
                target_time = slice.finish_at;
                if bytes_if_popped <= REDSAIL_RESUME_IN_FLIGHT_BYTES {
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

    fn commit_sent_bytes(&mut self, mut sent_len: usize) {
        let now = Instant::now();
        self.prune_completed(now);

        while sent_len > 0 {
            let Some(mut front) = self.staged.pop_front() else {
                break;
            };
            if front.bytes <= sent_len {
                sent_len -= front.bytes;
                self.cursor_time = self.cursor_time.max(now) + Duration::from_micros(front.exec_us);
                self.in_flight.push_back(InFlightSlice {
                    bytes: front.bytes,
                    finish_at: self.cursor_time,
                });
                self.in_flight_bytes += front.bytes;
            } else {
                // Command straddles a chunk boundary: count sent prefix bytes now and keep
                // execution duration attached to the remaining suffix until it arrives.
                let prefix_bytes = sent_len;
                front.bytes -= prefix_bytes;
                self.staged.push_front(front);
                self.in_flight.push_back(InFlightSlice {
                    bytes: prefix_bytes,
                    finish_at: self.cursor_time.max(now),
                });
                self.in_flight_bytes += prefix_bytes;
                sent_len = 0;
            }
        }
    }

    fn remaining_exec_time(&mut self) -> Duration {
        let now = Instant::now();
        self.prune_completed(now);
        self.cursor_time.saturating_duration_since(now)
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

/// Stream HP-GL using the Easy Cut Studio 6 / `RedsailSender` 64-byte chunked protocol with
/// 10 ms inter-chunk delay, bounded by a wall-clock RX buffer window so curves cut smoothly
/// without pausing and without overflowing the plotter's receive buffer.
#[cfg_attr(not(test), allow(dead_code))]
fn stream_hpgl_to_writer<W: Write + ?Sized>(
    writer: &mut W,
    commands: &str,
    baud_rate: u32,
    abort_flag: Option<&AtomicBool>,
    progress: Option<&AtomicUsize>,
    machine_speed_mms: f64,
    extra_curve_delay_ms: u64,
    throttle_rx_buffer: bool,
) -> io::Result<bool> {
    stream_hpgl_to_writer_with_log(
        writer,
        commands,
        baud_rate,
        abort_flag,
        progress,
        machine_speed_mms,
        extra_curve_delay_ms,
        throttle_rx_buffer,
        None,
    )
}

fn stream_hpgl_to_writer_with_log<W: Write + ?Sized>(
    writer: &mut W,
    commands: &str,
    _baud_rate: u32,
    abort_flag: Option<&AtomicBool>,
    progress: Option<&AtomicUsize>,
    machine_speed_mms: f64,
    extra_curve_delay_ms: u64,
    throttle_rx_buffer: bool,
    mut on_tx: Option<&mut dyn FnMut(&str)>,
) -> io::Result<bool> {
    let total_bytes = commands.len();
    let mut sent_bytes = 0;
    let mut tx_buf: Vec<u8> = Vec::with_capacity(REDSAIL_TX_CHUNK_BYTES * 2);
    let mut saw_pg = false;
    let mut short_write_count: usize = 0;
    let chunk_pause = Duration::from_millis(REDSAIL_CHUNK_DELAY_MS + extra_curve_delay_ms);
    let mut tracker = RxBufferTracker::new(machine_speed_mms);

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
        }

        let cmd_len = cmd.len() + 1;
        tx_buf.extend_from_slice(cmd.as_bytes());
        tx_buf.push(b';');
        tracker.stage_command(cmd, cmd_len);

        // Flush exact 64-byte chunks with per-chunk drain + 10 ms pacing delay (SKILL.md contract).
        // Draining per chunk keeps kernel buffering <= 64 bytes so high panel speeds never burst
        // multiple chunks into the plotter faster than the wire/MCU can handle.
        while tx_buf.len() >= REDSAIL_TX_CHUNK_BYTES {
            if throttle_rx_buffer && !tracker.wait_for_headroom(abort_flag)? {
                return Ok(false);
            }
            if is_aborted(abort_flag) {
                return Ok(false);
            }

            write_chunk_with_retry(writer, &tx_buf[..REDSAIL_TX_CHUNK_BYTES], &mut short_write_count)?;
            let _ = writer.flush();
            if let Some(cb) = on_tx.as_deref_mut() {
                let chunk_text = String::from_utf8_lossy(&tx_buf[..REDSAIL_TX_CHUNK_BYTES]);
                cb(&chunk_text);
            }
            tx_buf.drain(..REDSAIL_TX_CHUNK_BYTES);
            tracker.commit_sent_bytes(REDSAIL_TX_CHUNK_BYTES);

            sent_bytes += REDSAIL_TX_CHUNK_BYTES;
            if let Some(prog) = progress {
                prog.store(sent_bytes.min(total_bytes), Ordering::SeqCst);
            }

            abortible_sleep(chunk_pause, abort_flag)?;
            if is_aborted(abort_flag) {
                return Ok(false);
            }
        }
    }

    // Explicit end-of-job force flush for any partial (< 64-byte) tail
    if !tx_buf.is_empty() {
        if throttle_rx_buffer && !tracker.wait_for_headroom(abort_flag)? {
            return Ok(false);
        }
        let tail_len = tx_buf.len();
        write_chunk_with_retry(writer, &tx_buf, &mut short_write_count)?;
        let _ = writer.flush();
        if let Some(cb) = on_tx.as_deref_mut() {
            let chunk_text = String::from_utf8_lossy(&tx_buf);
            cb(&chunk_text);
        }
        tx_buf.clear();
        tracker.commit_sent_bytes(tail_len);

        sent_bytes += tail_len;
        if let Some(prog) = progress {
            prog.store(sent_bytes.min(total_bytes), Ordering::SeqCst);
        }
        abortible_sleep(Duration::from_millis(REDSAIL_CHUNK_DELAY_MS), abort_flag)?;
        if is_aborted(abort_flag) {
            return Ok(false);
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

    /// Stream HP-GL commands safely with buffer pacing
    pub fn send_hpgl(&mut self, commands: &str) -> io::Result<()> {
        let _ = self.send_hpgl_cancellable_paced(commands, None, None, DEFAULT_PACER_SPEED_MMS, 0)?;
        Ok(())
    }

    /// Stream HP-GL commands safely with buffer pacing, invoking `on_tx` for each flushed chunk.
    pub fn send_hpgl_logged(&mut self, commands: &str, on_tx: &mut dyn FnMut(&str)) -> io::Result<()> {
        let _ = self.send_hpgl_cancellable_paced_logged(
            commands,
            None,
            None,
            DEFAULT_PACER_SPEED_MMS,
            0,
            on_tx,
        )?;
        Ok(())
    }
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
    fn test_stream_hpgl_writes_exact_64_byte_chunks_and_tail() {
        let mut hpgl = String::from("IN;PA;PU;");
        for i in 0..20 {
            hpgl.push_str(&format!("PD{},100;", 100 + i * 20));
        }
        hpgl.push_str("PU0,0;");

        let mut rec = ChunkRecorder { writes: Vec::new(), flushes: 0 };
        let ok = stream_hpgl_to_writer(&mut rec, &hpgl, 38400, None, None, 200.0, 0, true).unwrap();
        assert!(ok);
        assert!(rec.writes.len() >= 3);
        for w in &rec.writes[..rec.writes.len() - 1] {
            assert_eq!(w.len(), 64, "all non-final writes must be exactly 64 bytes");
        }
        assert!(rec.writes.last().unwrap().len() < 64);
        assert!(rec.flushes >= 1);
        let combined: Vec<u8> = rec.writes.into_iter().flatten().collect();
        assert_eq!(String::from_utf8(combined).unwrap(), hpgl);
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
        let ok = stream_hpgl_to_writer(&mut rec, &hpgl, 9600, None, None, 200.0, 0, true).unwrap();
        let elapsed = t0.elapsed();
        assert!(ok);
        assert!(rec.writes.len() >= 5);
        // Physical execution at 200 mm/s is ~520 ms (IN + PU + drop + 30mm cut) + wire + 100 ms tail;
        // must finish without multi-second per-segment stalls.
        assert!(
            elapsed < Duration::from_millis(1200),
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
        let ok = stream_hpgl_to_writer(&mut rec, &hpgl, 38400, None, None, 200.0, 15, true).unwrap();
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
        let ok = stream_hpgl_to_writer(&mut rec, &hpgl, 9600, Some(&abort), None, 25.0, 0, true).unwrap();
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
        let ok = stream_hpgl_to_writer(&mut rec, &hpgl, 9600, None, None, 50.0, 0, true).unwrap();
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
        let ok = stream_hpgl_to_writer(&mut rec, &hpgl, 9600, None, None, 25.0, 0, true).unwrap();
        let elapsed = t0.elapsed();
        assert!(ok);
        assert!(
            elapsed < Duration::from_millis(1800),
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
            Some(&mut |chunk| chunks.push(chunk.to_string())),
        )
        .unwrap();
        assert!(ok);
        assert_eq!(chunks.len(), rec.writes.len());
        assert_eq!(chunks.concat(), hpgl);
    }

    #[test]
    fn test_rx_buffer_tracker_scales_pu_travel_at_low_speed_and_caps_high_speed_cuts() {
        let mut low = RxBufferTracker::new(10.0);
        low.stage_command("PU4000,0", 9); // 100 mm jump at 10 mm/s -> travel = 50 mm/s -> 2_000_000 us
        let low_pu_us = low.staged.back().unwrap().exec_us;
        assert!(
            low_pu_us >= 1_900_000,
            "expected low-speed 100mm PU travel to pace conservatively (>= 1.9s), got {} us",
            low_pu_us
        );

        let mut high = RxBufferTracker::new(150.0);
        high.stage_command("PU0,0", 6);
        high.stage_command("PD3600,0", 9); // 90 mm cut at 150 mm/s -> capped at 45 mm/s -> 2_000_000 us + drop
        let high_pd_us = high.staged.back().unwrap().exec_us;
        assert!(
            high_pd_us >= 2_000_000,
            "expected high-speed 90mm PD cut to be conservatively capped (<= 45 mm/s), got {} us",
            high_pd_us
        );
    }
}
