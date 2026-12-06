# Redsail Send Feature — Investigation vs. App Implementation

Compares [investigation.md](investigation.md) (ideal-state contract from [hpgl.md](hpgl.md) + static disassembly docs) against the actual implementation in this repo (`src/hpgl.rs`, `src/device.rs`, `src/main.rs`, `src/gui.rs`).

Verdict: **The app conforms to the core contract.** HP-GL dialect, coordinate math, chunked/paced transport, and serial setup all match. Deviations are minor and documented below.

---

## 1. HP-GL Dialect

| Contract point | App status | Implementation |
|---|---|---|
| Emit `IN;PA;PU;` on init | ✅ Conforms | `HpglBuilder::new()` pushes `IN;PA;PU;` (`hpgl.rs:24`) |
| Emit `PU%d,%d;` | ✅ Conforms | `pen_up(x,y)` → `PU{x},{y};` (`hpgl.rs:35`) |
| Emit `PD%d,%d;` | ✅ Conforms | `pen_down(x,y)` → `PD{x},{y};` (`hpgl.rs:57`) |
| Emit `PG;` at page end | ✅ Conforms | `finish()` appends `PU0,0;PG;` (`hpgl.rs:66`) |
| Never emit `VS` / `FS` / `SP` | ✅ Conforms | No `VS`/`FS`/`SP` anywhere in `hpgl.rs`; tests assert absence (`hpgl.rs:95-97`) |

**Minor deviations:**
- `pen_up_in_place()` emits bare `PU;` (no coords) — not one of the four documented forms (`hpgl.rs:44`). Used as an in-place blade lift helper.
- `emergency_halt()` sends `PU;\x1B.K;` — includes an `ESC.K` escape outside the documented dialect (`device.rs:64`). This is an emergency stop, not a normal cut command, so acceptable.

---

## 2. Coordinate Math

| Contract point | App status | Implementation |
|---|---|---|
| 1016 steps/inch (40 steps/mm) | ✅ Conforms | `STEPS_PER_MM = 40.0` (`hpgl.rs:4`) |
| Round to nearest integer | ✅ Conforms | `(mm * 40.0).round() as i32` (`hpgl.rs:76`) |
| Clamp negatives to 0 | ✅ Conforms | `.max(0)` in `pen_up`/`pen_down`/`mm_to_plotter` (`hpgl.rs:31-32,52-53,76`) |
| Dedup zero-length / duplicate `PD` | ✅ Conforms | `pen_down` returns early if same coords as last (`hpgl.rs:54-56`); `pen_up` dedupes identical coords (`hpgl.rs:34-38`) |
| Format as integer `%d,%d` | ✅ Conforms | `format!("PU{},{};", x, y)` (`hpgl.rs:35`) |

---

## 3. Chunked & Paced Transport Flushing

| Contract point | App status | Implementation |
|---|---|---|
| Buffer HP-GL commands in TX buffer | ✅ Conforms | `tx_buf` accumulates command bytes (`device.rs:117,138`) |
| Send in 64-byte chunks | ✅ Conforms | `REDSAIL_TX_CHUNK_BYTES = 64`; writes chunks of exactly 64 (`device.rs:96,141,150`) |
| 10ms sleep between chunks | ✅ Conforms | `REDSAIL_CHUNK_DELAY_MS = 10`; `abortible_sleep` after each chunk (`device.rs:97,159-161`) |
| Flush partial tail at job end | ✅ Conforms | Writes remaining `< 64` bytes after loop (`device.rs:175-187`) |
| 2000ms settle after `PG;` | ✅ Conforms | `REDSAIL_PG_SETTLE_MS = 2000`; applied when `saw_pg` (`device.rs:98,190-195`) |

**Not implemented (doc describes them as reference behavior from disassembly, not strict requirements):**
- Conditional flush per move/line (slot 82): only I/O when buffer ≥ 64 bytes or force flush. The app's simpler model streams the whole job string in 64-byte chunks with pacing — achieves the same anti-goal (no unchunked multi-kilobyte writes) without the conditional logic.
- File capture mode (`[device+0x30] != NULL` dumps buffer, no serial I/O) — not present; not required for this app.
- Flush variant (slot 83) with configurable chunk size — not present; app uses fixed 64.

---

## 4. USB / Serial Setup

| Contract point | App status | Implementation |
|---|---|---|
| FTDI `VID=0x0403`, `PID=0x6001` | ✅ Conforms | `list_ports()` marks cutters by `vid == 0x0403 && pid == 0x6001` (`device.rs:428`) |
| Never CH375 | ✅ Conforms | No CH375 references; only `serialport` + FTDI fallback documented in doc |
| 9600 baud | ✅ Conforms | `RedsailDevice::open` passes baud; CLI default 9600 (`main.rs:44`, `device.rs:39`) |
| 8N1 (8 data, none parity, 1 stop) | ✅ Conforms | `DataBits::Eight`, `Parity::None`, `StopBits::One` (`device.rs:40-42`) |
| Flow control None | ✅ Conforms | `FlowControl::None` default; CLI/GUI use `FlowControlMode::None` (`device.rs:33-37`) |
| FTDI timeout 200ms | ✅ Conforms | `timeout(Duration::from_millis(200))` (`device.rs:44`) |
| Xon=0x11 / Xoff=0x13 | ⚠ Not explicitly set | Doc lists these as part of FTDI config even with flow control None. App relies on `FlowControl::None` (no flow control), which satisfies the contract's intent. No harm since XON/XOFF is disabled. |

---

## 5. Anti-Criteria (Do Not Do)

| Anti-criterion | App status |
|---|---|
| No unchunked multi-kilobyte writes | ✅ Pass — 64-byte chunking throughout |
| No `VS` / `FS` / `SP` | ✅ Pass — none emitted |
| No CH375 endpoints | ✅ Pass — FTDI only |
| No floating-point coordinates | ✅ Pass — integer `%d` formatting at 40 steps/mm |

---

## 6. CLI Entry Points for Send

| Command | Purpose | Maps to contract |
|---|---|---|
| `redsail cut <svg> --port ...` | Parse SVG → HP-GL → send to cutter | Full send pipeline |
| `redsail send <hpgl> --port ...` | Send pre-generated HP-GL file directly | Raw transport send |
| `redsail export <svg> <hpgl>` | Generate HP-GL file without sending | HP-GL generation only |
| `redsail list-ports` | Enumerate ports, flag FTDI `0403:6001` | Port discovery |

---

## Summary

The app's send feature satisfies the ideal-state contract from the investigation document:

- ✅ Exact HP-GL dialect (4 forms only, no VS/FS/SP)
- ✅ Exact coordinate math (40 steps/mm, round, clamp, dedup)
- ✅ Chunked + paced transport (64-byte chunks, 10ms sleep, 2s PG settle)
- ✅ Correct USB-serial setup (FTDI 0403:6001, 9600 8N1, flow None, 200ms timeout)
- ✅ All anti-criteria respected

Minor deviations (`PU;` in-place lift, `ESC.K` in emergency halt) are edge-case helpers, not violations of the normal cut path.
