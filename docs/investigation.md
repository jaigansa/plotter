# Redsail Provider — "send" Feature Investigation

**Project:** `/home/jaigansa/Projects/rea`
**Provider ID:** `redsail`
**Feature:** `send` (cut data transmission to the plotter)
**Target:** `EasyCutStudio6-64bit.exe` (SHA-256: `62c8d9c601ac04304c8527dccf0a3d8688ce78606c5153d21145938e91e4f885`)
**Investigation basis:** `REDSAIL_HPGL_SPEC.md` (static disassembly documentation) and `.agents/skills/redsail-hpgl/SKILL.md` (ideal-state contract)

---

## 1. Evidence Base

| Source | Evidence ID | What it confirms |
|--------|-------------|------------------|
| `REDSAIL_HPGL_SPEC.md` | N/A (local doc) | Redsail protocol, vtable slots, struct offsets, transport details from static disassembly |
| `.agents/skills/redsail-hpgl/SKILL.md` | N/A (local doc) | Ideal-state contract for Redsail HP-GL send/transport |
| `analyze_javascript_application` on project dir | `ev_e4d006f1e3456c4b0622d9bff083a3879a2c8789198d069f91a2a5355aee8cd3` | Project inventory (EasyCutStudio6-64bit.exe + REDSAIL_HPGL_SPEC.md) |
| `open_binary` on EasyCutStudio6-64bit.exe | N/A | Confirmed native x86 PE32, not managed .NET |
| `inspect_managed_artifact` | `ev_53d4868e4fcd8f0fff89c6de24201a18608628e166b012b4551b5ddc46192735` | No CLI data directory — managed analysis unavailable |
| `inspect_artifact` | `ev_2d1387b3a8dee73bcca8e3800d4bfe72c44fa91917f8e5b410869c9c06c1ac27` | Root manifest inventory |
| `record_unknown` | `unk_a8149bc7666ac97bf1011e0f540f99625d5a63cb919ef55230c013027bba5b5b` | Native VA verification blocked — no decompiler provider available |

**Important caveat:** The spec references a binary with SHA-256 `324758c3c1456f29f436ed5dff63d04ea531458b8782210858bf430a7aeb75a4`, while the on-disk file hashes to `62c8d9c601ac04304c8527dccf0a3d8688ce78606c5153d21145938e91e4f885`. Documented virtual addresses (VAs) and vtable slot offsets are reference points from static disassembly of a possibly different binary version — they are **not** confirmed addresses of the on-disk binary.

Deep native analysis (Ghidra, Hopper, IDA, Kuna) could not be performed: no decompiler provider is installed, Java is missing (required for Ghidra), and Kuna does not yet admit PE format. All claims below are derived from the static-disassembly documentation, not from live analysis of the current binary.

---

## 2. What Is Sent: the HP-GL Dialect

Only four command forms are ever emitted to a Redsail plotter:

| Command | Meaning | Size |
|---------|---------|------|
| `IN;PA;PU;` | Initialize / pen up | 9 bytes |
| `PU%d,%d;` | Pen up / rapid move to (x,y) | variable |
| `PD%d,%d;` | Pen down / cut line to (x,y) | variable |
| `PG;` | Page end / finish | 3 bytes |

**Not sent:** `VS` (speed), `FS` (force), `SP` (select pen). Vtable slots 35, 38, and 92 are no-op `ret 0` — speed and blade force are controlled on the cutter hardware panel, not in software.

**Coordinate math:** Integer plotter units at **1016 steps/inch** (40 steps/mm = 0.025 mm/unit), formatted with `%d`, rounded to nearest integer, clamped to >= 0 when `[device+0x143] == 0`.

---

## 3. Connection Map: Vtable Operations

The send path flows through `CBK_ScalDeviceRedsail` (vtable at `0x141149128`, 132 slots, inherits `CBK_ScalDeviceHpgl`):

| Cut App Operation | HP-GL Output | Vtable Slot | Implementation VA | What it does |
|---|---|---|---|---|
| Initialize plotter | `IN;PA;PU;` | slot 86 (+0x2b0) | `0x1401a35b0` | Appends init string to TX buffer |
| Pen Up / format | `PU%d,%d;` | slot 88 (+0x2c0) | `0x14019ba80` | Formats integer X,Y into TX buffer |
| Pen Down / format | `PD%d,%d;` | slot 89 (+0x2c8) | `0x14019bb00` | Logs `%s` and formats X,Y into TX buffer |
| Move To `(x,y)` | `PU%d,%d;` (+flush) | slot 113 (+0x388) | `0x1401b8cc0` | Clamps, calls slot 88, updates coords, triggers slot 82 |
| Line To `(x,y)` | `PD%d,%d;` (+flush) | slot 114 (+0x390) | `0x1401b8dd0` | Dedupes vs last coords, calls slot 89, triggers slot 82 |
| Page End | `PG;` | slot 115 (+0x398) | `0x14019d530` | Appends `PG;` to TX buffer |
| Test Connection | `IN;PA;PU;PU0,500;PU0,0;PG;` | slot 53 (+0x1a8) | `0x1401b7510` | Logs, flushes, sleeps 1000ms, closes |
| Page Feed / Finish | `PU<x>,<y>;PG;` | slot 57 (+0x1c8) | `0x1401bbb30` | Offsets +200 units, emits PG, force flush |
| End Job / Origin Return | optional `PU0,0;`+`PG;` | slot 10 (+0x50) | `0x1401b7ab0` | MoveTo(0,0), PG, force flush, Sleep(2000ms) |
| Speed / Force / Tool | *(none)* | slot 35/38/92 | `0x14004e240` (`ret 0`) | No-op on Redsail |
| Transform `(x,y)` | *(in-place int add)* | slot 107 (+0x358) | `0x14019a180` | Adds device offsets + tile offsets + settings origin |
| Flush (conditional/chunked) | writes `[+0x4d8]` | slot 82 (+0x290) | `0x1401b7d00` | Writes 64-byte chunks when len>=64 or force!=0, sleeps 10ms |
| Force Flush | writes all remaining | slot 81 (+0x288) | `0x14019a7c0` | Tail-calls slot 82(force=1) |
| Flush Variant | writes `[+0x4d8]` | slot 83 (+0x298) | `0x1401b7b30` | Uses `[+0x178]` chunk size, logs "FLUSH END" |

---

## 4. Flush State Machine: How Bytes Reach the Wire (`slot 82`, `0x1401b7d00`)

The HP-GL stream is **buffered, not sent per-command**:

1. Every `PUx,y;` / `PDx,y;` / `IN;PA;PU;` / `PG;` appends ASCII bytes into `[device + 0x4d8]` (TX buffer).
2. After `moveTo` (slot 113) or `lineTo` (slot 114), the code calls `flush(force = ![device+0x194], 0)`.
3. Inside `slot 82(force, ...)`:
   - **File capture mode:** If `[device + 0x30] != NULL`, dumps entire buffer and clears it — **no serial I/O**.
   - **Backpressure:** If `force == 0` and `buffer.size() < 64`, returns immediately without I/O.
   - **Chunked write loop** while `remaining >= 64`:
     - Calls `transport->write(ptr, 64, &written)` (slot 8 on `CBK_ScalUsb_Redsail`).
     - Advances `ptr += written`, `remaining -= written`.
     - Sleeps **10ms** (`[device+0x198]`) between chunks.
     - Short writes logged as `"Write Err: %d -> %d"`, aborts after >10 short writes.
   - **Tail flush:** If `force != 0` and `0 < remaining < 64`, writes remaining bytes.
   - Erases sent bytes from `[device+0x4d8]`; unsent partial tail remains queued.

**Force flush** (`slot 81`, `0x14019a7c0`) tail-calls `slot 82(force=1, ...)` to drain the buffer at job/page/test-cut boundaries.

**Flush variant** (`slot 83`, `0x1401b7b30`) uses `[device+0x178]` chunk size and logs `"FLUSH END (%d -> %d): %s"` when `[device+0x16c] != 0`.

**Chunk size:** 64 bytes (`[device+0x190] = 0x40`, set by `CBK_ScalDeviceRedsail::ctor` at `0x1401c9cc0`, overriding base 32).
**Sleep:** 10ms (`[device+0x198] = 0xa`, from `CBK_ScalDeviceHpgl::ctor` at `0x1401991d0`).

---

## 5. Transport Layer: Physical Delivery (`CBK_ScalUsb_Redsail`, `0x141179358`)

`slot2` at `0x1403c2690` selects transport by `conn_type = [settings+0x178]`:

### Mode 0/1 — USB-to-Serial (FTDI `VID=0x0403`, `PID=0x6001`)

**Primary** (`slot 32`, `0x1403c3910` → `CBK_ScalDevice_GenericComIO`):
- Enumerates Windows COM ports via SetupAPI, filters by USB hardware ID `VID=0x0403` / `PID=0x6001`.
- Opens `COMx` (1–9) or `\\.\COMx` (>9) with `CreateFileW(GENERIC_READ | GENERIC_WRITE, ..., FILE_FLAG_OVERLAPPED optional)`.
- `SetCommState` (DCB): BaudRate = 9600, ByteSize = 8, Parity = NOPARITY, StopBits = ONESTOPBIT, XonChar = 0x11, XoffChar = 0x13, flow control flags = 0 (None).
- Writes via `WriteFile` (with `CreateEventW` + `GetOverlappedResult` if overlapped).

**Fallback** (`conn_type == 0` only, `slot 33`, `0x1403c3ab0` → `CBK_ScalDevice_GenericFtdi`):
- Loads `ftd2xx.dll`, resolves `FT_ListDevices`, `FT_CreateDeviceInfoList`, `FT_GetDeviceInfoList`, `FT_Open`, `FT_Close`, `FT_SetBaudRate`, `FT_SetDataCharacteristics`, `FT_SetFlowControl`, `FT_SetTimeouts`, `FT_Write`.
- Enumerates devices, matching `(ID >> 16) == 0x0403` and `(ID & 0xffff) == 0x6001`.
- Configures `FT_SetBaudRate(9600)`, `FT_SetDataCharacteristics(8, 0, 0)`, optional `FT_SetFlowControl`, `FT_SetTimeouts(200, 200)`.
- On Linux/macOS/cross-platform: FTDI FT232 appears natively as `/dev/ttyUSB*` (`ftdi_sio`) or `/dev/cu.usbserial-*` or via `libusb`/`libftdi`.

### Mode 5 — Local Network Session (`slot 42`, `0x1403c3f30` → `CBK_ScalDevice_GenericLocalNetwork`)
- Wraps output in `<scal_cut_session>\n` + `<data c="...">` XML via Easy Cut Studio's internal network spooler. Not a raw TCP/IP plotter socket. Stand-alone apps targeting Redsail directly only need USB-Serial (9600 8N1).

**CH375 is not used** — `CH375DLL64.DLL` is absent from the Redsail path.

---

## 6. Summary: How "send" Is Represented and Connected

The "send" feature in the Redsail provider is a **buffered, chunked, paced HP-GL transmission pipeline**:

1. **Cut operations** (move, line, init, page-end) format HP-GL command strings into a TX buffer at `[device+0x4d8]` via vtable slots 86–115.
2. **Each move/line triggers a conditional flush** (slot 82) that only performs I/O when the buffer reaches 64 bytes or a force flush is requested — preventing small per-command writes.
3. **Chunked transport** writes 64-byte chunks with 10ms pacing between them, draining partial tails only at explicit flush boundaries (job end, page end, test connection).
4. **The physical transport** is FTDI USB-Serial (`VID=0x0403`, `PID=0x6001`) at 9600 baud 8N1 with no flow control, via either Win32 COM ports or the `ftd2xx.dll` fallback.

---

## 7. Unknowns Requiring Native Analysis

Recorded as unknown `unk_a8149bc7666ac97bf1011e0f540f99625d5a63cb919ef55230c013027bba5b5b` (severity: high, domain: native-binary-analysis):

| Unknown | Why blocked | Required probe |
|---------|-------------|----------------|
| Verify vtable slot addresses and implementation VAs in on-disk binary (slot 82 flush, slot 113 moveTo, slot 114 lineTo, slot 88/89 format) | No native decompiler provider installed (Ghidra/Hopper/IDA/Kuna); Java missing for Ghidra; Kuna does not admit PE format | `open_binary` with native provider, then `trace_application_feature` with slot-82 seed |
| Exact read sites for `[device+0x14]`, `[device+0x18]`, `[device+0x500]` in `CBK_ScalDeviceRedsail::ctor` | Same as above | Native analysis with decompiler |
| UI field mapping for settings capability bitmasks (`0x8007`, `0x160e1d7f`, `0x200`) and scalar constants (28, 33, 67) | UI dialog handlers were not disassembled | Native analysis with UI string/xref tracing |

To resolve these unknowns, install and configure a native analysis provider:
- **Ghidra 12.1+**: Set `GHIDRA_INSTALL_DIR` and ensure `java` is available.
- **Hopper**: Set `HOPPER_LAUNCHER_PATH` to `/opt/hopper/bin/Hopper`.
- **IDA**: Set `REA_IDA_MCP_CONFIG` to an upstream IDA MCP JSON registration.
- **Kuna**: Set `REA_KUNA_COMMAND` to a kuna 1.990 executable (note: PE format not yet admitted).

---

## 8. Ideal-State Contract (from SKILL.md)

Every Redsail implementation in this repository must satisfy:

- **Exact HP-GL dialect:** Only emit `IN;PA;PU;`, `PU%d,%d;`, `PD%d,%d;`, `PG;`. Never emit `VS`, `FS`, or `SP`.
- **Exact coordinate math:** 1016 steps/inch, round to nearest integer, deduplicate zero-length `PD` segments, clamp negative coordinates to 0 unless negative-coordinate mode is enabled.
- **Chunked & paced transport flushing:** Buffer HP-GL commands, send in 64-byte chunks with 10ms sleep after every chunk write; only flush partial tails on explicit flush boundaries; wait/settle cleanly (2000ms after `PG;` at job end).
- **Correct USB/Serial setup:** FTDI `VID=0x0403`, `PID=0x6001` (serial COM / ttyUSB / D2XX fallback — never CH375) at 9600 baud, 8N1, flow control None (`Xon=0x11`, `Xoff=0x13`; FTDI timeout 200ms).

---

## 9. Anti-Criteria (Do Not Do)

- Do not stream multi-kilobyte HP-GL buffers in one unchunked write without 64-byte chunking + 10ms pacing.
- Do not send `VS` / `FS` / `SP` commands to Redsail.
- Do not assume CH375 USB endpoints for Redsail (`VID=0x0403`, `PID=0x6001` only).
- Do not emit floating-point coordinates (always integer HP-GL `%d,%d` at 1016 steps/inch).

---

To send a curve path to a Redsail plotter via HP-GL, you approximate it as a polyline — there is no native curve/arc command. The Redsail only accepts four command forms:
Command	Meaning
IN;PA;PU;	Initialize / pen up
PU<x>,<y>;	Pen up / rapid move to (x,y)
PD<x>,<y>;	Pen down / cut line to (x,y)
PG;	Page end / finish
How to send a curve:
1.Tessellate the curve into many small straight line segments (polyline approximation).
2.Convert coordinates to integer plotter units at 1016 steps/inch (40 steps/mm = 0.025 mm/unit), round to nearest integer, format with %d.
3.Clamp negatives to 0 unless negative-coordinate mode is enabled.
4.Emit the first vertex as PU<x>,<y>; (pen up, move to start).
5.Emit remaining vertices as PD<x>,<y>; (pen down, cut line to each point).
6.Finish with PG;.
7.Buffer and flush: Append commands to a TX buffer, send in 64-byte chunks with a 10 ms sleep between chunks; flush the partial tail at job end.
Example:
IN;PA;PU;
PU100,200;
PD150,210;
PD200,190;
PD250,205;
PG;
Transport: FTDI USB-Serial (VID=0x0403, PID=0x6001), 9600 baud, 8N1, flow control None. No VS, FS, or SP commands — those are no-ops on Redsail.