---
name: redsail-hpgl
description: "Build and debug the Redsail vinyl plotter cut application using exact HP-GL command sequences, operation-to-wire mappings, 1016 steps/inch coordinate scaling, 64-byte buffered/paced flushing, and FTDI USB-Serial (0403:6001) transport details reverse-engineered from Easy Cut Studio 6. Use when writing plotter drivers, HP-GL encoders, serial/USB transport layers, origin/test-cut routines, or cut-job pipelines for Redsail plotters in this repository."
---

# Redsail HP-GL Plotter Driver Skill

Use this skill when implementing or modifying any code in this repository that talks to a **Redsail** vinyl cutting plotter. Full reverse-engineered evidence, VAs, and struct offsets live in [REDSAIL_HPGL_SPEC.md](../../../REDSAIL_HPGL_SPEC.md).

## Ideal State (What Every Redsail Implementation Here Must Satisfy)

- **Exact HP-GL dialect:** Only emit the 4 Redsail command forms (`IN;PA;PU;`, `PU%d,%d;`, `PD%d,%d;`, `PG;`). Never emit `VS`, `FS`, or `SP` commands (`slot 35`, `slot 38`, `slot 92` are no-ops).
- **Exact coordinate math:** Convert physical inches to integer plotter units at **`1016` steps/inch** (`40` steps/mm = `0.025` mm/unit), round to nearest integer, deduplicate zero-length `PD` segments against previous coordinates, and clamp negative coordinates to `0` unless explicit negative-coordinate mode is enabled.
- **Chunked & paced transport flushing:** Buffer HP-GL commands and send in **`64`-byte chunks** with a **`10 ms` sleep** after every chunk write; only flush partial `< 64`-byte tails on explicit job/page/test-cut flush boundaries. Wait/settle cleanly (reference uses `2000 ms` after `PG;` at job end).
- **Correct USB / Serial port setup:** Target FTDI USB-Serial **`VID = 0x0403`**, **`PID = 0x6001`** (serial COM / ttyUSB / D2XX fallback — never CH375) configured at **`9600` baud, `8N1`**, flow control **`None`** (`Xon=0x11`, `Xoff=0x13` if XON/XOFF enabled; FTDI timeout `200 ms`).

## Operation-to-Command Mapping

| Cut App Operation | HP-GL Output | Flush Behavior | Reference Method / Slot |
|---|---|---|---|
| **Job Start / Init** | `IN;PA;PU;` | Buffered | `slot 86` (`0x1401a35b0`) |
| **Pen Up Move `(x, y)`** | `PU<x>,<y>;` | Flush full `64`-byte chunks if unbuffered flag off | `slot 113` (`0x1401b8cc0`) -> `slot 88` (`0x14019ba80`) |
| **Pen Down Cut `(x, y)`** | `PD<x>,<y>;` | Deduplicate zero delta; flush full `64`-byte chunks | `slot 114` (`0x1401b8dd0`) -> `slot 89` (`0x14019bb00`) |
| **Return to Origin** | `PU0,0;` then `PG;` | Force flush all bytes + `2000 ms` settle | `slot 10` (`0x1401b7ab0`) |
| **Page Feed / Finish** | `PU<x_off>,<y_off>;PG;` | Offset `+200` units past bounds; force flush | `slot 57` (`0x1401bbb30`) |
| **Test Connection** | `IN;PA;PU;` -> `PU0,500;` -> `PU0,0;` -> `PG;` | Flush after init, force flush at end, sleep `1000 ms` | `slot 53` (`0x1401b7510`) |
| **Explicit Flush** | *(writes pending buffer)* | Sends `64`-byte chunks (`10 ms` delay) + `<64`-byte tail | `slot 81` (`0x14019a7c0`) -> `slot 82` (`0x1401b7d00`) |
| **Speed / Force Change** | *(nothing)* | Speed & blade force are controlled on plotter panel | `slot 38` / `slot 92` (`0x14004e240`) |

## Transport Contract

1. **Device discovery**: Match USB `VID=0x0403`, `PID=0x6001`.
   - Windows: SetupAPI `Ports` / `PortName` (`COMx` for `<= 9`, `\\.\COMx` for `> 9`), fallback `ftd2xx.dll`.
   - Linux/macOS: USB-serial device (`/dev/ttyUSB*` matching `idVendor=0403`, `idProduct=6001`) or `libftdi`/`libusb` D2XX-equivalent.
2. **Serial parameters**:
   - Baud: `9600`
   - Frame: `8` data bits, `No` parity, `1` stop bit
   - Flow control: `None` by default
3. **Chunked write loop** (critical to avoid overflowing the plotter's small serial receive buffer):
   ```text
   append cmd bytes to tx_buf
   while len(tx_buf) >= 64:
       write tx_buf[0:64]
       sleep 10 ms
       consume written bytes from tx_buf
   on force_flush (end of job / page / test):
       write remaining tx_buf (< 64 bytes)
       sleep 10 ms if needed
       clear tx_buf
   ```

## Anti-Criteria (Do Not Do)

- Do **not** stream multi-kilobyte HP-GL buffers in one unchunked write without `64`-byte chunking + `10 ms` pacing.
- Do **not** send `VS` / `FS` / `SP` commands to Redsail.
- Do **not** assume CH375 USB endpoints for Redsail (`VID=0x0403, PID=0x6001` only).
- Do **not** emit floating-point coordinates (always integer HP-GL `%d,%d` at `1016` steps/inch).
