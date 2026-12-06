# Plotter - Vinyl Cutter Controller (Pure Rust)

A lightweight, standalone pure Rust desktop CAD/CAM application & CLI tool to parse SVGs, compute swivel blade offset compensation, generate standard HP-GL cut commands, and stream directly to vinyl cutting plotters (including Redsail and compatible HP-GL plotters) on Linux.

## Features

- **Pure Rust**: No Python runtime, no Wine, no C dependencies.
- **Hardware Handshaking**: RTS/CTS hardware flow control + baud-timed FIFO pacing prevents buffer overruns and pauses.
- **Visual Canvas Preview**: Real-time rendering of artwork and outer weeding frame.
- **Auto-Weeding Box**: Automatically cuts a rectangular outer weeding frame around your artwork with configurable margin. Cuts last to keep vinyl anchored.
- **Drag Blade Compensation**: Applies swivel blade offset and corner overcut/arcs so sharp corners don't tear or round off.
- **Axes Normalization**: Auto-zeros origin with positive safety margins and flips SVG Y-axis to match plotter coordinates.

## Quick Start & Installation

All build, run, install, update, removal, and release workflows live in [`plotter.sh`](plotter.sh):

### Build & Run
```bash
./plotter.sh build            # Builds optimized release binary
./plotter.sh build --debug    # Builds debug binary
./plotter.sh build --test     # Runs unit tests
./plotter.sh run              # Launches the GUI (builds release if missing)
./plotter.sh run list-ports   # Runs any CLI subcommand
```

### Install, Update & Remove
```bash
# Install for current user (~/.local/bin + desktop app launcher icon):
./plotter.sh install --user

# Or install system-wide (/usr/local/bin + udev rules):
sudo ./plotter.sh install --system

# Rebuild, run tests & reinstall latest build:
./plotter.sh update

# Remove installed binary, desktop entry & icon:
./plotter.sh remove --user
```

### Packaging & GitHub Releases
```bash
# Create distribution tarball (.tar.gz) + SHA256SUMS in dist/:
./plotter.sh package

# Create tag and publish release to GitHub using gh CLI:
./plotter.sh release
./plotter.sh release --dry-run   # Preview release notes without publishing
```

## Launching the GUI

```bash
redsail-cutter gui
```
*(or `./target/release/redsail-cutter gui`)*

## CLI Commands

### 1. Check Connected Cutters / Ports
```bash
./target/release/redsail-cutter list-ports
```

### 2. Preview / Dry Run a Cut
```bash
./target/release/redsail-cutter cut design.svg --dry-run
```

### 3. Cut to Plotter (with Weeding Box)
```bash
# Auto-detects /dev/ttyUSB0, cuts artwork and 5mm outer weeding box:
./target/release/redsail-cutter cut design.svg --speed 20 --force 80 --weeding-box --weeding-margin 5.0

# Specify port explicitly:
./target/release/redsail-cutter cut design.svg --port /dev/ttyUSB0 --speed 20 --force 80
```

### 4. Export SVG to HP-GL (.plt / .hpgl)
```bash
./target/release/redsail-cutter export design.svg -o output.hpgl --weeding-box --weeding-margin 5.0
```

## Options

- `--speed`, `-s`: Cutting speed in cm/s (default: 20)
- `--force`, `-f`: Downward pressure/force in grams (default: 80)
- `--blade-offset`: Knife tip offset in mm (default: 0.25 mm)
- `--weeding-box`: Add an outer rectangular weeding frame (default: true)
- `--weeding-margin`: Distance in mm between artwork and weeding box (default: 5.0 mm)
- `--flip-y`: Flip Y axis to match plotter orientation (default: true)
- `--swap-xy`: Rotate cut by 90 degrees (default: true)
- `--tolerance`: Curve flattening resolution in mm (default: 0.025 mm)
- `--scale`: Scale factor (default: 1.0)

## Recommended Redsail Setup

- **Serial Port**: `/dev/ttyUSB0` at `9600` baud (`8N1`, `Flow Control: None`, `64`-byte chunked HP-GL streaming + `2000 ms` `PG;` settle).
- **Verified Speed Pairing**: **Auto App Pacing** selects **`25 mm/s`** for cut lengths `<= 1000 mm` and **`50 mm/s`** for cut lengths `> 1000 mm` (clamped `25–50 mm/s`), paired with **`100 mm/s` on the Redsail front panel**. Curves stay smooth without RX buffer overflow.
- **Live Serial Console**: Clicking **CUT NOW** (or **Test Box**) opens the bottom **Serial Console** drawer and streams every transmitted `[TX]` chunk live.

## Documentation

- [`docs/hpgl.md`](docs/hpgl.md) — Redsail HP-GL protocol contract and FTDI transport specification.
- [`docs/investigation.md`](docs/investigation.md) — Static-analysis reference of the Easy Cut Studio 6 send pipeline.
- [`docs/comparison.md`](docs/comparison.md) — Contract vs. Rust implementation comparison.
