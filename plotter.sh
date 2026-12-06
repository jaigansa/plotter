#!/usr/bin/env bash
set -euo pipefail

# -----------------------------------------------------------------------------
# Redsail Cutter - Unified CLI Wrapper (run, build, release, install, update, remove)
# -----------------------------------------------------------------------------

PROJECT_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd "${PROJECT_ROOT}"

run_cargo() {
    cargo "$@" 2>&1 | awk '
        /warning: failed to save last-use data/ { skip=6; next }
        skip > 0 { skip--; next }
        { print }
    '
    return "${PIPESTATUS[0]}"
}

print_usage() {
    cat <<EOF
Usage: ./plotter.sh <COMMAND> [OPTIONS]

Commands:
    run [ARGS...]        Launch redsail-cutter (defaults to 'gui'; builds release if needed)
                         Use 'run --debug [ARGS...]' to run the debug binary.
    build [OPTIONS]      Compile or test the project (--release [default], --debug, --check, --test, --clean)
    release [OPTIONS]    Package tar.gz + SHA256SUMS and publish GitHub release
                         (--dry-run, --prerelease, --draft, --package-only)
    package              Build release archive (.tar.gz) and SHA256SUMS in dist/
    install [OPTIONS]    Install binary, desktop launcher & icon (--user, --system)
    update [OPTIONS]     Pull clean git updates (if configured), rebuild, test & reinstall (--user, --system)
    remove [OPTIONS]     Uninstall binary, desktop entry, icon & udev rules (--user, --system)
    help                 Show this help message

Examples:
    ./plotter.sh run
    ./plotter.sh run cut design.svg --dry-run
    ./plotter.sh build --test
    ./plotter.sh build --release
    ./plotter.sh install --user
    ./plotter.sh update
    ./plotter.sh remove --user
    ./plotter.sh release --dry-run
EOF
}

resolve_install_dirs() {
    local user_mode=0
    local is_root=0
    if [[ ${EUID} -eq 0 ]]; then
        is_root=1
    fi

    while [[ $# -gt 0 ]]; do
        case "$1" in
            --user)
                user_mode=1
                shift
                ;;
            --system)
                user_mode=0
                shift
                ;;
            *)
                echo "Unknown option for ${CURRENT_CMD}: $1" >&2
                return 1
                ;;
        esac
    done

    if [[ ${user_mode} -eq 1 || (${is_root} -eq 0 && ${user_mode} -eq 0) ]]; then
        INSTALL_TYPE="User (${HOME}/.local)"
        BIN_DIR="${HOME}/.local/bin"
        DESKTOP_DIR="${HOME}/.local/share/applications"
        ICON_DIR="${HOME}/.local/share/icons/hicolor/scalable/apps"
        UDEV_DIR=""
    else
        if [[ ${is_root} -eq 0 ]]; then
            echo "Error: --system requires root privileges (run with sudo)." >&2
            return 1
        fi
        INSTALL_TYPE="System (/usr/local & /usr/share)"
        BIN_DIR="/usr/local/bin"
        DESKTOP_DIR="/usr/share/applications"
        ICON_DIR="/usr/share/icons/hicolor/scalable/apps"
        UDEV_DIR="/etc/udev/rules.d"
    fi
    IS_ROOT=${is_root}
}

cmd_build() {
    local mode="release"
    local do_clean=0
    local do_check_only=0
    local do_test=0

    while [[ $# -gt 0 ]]; do
        case "$1" in
            --release)
                mode="release"
                shift
                ;;
            --debug)
                mode="debug"
                shift
                ;;
            --check)
                do_check_only=1
                shift
                ;;
            --test)
                do_test=1
                shift
                ;;
            --clean)
                do_clean=1
                shift
                ;;
            -h|--help)
                echo "Usage: ./plotter.sh build [--release|--debug|--check|--test|--clean]"
                return 0
                ;;
            *)
                echo "Unknown build option: $1" >&2
                echo "Usage: ./plotter.sh build [--release|--debug|--check|--test|--clean]" >&2
                return 1
                ;;
        esac
    done

    echo "==> Redsail Cutter Build"
    echo "    Project Root: ${PROJECT_ROOT}"

    if [[ ${do_clean} -eq 1 ]]; then
        echo "==> Cleaning build artifacts..."
        run_cargo clean
    fi

    if [[ ${do_check_only} -eq 1 ]]; then
        echo "==> Running cargo check..."
        run_cargo check
        echo "==> Check passed successfully!"
        return 0
    fi

    if [[ ${do_test} -eq 1 ]]; then
        echo "==> Running cargo test..."
        run_cargo test
        echo "==> Tests passed successfully!"
        return 0
    fi

    local start_time
    start_time=$(date +%s)
    local target_bin

    if [[ "${mode}" == "release" ]]; then
        echo "==> Compiling in RELEASE mode (--release)..."
        run_cargo build --release
        target_bin="${PROJECT_ROOT}/target/release/redsail-cutter"

        if command -v strip >/dev/null 2>&1; then
            echo "==> Stripping release binary..."
            strip "${target_bin}" 2>/dev/null || true
        fi
    else
        echo "==> Compiling in DEBUG mode..."
        run_cargo build
        target_bin="${PROJECT_ROOT}/target/debug/redsail-cutter"
    fi

    local end_time duration bin_size
    end_time=$(date +%s)
    duration=$((end_time - start_time))

    if [[ -f "${target_bin}" ]]; then
        bin_size=$(du -h "${target_bin}" | cut -f1)
        echo "--------------------------------------------------------"
        echo " Build Complete in ${duration}s!"
        echo " Mode:        ${mode}"
        echo " Binary:      ${target_bin}"
        echo " Binary Size: ${bin_size}"
        echo "--------------------------------------------------------"
    else
        echo "Error: Target binary not found at ${target_bin}" >&2
        return 1
    fi
}

cmd_run() {
    local mode="release"
    if [[ $# -gt 0 ]]; then
        case "$1" in
            --debug)
                mode="debug"
                shift
                ;;
            --release)
                mode="release"
                shift
                ;;
            -h|--help)
                echo "Usage: ./plotter.sh run [--release|--debug] [APP_ARGS...]"
                echo "       Defaults to 'gui' when no APP_ARGS are given."
                return 0
                ;;
        esac
    fi

    local target_bin
    if [[ "${mode}" == "debug" ]]; then
        target_bin="${PROJECT_ROOT}/target/debug/redsail-cutter"
        if [[ ! -x "${target_bin}" ]]; then
            cmd_build --debug
        fi
    else
        target_bin="${PROJECT_ROOT}/target/release/redsail-cutter"
        if [[ ! -x "${target_bin}" ]]; then
            cmd_build --release
        fi
    fi

    if [[ $# -eq 0 ]]; then
        exec "${target_bin}" gui
    else
        exec "${target_bin}" "$@"
    fi
}

cmd_install() {
    resolve_install_dirs "$@"

    echo "==> Installing Redsail Cutter..."
    echo "    Mode:        ${INSTALL_TYPE}"
    echo "    Binary Dir:  ${BIN_DIR}"
    echo "    Desktop Dir: ${DESKTOP_DIR}"
    echo "    Icon Dir:    ${ICON_DIR}"

    local release_bin="${PROJECT_ROOT}/target/release/redsail-cutter"
    if [[ ! -f "${release_bin}" ]]; then
        echo "==> Release binary not found. Building now..."
        cmd_build --release
    fi

    mkdir -p "${BIN_DIR}" "${DESKTOP_DIR}" "${ICON_DIR}"

    echo "==> Installing executable to ${BIN_DIR}/redsail-cutter..."
    install -m 755 "${release_bin}" "${BIN_DIR}/redsail-cutter"

    echo "==> Installing desktop entry to ${DESKTOP_DIR}/redsail-cutter.desktop..."
    install -m 644 "${PROJECT_ROOT}/assets/redsail-cutter.desktop" "${DESKTOP_DIR}/redsail-cutter.desktop"

    echo "==> Installing icon to ${ICON_DIR}/redsail-cutter.svg..."
    install -m 644 "${PROJECT_ROOT}/assets/redsail-cutter.svg" "${ICON_DIR}/redsail-cutter.svg"

    if [[ -n "${UDEV_DIR}" && ${IS_ROOT} -eq 1 ]]; then
        echo "==> Installing udev rules to ${UDEV_DIR}/99-redsail.rules..."
        install -m 644 "${PROJECT_ROOT}/assets/99-redsail.rules" "${UDEV_DIR}/99-redsail.rules"
        if command -v udevadm >/dev/null 2>&1; then
            echo "==> Reloading udev rules..."
            udevadm control --reload-rules || true
            udevadm trigger || true
        fi
    elif [[ -f "${PROJECT_ROOT}/assets/99-redsail.rules" && ${IS_ROOT} -eq 0 ]]; then
        echo ""
        echo "Note: To allow non-root USB serial access for all users, run:"
        echo "      sudo install -m 644 assets/99-redsail.rules /etc/udev/rules.d/99-redsail.rules"
        echo "      sudo udevadm control --reload-rules && sudo udevadm trigger"
        echo "      sudo usermod -aG dialout,uucp \$USER"
        echo ""
    fi

    if command -v update-desktop-database >/dev/null 2>&1; then
        update-desktop-database "${DESKTOP_DIR}" || true
    fi

    if [[ "${INSTALL_TYPE}" == *"User"* ]] && [[ ":${PATH}:" != *":${HOME}/.local/bin:"* ]]; then
        echo "Tip: Ensure ${HOME}/.local/bin is in your PATH environment variable:"
        echo "     export PATH=\"\$HOME/.local/bin:\$PATH\""
    fi

    echo "--------------------------------------------------------"
    echo " Installation Complete!"
    echo " Launch via: redsail-cutter gui (or ./plotter.sh run)"
    echo "--------------------------------------------------------"
}

cmd_remove() {
    resolve_install_dirs "$@"

    echo "==> Removing Redsail Cutter (${INSTALL_TYPE})..."
    rm -f "${BIN_DIR}/redsail-cutter"
    rm -f "${DESKTOP_DIR}/redsail-cutter.desktop"
    rm -f "${ICON_DIR}/redsail-cutter.svg"

    if [[ -n "${UDEV_DIR}" && -f "${UDEV_DIR}/99-redsail.rules" ]]; then
        echo "==> Removing udev rules..."
        rm -f "${UDEV_DIR}/99-redsail.rules"
        if command -v udevadm >/dev/null 2>&1; then
            udevadm control --reload-rules || true
            udevadm trigger || true
        fi
    fi

    if command -v update-desktop-database >/dev/null 2>&1; then
        update-desktop-database "${DESKTOP_DIR}" || true
    fi
    if command -v gtk-update-icon-cache >/dev/null 2>&1; then
        gtk-update-icon-cache -f -t "$(dirname "$(dirname "${ICON_DIR}")")" || true
    fi

    echo "==> Redsail Cutter successfully removed!"
}

cmd_update() {
    local install_args=()
    while [[ $# -gt 0 ]]; do
        case "$1" in
            --user|--system)
                install_args+=("$1")
                shift
                ;;
            -h|--help)
                echo "Usage: ./plotter.sh update [--user|--system]"
                return 0
                ;;
            *)
                echo "Unknown update option: $1" >&2
                return 1
                ;;
        esac
    done

    echo "==> Updating Redsail Cutter..."
    if command -v git >/dev/null 2>&1 && git rev-parse --is-inside-work-tree >/dev/null 2>&1; then
        if git rev-parse --abbrev-ref --symbolic-full-name '@{u}' >/dev/null 2>&1; then
            if [[ -z "$(git status --porcelain)" ]]; then
                echo "==> Pulling latest changes from upstream..."
                git pull --ff-only
            else
                echo "==> Local modifications present; skipping git pull and rebuilding current workspace."
            fi
        else
            echo "==> No git upstream configured; rebuilding current workspace."
        fi
    fi

    cmd_build --test
    cmd_build --release
    if [[ ${#install_args[@]} -gt 0 ]]; then
        cmd_install "${install_args[@]}"
    else
        cmd_install
    fi
}

cmd_package() {
    local version arch pkg_name dist_dir stage_dir archive_path
    version=$(grep -m1 '^version *=' Cargo.toml | sed -E 's/version *= *"([^"]+)".*/\1/')
    arch=$(uname -m)
    pkg_name="redsail-cutter-v${version}-linux-${arch}"
    dist_dir="${PROJECT_ROOT}/dist"
    stage_dir="${dist_dir}/${pkg_name}"
    archive_path="${dist_dir}/${pkg_name}.tar.gz"

    echo "==> Packaging Redsail Cutter"
    echo "    Version:      v${version}"
    echo "    Architecture: ${arch}"
    echo "    Output File:  ${archive_path}"

    cmd_build --release

    rm -rf "${stage_dir}" "${archive_path}"
    mkdir -p "${stage_dir}/assets"

    install -m 755 "${PROJECT_ROOT}/target/release/redsail-cutter" "${stage_dir}/redsail-cutter"
    if command -v strip >/dev/null 2>&1; then
        strip "${stage_dir}/redsail-cutter" || true
    fi

    install -m 644 "${PROJECT_ROOT}/assets/redsail-cutter.desktop" "${stage_dir}/assets/"
    install -m 644 "${PROJECT_ROOT}/assets/redsail-cutter.svg" "${stage_dir}/assets/"
    install -m 644 "${PROJECT_ROOT}/assets/99-redsail.rules" "${stage_dir}/assets/"
    install -m 644 "${PROJECT_ROOT}/README.md" "${stage_dir}/"

    cat << 'EOF' > "${stage_dir}/install.sh"
#!/usr/bin/env bash
set -euo pipefail

DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

if [[ $EUID -eq 0 ]]; then
    BIN_DIR="/usr/local/bin"
    DESKTOP_DIR="/usr/share/applications"
    ICON_DIR="/usr/share/icons/hicolor/scalable/apps"
    UDEV_DIR="/etc/udev/rules.d"
    echo "==> Installing Redsail Cutter system-wide..."
else
    BIN_DIR="${HOME}/.local/bin"
    DESKTOP_DIR="${HOME}/.local/share/applications"
    ICON_DIR="${HOME}/.local/share/icons/hicolor/scalable/apps"
    UDEV_DIR=""
    echo "==> Installing Redsail Cutter for current user (${HOME}/.local)..."
fi

mkdir -p "${BIN_DIR}" "${DESKTOP_DIR}" "${ICON_DIR}"
install -m 755 "${DIR}/redsail-cutter" "${BIN_DIR}/redsail-cutter"
install -m 644 "${DIR}/assets/redsail-cutter.desktop" "${DESKTOP_DIR}/redsail-cutter.desktop"
install -m 644 "${DIR}/assets/redsail-cutter.svg" "${ICON_DIR}/redsail-cutter.svg"

if [[ -n "${UDEV_DIR}" && -d "${UDEV_DIR}" ]]; then
    install -m 644 "${DIR}/assets/99-redsail.rules" "${UDEV_DIR}/99-redsail.rules"
    if command -v udevadm >/dev/null 2>&1; then
        udevadm control --reload-rules || true
        udevadm trigger || true
    fi
fi

if command -v update-desktop-database >/dev/null 2>&1; then
    update-desktop-database "${DESKTOP_DIR}" || true
fi

echo "==> Installation complete! Run 'redsail-cutter gui' to start."
EOF
    chmod +x "${stage_dir}/install.sh"

    echo "==> Compressing archive..."
    tar -czf "${archive_path}" -C "${dist_dir}" "${pkg_name}"

    echo "==> Generating SHA256 checksums..."
    (cd "${dist_dir}" && sha256sum "$(basename "${archive_path}")" > "${dist_dir}/SHA256SUMS")

    rm -rf "${stage_dir}"

    local archive_size
    archive_size=$(du -h "${archive_path}" | cut -f1)
    echo "--------------------------------------------------------"
    echo " Package Created Successfully!"
    echo " Archive:  ${archive_path}"
    echo " Size:     ${archive_size}"
    echo " Checksum: $(cat "${dist_dir}/SHA256SUMS")"
    echo "--------------------------------------------------------"
}

cmd_release() {
    local dry_run=0
    local prerelease=0
    local draft=0
    local package_only=0

    while [[ $# -gt 0 ]]; do
        case "$1" in
            --dry-run)
                dry_run=1
                shift
                ;;
            --prerelease)
                prerelease=1
                shift
                ;;
            --draft)
                draft=1
                shift
                ;;
            --package-only)
                package_only=1
                shift
                ;;
            -h|--help)
                echo "Usage: ./plotter.sh release [--dry-run|--prerelease|--draft|--package-only]"
                return 0
                ;;
            *)
                echo "Unknown release option: $1" >&2
                echo "Usage: ./plotter.sh release [--dry-run|--prerelease|--draft|--package-only]" >&2
                return 1
                ;;
        esac
    done

    local version tag arch dist_dir pkg_name archive_path checksum_path notes_file
    version=$(grep -m1 '^version *=' Cargo.toml | sed -E 's/version *= *"([^"]+)".*/\1/')
    tag="v${version}"
    arch=$(uname -m)
    dist_dir="${PROJECT_ROOT}/dist"
    pkg_name="redsail-cutter-${tag}-linux-${arch}"
    archive_path="${dist_dir}/${pkg_name}.tar.gz"
    checksum_path="${dist_dir}/SHA256SUMS"
    notes_file="${dist_dir}/RELEASE_NOTES_${tag}.md"

    echo "==> Preparing Release for ${tag}..."
    cmd_package

    if [[ ${package_only} -eq 1 ]]; then
        return 0
    fi

    if [[ ! -f "${archive_path}" || ! -f "${checksum_path}" ]]; then
        echo "Error: Release artifacts not found in ${dist_dir}" >&2
        return 1
    fi

    cat << EOF > "${notes_file}"
# Plotter ${tag}

Native Linux controller and HP-GL streamer for Redsail vinyl cutting plotters (RS360C, RS720C, RS800C, RS1120C, RS1360C, and compatible HP-GL models).

### Features
- **Pure Rust**: Standalone native Linux binary with no Python, Wine, or C dependencies.
- **Reliable 9600-Baud Streaming**: 64-byte chunked HP-GL transport with \`RxBufferTracker\` pacing, auto speed scaling (\`25 mm/s\` <= 1000 mm, \`50 mm/s\` > 1000 mm), and live Serial Console \`[TX]\` output.
- **Interactive GUI & CLI**: 2D vector preview, SVG layer hierarchy, blade offset compensation, weeding border, and precision jog controls.

### Artifacts & Checksums
- \`$(basename "${archive_path}")\`
\`\`\`
$(cat "${checksum_path}")
\`\`\`

### Installation
\`\`\`bash
tar -xzf $(basename "${archive_path}")
cd ${pkg_name}
./install.sh
\`\`\`
EOF

    echo "==> Release notes generated at ${notes_file}:"
    cat "${notes_file}"
    echo ""

    if [[ ${dry_run} -eq 1 ]]; then
        echo "==> [DRY RUN] Release artifacts prepared in ${dist_dir}. Skipping tag/publish."
        return 0
    fi

    if git rev-parse "${tag}" >/dev/null 2>&1; then
        echo "==> Git tag ${tag} already exists."
    else
        echo "==> Creating git tag ${tag}..."
        git tag -a "${tag}" -m "Release ${tag}" || {
            echo "Note: Could not create git tag (ensure git is initialized with a commit)."
        }
    fi

    if command -v gh >/dev/null 2>&1; then
        if gh auth status >/dev/null 2>&1; then
            echo "==> Publishing release to GitHub..."
            local gh_args=()
            [[ ${prerelease} -eq 1 ]] && gh_args+=("--prerelease")
            [[ ${draft} -eq 1 ]] && gh_args+=("--draft")

            gh release create "${tag}" \
                "${archive_path}" \
                "${checksum_path}" \
                --title "Plotter ${tag}" \
                --notes-file "${notes_file}" \
                "${gh_args[@]}"
            echo "==> GitHub release published successfully!"
        else
            echo "==> GitHub CLI installed but not authenticated. Run: gh auth login"
        fi
    else
        echo "==> GitHub CLI (gh) not found. Upload artifacts manually from ${dist_dir}."
    fi
}

CURRENT_CMD="${1:-help}"
if [[ $# -gt 0 ]]; then
    shift
fi

case "${CURRENT_CMD}" in
    run)
        cmd_run "$@"
        ;;
    build)
        cmd_build "$@"
        ;;
    release)
        cmd_release "$@"
        ;;
    package)
        cmd_package "$@"
        ;;
    install)
        cmd_install "$@"
        ;;
    update)
        cmd_update "$@"
        ;;
    remove|uninstall)
        cmd_remove "$@"
        ;;
    help|-h|--help)
        print_usage
        ;;
    *)
        echo "Unknown command: ${CURRENT_CMD}" >&2
        print_usage
        exit 1
        ;;
esac
