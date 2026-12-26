#!/usr/bin/env bash
# Install or uninstall supernova-ctl, supernova-gui, and supernova-tray for the current user (XDG paths, ZERO-GL check).
set -Eeuo pipefail
IFS=$'\n\t'

script_dir=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)
repo_root=$(cd -- "$script_dir/.." && pwd -P)

skip_build=0
desktop_shortcut=0
autostart=0
uninstall=0
dry_run=0
tmp_desktop=""

cleanup() {
    if [[ -n "$tmp_desktop" && -e "$tmp_desktop" ]]; then
        rm -f -- "$tmp_desktop"
    fi
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM

usage() {
    printf 'Usage: ./dev-tools/install-local.sh [--skip-build] [--desktop-shortcut] [--autostart] [--uninstall] [--dry-run] [-h|--help]\n'
}

while (( $# > 0 )); do
    case "$1" in
        --skip-build) skip_build=1; shift ;;
        --desktop-shortcut) desktop_shortcut=1; shift ;;
        --autostart) autostart=1; shift ;;
        --uninstall) uninstall=1; shift ;;
        --dry-run) dry_run=1; shift ;;
        -h|--help) usage; exit 0 ;;
        *) printf 'Unknown option: %s\n' "$1" >&2; usage >&2; exit 2 ;;
    esac
done

if (( uninstall && (desktop_shortcut || autostart) )); then
    printf 'Cannot combine --uninstall with --desktop-shortcut or --autostart\n' >&2
    exit 2
fi

if [[ -z "${HOME:-}" || "$HOME" != /* || -z "${HOME%/}" ]]; then
    printf 'HOME must be set to a non-root absolute path\n' >&2
    exit 1
fi

home_dir="${HOME%/}"
if [[ -n "${XDG_DATA_HOME:-}" && "$XDG_DATA_HOME" == /* && -n "${XDG_DATA_HOME%/}" ]]; then
    data_dir="${XDG_DATA_HOME%/}"
else
    data_dir="$home_dir/.local/share"
fi
if [[ -n "${XDG_CONFIG_HOME:-}" && "$XDG_CONFIG_HOME" == /* && -n "${XDG_CONFIG_HOME%/}" ]]; then
    config_dir="${XDG_CONFIG_HOME%/}"
else
    config_dir="$home_dir/.config"
fi

bin_dir="$home_dir/.local/bin"
app_dir="$data_dir/applications"
autostart_dir="$config_dir/autostart"
icon_base="$data_dir/icons/hicolor"
svg_src="$repo_root/assets/supernova-gui.svg"
desktop_src="$repo_root/assets/supernova-gui.desktop"
tray_desktop_src="$repo_root/assets/supernova-tray.desktop"
udev_src="$repo_root/udev/70-gamesir-supernova.rules"
desktop_dir=""

resolve_desktop_dir() {
    local d=""
    if command -v xdg-user-dir >/dev/null 2>&1; then
        d=$(xdg-user-dir DESKTOP 2>/dev/null || true)
    fi
    if [[ -z "$d" || "$d" != /* || -z "${d%/}" ]]; then
        d="$home_dir/Desktop"
    fi
    printf '%s' "${d%/}"
}

run_cmd() {
    if (( dry_run )); then
        printf 'DRY-RUN:'
        printf ' %q' "$@"
        printf '\n'
    else
        "$@"
    fi
}

check_zero_gl() {
    local gl_re='libGL\.so|libGLX\.so|libEGL\.so|libvulkan\.so|libgbm\.so|libOpenGL\.so|libdrm\.so'
    local bin_src="$1"
    local out=""
    command -v ldd >/dev/null 2>&1 || { printf 'ZERO-GL: ldd missing (fail-closed)\n' >&2; exit 1; }
    out=$(LC_ALL=C ldd -- "$bin_src") || { printf 'ZERO-GL: ldd failed on %s\n' "$bin_src" >&2; exit 1; }
    if grep -qE -- "$gl_re" <<<"$out"; then
        printf 'ZERO-GL: forbidden GL/Vulkan/GBM/DRM lib in %s\n' "$bin_src" >&2
        grep -E -- "$gl_re" <<<"$out" >&2
        exit 1
    fi
}

refresh_caches() {
    if (( dry_run )); then
        printf 'DRY-RUN: refresh icon/desktop caches\n'
        return 0
    fi
    if command -v gtk-update-icon-cache >/dev/null 2>&1 && [[ -f "$icon_base/index.theme" ]]; then
        gtk-update-icon-cache -f -t -- "$icon_base" >/dev/null 2>&1 || true
    fi
    if command -v update-desktop-database >/dev/null 2>&1 && [[ -d "$app_dir" ]]; then
        update-desktop-database -- "$app_dir" >/dev/null 2>&1 || true
    fi
    if command -v kbuildsycoca6 >/dev/null 2>&1; then
        kbuildsycoca6 --noincremental >/dev/null 2>&1 || true
    fi
}

escape_desktop_exec_path() {
    local p="$1"
    if [[ "$p" =~ [[:space:]\"\'\`\$\;\|\&\<\>\(\)\{\}\[\]\*\?\!\\] ]]; then
        p=${p//\\/\\\\}
        p=${p//\"/\\\"}
        p=${p//\`/\\\`}
        p=${p//\$/\\\$}
        printf '"%s"' "$p"
    else
        printf '%s' "$p"
    fi
}

write_desktop_from_template() {
    local src="$1"
    local dest="$2"
    local exec_line="$3"
    local dest_dir=""
    if (( dry_run )); then
        printf 'DRY-RUN: validate and write %s (Exec=%s)\n' "$dest" "$exec_line"
        return 0
    fi
    dest_dir=$(dirname -- "$dest")
    mkdir -p -- "$dest_dir"
    tmp_desktop=$(mktemp "$dest_dir/.supernova-XXXXXX.desktop")
    local line=""
    local replaced=0
    while IFS= read -r line || [[ -n "$line" ]]; do
        if [[ "$line" == Exec=* ]]; then
            printf 'Exec=%s\n' "$exec_line" >> "$tmp_desktop"
            replaced=1
        else
            printf '%s\n' "$line" >> "$tmp_desktop"
        fi
    done < "$src"
    if (( ! replaced )); then
        printf 'Template missing Exec= entry: %s\n' "$src" >&2
        exit 1
    fi
    chmod 644 -- "$tmp_desktop"
    if command -v desktop-file-validate >/dev/null 2>&1; then
        desktop-file-validate -- "$tmp_desktop"
    fi
    mv -f -- "$tmp_desktop" "$dest"
    tmp_desktop=""
}

if (( uninstall )); then
    desktop_dir=$(resolve_desktop_dir)
    # Explicit exact paths only; preserves user config/state under XDG dirs.
    targets=(
        "$bin_dir/supernova-ctl"
        "$bin_dir/supernova-gui"
        "$bin_dir/supernova-tray"
        "$app_dir/supernova-gui.desktop"
        "$app_dir/supernova-tray.desktop"
        "$autostart_dir/supernova-tray.desktop"
        "$desktop_dir/supernova-gui.desktop"
        "$icon_base/scalable/apps/supernova-gui.svg"
    )
    for sz in 32 48 64 128 256; do
        targets+=("$icon_base/${sz}x${sz}/apps/supernova-gui.png")
    done
    for path in "${targets[@]}"; do
        if [[ -e "$path" || -L "$path" ]]; then
            run_cmd rm -f -- "$path"
        fi
    done
    refresh_caches
    printf 'UNINSTALL_LOCAL: PASS (config/state preserved)\n'
    exit 0
fi

if (( desktop_shortcut )); then
    desktop_dir=$(resolve_desktop_dir)
fi

if (( ! skip_build )); then
    run_cmd cargo build --release --locked --manifest-path "$repo_root/Cargo.toml" -p supernova-cli -p supernova-gui -p supernova-tray
fi

for name in supernova-ctl supernova-gui supernova-tray; do
    bin_src="$repo_root/target/release/$name"
    if (( dry_run )); then
        printf 'DRY-RUN: ZERO-GL ldd %s\n' "$bin_src"
    else
        [[ -x "$bin_src" ]] || { printf 'Missing release binary: %s (omit --skip-build)\n' "$bin_src" >&2; exit 1; }
        check_zero_gl "$bin_src"
    fi
done

if (( ! dry_run )); then
    [[ -f "$svg_src" ]] || { printf 'Missing icon SVG: %s\n' "$svg_src" >&2; exit 1; }
    [[ -f "$desktop_src" ]] || { printf 'Missing desktop template: %s\n' "$desktop_src" >&2; exit 1; }
    [[ -f "$tray_desktop_src" ]] || { printf 'Missing tray desktop template: %s\n' "$tray_desktop_src" >&2; exit 1; }
fi

run_cmd mkdir -p -- "$bin_dir" "$app_dir" "$icon_base/scalable/apps"
for name in supernova-ctl supernova-gui supernova-tray; do
    run_cmd install -m 755 -- "$repo_root/target/release/$name" "$bin_dir/$name"
done
run_cmd install -m 644 -- "$svg_src" "$icon_base/scalable/apps/supernova-gui.svg"

if command -v rsvg-convert >/dev/null 2>&1; then
    for sz in 32 48 64 128 256; do
        run_cmd mkdir -p -- "$icon_base/${sz}x${sz}/apps"
        run_cmd rsvg-convert -w "$sz" -h "$sz" -o "$icon_base/${sz}x${sz}/apps/supernova-gui.png" -- "$svg_src"
    done
else
    printf 'NOTE: rsvg-convert not found; installed scalable SVG only.\n' >&2
fi

if [[ ! -f "$icon_base/index.theme" && -f /usr/share/icons/hicolor/index.theme ]]; then
    run_cmd cp -- /usr/share/icons/hicolor/index.theme "$icon_base/index.theme"
fi

gui_exec_target=$(escape_desktop_exec_path "$bin_dir/supernova-gui")
write_desktop_from_template "$desktop_src" "$app_dir/supernova-gui.desktop" "$gui_exec_target"

tray_exec_target=$(escape_desktop_exec_path "$bin_dir/supernova-tray")
write_desktop_from_template "$tray_desktop_src" "$app_dir/supernova-tray.desktop" "$tray_exec_target"

if (( autostart )); then
    write_desktop_from_template "$tray_desktop_src" "$autostart_dir/supernova-tray.desktop" "$tray_exec_target"
fi

if (( desktop_shortcut )); then
    run_cmd mkdir -p -- "$desktop_dir"
    run_cmd install -m 755 -- "$app_dir/supernova-gui.desktop" "$desktop_dir/supernova-gui.desktop"
fi

refresh_caches

if [[ ! -f /etc/udev/rules.d/70-gamesir-supernova.rules && ! -f /usr/lib/udev/rules.d/70-gamesir-supernova.rules ]]; then
    printf 'NOTE: udev rule not installed. For non-root /dev/hidraw* access run:\n'
    printf '  sudo install -m 0644 %q /etc/udev/rules.d/ && sudo udevadm control --reload-rules && sudo udevadm trigger --subsystem-match=hidraw\n' "$udev_src"
fi

printf 'INSTALL_LOCAL: PASS\n'
