# Contributing to supernova-ctl

Keep changes minimal, offline-testable, and aligned with the project's safety, ZERO-GL, and privacy invariants.

## Prerequisites

- Linux with `pkg-config`, `fontconfig`, `wayland`, `x11`, and `xkbcommon` development headers
- Rust stable toolchain (edition 2024; `supernova-core`/`supernova-cli` MSRV `1.85`, `supernova-gui`/`supernova-tray` MSRV `1.95` for Slint `1.19.1`) with `rustfmt` and `clippy`
- `shellcheck` and `python3` (required by `dev-tools/verify-rust.sh`)
- Optional (CI / release checks): `udevadm`, `cargo-deny`, `cargo-mutants`, `file`, `namcap`

## Verification

Run before opening a pull request:

```bash
./dev-tools/verify-rust.sh --strict-tools --zero-gl --deny
```

Targeted flags in `dev-tools/verify-rust.sh`:

- `-q` / `--quiet`: concise output; retains `/tmp/supernova-verify.*.log` on failure
- `--zero-gl`: builds workspace binaries and asserts via `ldd` that no GL/Vulkan/GBM libraries are linked
- `--deny`: runs `cargo deny --offline check licenses bans sources` against `deny.toml`
- `--release-strip`: asserts existing `target/release/*` workspace binaries are stripped
- `--cov-diff` / `--mutants-diff`: isolated `target/llvm-cov` coverage and `cargo-mutants --in-diff` checks

## Key Invariants

- **ZERO-GL:** `supernova-gui` and `supernova-tray` must never link `libGL`, `libGLX`, `libEGL`, `libvulkan`, `libgbm`, or `libOpenGL`.
- **Hardware Safety:** keep atomic RMW + rollback on writes, descriptor/device-type guards, and explicit RAM-only vs flash (`0x08/03`) semantics. Preserve firmware compatibility write gates.
- **No Unchecked Panics:** workspace lints deny `dbg!`, `todo!`, `unimplemented!` and warn on `unwrap_used` in runtime code. Every `unsafe` block requires a `// SAFETY:` comment.
- **Offline Tests:** unit and headless Slint tests must pass without a physical controller, Wayland/X11 server, or live D-Bus session.
- **Privacy / OPSEC:** never commit backups (`*_backup.json`), packet captures (`*.pcapng`), hardware serials/real MACs, hardcoded home paths, local IPs, or internal planning documents.
