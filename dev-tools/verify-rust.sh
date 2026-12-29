#!/usr/bin/env bash
# Lean Rust verification gate for supernova-ctl (locked offline, isolated cov target, ZERO-GL ldd check).
set -Eeuo pipefail
IFS=$'\n\t'

script_dir=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)
repo_root=$(cd -- "$script_dir/.." && pwd -P)
cd "$repo_root"

quiet=0; run_cov=0; run_cov_diff=0; run_mutants=0; mutants_only=0; mutants_list=0
run_zero_gl=0; run_release_strip=0; run_deny=0; strict_tools=0
mutants_filter=""; diff_base=""; external_diff=""
test_timeout_secs="${SUPERNOVA_TEST_TIMEOUT_SECS:-180}"
[[ "$test_timeout_secs" =~ ^[1-9][0-9]*$ ]] || { printf 'Invalid SUPERNOVA_TEST_TIMEOUT_SECS: %s\n' "$test_timeout_secs" >&2; exit 2; }
[[ "${CI:-}" == "true" ]] && strict_tools=1

while (( $# > 0 )); do
    case "$1" in
        -q|--quiet) quiet=1; shift ;;
        --cov) run_cov=1; shift ;;
        --cov-diff) run_cov_diff=1; shift ;;
        --skip-footprint) shift ;; # No-op alias for multi-project verify-rust.sh contract parity.
        --mutants-diff) run_mutants=1; shift ;;
        --mutants-only) mutants_only=1; run_mutants=1; shift ;;
        --mutants-list) mutants_list=1; mutants_only=1; run_mutants=1; shift ;;
        --mutants-filter) (( $# >= 2 )) || { printf 'Missing regex after %s\n' "$1" >&2; exit 2; }; mutants_filter="$2"; run_mutants=1; shift 2 ;;
        --base) (( $# >= 2 )) || { printf 'Missing git ref after %s\n' "$1" >&2; exit 2; }; diff_base="$2"; shift 2 ;;
        --diff-file) (( $# >= 2 )) || { printf 'Missing patch path after %s\n' "$1" >&2; exit 2; }; external_diff="$2"; shift 2 ;;
        --zero-gl) run_zero_gl=1; shift ;;
        --release-strip) run_release_strip=1; shift ;;
        --deny) run_deny=1; shift ;;
        --strict-tools) strict_tools=1; shift ;;
        *) printf 'Unknown arg: %s\n' "$1" >&2; exit 2 ;;
    esac
done
[[ -n "$diff_base" && -n "$external_diff" ]] && { printf 'Cannot combine --base and --diff-file\n' >&2; exit 2; }
[[ -n "$external_diff" && ! -f "$external_diff" ]] && { printf 'Diff file not found: %s\n' "$external_diff" >&2; exit 2; }

validate_external_diff() {
    local patch="$1"
    command -v python3 >/dev/null 2>&1 || { printf 'VERIFY_RUST: FAIL (missing required tool: python3)\n' >&2; exit 1; }
    PYTHONDONTWRITEBYTECODE=1 python3 -B - "$patch" <<'PY'
import pathlib, re, sys

patch_path = pathlib.Path(sys.argv[1])
hunk_re = re.compile(r"^@@ -\d+(?:,(\d+))? \+\d+(?:,(\d+))? @@")
old_rem = 0
new_rem = 0
bad = []

def extract_path(raw: str) -> str:
    head = raw.split("\t", 1)[0].strip()
    if len(head) >= 2 and head[0] == '"' and head[-1] == '"':
        head = head[1:-1]
    return head

with patch_path.open("r", encoding="utf-8", errors="replace") as fh:
    for lineno, line in enumerate(fh, 1):
        line = line.rstrip("\r\n")
        if old_rem > 0 or new_rem > 0:
            if line.startswith(" "):
                if old_rem > 0: old_rem -= 1
                if new_rem > 0: new_rem -= 1
            elif line.startswith("-"):
                if old_rem > 0: old_rem -= 1
            elif line.startswith("+"):
                if new_rem > 0: new_rem -= 1
            elif line.startswith("\\"):
                pass
            else:
                old_rem = 0
                new_rem = 0
            continue
        m = hunk_re.match(line)
        if m:
            old_rem = 1 if m.group(1) is None else int(m.group(1))
            new_rem = 1 if m.group(2) is None else int(m.group(2))
            continue
        if line.startswith("--- ") or line.startswith("+++ "):
            prefix, rest = line[:3], line[4:]
            path = extract_path(rest)
            if path.startswith("/") and path != "/dev/null":
                bad.append((lineno, prefix, path))

if bad:
    print(f"VERIFY_RUST: FAIL (invalid --diff-file header in {patch_path}: absolute paths rejected; use diff -u --label 'a/<rel>' --label 'b/<rel>')", file=sys.stderr)
    for lineno, prefix, path in bad[:5]:
        print(f"  line {lineno}: {prefix} {path}", file=sys.stderr)
    sys.exit(2)
PY
}
if [[ -n "$external_diff" ]]; then
    validate_external_diff "$external_diff"
fi

target_dir="${CARGO_TARGET_DIR:-$repo_root/target}"
cov_target_dir="$target_dir/llvm-cov"
dirty_stamp="$target_dir/.supernova-mutants-dirty"
log=""; diff_file=""; filtered_diff=""; list_out=""; mut_dir=""; keep_log=0

clean_dirty_pkgs() {
    if [[ ! -f "$dirty_stamp" || -L "$dirty_stamp" ]]; then
        return 0
    fi
    local pkg
    while IFS= read -r pkg; do
        if [[ -n "$pkg" ]]; then
            cargo clean --target-dir "$target_dir" -p "$pkg" >/dev/null 2>&1 || true
        fi
    done < "$dirty_stamp"
    rm -f -- "$dirty_stamp"
}
cleanup() {
    clean_dirty_pkgs
    if [[ -n "$mut_dir" && -d "$mut_dir" ]]; then rm -rf -- "$mut_dir"; fi
    if [[ -n "$diff_file" && -e "$diff_file" ]]; then rm -f -- "$diff_file"; fi
    if [[ -n "$filtered_diff" && -e "$filtered_diff" ]]; then rm -f -- "$filtered_diff"; fi
    if [[ -n "$list_out" && -e "$list_out" ]]; then rm -f -- "$list_out"; fi
    if (( ! keep_log )) && [[ -n "$log" && -e "$log" ]]; then rm -f -- "$log"; fi
}
trap cleanup EXIT; trap 'exit 130' INT; trap 'exit 143' TERM
if (( quiet )); then
    log=$(mktemp /tmp/supernova-verify.XXXXXX.log)
fi
clean_dirty_pkgs

require_cmd() { command -v "$1" >/dev/null 2>&1 || { printf 'VERIFY_RUST: FAIL (missing required tool: %s)\n' "$1" >&2; exit 1; }; }
run_step() {
    local label="$1"; shift
    if (( quiet )); then
        if ! "$@" >>"$log" 2>&1; then
            keep_log=1; printf 'VERIFY_RUST: FAIL (%s) — see %s\n' "$label" "$log" >&2
            tail -n 30 "$log" >&2; exit 1
        fi
    else
        printf '=== %s ===\n' "$label"; "$@"
    fi
}
check_pkg_tool() {
    local tool="$1"; shift
    (( $# > 0 )) || return 0
    if command -v "$tool" >/dev/null 2>&1; then "$@"
    elif (( strict_tools )); then printf 'missing required tool: %s\n' "$tool" >&2; return 1
    else printf 'WARN/SKIP: %s not installed\n' "$tool" >&2; fi
}
check_udev_rules() {
    shopt -s nullglob
    local rules=(udev/*.rules) rc=0 rule line lineno=0
    shopt -u nullglob
    if (( ${#rules[@]} > 0 )); then
        check_pkg_tool udevadm udevadm verify "${rules[@]}" || rc=1
        for rule in "${rules[@]}"; do
            lineno=0
            while IFS= read -r line || [[ -n "$line" ]]; do
                lineno=$((lineno + 1))
                [[ "$line" =~ ^[[:space:]]*($|#) ]] && continue
                if [[ "$line" == *'0666'* ]]; then
                    printf 'UDEV-POLICY: %s:%d forbids world-writable 0666 mode\n' "$rule" "$lineno" >&2
                    rc=1
                fi
                if [[ "$line" == *'KERNEL=="event*"'* ]]; then
                    printf 'UDEV-POLICY: %s:%d forbids broad KERNEL=="event*" rule\n' "$rule" "$lineno" >&2
                    rc=1
                fi
                if [[ "$line" != *'ATTR{idVendor}=="3537"'* && "$line" != *'ATTRS{idVendor}=="3537"'* ]]; then
                    printf 'UDEV-POLICY: %s:%d must scope strictly to idVendor=="3537"\n' "$rule" "$lineno" >&2
                    rc=1
                fi
            done <"$rule"
        done
    fi
    return "$rc"
}
build_diff() {
    local out="$1" f rc
    if [[ -n "$diff_base" ]]; then git diff "$diff_base" >"$out"
    elif git rev-parse --verify HEAD >/dev/null 2>&1; then git diff HEAD >"$out"
    else git diff >"$out"; fi
    while IFS= read -r -d '' f; do
        [[ "$f" == *.orig ]] && continue
        rc=0; git diff --no-index -- /dev/null "$f" >>"$out" || rc=$?
        (( rc <= 1 )) || { printf 'git diff --no-index failed (rc=%d) for %s\n' "$rc" "$f" >&2; exit 1; }
    done < <(git ls-files -z --others --exclude-standard -- '*.rs')
}
dirty_crates_for_diff() {
    PYTHONDONTWRITEBYTECODE=1 python3 -B - "$1" <<'PY'
import json, pathlib, re, subprocess, sys
root = pathlib.Path.cwd().resolve()
changed = [(root / m).resolve() for m in re.findall(r"^(?:\+\+\+ b/|--- a/)(.+)$", pathlib.Path(sys.argv[1]).read_text(errors="replace"), re.M) if m != "/dev/null"]
if not changed: sys.exit(0)
meta = json.loads(subprocess.check_output(["cargo", "metadata", "--offline", "--no-deps", "--format-version", "1"]))
pkg_dirs = sorted(((p["name"], pathlib.Path(p["manifest_path"]).resolve().parent) for p in meta["packages"]), key=lambda x: len(x[1].parts), reverse=True)
touched = set()
for f in changed:
    for name, pdir in pkg_dirs:
        if f == pdir or pdir in f.parents:
            touched.add(name); break
if not touched: sys.exit(0)
pkgs = {p["name"] for p in meta["packages"]}
rev = {p: set() for p in pkgs}
for p in meta["packages"]:
    for d in p.get("dependencies", []):
        if d["name"] in pkgs: rev[d["name"]].add(p["name"])
seen, stack = set(), list(touched & pkgs)
while stack:
    cur = stack.pop()
    if cur not in seen: seen.add(cur); stack.extend(rev.get(cur, ()))
if seen: print("\n".join(sorted(seen)))
PY
}
cov_pkgs_for_diff() {
    PYTHONDONTWRITEBYTECODE=1 python3 -B - "$1" <<'PY'
import json, pathlib, re, subprocess, sys
root = pathlib.Path.cwd().resolve()
changed = [(root / m).resolve() for m in re.findall(r"^(?:\+\+\+ b/|--- a/)(.+\.rs)$", pathlib.Path(sys.argv[1]).read_text(errors="replace"), re.M)]
if not changed: sys.exit(0)
meta = json.loads(subprocess.check_output(["cargo", "metadata", "--offline", "--no-deps", "--format-version", "1"]))
pkg_dirs = sorted(((p["name"], pathlib.Path(p["manifest_path"]).resolve().parent) for p in meta["packages"]), key=lambda x: len(x[1].parts), reverse=True)
out = set()
for f in changed:
    for name, pdir in pkg_dirs:
        if f == pdir or pdir in f.parents:
            out.add(name); break
if out: print("\n".join(sorted(out)))
PY
}
workspace_bins() {
    PYTHONDONTWRITEBYTECODE=1 python3 -B -c 'import json,subprocess; m=json.loads(subprocess.check_output(["cargo","metadata","--offline","--no-deps","--format-version","1"])); print("\n".join(t["name"] for p in m["packages"] for t in p["targets"] if "bin" in t["kind"]))'
}
check_zero_gl() {
    local gl_re='libGL\.so|libGLX\.so|libEGL\.so|libvulkan\.so|libgbm\.so|libOpenGL\.so|libudev\.so|libevdev\.so|libdbus' bin out bins_raw
    local bins=()
    bins_raw=$(workspace_bins) || {
        printf 'ZERO-GL: failed to query workspace binaries\n' >&2; return 1
    }
    [[ -n "$bins_raw" ]] || { printf 'ZERO-GL: no workspace binaries found\n' >&2; return 1; }
    mapfile -t bins <<<"$bins_raw"
    for bin in "${bins[@]}"; do
        local path="$target_dir/debug/$bin"
        [[ -x "$path" ]] || { printf 'ZERO-GL: missing binary %s\n' "$path" >&2; return 1; }
        out=$(LC_ALL=C ldd "$path") || { printf 'ZERO-GL: ldd failed on %s\n' "$path" >&2; return 1; }
        if grep -qE "$gl_re" <<<"$out"; then
            printf 'ZERO-GL: forbidden GL/Vulkan/GBM/udev/evdev/dbus lib in %s:\n' "$path" >&2; grep -E "$gl_re" <<<"$out" >&2; return 1
        fi
    done
}
check_release_strip() {
    local bin out bins_raw
    local bins=()
    bins_raw=$(workspace_bins) || {
        printf 'RELEASE-STRIP: failed to query workspace binaries\n' >&2; return 1
    }
    [[ -n "$bins_raw" ]] || { printf 'RELEASE-STRIP: no workspace binaries found\n' >&2; return 1; }
    mapfile -t bins <<<"$bins_raw"
    for bin in "${bins[@]}"; do
        local path="$target_dir/release/$bin"
        [[ -x "$path" ]] || { printf 'RELEASE-STRIP: missing release binary %s\n' "$path" >&2; return 1; }
        out=$(LC_ALL=C file --brief -- "$path") || { printf 'RELEASE-STRIP: file failed on %s\n' "$path" >&2; return 1; }
        if [[ "$out" == *"not stripped"* || "$out" != *"stripped"* ]]; then
            printf 'RELEASE-STRIP: unstripped release binary %s (%s)\n' "$path" "$out" >&2; return 1
        fi
    done
}

if (( ! mutants_only )); then
    for tool in cargo rustc shellcheck python3 cargo-clippy cargo-fmt; do require_cmd "$tool"; done
    (( run_deny )) && require_cmd cargo-deny
    (( run_zero_gl )) && require_cmd ldd
    (( run_release_strip )) && require_cmd file
    (( run_cov || run_cov_diff )) && require_cmd cargo-llvm-cov
    shopt -s nullglob; sh_files=(dev-tools/*.sh); shopt -u nullglob
    (( ${#sh_files[@]} > 0 )) || { printf 'VERIFY_RUST: FAIL (no dev-tools/*.sh found)\n' >&2; exit 1; }
    run_step "shellcheck" shellcheck -S warning "${sh_files[@]}"
    run_step "udev-rules" check_udev_rules
    run_step "fmt" cargo fmt --all -- --check
    run_step "clippy" cargo clippy --workspace --all-targets --locked --offline -- -D warnings
    run_step "test-build" cargo test --workspace --no-run --locked --offline
    run_step "test" timeout -k 10 "$test_timeout_secs" cargo test --workspace --locked --offline
    (( run_deny )) && run_step "deny" cargo deny --offline check licenses bans sources
    if (( run_zero_gl )); then
        run_step "build-bins" cargo build --workspace --bins --locked --offline
        run_step "zero-gl" check_zero_gl
    fi
    (( run_release_strip )) && run_step "release-strip" check_release_strip
fi

if (( (run_cov || run_cov_diff) && ! mutants_only )); then
    cov_env=(CARGO_TARGET_DIR="$cov_target_dir")
    [[ -z "${LLVM_COV:-}" ]] && command -v llvm-cov >/dev/null 2>&1 && cov_env+=(LLVM_COV="$(command -v llvm-cov)")
    [[ -z "${LLVM_PROFDATA:-}" ]] && command -v llvm-profdata >/dev/null 2>&1 && cov_env+=(LLVM_PROFDATA="$(command -v llvm-profdata)")
    if (( run_cov )); then
        run_step "llvm-cov" env "${cov_env[@]}" timeout -k 10 "$test_timeout_secs" cargo llvm-cov --workspace --locked --offline --summary-only
    else
        if [[ -n "$external_diff" ]]; then cov_diff="$external_diff"
        else diff_file=$(mktemp /tmp/supernova-covdiff.XXXXXX.patch); build_diff "$diff_file"; cov_diff="$diff_file"; fi
        cov_args=()
        if grep -qE '^(\+\+\+ b/|--- a/)(([^/]+/)*Cargo\.toml|Cargo\.lock)$|^[+-].*#\[cfg\(feature' "$cov_diff"; then
            cov_args=(--workspace)
        else
            cov_pkgs_raw=$(cov_pkgs_for_diff "$cov_diff")
            if [[ -n "$cov_pkgs_raw" ]]; then
                mapfile -t cov_pkgs <<<"$cov_pkgs_raw"
                for p in "${cov_pkgs[@]}"; do [[ -n "$p" ]] && cov_args+=(-p "$p"); done
            fi
        fi
        [[ -n "$diff_file" ]] && { rm -f -- "$diff_file"; diff_file=""; }
        if (( ${#cov_args[@]} == 0 )); then printf 'COV_DIFF: SKIP (no crate .rs or manifest changes)\n'
        else run_step "llvm-cov-diff" env "${cov_env[@]}" timeout -k 10 "$test_timeout_secs" cargo llvm-cov "${cov_args[@]}" --locked --offline --summary-only; fi
    fi
    (( ! quiet )) || { grep -E '^TOTAL[[:space:]]' "$log" | tail -n 1 || true; }
fi

if (( run_mutants )); then
    require_cmd cargo-mutants
    if [[ -n "$external_diff" ]]; then local_diff="$external_diff"
    else diff_file=$(mktemp /tmp/supernova-diff.XXXXXX.patch); build_diff "$diff_file"; local_diff="$diff_file"; fi
    if [[ ! -s "$local_diff" ]]; then printf 'MUTANTS: SKIP (empty diff)\n'
    else
        mut_args=(--in-diff "$local_diff")
        [[ -n "$mutants_filter" ]] && mut_args+=(--re "$mutants_filter")
        filtered_diff=$(mktemp /tmp/supernova-mutfilter.XXXXXX.patch); list_out=$(mktemp /tmp/supernova-mutlist.XXXXXX.txt)
        NO_COLOR=1 CARGO_TERM_COLOR=never cargo mutants --list "${mut_args[@]}" >"$list_out"
        filter_rc=0
        PYTHONDONTWRITEBYTECODE=1 python3 -B - "$list_out" "$mutants_filter" "$filtered_diff" <<'PY' || filter_rc=$?
import pathlib, re, sys
lines = [l for l in pathlib.Path(sys.argv[1]).read_text(errors="replace").splitlines() if l.strip()]
pat, out_patch = sys.argv[2], pathlib.Path(sys.argv[3])
if not pat: sys.exit(10 if not lines else 0)
rx = re.compile(pat)
kept = [l for l in lines if rx.search(l)]
if not kept: sys.exit(10)
if len(kept) == len(lines): sys.exit(0)
by_file = {}
for l in kept:
    if (m := re.match(r"^([^:]+):(\d+):", l)): by_file.setdefault(m.group(1), set()).add(int(m.group(2)))
if not by_file: sys.exit(0)
chunks = []
for f, lns in sorted(by_file.items()):
    src = pathlib.Path(f).read_text(encoding="utf-8", errors="replace").splitlines()
    chunks.append(f"diff --git a/{f} b/{f}\n--- a/{f}\n+++ b/{f}\n")
    chunks.extend(f"@@ -{ln},0 +{ln},1 @@\n+{src[ln - 1]}\n" for ln in sorted(lns) if 1 <= ln <= len(src))
out_patch.write_text("".join(chunks), encoding="utf-8")
pathlib.Path(sys.argv[1]).write_text("\n".join(kept) + "\n", encoding="utf-8")
sys.exit(20)
PY
        if (( filter_rc == 10 )); then
            if [[ -n "$mutants_filter" ]]; then
                printf 'VERIFY_RUST: FAIL (explicit --mutants-filter matched 0 mutants: %s)\n' "$mutants_filter" >&2
                exit 1
            fi
            printf 'MUTANTS: SKIP (0 matching mutants)\n'
        elif (( filter_rc == 20 )); then mut_args=(--in-diff "$filtered_diff" --re "$mutants_filter")
        elif (( filter_rc != 0 )); then exit "$filter_rc"; fi
        if (( filter_rc != 10 )); then
            if (( mutants_list )); then cat "$list_out"
            else
                mut_dir=$(mktemp -d /var/tmp/supernova-mutants.XXXXXX); mkdir -p -- "$target_dir"
                if ! dirty_crates_for_diff "$local_diff" >"$dirty_stamp" 2>/dev/null || [[ ! -s "$dirty_stamp" ]]; then
                    PYTHONDONTWRITEBYTECODE=1 python3 -B -c 'import json,subprocess; m=json.loads(subprocess.check_output(["cargo","metadata","--offline","--no-deps","--format-version","1"])); print("\n".join(sorted(p["name"] for p in m["packages"])))' > "$dirty_stamp"
                fi
                run_step "mutants-diff" env TMPDIR="$mut_dir" CARGO_TARGET_DIR="$target_dir" CARGO_NET_OFFLINE=true \
                    cargo mutants "${mut_args[@]}" --output "$mut_dir" --copy-target=false --copy-vcs=false --timeout 60
                clean_dirty_pkgs
            fi
        fi
        rm -f -- "$filtered_diff" "$list_out"; filtered_diff=""; list_out=""
    fi
    [[ -n "$diff_file" ]] && { rm -f -- "$diff_file"; diff_file=""; }
fi
printf 'VERIFY_RUST: PASS\n'
