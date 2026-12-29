//! Hardened, bounded subprocess execution helper for `supernova-core`.
//!
//! Security invariants:
//! - Bare-basename allowlist (`ALLOWED_BINS`): no arbitrary paths, no shell (`sh -c`).
//! - Sanitized `PATH`, `LC_ALL=C`, `LANG=C` for deterministic parsing.
//! - Concurrent `stdout`/`stderr` reader threads with hard byte caps (prevents pipe deadlocks and OOM).
//! - Sleep-backed timeout loop with `kill()` + `wait()` (no busy-spin, no zombie children).

use std::ffi::OsStr;
use std::io::{self, Read};
use std::path::Path;
use std::process::{Command, ExitStatus, Stdio};
use std::thread;
use std::time::{Duration, Instant};

pub const ALLOWED_BINS: &[&str] = &[
    "curl",
    "tar",
    "sha256sum",
    "ldd",
    "git",
    "cargo",
    "journalctl",
];
const SANITIZED_PATH: &str = "/usr/bin:/bin:/usr/local/bin";
const POLL_INTERVAL: Duration = Duration::from_millis(15);

/// Options governing a bounded subprocess run.
#[derive(Debug, Clone, Copy)]
pub struct ExecOpts {
    pub timeout: Duration,
    pub max_stdout_bytes: usize,
    pub max_stderr_bytes: usize,
}

impl ExecOpts {
    #[must_use]
    pub const fn new(timeout_secs: u64, max_stdout_bytes: usize, max_stderr_bytes: usize) -> Self {
        Self {
            timeout: Duration::from_secs(timeout_secs),
            max_stdout_bytes,
            max_stderr_bytes,
        }
    }
}

/// Captured result from a completed subprocess.
#[derive(Debug, Clone)]
pub struct ExecOutput {
    pub status: ExitStatus,
    pub stdout: Vec<u8>,
    pub stderr: Vec<u8>,
    pub stdout_truncated: bool,
    pub stderr_truncated: bool,
}

/// Typed error surface for bounded subprocess execution.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum ExecError {
    DisallowedProgram(String),
    MissingTool(String),
    Timeout { program: String, secs: u64 },
    SpawnFailed { program: String, detail: String },
    WaitFailed { program: String, detail: String },
}

impl std::fmt::Display for ExecError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::DisallowedProgram(p) => write!(f, "program '{p}' is not in ALLOWED_BINS"),
            Self::MissingTool(p) => write!(f, "required tool '{p}' was not found in PATH"),
            Self::Timeout { program, secs } => {
                write!(f, "command '{program}' timed out after {secs}s")
            }
            Self::SpawnFailed { program, detail } => {
                write!(f, "failed to spawn '{program}': {detail}")
            }
            Self::WaitFailed { program, detail } => {
                write!(f, "failed while waiting for '{program}': {detail}")
            }
        }
    }
}

impl std::error::Error for ExecError {}

fn resolve_allowed_bin(program: &str) -> Result<&'static str, ExecError> {
    ALLOWED_BINS
        .iter()
        .copied()
        .find(|allowed| *allowed == program)
        .ok_or_else(|| ExecError::DisallowedProgram(program.to_owned()))
}

fn read_capped<R: Read>(mut reader: R, limit: usize) -> (Vec<u8>, bool) {
    let cap = u64::try_from(limit).unwrap_or(u64::MAX);
    let mut buf = Vec::with_capacity(limit.min(8192));
    let mut truncated = false;
    let _ = (&mut reader).take(cap).read_to_end(&mut buf);
    let mut probe = [0u8; 1];
    if matches!(reader.read(&mut probe), Ok(n) if n > 0) {
        truncated = true;
        // Drain remaining bytes so the child never stalls on SIGPIPE/EPIPE before timeout.
        let mut sink = [0u8; 4096];
        while matches!(reader.read(&mut sink), Ok(n) if n > 0) {}
    }
    (buf, truncated)
}

/// Runs an allowlisted bare-basename executable without a shell.
pub fn run_allowed(
    program: &str,
    args: &[&OsStr],
    cwd: Option<&Path>,
    opts: ExecOpts,
) -> Result<ExecOutput, ExecError> {
    let bin = resolve_allowed_bin(program)?;
    let path_env = if bin == "cargo" {
        match std::env::var("HOME") {
            Ok(home) if Path::new(&home).is_absolute() && !home.contains(':') => {
                format!("{SANITIZED_PATH}:{home}/.cargo/bin")
            }
            _ => SANITIZED_PATH.to_owned(),
        }
    } else {
        SANITIZED_PATH.to_owned()
    };
    let mut cmd = Command::new(bin);
    cmd.args(args)
        .env("PATH", path_env)
        .env("LC_ALL", "C")
        .env("LANG", "C")
        .stdin(Stdio::null())
        .stdout(Stdio::piped())
        .stderr(Stdio::piped());
    if let Some(dir) = cwd {
        cmd.current_dir(dir);
    }
    spawn_and_collect(bin, cmd, opts)
}

/// Runs an explicit regular executable path strictly for smoke-testing staged sibling binaries
/// (e.g. `<staging>/supernova-ctl --version`). Never uses `$PATH` or a shell.
pub fn run_verified_binary_smoke(
    binary: &Path,
    arg: &str,
    opts: ExecOpts,
) -> Result<ExecOutput, ExecError> {
    if !binary.is_absolute()
        || !std::fs::symlink_metadata(binary).is_ok_and(|m| m.file_type().is_file())
    {
        return Err(ExecError::DisallowedProgram(binary.display().to_string()));
    }
    let mut cmd = Command::new(binary);
    cmd.arg(arg)
        .env("PATH", SANITIZED_PATH)
        .env("LC_ALL", "C")
        .env("LANG", "C")
        .stdin(Stdio::null())
        .stdout(Stdio::piped())
        .stderr(Stdio::piped());
    let label = binary
        .file_name()
        .and_then(OsStr::to_str)
        .unwrap_or("binary");
    spawn_and_collect(label, cmd, opts)
}

fn spawn_and_collect(
    label: &str,
    mut cmd: Command,
    opts: ExecOpts,
) -> Result<ExecOutput, ExecError> {
    let mut child = cmd.spawn().map_err(|e| {
        if e.kind() == io::ErrorKind::NotFound {
            ExecError::MissingTool(label.to_owned())
        } else {
            ExecError::SpawnFailed {
                program: label.to_owned(),
                detail: e.to_string(),
            }
        }
    })?;

    let stdout_pipe = child.stdout.take();
    let stderr_pipe = child.stderr.take();
    let max_out = opts.max_stdout_bytes;
    let max_err = opts.max_stderr_bytes;

    let out_handle = thread::spawn(move || {
        stdout_pipe.map_or_else(|| (Vec::new(), false), |r| read_capped(r, max_out))
    });
    let err_handle = thread::spawn(move || {
        stderr_pipe.map_or_else(|| (Vec::new(), false), |r| read_capped(r, max_err))
    });

    let deadline = Instant::now() + opts.timeout;
    let status = loop {
        match child.try_wait() {
            Ok(Some(st)) => break st,
            Ok(None) => {
                if Instant::now() >= deadline {
                    let _ = child.kill();
                    let _ = child.wait();
                    let _ = out_handle.join();
                    let _ = err_handle.join();
                    return Err(ExecError::Timeout {
                        program: label.to_owned(),
                        secs: opts.timeout.as_secs(),
                    });
                }
                thread::sleep(POLL_INTERVAL);
            }
            Err(e) => {
                let _ = child.kill();
                let _ = child.wait();
                let _ = out_handle.join();
                let _ = err_handle.join();
                return Err(ExecError::WaitFailed {
                    program: label.to_owned(),
                    detail: e.to_string(),
                });
            }
        }
    };

    let (stdout, stdout_truncated) = out_handle.join().unwrap_or_else(|_| (Vec::new(), false));
    let (stderr, stderr_truncated) = err_handle.join().unwrap_or_else(|_| (Vec::new(), false));

    Ok(ExecOutput {
        status,
        stdout,
        stderr,
        stdout_truncated,
        stderr_truncated,
    })
}

/// Convenience wrapper for string arguments (`&[&str]`).
pub fn run_allowed_strs(
    program: &str,
    args: &[&str],
    cwd: Option<&Path>,
    opts: ExecOpts,
) -> Result<ExecOutput, ExecError> {
    let os_args: Vec<&OsStr> = args.iter().map(OsStr::new).collect();
    run_allowed(program, &os_args, cwd, opts)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn disallowed_program_is_rejected_without_spawning() {
        let err = run_allowed_strs(
            "sh",
            &["-c", "echo pwned"],
            None,
            ExecOpts::new(2, 1024, 1024),
        )
        .expect_err("shell must be blocked");
        assert!(matches!(err, ExecError::DisallowedProgram(ref p) if p == "sh"));

        let err2 = run_allowed_strs("/usr/bin/curl", &[], None, ExecOpts::new(2, 1024, 1024))
            .expect_err("absolute paths must be blocked from ALLOWED_BINS");
        assert!(matches!(err2, ExecError::DisallowedProgram(_)));
    }

    #[test]
    fn read_capped_truncates_cleanly_and_drains_remaining() {
        let data = b"abcdefghij".to_vec();
        let (buf, trunc) = read_capped(io::Cursor::new(data), 4);
        assert_eq!(buf, b"abcd");
        assert!(trunc);

        let exact = b"abcd".to_vec();
        let (buf2, trunc2) = read_capped(io::Cursor::new(exact), 4);
        assert_eq!(buf2, b"abcd");
        assert!(!trunc2);
    }

    #[test]
    fn relative_smoke_binary_path_is_rejected() {
        let err = run_verified_binary_smoke(
            Path::new("relative-bin"),
            "--version",
            ExecOpts::new(2, 1024, 1024),
        )
        .expect_err("relative path must fail closed");
        assert!(matches!(err, ExecError::DisallowedProgram(_)));
    }

    #[test]
    fn allowed_bins_smoke_with_ldd_or_tar_version() {
        let out = run_allowed_strs("tar", &["--version"], None, ExecOpts::new(5, 4096, 1024))
            .expect("tar --version should run");
        assert!(out.status.success());
        assert!(!out.stdout_truncated);
        assert!(
            String::from_utf8_lossy(&out.stdout)
                .to_lowercase()
                .contains("tar")
        );
    }

    #[test]
    fn exec_error_display_is_informative() {
        assert!(
            ExecError::MissingTool("curl".to_owned())
                .to_string()
                .contains("curl")
        );
        assert!(
            ExecError::Timeout {
                program: "curl".to_owned(),
                secs: 8
            }
            .to_string()
            .contains("8s")
        );
    }
}
