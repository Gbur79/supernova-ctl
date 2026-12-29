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

const MAX_READ_EINTR_RETRIES: usize = 64;

fn read_capped<R: Read>(mut reader: R, limit: usize) -> (Vec<u8>, bool) {
    let cap = u64::try_from(limit).unwrap_or(u64::MAX);
    let mut buf = Vec::with_capacity(limit.min(8192));
    let mut truncated = false;
    let _ = (&mut reader).take(cap).read_to_end(&mut buf);
    let mut probe = [0u8; 1];
    let mut eintr = 0usize;
    let has_more = loop {
        match reader.read(&mut probe) {
            Ok(n) => break n > 0,
            Err(e) if e.kind() == io::ErrorKind::Interrupted && eintr < MAX_READ_EINTR_RETRIES => {
                eintr = eintr.saturating_add(1);
            }
            Err(_) => break false,
        }
    };
    if has_more {
        truncated = true;
        // Drain remaining bytes so the child never stalls on SIGPIPE/EPIPE before timeout.
        let mut sink = [0u8; 4096];
        let mut sink_eintr = 0usize;
        loop {
            match reader.read(&mut sink) {
                Ok(0) => break,
                Ok(_) => {}
                Err(e)
                    if e.kind() == io::ErrorKind::Interrupted
                        && sink_eintr < MAX_READ_EINTR_RETRIES =>
                {
                    sink_eintr = sink_eintr.saturating_add(1);
                }
                Err(_) => break,
            }
        }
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

    let deadline = Instant::now().checked_add(opts.timeout);
    let status = loop {
        match child.try_wait() {
            Ok(Some(st)) => break st,
            Ok(None) => {
                if deadline.is_some_and(|d| Instant::now() >= d) {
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

    #[test]
    fn read_capped_retries_interrupted_on_probe_and_sink() {
        struct FlakyReader {
            data: Vec<u8>,
            pos: usize,
            probe_eintr_left: usize,
            sink_eintr_left: usize,
        }
        impl Read for FlakyReader {
            fn read(&mut self, buf: &mut [u8]) -> io::Result<usize> {
                if self.pos == 4 && self.probe_eintr_left > 0 {
                    self.probe_eintr_left -= 1;
                    return Err(io::Error::from(io::ErrorKind::Interrupted));
                }
                if self.pos > 4 && self.sink_eintr_left > 0 {
                    self.sink_eintr_left -= 1;
                    return Err(io::Error::from(io::ErrorKind::Interrupted));
                }
                let rem = self.data.len().saturating_sub(self.pos);
                let n = rem.min(buf.len());
                buf[..n].copy_from_slice(&self.data[self.pos..self.pos + n]);
                self.pos += n;
                Ok(n)
            }
        }

        let mut reader = FlakyReader {
            data: b"abcdefghij".to_vec(),
            pos: 0,
            probe_eintr_left: 2,
            sink_eintr_left: 1,
        };
        let (buf, trunc) = read_capped(&mut reader, 4);
        assert_eq!(buf, b"abcd");
        assert!(trunc);
        assert_eq!(reader.pos, 10);
        assert_eq!(reader.probe_eintr_left, 0);
        assert_eq!(reader.sink_eintr_left, 0);

        struct ErrOnRead {
            prefix: &'static [u8],
            pos: usize,
            err_kind: io::ErrorKind,
            err_after_extra: usize,
        }
        impl Read for ErrOnRead {
            fn read(&mut self, buf: &mut [u8]) -> io::Result<usize> {
                if self.pos < self.prefix.len() {
                    let n = (self.prefix.len() - self.pos).min(buf.len());
                    buf[..n].copy_from_slice(&self.prefix[self.pos..self.pos + n]);
                    self.pos += n;
                    return Ok(n);
                }
                if self.err_after_extra > 0 {
                    self.err_after_extra -= 1;
                    buf[0] = b'x';
                    return Ok(1);
                }
                Err(io::Error::from(self.err_kind))
            }
        }
        let (pbuf, ptrunc) = read_capped(
            ErrOnRead {
                prefix: b"abcd",
                pos: 0,
                err_kind: io::ErrorKind::BrokenPipe,
                err_after_extra: 0,
            },
            4,
        );
        assert_eq!(pbuf, b"abcd");
        assert!(!ptrunc);

        let mut sink_calls = 0usize;
        struct CountErrAfterProbe<'a> {
            pos: usize,
            calls_after_probe: &'a mut usize,
        }
        impl Read for CountErrAfterProbe<'_> {
            fn read(&mut self, buf: &mut [u8]) -> io::Result<usize> {
                if self.pos < 4 {
                    let n = (4 - self.pos).min(buf.len());
                    buf[..n].copy_from_slice(&b"abcd"[self.pos..self.pos + n]);
                    self.pos += n;
                    return Ok(n);
                }
                if self.pos == 4 {
                    self.pos += 1;
                    buf[0] = b'x';
                    return Ok(1);
                }
                *self.calls_after_probe += 1;
                Err(io::Error::from(io::ErrorKind::BrokenPipe))
            }
        }
        let (sbuf, strunc) = read_capped(
            CountErrAfterProbe {
                pos: 0,
                calls_after_probe: &mut sink_calls,
            },
            4,
        );
        assert_eq!(sbuf, b"abcd");
        assert!(strunc);
        assert_eq!(sink_calls, 1);

        // Bound EINTR storms on both probe and sink (exact MAX_READ_EINTR_RETRIES + 1 reads).
        struct EintrStorm<'a> {
            pos: usize,
            emit_extra: bool,
            eintr_calls: &'a mut usize,
        }
        impl Read for EintrStorm<'_> {
            fn read(&mut self, buf: &mut [u8]) -> io::Result<usize> {
                if self.pos < 4 {
                    let n = (4 - self.pos).min(buf.len());
                    buf[..n].copy_from_slice(&b"abcd"[self.pos..self.pos + n]);
                    self.pos += n;
                    return Ok(n);
                }
                if self.emit_extra {
                    self.emit_extra = false;
                    buf[0] = b'x';
                    return Ok(1);
                }
                *self.eintr_calls += 1;
                Err(io::Error::from(io::ErrorKind::Interrupted))
            }
        }
        let mut probe_storm_calls = 0usize;
        let (psbuf, pstrunc) = read_capped(
            EintrStorm {
                pos: 0,
                emit_extra: false,
                eintr_calls: &mut probe_storm_calls,
            },
            4,
        );
        assert_eq!(psbuf, b"abcd");
        assert!(!pstrunc);
        assert_eq!(probe_storm_calls, MAX_READ_EINTR_RETRIES + 1);

        let mut sink_storm_calls = 0usize;
        let (ssbuf, sstrunc) = read_capped(
            EintrStorm {
                pos: 0,
                emit_extra: true,
                eintr_calls: &mut sink_storm_calls,
            },
            4,
        );
        assert_eq!(ssbuf, b"abcd");
        assert!(sstrunc);
        assert_eq!(sink_storm_calls, MAX_READ_EINTR_RETRIES + 1);
    }

    #[test]
    fn run_verified_binary_smoke_enforces_timeout_and_drains_large_pipes() {
        use std::os::unix::fs::PermissionsExt;

        let dir = std::env::temp_dir().join(format!("supernova-exec-test-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).expect("create temp test dir");
        let script = dir.join("helper.sh");
        std::fs::write(
            &script,
            "#!/bin/sh\nif [ \"$1\" = \"sleep\" ]; then\n  exec sleep 2\nfi\nhead -c 131072 /dev/zero | tr '\\0' 'o'\nhead -c 131072 /dev/zero | tr '\\0' 'e' >&2\n",
        )
        .expect("write helper script");
        let mut perms = std::fs::metadata(&script)
            .expect("stat helper script")
            .permissions();
        perms.set_mode(0o755);
        std::fs::set_permissions(&script, perms).expect("chmod helper script");

        let timeout_err = run_verified_binary_smoke(
            &script,
            "sleep",
            ExecOpts {
                timeout: Duration::from_millis(80),
                max_stdout_bytes: 1024,
                max_stderr_bytes: 1024,
            },
        )
        .expect_err("long-running process must time out");
        assert!(matches!(timeout_err, ExecError::Timeout { .. }));

        let large = run_verified_binary_smoke(
            &script,
            "pipes",
            ExecOpts {
                timeout: Duration::from_secs(5),
                max_stdout_bytes: 4096,
                max_stderr_bytes: 2048,
            },
        )
        .expect("large stdout/stderr pipes must drain without deadlocking");
        assert!(large.status.success());
        assert_eq!(large.stdout.len(), 4096);
        assert_eq!(large.stderr.len(), 2048);
        assert!(large.stdout_truncated);
        assert!(large.stderr_truncated);

        let _ = std::fs::remove_dir_all(&dir);
    }
}
