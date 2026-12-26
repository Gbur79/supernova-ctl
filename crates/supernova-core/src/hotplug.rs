//! Event-driven Linux `/dev/hidraw*` hotplug watcher backed by `inotify` + `eventfd` + `poll`.
//!
//! Zero external crates beyond existing `libc`. All `unsafe` blocks contain a single FFI call
//! with an explicit `// SAFETY:` justification, and every file descriptor is wrapped in `OwnedFd`
//! immediately after `check_posix_rc` validation so partial initialization cannot leak fds.

use std::ffi::CString;
use std::io;
use std::mem::{offset_of, size_of};
use std::os::fd::{AsRawFd, FromRawFd, OwnedFd};
use std::os::unix::ffi::OsStrExt;
use std::path::Path;
use std::sync::Arc;
use std::time::{Duration, Instant};

use crate::ipc::check_posix_rc;

/// Default debounce window after the first `hidraw*` event so `udev` finishes applying
/// permissions and symlinks before consumers probe `/dev/hidraw*`.
pub const DEFAULT_HOTPLUG_DEBOUNCE: Duration = Duration::from_millis(250);

const WATCH_MASK: u32 = libc::IN_CREATE | libc::IN_DELETE | libc::IN_ATTRIB;
const INOTIFY_HEADER_SIZE: usize = size_of::<libc::inotify_event>();
const INOTIFY_MASK_OFFSET: usize = offset_of!(libc::inotify_event, mask);
const INOTIFY_LEN_OFFSET: usize = offset_of!(libc::inotify_event, len);
const INOTIFY_BUF_LEN: usize = 4096;

const _: () = assert!(INOTIFY_HEADER_SIZE == 16);
const _: () = assert!(INOTIFY_MASK_OFFSET + 4 <= INOTIFY_HEADER_SIZE);
const _: () = assert!(INOTIFY_LEN_OFFSET + 4 <= INOTIFY_HEADER_SIZE);

/// Result of waiting for a `/dev/hidraw*` hotplug event.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum HotplugWaitOutcome {
    /// At least one matching `hidraw*` event (or `IN_Q_OVERFLOW`) arrived and debounce settled.
    Changed,
    /// Interrupted cleanly via [`HotplugWaker::wake`].
    Woken,
    /// The caller's timeout expired with no matching `hidraw*` event.
    Timeout,
    /// Fatal `poll`/`inotify` error; callers should degrade to periodic timer polling.
    Error,
}

/// Internal classification of a single `poll()` wakeup.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PollAction {
    Woken,
    InotifyReady,
    Error,
    Idle,
}

/// Thread-safe handle that cleanly wakes and unblocks [`HidrawWatcher::wait_event`].
#[derive(Clone)]
pub struct HotplugWaker {
    fd: Arc<OwnedFd>,
}

impl HotplugWaker {
    /// Signals the paired [`HidrawWatcher`] to return [`HotplugWaitOutcome::Woken`].
    pub fn wake(&self) {
        let val = 1_u64.to_ne_bytes();
        loop {
            // SAFETY: `self.fd` is an open `eventfd` owned by `Arc<OwnedFd>` for the duration of
            // this call, and `val` is a valid initialized 8-byte buffer.
            let rc = unsafe { libc::write(self.fd.as_raw_fd(), val.as_ptr().cast(), val.len()) };
            if rc >= 0 {
                return;
            }
            let err = io::Error::last_os_error();
            if err.kind() == io::ErrorKind::Interrupted {
                continue;
            }
            // `EAGAIN`/`EWOULDBLOCK` means the counter is saturated and a wakeup is already pending.
            return;
        }
    }
}

/// Linux `inotify` watcher for `/dev/hidraw*` creation, removal, and permission updates.
pub struct HidrawWatcher {
    inotify_fd: OwnedFd,
    watch_fd: libc::c_int,
    wake_fd: Arc<OwnedFd>,
}

impl HidrawWatcher {
    /// Opens a watcher on `/dev` watching `IN_CREATE | IN_DELETE | IN_ATTRIB`.
    pub fn new() -> io::Result<Self> {
        Self::new_at(Path::new("/dev"))
    }

    /// Opens a watcher on an arbitrary directory (useful for hermetic unit tests).
    pub fn new_at(dir: &Path) -> io::Result<Self> {
        let path_c = CString::new(dir.as_os_str().as_bytes()).map_err(|_| {
            io::Error::new(
                io::ErrorKind::InvalidInput,
                "hotplug watch path contains NUL",
            )
        })?;

        // SAFETY: `inotify_init1` has no pointer preconditions and returns a new fd or `-1`.
        let raw_in =
            check_posix_rc(unsafe { libc::inotify_init1(libc::IN_NONBLOCK | libc::IN_CLOEXEC) })?;
        // SAFETY: `check_posix_rc` verified `raw_in >= 0` is a uniquely owned new descriptor.
        let inotify_fd = unsafe { OwnedFd::from_raw_fd(raw_in) };

        // SAFETY: `inotify_fd` is valid and `path_c` is a NUL-terminated C string living across the call.
        let watch_fd = check_posix_rc(unsafe {
            libc::inotify_add_watch(inotify_fd.as_raw_fd(), path_c.as_ptr(), WATCH_MASK)
        })?;

        // SAFETY: `eventfd` has no pointer preconditions and returns a new fd or `-1`.
        let raw_ev =
            check_posix_rc(unsafe { libc::eventfd(0, libc::EFD_NONBLOCK | libc::EFD_CLOEXEC) })?;
        // SAFETY: `check_posix_rc` verified `raw_ev >= 0` is a uniquely owned new descriptor.
        let wake_fd = Arc::new(unsafe { OwnedFd::from_raw_fd(raw_ev) });

        Ok(Self {
            inotify_fd,
            watch_fd,
            wake_fd,
        })
    }

    /// Returns a cloneable waker that unblocks [`Self::wait_event`].
    #[must_use]
    pub fn waker(&self) -> HotplugWaker {
        HotplugWaker {
            fd: Arc::clone(&self.wake_fd),
        }
    }

    /// Waits up to `timeout` for a `hidraw*` event, coalescing bursts across `debounce`.
    #[must_use]
    pub fn wait_event(&self, timeout: Duration, debounce: Duration) -> HotplugWaitOutcome {
        let deadline = Instant::now().checked_add(timeout);
        loop {
            let remaining =
                deadline.map_or(timeout, |d| d.saturating_duration_since(Instant::now()));
            match self.poll_once(remaining) {
                PollAction::Woken => return HotplugWaitOutcome::Woken,
                PollAction::Error => return HotplugWaitOutcome::Error,
                PollAction::Idle => {
                    if deadline.is_some_and(|d| Instant::now() >= d) {
                        return HotplugWaitOutcome::Timeout;
                    }
                }
                PollAction::InotifyReady => {
                    let Ok(matched) = self.drain_inotify() else {
                        return HotplugWaitOutcome::Error;
                    };
                    if matched {
                        return self.finish_debounce(debounce);
                    }
                    if deadline.is_some_and(|d| Instant::now() >= d) {
                        return HotplugWaitOutcome::Timeout;
                    }
                }
            }
        }
    }

    fn finish_debounce(&self, debounce: Duration) -> HotplugWaitOutcome {
        if debounce.is_zero() {
            return HotplugWaitOutcome::Changed;
        }
        let debounce_deadline = Instant::now().checked_add(debounce);
        loop {
            let remaining =
                debounce_deadline.map_or(debounce, |d| d.saturating_duration_since(Instant::now()));
            if remaining.is_zero() {
                return HotplugWaitOutcome::Changed;
            }
            match self.poll_once(remaining) {
                PollAction::Woken => return HotplugWaitOutcome::Woken,
                PollAction::Error => return HotplugWaitOutcome::Error,
                PollAction::Idle => return HotplugWaitOutcome::Changed,
                PollAction::InotifyReady => {
                    if self.drain_inotify().is_err() {
                        return HotplugWaitOutcome::Error;
                    }
                }
            }
        }
    }

    fn poll_once(&self, timeout: Duration) -> PollAction {
        let deadline = Instant::now().checked_add(timeout);
        loop {
            let rem = deadline.map_or(timeout, |d| d.saturating_duration_since(Instant::now()));
            let mut fds = [
                libc::pollfd {
                    fd: self.inotify_fd.as_raw_fd(),
                    events: libc::POLLIN,
                    revents: 0,
                },
                libc::pollfd {
                    fd: self.wake_fd.as_raw_fd(),
                    events: libc::POLLIN,
                    revents: 0,
                },
            ];
            // SAFETY: `fds` points to 2 initialized `libc::pollfd` structs valid for this call.
            let rc = unsafe { libc::poll(fds.as_mut_ptr(), 2, poll_timeout_ms(rem)) };
            if rc < 0 {
                let err = io::Error::last_os_error();
                if err.kind() == io::ErrorKind::Interrupted {
                    continue;
                }
                return PollAction::Error;
            }
            if rc == 0 {
                return PollAction::Idle;
            }
            let action = check_poll_revents(fds[0].revents, fds[1].revents);
            if action == PollAction::Woken {
                self.drain_waker();
            }
            return action;
        }
    }

    fn drain_inotify(&self) -> io::Result<bool> {
        let mut buf = [0_u8; INOTIFY_BUF_LEN];
        let mut matched = false;
        loop {
            // SAFETY: `self.inotify_fd` is valid and `buf` is a valid mutable byte buffer.
            let rc = unsafe {
                libc::read(
                    self.inotify_fd.as_raw_fd(),
                    buf.as_mut_ptr().cast(),
                    buf.len(),
                )
            };
            if rc > 0 {
                let n = usize::try_from(rc).unwrap_or(0).min(buf.len());
                matched |= buffer_has_hidraw_event(&buf[..n]);
                continue;
            }
            if rc == 0 {
                break;
            }
            let err = io::Error::last_os_error();
            if err.kind() == io::ErrorKind::Interrupted {
                continue;
            }
            if err.kind() == io::ErrorKind::WouldBlock {
                break;
            }
            return Err(err);
        }
        Ok(matched)
    }

    fn drain_waker(&self) {
        let mut buf = [0_u8; 8];
        loop {
            // SAFETY: `self.wake_fd` is valid and `buf` is a valid 8-byte buffer for `eventfd` read.
            let rc =
                unsafe { libc::read(self.wake_fd.as_raw_fd(), buf.as_mut_ptr().cast(), buf.len()) };
            if rc >= 0 {
                break;
            }
            let err = io::Error::last_os_error();
            if err.kind() == io::ErrorKind::Interrupted {
                continue;
            }
            break;
        }
    }
}

impl Drop for HidrawWatcher {
    fn drop(&mut self) {
        if self.watch_fd >= 0 {
            // SAFETY: `self.inotify_fd` is still open until after `drop()` completes.
            let _ = unsafe { libc::inotify_rm_watch(self.inotify_fd.as_raw_fd(), self.watch_fd) };
        }
    }
}

/// Returns `true` iff `bytes` is strictly `hidraw` followed by one or more ASCII digits.
#[must_use]
pub fn is_hidraw_event_name(bytes: &[u8]) -> bool {
    bytes
        .strip_prefix(b"hidraw")
        .is_some_and(|rest| !rest.is_empty() && rest.iter().all(u8::is_ascii_digit))
}

/// Returns `true` if a raw `inotify` read buffer contains a relevant `hidraw*` event or queue overflow.
#[must_use]
pub fn buffer_has_hidraw_event(buf: &[u8]) -> bool {
    let mut offset: usize = 0;
    while buf.len().saturating_sub(offset) >= INOTIFY_HEADER_SIZE {
        let Some(mask_bytes) = buf
            .get(offset + INOTIFY_MASK_OFFSET..offset + INOTIFY_MASK_OFFSET + 4)
            .and_then(|s| <[u8; 4]>::try_from(s).ok())
        else {
            break;
        };
        let Some(len_bytes) = buf
            .get(offset + INOTIFY_LEN_OFFSET..offset + INOTIFY_LEN_OFFSET + 4)
            .and_then(|s| <[u8; 4]>::try_from(s).ok())
        else {
            break;
        };
        let mask = u32::from_ne_bytes(mask_bytes);
        let name_len = u32::from_ne_bytes(len_bytes);
        if (mask & libc::IN_Q_OVERFLOW) != 0 {
            return true;
        }
        let Some(name_start) = offset.checked_add(INOTIFY_HEADER_SIZE) else {
            break;
        };
        let Ok(name_len_usize) = usize::try_from(name_len) else {
            break;
        };
        let Some(name_end) = name_start.checked_add(name_len_usize) else {
            break;
        };
        let Some(raw_name) = buf.get(name_start..name_end) else {
            break;
        };
        if (mask & WATCH_MASK) != 0 {
            let trimmed = raw_name.split(|&b| b == 0).next().unwrap_or(&[]);
            if is_hidraw_event_name(trimmed) {
                return true;
            }
        }
        offset = name_end;
    }
    false
}

/// Converts a `Duration` to a bounded `poll(2)` timeout in milliseconds (`1` for sub-ms non-zero).
#[must_use]
pub fn poll_timeout_ms(timeout: Duration) -> libc::c_int {
    if timeout.is_zero() {
        return 0;
    }
    let clamped = timeout.as_millis().min(libc::c_int::MAX as u128);
    let ms = libc::c_int::try_from(clamped).unwrap_or(libc::c_int::MAX);
    if ms == 0 { 1 } else { ms }
}

const WAKE_REVENTS_MASK: libc::c_short =
    libc::POLLIN | libc::POLLERR | libc::POLLHUP | libc::POLLNVAL;
const ERROR_REVENTS_MASK: libc::c_short = libc::POLLERR | libc::POLLHUP | libc::POLLNVAL;

/// Classifies `poll(2)` `revents` for `[inotify_fd, wake_fd]` with wake priority.
#[must_use]
pub const fn check_poll_revents(
    inotify_revents: libc::c_short,
    wake_revents: libc::c_short,
) -> PollAction {
    if (wake_revents & WAKE_REVENTS_MASK) != 0 {
        PollAction::Woken
    } else if (inotify_revents & ERROR_REVENTS_MASK) != 0 {
        PollAction::Error
    } else if (inotify_revents & libc::POLLIN) != 0 {
        PollAction::InotifyReady
    } else {
        PollAction::Idle
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::fs::{self, File};
    use std::os::unix::fs::PermissionsExt;
    use std::sync::atomic::{AtomicUsize, Ordering};
    use std::thread;

    static TEMP_SEQ: AtomicUsize = AtomicUsize::new(0);

    fn make_temp_dir(label: &str) -> std::path::PathBuf {
        let id = TEMP_SEQ.fetch_add(1, Ordering::Relaxed);
        let dir = std::env::temp_dir().join(format!(
            "supernova-hotplug-{label}-{}-{id}",
            std::process::id()
        ));
        let _ = fs::remove_dir_all(&dir);
        fs::create_dir_all(&dir).expect("create temp dir");
        dir
    }

    fn push_event(out: &mut Vec<u8>, wd: i32, mask: u32, cookie: u32, name: &[u8]) {
        let padded_len = if name.is_empty() {
            0
        } else {
            (name.len() + 1).div_ceil(4) * 4
        };
        out.extend_from_slice(&wd.to_ne_bytes());
        out.extend_from_slice(&mask.to_ne_bytes());
        out.extend_from_slice(&cookie.to_ne_bytes());
        let len_u32 = u32::try_from(padded_len).expect("len fits u32");
        out.extend_from_slice(&len_u32.to_ne_bytes());
        out.extend_from_slice(name);
        out.resize(out.len() + (padded_len - name.len()), 0);
    }

    #[test]
    fn hidraw_event_name_matching() {
        assert!(is_hidraw_event_name(b"hidraw0"));
        assert!(is_hidraw_event_name(b"hidraw12"));
        assert!(is_hidraw_event_name(b"hidraw999"));

        assert!(!is_hidraw_event_name(b""));
        assert!(!is_hidraw_event_name(b"hidraw"));
        assert!(!is_hidraw_event_name(b"hidraw0\0"));
        assert!(!is_hidraw_event_name(b"hidraw0a"));
        assert!(!is_hidraw_event_name(b"hidraw-1"));
        assert!(!is_hidraw_event_name(b"xhidraw0"));
        assert!(!is_hidraw_event_name(b"input0"));
        assert!(!is_hidraw_event_name(b"hidraw0.tmp"));
    }

    #[test]
    fn buffer_parsing_handles_matching_nonmatching_overflow_and_truncation() {
        // Empty and truncated header.
        assert!(!buffer_has_hidraw_event(&[]));
        assert!(!buffer_has_hidraw_event(&[0_u8; INOTIFY_HEADER_SIZE - 1]));

        // Non-matching device followed by matching CREATE.
        let mut buf = Vec::new();
        push_event(&mut buf, 1, libc::IN_CREATE, 0, b"null");
        assert!(!buffer_has_hidraw_event(&buf));
        push_event(&mut buf, 1, libc::IN_CREATE, 0, b"hidraw3");
        assert!(buffer_has_hidraw_event(&buf));

        // Non-zero offset with matching event at second slot checks offset math.
        let mut multi = Vec::new();
        push_event(&mut multi, 1, libc::IN_CREATE, 0, b"event0");
        push_event(&mut multi, 1, libc::IN_ATTRIB, 0, b"hidraw1");
        assert!(buffer_has_hidraw_event(&multi));

        // Empty name with CREATE mask is safely ignored.
        let mut empty_name = Vec::new();
        push_event(&mut empty_name, 1, libc::IN_CREATE, 0, b"");
        assert!(!buffer_has_hidraw_event(&empty_name));

        // DELETE and ATTRIB match; unrelated mask ignored.
        for (mask, expected) in [
            (libc::IN_DELETE, true),
            (libc::IN_ATTRIB, true),
            (libc::IN_OPEN, false),
            (libc::IN_ACCESS, false),
        ] {
            let mut single = Vec::new();
            push_event(&mut single, 1, mask, 0, b"hidraw0");
            assert_eq!(buffer_has_hidraw_event(&single), expected);
        }

        // Queue overflow triggers fail-closed match even with empty name.
        let mut overflow = Vec::new();
        push_event(&mut overflow, -1, libc::IN_Q_OVERFLOW, 0, b"");
        assert!(buffer_has_hidraw_event(&overflow));

        // Truncated name payload safely stops without panic or false match.
        let mut truncated = Vec::new();
        push_event(&mut truncated, 1, libc::IN_CREATE, 0, b"hidraw7");
        truncated.pop();
        assert!(!buffer_has_hidraw_event(&truncated));
    }

    #[test]
    fn poll_timeout_and_revents_classification() {
        assert_eq!(poll_timeout_ms(Duration::ZERO), 0);
        assert_eq!(poll_timeout_ms(Duration::from_nanos(1)), 1);
        assert_eq!(poll_timeout_ms(Duration::from_micros(999)), 1);
        assert_eq!(poll_timeout_ms(Duration::from_millis(250)), 250);
        assert_eq!(poll_timeout_ms(Duration::from_secs(u64::MAX)), i32::MAX);

        assert_eq!(check_poll_revents(0, libc::POLLIN), PollAction::Woken);
        assert_eq!(
            check_poll_revents(libc::POLLIN, libc::POLLIN),
            PollAction::Woken
        );
        assert_eq!(check_poll_revents(0, libc::POLLERR), PollAction::Woken);
        assert_eq!(check_poll_revents(0, libc::POLLNVAL), PollAction::Woken);
        assert_eq!(check_poll_revents(0, libc::POLLHUP), PollAction::Woken);
        assert_eq!(
            check_poll_revents(0, libc::POLLIN | libc::POLLERR),
            PollAction::Woken
        );
        assert_eq!(
            check_poll_revents(0, libc::POLLERR | libc::POLLHUP),
            PollAction::Woken
        );
        assert_eq!(
            check_poll_revents(0, libc::POLLHUP | libc::POLLNVAL),
            PollAction::Woken
        );
        assert_eq!(check_poll_revents(libc::POLLERR, 0), PollAction::Error);
        assert_eq!(check_poll_revents(libc::POLLNVAL, 0), PollAction::Error);
        assert_eq!(check_poll_revents(libc::POLLHUP, 0), PollAction::Error);
        assert_eq!(
            check_poll_revents(libc::POLLERR | libc::POLLHUP, 0),
            PollAction::Error
        );
        assert_eq!(
            check_poll_revents(libc::POLLHUP | libc::POLLNVAL, 0),
            PollAction::Error
        );
        assert_eq!(
            check_poll_revents(libc::POLLIN, 0),
            PollAction::InotifyReady
        );
        assert_eq!(check_poll_revents(0, 0), PollAction::Idle);
    }

    #[test]
    fn watcher_invalid_path_degrades_with_err_and_nul_rejected() {
        let missing = Path::new("/tmp/supernova-nonexistent-hotplug-dir-0000");
        assert!(HidrawWatcher::new_at(missing).is_err());

        let with_nul = Path::new("/tmp/bad\0path");
        assert_eq!(
            HidrawWatcher::new_at(with_nul).err().map(|e| e.kind()),
            Some(io::ErrorKind::InvalidInput)
        );
    }

    #[test]
    fn watcher_detects_create_attrib_delete_coalesces_debounce_and_wakes() {
        let dir = make_temp_dir("live");
        let watcher = HidrawWatcher::new_at(&dir).expect("watch temp dir");
        let waker = watcher.waker();

        // Unrelated file creation must time out without reporting Changed.
        let other = dir.join("not-hidraw");
        let _ = File::create(&other).expect("create unrelated");
        assert_eq!(
            watcher.wait_event(Duration::from_millis(40), Duration::from_millis(20)),
            HotplugWaitOutcome::Timeout
        );

        // Creating + chmod + deleting hidraw0 coalesces into a single Changed after debounce.
        let target = dir.join("hidraw0");
        let start = Instant::now();
        let writer = thread::spawn(move || {
            thread::sleep(Duration::from_millis(15));
            let _ = File::create(&target).expect("create hidraw0");
            thread::sleep(Duration::from_millis(10));
            let perms = fs::Permissions::from_mode(0o660);
            fs::set_permissions(&target, perms).expect("chmod hidraw0");
        });
        let outcome = watcher.wait_event(Duration::from_secs(2), Duration::from_millis(80));
        let elapsed = start.elapsed();
        writer.join().expect("join writer");
        assert_eq!(outcome, HotplugWaitOutcome::Changed);
        assert!(elapsed >= Duration::from_millis(75));

        // Deletion also triggers Changed.
        let target_del = dir.join("hidraw0");
        let deleter = thread::spawn(move || {
            thread::sleep(Duration::from_millis(10));
            fs::remove_file(&target_del).expect("remove hidraw0");
        });
        assert_eq!(
            watcher.wait_event(Duration::from_secs(2), Duration::from_millis(20)),
            HotplugWaitOutcome::Changed
        );
        deleter.join().expect("join deleter");

        // Waker unblocks immediately even during a long wait.
        let wake_start = Instant::now();
        let wake_clone = waker.clone();
        let wake_thread = thread::spawn(move || {
            thread::sleep(Duration::from_millis(20));
            wake_clone.wake();
        });
        assert_eq!(
            watcher.wait_event(Duration::from_secs(5), Duration::from_millis(100)),
            HotplugWaitOutcome::Woken
        );
        wake_thread.join().expect("join waker");
        assert!(wake_start.elapsed() < Duration::from_secs(1));

        drop(watcher);
        let _ = fs::remove_dir_all(&dir);
    }

    #[test]
    fn wait_event_duration_max_wakes_without_panic() {
        let dir = make_temp_dir("max-timeout");
        let watcher = HidrawWatcher::new_at(&dir).expect("watch temp dir");
        let waker = watcher.waker();

        let start = Instant::now();
        let wake_thread = thread::spawn(move || {
            thread::sleep(Duration::from_millis(20));
            waker.wake();
        });
        assert_eq!(
            watcher.wait_event(Duration::MAX, Duration::from_millis(20)),
            HotplugWaitOutcome::Woken
        );
        wake_thread.join().expect("join waker");
        assert!(start.elapsed() < Duration::from_secs(1));

        drop(watcher);
        let _ = fs::remove_dir_all(&dir);
    }
}
