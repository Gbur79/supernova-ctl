//! Race-free, fail-closed single-instance guard & read-only IPC server for `supernova-gui`.
//!
//! Protocol (SSOT in `supernova_core::ipc`):
//! - Acquires an exclusive non-blocking `flock` (`File::try_lock()`) on an owner-only
//!   `0600` lock file (`supernova-gui.sock.lock`, opened with `O_NOFOLLOW | O_CLOEXEC`).
//! - Primary removes any stale non-symlink Unix socket while holding the lock, binds
//!   `$XDG_RUNTIME_DIR/supernova-gui.sock` with mode `0600`, and runs a blocking accept
//!   thread (`~0%` idle CPU) listening for `SHOW\n` and read-only `STATUS\n`.
//! - Secondary sends `SHOW\n` with bounded retry, waits for `OK\n`, and exits `0`
//!   without constructing `AppWindow` or opening `/dev/hidraw*`.

use std::fs::{self, File, Permissions, TryLockError};
use std::io::Write;
use std::os::unix::fs::{FileTypeExt, MetadataExt, PermissionsExt};
use std::os::unix::net::{UnixListener, UnixStream};
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex};
use std::thread::{self, JoinHandle};

use supernova_core::ipc::{
    CONNECT_RETRY_WINDOW, IPC_IO_TIMEOUT, IpcCommand, MAX_IPC_CMD_BYTES, REPLY_ERR, REPLY_OK,
    StatusSnapshot, current_euid, encode_status_reply, gui_lock_path, gui_socket_path,
    parse_ipc_command, read_bounded_frame, send_show_device_with_retry,
};
use supernova_core::ops::open_owner_lock_file;

pub enum AcquireOutcome {
    Primary(SingleInstanceGuard),
    Forwarded,
}

pub struct SingleInstanceGuard {
    sock_path: PathBuf,
    stopping: Arc<AtomicBool>,
    accept_thread: Option<JoinHandle<()>>,
    // Field order matters: lock is dropped LAST, after the socket is unlinked.
    _lock_file: File,
}

impl Drop for SingleInstanceGuard {
    fn drop(&mut self) {
        self.stopping.store(true, Ordering::Release);
        // Self-connect wakes the blocking `accept()` immediately without busy-polling.
        // Only join if self-connect succeeded; if the socket was externally unlinked,
        // `accept()` cannot wake and joining would hang process shutdown.
        if UnixStream::connect(&self.sock_path).is_ok()
            && let Some(handle) = self.accept_thread.take()
        {
            let _ = handle.join();
        }
        if let Ok(meta) = fs::symlink_metadata(&self.sock_path)
            && meta.file_type().is_socket()
        {
            let _ = fs::remove_file(&self.sock_path);
        }
    }
}

pub fn acquire(
    device_selector: Option<&str>,
    on_raise: Arc<dyn Fn(Option<String>) + Send + Sync>,
    status_snapshot: Arc<Mutex<StatusSnapshot>>,
) -> Result<AcquireOutcome, String> {
    let sock_path = gui_socket_path().map_err(|e| e.to_string())?;
    let lock_path = gui_lock_path().map_err(|e| e.to_string())?;
    acquire_at(
        &sock_path,
        &lock_path,
        device_selector,
        on_raise,
        status_snapshot,
    )
}

pub fn acquire_at(
    sock_path: &Path,
    lock_path: &Path,
    device_selector: Option<&str>,
    on_raise: Arc<dyn Fn(Option<String>) + Send + Sync>,
    status_snapshot: Arc<Mutex<StatusSnapshot>>,
) -> Result<AcquireOutcome, String> {
    let lock_file = open_owner_lock_file(lock_path)
        .map_err(|e| format!("single-instance lock open failed: {e}"))?;

    match lock_file.try_lock() {
        Ok(()) => {}
        Err(TryLockError::WouldBlock) => {
            send_show_device_with_retry(sock_path, device_selector, CONNECT_RETRY_WINDOW).map_err(
                |e| {
                    format!(
                        "another supernova-gui holds the lock, but IPC failed on '{}': {e}",
                        sock_path.display()
                    )
                },
            )?;
            return Ok(AcquireOutcome::Forwarded);
        }
        Err(TryLockError::Error(e)) => {
            return Err(format!("single-instance flock failed: {e}"));
        }
    }

    let owner_uid = current_euid();

    // Exclusive lock is held: clean up any stale Unix socket (fail-closed on symlinks/non-sockets).
    match fs::symlink_metadata(sock_path) {
        Ok(meta) => {
            if meta.file_type().is_symlink() || !meta.file_type().is_socket() {
                return Err(format!(
                    "refusing to replace non-socket path '{}'",
                    sock_path.display()
                ));
            }
            if meta.uid() != owner_uid {
                return Err(format!(
                    "refusing to replace socket '{}' owned by another user",
                    sock_path.display()
                ));
            }
            fs::remove_file(sock_path).map_err(|e| {
                format!(
                    "failed to remove stale socket '{}': {e}",
                    sock_path.display()
                )
            })?;
        }
        Err(e) if e.kind() == std::io::ErrorKind::NotFound => {}
        Err(e) => {
            return Err(format!(
                "failed to stat socket '{}': {e}",
                sock_path.display()
            ));
        }
    }

    let listener = UnixListener::bind(sock_path)
        .map_err(|e| format!("failed to bind socket '{}': {e}", sock_path.display()))?;
    if let Err(e) = fs::set_permissions(sock_path, Permissions::from_mode(0o600)) {
        let _ = fs::remove_file(sock_path);
        return Err(format!(
            "failed to chmod 0600 socket '{}': {e}",
            sock_path.display()
        ));
    }

    let stopping = Arc::new(AtomicBool::new(false));
    let stopping_bg = Arc::clone(&stopping);
    let accept_thread = thread::Builder::new()
        .name("supernova-ipc".to_owned())
        .spawn(move || {
            for incoming in listener.incoming() {
                if stopping_bg.load(Ordering::Acquire) {
                    break;
                }
                let Ok(mut stream) = incoming else {
                    continue;
                };
                if stopping_bg.load(Ordering::Acquire) {
                    break;
                }
                let _ = stream.set_read_timeout(Some(IPC_IO_TIMEOUT));
                let _ = stream.set_write_timeout(Some(IPC_IO_TIMEOUT));
                let Ok(frame) = read_bounded_frame(&mut stream, MAX_IPC_CMD_BYTES) else {
                    let _ = stream.write_all(REPLY_ERR);
                    let _ = stream.flush();
                    let _ = stream.shutdown(std::net::Shutdown::Write);
                    continue;
                };
                if frame.is_empty() {
                    continue;
                }
                match parse_ipc_command(&frame) {
                    Some(IpcCommand::Show) => {
                        on_raise(None);
                        let _ = stream.write_all(REPLY_OK);
                    }
                    Some(IpcCommand::ShowDevice(sel)) => {
                        on_raise(Some(sel));
                        let _ = stream.write_all(REPLY_OK);
                    }
                    Some(IpcCommand::Status) => {
                        let snap = status_snapshot
                            .lock()
                            .unwrap_or_else(|e| e.into_inner())
                            .clone();
                        match encode_status_reply(&snap) {
                            Ok(reply) => {
                                let _ = stream.write_all(&reply);
                            }
                            Err(_) => {
                                let _ = stream.write_all(REPLY_ERR);
                            }
                        }
                    }
                    None => {
                        // Fail-closed: no write-proxy commands allowed in v1.
                        let _ = stream.write_all(REPLY_ERR);
                    }
                }
            }
        })
        .map_err(|e| {
            let _ = fs::remove_file(sock_path);
            format!("failed to spawn IPC thread: {e}")
        })?;

    Ok(AcquireOutcome::Primary(SingleInstanceGuard {
        sock_path: sock_path.to_path_buf(),
        stopping,
        accept_thread: Some(accept_thread),
        _lock_file: lock_file,
    }))
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::sync::atomic::AtomicUsize;
    use supernova_core::ipc::{MAX_STATUS_BYTES, lock_path_for, query_status, send_raw_command};
    use supernova_core::model::{ConnectionKind, DpadLayout};

    fn temp_test_dir(tag: &str) -> PathBuf {
        let dir = std::env::temp_dir().join(format!("supernova-ipc-{tag}-{}", std::process::id()));
        let _ = fs::remove_dir_all(&dir);
        fs::create_dir_all(&dir).expect("create temp dir");
        fs::set_permissions(&dir, Permissions::from_mode(0o700)).expect("chmod 0700");
        dir
    }

    #[test]
    fn primary_secondary_ipc_forwards_show_serves_status_and_rejects_writes() {
        let dir = temp_test_dir("fwd");
        let sock = dir.join("app.sock");
        let lock = lock_path_for(&sock);
        let raises = Arc::new(AtomicUsize::new(0));
        let raises_cb = Arc::clone(&raises);
        let seen_devices: Arc<Mutex<Vec<Option<String>>>> = Arc::new(Mutex::new(Vec::new()));
        let seen_cb = Arc::clone(&seen_devices);
        let snap = StatusSnapshot {
            connected: true,
            demo: false,
            busy: false,
            connection: Some(ConnectionKind::Dongle24Ghz),
            battery_percent: Some(84),
            charging: false,
            pad_fw: Some("V1.2.4".to_owned()),
            dongle_fw: Some("0250917A".to_owned()),
            layout: Some(DpadLayout::AbxyXbox),
            brightness: Some(50),
            vibration_level: Some(100),
            dirty_ram: true,
            last_saved_epoch_ms: 88,
            updated_at_epoch_ms: 99,
            ..StatusSnapshot::default()
        };
        let status = Arc::new(Mutex::new(snap.clone()));

        let outcome = acquire_at(
            &sock,
            &lock,
            None,
            Arc::new(move |sel| {
                raises_cb.fetch_add(1, Ordering::SeqCst);
                seen_cb.lock().expect("lock seen").push(sel);
            }),
            Arc::clone(&status),
        )
        .expect("primary acquire");
        let AcquireOutcome::Primary(guard) = outcome else {
            panic!("expected primary outcome");
        };

        let meta = fs::symlink_metadata(&sock).expect("stat sock");
        assert!(meta.file_type().is_socket());
        assert_eq!(meta.mode() & 0o777, 0o600);

        let second = acquire_at(&sock, &lock, None, Arc::new(|_| {}), Arc::clone(&status))
            .expect("secondary");
        assert!(matches!(second, AcquireOutcome::Forwarded));
        assert_eq!(raises.load(Ordering::SeqCst), 1);

        let third = acquire_at(
            &sock,
            &lock,
            Some("PadAlpha"),
            Arc::new(|_| {}),
            Arc::clone(&status),
        )
        .expect("secondary with selector");
        assert!(matches!(third, AcquireOutcome::Forwarded));
        assert_eq!(raises.load(Ordering::SeqCst), 2);

        let fourth = acquire_at(
            &sock,
            &lock,
            Some("/dev/hidraw5"),
            Arc::new(|_| {}),
            Arc::clone(&status),
        )
        .expect("secondary with hidraw");
        assert!(matches!(fourth, AcquireOutcome::Forwarded));
        assert_eq!(raises.load(Ordering::SeqCst), 3);
        assert_eq!(
            *seen_devices.lock().expect("lock seen"),
            vec![
                None,
                Some("PadAlpha".to_owned()),
                Some("/dev/hidraw5".to_owned())
            ]
        );

        // Read-only STATUS returns exact cached snapshot.
        let got = query_status(&sock).expect("query status");
        assert_eq!(got, snap);

        // Unknown / write-proxy / malformed SHOW commands fail closed without raising window.
        for rejected in [
            b"SAVE\n".as_slice(),
            b"SHOW ../evil\n".as_slice(),
            b"SHOW a b\n".as_slice(),
            b"SHOW /tmp/hidraw1\n".as_slice(),
            b"SHOW PadAlpha;SAVE\n".as_slice(),
        ] {
            let bad = send_raw_command(&sock, rejected, MAX_STATUS_BYTES).expect("send bad");
            assert_eq!(bad, REPLY_ERR, "expected ERR for {rejected:?}");
        }
        assert_eq!(raises.load(Ordering::SeqCst), 3);

        let huge_cmd = vec![b'X'; MAX_IPC_CMD_BYTES + 4];
        let mut s = UnixStream::connect(&sock).expect("connect huge");
        s.write_all(&huge_cmd).expect("write huge");
        let reply = read_bounded_frame(&mut s, MAX_IPC_CMD_BYTES).expect("read huge reply");
        assert_eq!(reply, REPLY_ERR);

        drop(guard);
        assert!(!sock.exists(), "socket must be removed on drop");
        let _ = fs::remove_dir_all(&dir);
    }

    #[test]
    fn stale_socket_is_recovered_when_lock_is_free() {
        let dir = temp_test_dir("stale");
        let sock = dir.join("app.sock");
        let lock = lock_path_for(&sock);
        let status = Arc::new(Mutex::new(StatusSnapshot::default()));

        let stale = UnixListener::bind(&sock).expect("bind stale");
        drop(stale);
        assert!(sock.exists());

        let outcome =
            acquire_at(&sock, &lock, None, Arc::new(|_| {}), status).expect("recover stale");
        let AcquireOutcome::Primary(guard) = outcome else {
            panic!("expected primary after stale recovery");
        };
        assert_eq!(
            fs::symlink_metadata(&sock).expect("stat").mode() & 0o777,
            0o600
        );
        drop(guard);
        let _ = fs::remove_dir_all(&dir);
    }

    #[test]
    fn symlink_and_regular_file_socket_paths_fail_closed() {
        let dir = temp_test_dir("fail");
        let lock = dir.join("app.sock.lock");
        let status = Arc::new(Mutex::new(StatusSnapshot::default()));

        let reg = dir.join("regular.sock");
        fs::write(&reg, b"not a socket").expect("write reg");
        assert!(acquire_at(&reg, &lock, None, Arc::new(|_| {}), Arc::clone(&status)).is_err());

        let sym = dir.join("sym.sock");
        std::os::unix::fs::symlink(&reg, &sym).expect("symlink");
        assert!(acquire_at(&sym, &lock, None, Arc::new(|_| {}), Arc::clone(&status)).is_err());

        let bad_parent = reg.join("child.sock");
        let err = acquire_at(&bad_parent, &lock, None, Arc::new(|_| {}), status)
            .err()
            .expect("expected ENOTDIR error");
        assert!(err.contains("failed to stat socket"), "unexpected: {err}");

        let _ = fs::remove_dir_all(&dir);
    }
}
