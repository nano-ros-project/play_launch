//! What each companion publisher sent, in shared memory (#711).
//!
//! The interceptor never sees a companion's frames, so this library records
//! them itself: one [`Slot`] per companion publisher in a table play_launch
//! makes and reads (`execution::e2e_sending`, which includes this file, so
//! both sides have one layout). `PLAY_LAUNCH_E2E_SENDING` names the table,
//! a memfd opened through play_launch's `/proc/<pid>/fd`: nothing is
//! inherited, no file is left behind, and no page of it is ever written
//! back to a disk, which could hold up the publishing thread.
//!
//! Times are `CLOCK_MONOTONIC`. A gap runs from BEFORE one frame's publish
//! to AFTER the next one's, so it is never shorter than the time between the
//! two frames leaving. Only a publish that succeeded counts: a frame that
//! never left is silence to its receiver.

use std::{
    fs::File,
    os::fd::AsRawFd,
    path::Path,
    sync::atomic::{AtomicU8, AtomicU32, AtomicU64, Ordering},
};

/// The variable naming the table.
pub const ENV: &str = "PLAY_LAUNCH_E2E_SENDING";
const MAGIC: u64 = u64::from_le_bytes(*b"PLE2ESN1");
/// Publishers a run can record. A respawned process takes new slots.
pub const SLOTS: usize = 1024;
/// Longer than any topic name ROS 2 accepts.
const TOPIC_MAX: usize = 256;

#[repr(C)]
struct Head {
    magic: AtomicU64,
    /// Slots asked for, which may pass [`SLOTS`].
    asked: AtomicU32,
}

/// One companion publisher. Written by one thread at a time (under the
/// companion's lock), read by play_launch while it is written.
#[repr(C)]
pub struct Slot {
    /// 1 once the topic is written.
    ready: AtomicU32,
    topic_len: AtomicU32,
    topic: [AtomicU8; TOPIC_MAX],
    sends: AtomicU64,
    failures: AtomicU64,
    /// After the first frame's publish; 0 before one.
    first_ns: AtomicU64,
    /// Before the last frame's publish.
    last_ns: AtomicU64,
    longest_ns: AtomicU64,
    longest_end_ns: AtomicU64,
}

/// One slot, read.
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct Sent {
    pub topic: String,
    pub sends: u64,
    /// Messages whose frame was not sent.
    pub failures: u64,
    pub first_ns: u64,
    pub last_ns: u64,
    pub longest_ns: u64,
    /// When the longest gap ended.
    pub longest_end_ns: u64,
}

impl Slot {
    /// A frame left: its publish ran from `before` to `after`.
    pub fn sent(&self, before: u64, after: u64) {
        let last = self.last_ns.load(Ordering::Relaxed);
        if self.first_ns.load(Ordering::Relaxed) == 0 {
            self.first_ns.store(after, Ordering::Relaxed);
        } else {
            let gap = after.saturating_sub(last);
            if gap > self.longest_ns.load(Ordering::Relaxed) {
                self.longest_end_ns.store(after, Ordering::Relaxed);
                self.longest_ns.store(gap, Ordering::Relaxed);
            }
        }
        self.sends.fetch_add(1, Ordering::Relaxed);
        // Last, and read first: a reader that sees this frame sees the gap
        // it ended.
        self.last_ns.store(before, Ordering::Release);
    }

    /// A message got no frame, or its frame's publish failed.
    pub fn failed(&self) {
        self.failures.fetch_add(1, Ordering::Relaxed);
    }

    fn read(&self) -> Option<Sent> {
        if self.ready.load(Ordering::Acquire) == 0 {
            return None;
        }
        let last_ns = self.last_ns.load(Ordering::Acquire);
        let len = (self.topic_len.load(Ordering::Relaxed) as usize).min(TOPIC_MAX);
        let topic: Vec<u8> = self.topic[..len]
            .iter()
            .map(|b| b.load(Ordering::Relaxed))
            .collect();
        Some(Sent {
            topic: String::from_utf8_lossy(&topic).into_owned(),
            sends: self.sends.load(Ordering::Relaxed),
            failures: self.failures.load(Ordering::Relaxed),
            first_ns: self.first_ns.load(Ordering::Relaxed),
            last_ns,
            longest_ns: self.longest_ns.load(Ordering::Relaxed),
            longest_end_ns: self.longest_end_ns.load(Ordering::Relaxed),
        })
    }
}

#[repr(C)]
struct Layout {
    head: Head,
    slots: [Slot; SLOTS],
}

/// The table, mapped for the life of the process.
pub struct Table(&'static Layout);

impl Table {
    /// A new table in an anonymous memory file. Keep the `File` open: its
    /// descriptor is the name children open the table by.
    pub fn create() -> std::io::Result<(File, Table)> {
        use std::os::fd::FromRawFd;
        // SAFETY: a valid C string; the descriptor is checked and owned here.
        let fd = unsafe { libc::memfd_create(c"play_launch_e2e".as_ptr(), libc::MFD_CLOEXEC) };
        if fd < 0 {
            return Err(std::io::Error::last_os_error());
        }
        let file = unsafe { File::from_raw_fd(fd) };
        file.set_len(size_of::<Layout>() as u64)?;
        let table = Table::map(&file)?;
        table.0.head.magic.store(MAGIC, Ordering::Release);
        Ok((file, table))
    }

    /// The table at `path`, refused when it is not one.
    pub fn open(path: &Path) -> std::io::Result<Table> {
        let file = File::options().read(true).write(true).open(path)?;
        let bad = || std::io::Error::other("not a sending table of this version");
        // A file too short to hold the table would fault when read.
        if file.metadata()?.len() != size_of::<Layout>() as u64 {
            return Err(bad());
        }
        let table = Table::map(&file)?;
        if table.0.head.magic.load(Ordering::Acquire) != MAGIC {
            return Err(bad());
        }
        Ok(table)
    }

    fn map(file: &File) -> std::io::Result<Table> {
        // SAFETY: a fresh shared mapping of a file at least this long; every
        // field is an atomic, for which any bytes are a value. Never unmapped.
        let p = unsafe {
            libc::mmap(
                std::ptr::null_mut(),
                size_of::<Layout>(),
                libc::PROT_READ | libc::PROT_WRITE,
                libc::MAP_SHARED,
                file.as_raw_fd(),
                0,
            )
        };
        if p == libc::MAP_FAILED {
            return Err(std::io::Error::last_os_error());
        }
        Ok(Table(unsafe { &*p.cast::<Layout>() }))
    }

    /// A slot for a new companion publisher of `topic`; `None` when they are
    /// all taken.
    pub fn claim(&self, topic: &str) -> Option<&'static Slot> {
        let n = self.0.head.asked.fetch_add(1, Ordering::AcqRel) as usize;
        let slot = self.0.slots.get(n)?;
        let bytes = topic.as_bytes();
        for (to, from) in slot.topic.iter().zip(bytes) {
            to.store(*from, Ordering::Relaxed);
        }
        slot.topic_len
            .store(bytes.len().min(TOPIC_MAX) as u32, Ordering::Relaxed);
        slot.ready.store(1, Ordering::Release);
        Some(slot)
    }

    /// Every publisher recorded, in the order they were made, and how many
    /// found no slot.
    pub fn read(&self) -> (Vec<Sent>, usize) {
        let asked = self.0.head.asked.load(Ordering::Acquire) as usize;
        let sent = self.0.slots[..asked.min(SLOTS)]
            .iter()
            .filter_map(Slot::read)
            .collect();
        (sent, asked.saturating_sub(SLOTS))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn path_of(f: &File) -> std::path::PathBuf {
        format!("/proc/{}/fd/{}", std::process::id(), f.as_raw_fd()).into()
    }

    #[test]
    fn a_table_opened_by_its_path_is_the_same_table() {
        let (file, ours) = Table::create().unwrap();
        let theirs = Table::open(&path_of(&file)).unwrap();
        let slot = theirs.claim("/a").unwrap();
        slot.sent(100, 110);
        slot.sent(200, 215);
        slot.sent(230, 240);
        slot.failed();
        let (read, lost) = ours.read();
        assert_eq!(lost, 0);
        assert_eq!(
            read,
            vec![Sent {
                topic: "/a".into(),
                sends: 3,
                failures: 1,
                first_ns: 110,
                last_ns: 230,
                // From before the first publish (100) to after the second.
                longest_ns: 115,
                longest_end_ns: 215,
            }]
        );
    }

    #[test]
    fn a_file_that_is_no_table_is_refused() {
        let (file, table) = Table::create().unwrap();
        table.0.head.magic.store(1, Ordering::Release);
        assert!(Table::open(&path_of(&file)).is_err());
        // The right mark, and too short to hold the table.
        table.0.head.magic.store(MAGIC, Ordering::Release);
        assert!(Table::open(&path_of(&file)).is_ok());
        file.set_len(64).unwrap();
        assert!(Table::open(&path_of(&file)).is_err());
    }

    #[test]
    fn publishers_past_the_last_slot_are_counted() {
        let (_file, table) = Table::create().unwrap();
        for _ in 0..SLOTS {
            assert!(table.claim("/a").is_some());
        }
        assert!(table.claim("/a").is_none());
        assert_eq!((table.read().0.len(), table.read().1), (SLOTS, 1));
    }
}
