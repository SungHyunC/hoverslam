//! Recording and command-history writes on a dedicated thread.
//!
//! The station core is the single hot path for telemetry and the command
//! retry timers, so it must never wait on the disk. It hands records and
//! history lines to a [`FileSink`] over a bounded channel; a plain OS thread
//! does the blocking `std::fs` writes. If the disk stalls long enough to fill
//! the queue ([`QUEUE_CAPACITY`], minutes of telemetry), further records are
//! dropped and counted instead of blocking ingest; the count is logged and
//! reported when the sink closes.

use std::fs::File;
use std::io::{self, BufWriter, Write};
use std::sync::mpsc::{sync_channel, Receiver, SyncSender, TrySendError};
use std::thread::JoinHandle;
use std::time::Duration;

use tokio::sync::oneshot;

use crate::recording::RecordWriter;
use crate::telemetry::Source;

/// Jobs queued before records are dropped: about 10 minutes at 50 Hz state
/// plus events and truth.
pub const QUEUE_CAPACITY: usize = 65_536;

/// A writer that can be made durable when the sink closes.
pub trait Durable: Write + Send + 'static {
    /// Flushes and syncs to stable storage.
    fn sync(&mut self) -> io::Result<()> {
        self.flush()
    }
}

impl Durable for BufWriter<File> {
    fn sync(&mut self) -> io::Result<()> {
        self.flush()?;
        self.get_ref().sync_all()
    }
}

impl Durable for Vec<u8> {}

enum Job {
    Record {
        rx: Duration,
        source: Source,
        bytes: Vec<u8>,
    },
    History(String),
    Flush,
    Finish(oneshot::Sender<SinkReport>),
}

/// What the sink wrote, reported when it closes.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct SinkReport {
    /// Records written to the recording.
    pub records: u64,
    /// Write, flush or sync errors.
    pub errors: u64,
}

/// Handle to the writer thread.
#[derive(Debug)]
pub struct FileSink {
    tx: SyncSender<Job>,
    thread: Option<JoinHandle<()>>,
    dropped: u64,
}

impl FileSink {
    /// Starts the writer thread with a queue of `capacity` jobs. Returns
    /// `None` if there is nothing to write.
    pub fn spawn<R: Durable, H: Durable>(
        recorder: Option<RecordWriter<R>>,
        history: Option<H>,
        capacity: usize,
    ) -> Option<Self> {
        if recorder.is_none() && history.is_none() {
            return None;
        }
        let (tx, rx) = sync_channel(capacity);
        let thread = std::thread::Builder::new()
            .name("hs-ground-files".into())
            .spawn(move || writer(rx, recorder, history))
            .ok()?;
        Some(Self {
            tx,
            thread: Some(thread),
            dropped: 0,
        })
    }

    fn push(&mut self, job: Job) {
        match self.tx.try_send(job) {
            Ok(()) => {}
            Err(TrySendError::Full(_)) => {
                self.dropped += 1;
                if self.dropped.is_power_of_two() {
                    tracing::error!(
                        "disk too slow: file queue full, {} writes dropped so far",
                        self.dropped
                    );
                }
            }
            Err(TrySendError::Disconnected(_)) => self.dropped += 1,
        }
    }

    /// Queues one recorded datagram. Never blocks.
    pub fn record(&mut self, rx: Duration, source: Source, bytes: &[u8]) {
        self.push(Job::Record {
            rx,
            source,
            bytes: bytes.to_vec(),
        });
    }

    /// Queues one command-history line (without the newline). Never blocks.
    pub fn history(&mut self, line: String) {
        self.push(Job::History(line));
    }

    /// Asks the thread to flush its buffers. Never blocks.
    pub fn flush(&mut self) {
        self.push(Job::Flush);
    }

    /// Writes dropped because the queue was full.
    pub fn dropped(&self) -> u64 {
        self.dropped
    }

    /// Writes everything queued, syncs and closes the files, and stops the
    /// thread. Waits without blocking the async runtime.
    pub async fn finish(mut self) -> SinkReport {
        let (tx, rx) = oneshot::channel();
        // A blocking send would stall the runtime if the queue is full; wait
        // for room asynchronously instead.
        let mut job = Job::Finish(tx);
        loop {
            match self.tx.try_send(job) {
                Ok(()) => break,
                Err(TrySendError::Full(j)) => {
                    job = j;
                    tokio::time::sleep(Duration::from_millis(5)).await;
                }
                Err(TrySendError::Disconnected(_)) => return SinkReport::default(),
            }
        }
        let report = rx.await.unwrap_or_default();
        if let Some(t) = self.thread.take() {
            // The thread has answered and is returning.
            let _ = tokio::task::spawn_blocking(move || t.join()).await;
        }
        report
    }
}

fn fail(what: &str, e: io::Error, report: &mut SinkReport) {
    report.errors += 1;
    if report.errors.is_power_of_two() {
        tracing::error!("{what} failed: {e} ({} errors)", report.errors);
    }
}

fn writer<R: Durable, H: Durable>(
    rx: Receiver<Job>,
    mut recorder: Option<RecordWriter<R>>,
    mut history: Option<H>,
) {
    let mut report = SinkReport::default();
    while let Ok(job) = rx.recv() {
        match job {
            Job::Record { rx, source, bytes } => {
                if let Some(r) = recorder.as_mut() {
                    match r.write(rx, source, &bytes) {
                        Ok(()) => report.records += 1,
                        Err(e) => fail("recording write", e, &mut report),
                    }
                }
            }
            Job::History(line) => {
                if let Some(h) = history.as_mut() {
                    if let Err(e) = writeln!(h, "{line}") {
                        fail("command history write", e, &mut report);
                    }
                }
            }
            Job::Flush => {
                if let Some(r) = recorder.as_mut() {
                    if let Err(e) = r.flush() {
                        fail("recording flush", e, &mut report);
                    }
                }
                if let Some(h) = history.as_mut() {
                    if let Err(e) = h.flush() {
                        fail("command history flush", e, &mut report);
                    }
                }
            }
            Job::Finish(done) => {
                if let Some(r) = recorder.take() {
                    if let Err(e) = r.into_inner().and_then(|mut w| w.sync()) {
                        fail("recording close", e, &mut report);
                    }
                }
                if let Some(mut h) = history.take() {
                    if let Err(e) = h.sync() {
                        fail("command history close", e, &mut report);
                    }
                }
                let _ = done.send(report);
                return;
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::recording::{FileHeader, RecordReader};
    use std::sync::{Arc, Condvar, Mutex};

    /// A writer that blocks every write until the test opens the gate, like a
    /// stalled disk, and keeps what was written.
    #[derive(Clone, Default)]
    struct Gate {
        open: Arc<(Mutex<bool>, Condvar)>,
        data: Arc<Mutex<Vec<u8>>>,
    }

    impl Gate {
        fn set(&self, open: bool) {
            *self.open.0.lock().unwrap() = open;
            self.open.1.notify_all();
        }
    }

    impl Write for Gate {
        fn write(&mut self, buf: &[u8]) -> io::Result<usize> {
            let (m, cv) = &*self.open;
            let _open = cv.wait_while(m.lock().unwrap(), |o| !*o).unwrap();
            self.data.lock().unwrap().extend_from_slice(buf);
            Ok(buf.len())
        }
        fn flush(&mut self) -> io::Result<()> {
            Ok(())
        }
    }

    impl Durable for Gate {}

    #[tokio::test]
    async fn a_stalled_disk_never_blocks_the_caller() {
        let gate = Gate::default();
        gate.set(true);
        let header = FileHeader {
            schema_hash: 1,
            start_unix_us: 0,
        };
        let rec = RecordWriter::new(gate.clone(), header).unwrap();
        gate.set(false);
        let mut sink = FileSink::spawn(Some(rec), None::<Vec<u8>>, 8).unwrap();

        // The disk is stalled: 100 records and history lines are queued or
        // dropped, but every call returns at once.
        let t0 = std::time::Instant::now();
        for i in 0..100u64 {
            sink.record(Duration::from_millis(i), Source::Telemetry, &[i as u8; 20]);
            sink.history(format!("line {i}"));
        }
        assert!(t0.elapsed() < Duration::from_millis(200));
        assert!(sink.dropped() > 150, "the 8-slot queue overflowed");

        // The disk recovers: everything that was queued is written, in order.
        gate.set(true);
        let report = sink.finish().await;
        let written = report.records;
        assert!((1..=9).contains(&written), "{written}");
        let file = gate.data.lock().unwrap().clone();
        let got = RecordReader::new(&file[..]).unwrap().read_all().unwrap();
        assert_eq!(got.len() as u64, written);
        assert!(got.windows(2).all(|w| w[0].rx < w[1].rx));
        assert_eq!(report.errors, 0);
    }

    #[tokio::test]
    async fn writes_history_and_recording_and_flushes_on_finish() {
        let header = FileHeader {
            schema_hash: 1,
            start_unix_us: 0,
        };
        let rec = RecordWriter::new(Vec::new(), header).unwrap();
        let hist = Gate::default();
        hist.set(true);
        let mut sink = FileSink::spawn(Some(rec), Some(hist.clone()), 64).unwrap();
        sink.record(Duration::from_millis(1), Source::Uplink, &[1, 2, 3]);
        sink.history("{\"cmd_seq\":1}".into());
        sink.flush();
        let report = sink.finish().await;
        assert_eq!(report.records, 1);
        assert_eq!(&*hist.data.lock().unwrap(), b"{\"cmd_seq\":1}\n");
    }
}
