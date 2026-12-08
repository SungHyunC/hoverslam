//! Recording and command-history writes on dedicated threads.
//!
//! The station core is the single hot path for telemetry and the command
//! retry timers, so it must never wait on the disk. It hands records to a
//! [`FileSink`] over a bounded channel; a plain OS thread does the blocking
//! `std::fs` writes. If the disk stalls long enough to fill the queue
//! ([`QUEUE_CAPACITY`], minutes of telemetry), further records are dropped
//! and counted instead of blocking ingest; the count is logged and reported
//! when the sink closes.
//!
//! Command-history lines (what was uplinked, operator acknowledgements) go to
//! a second thread over an unbounded channel and are never dropped: they come
//! a few per minute, so even a disk stalled for hours holds them in memory,
//! and a full telemetry queue cannot push them out.

use std::fs::File;
use std::io::{self, BufWriter, Write};
use std::sync::mpsc::{channel, sync_channel, Receiver, Sender, SyncSender, TrySendError};
use std::thread::JoinHandle;
use std::time::Duration;

use tokio::sync::oneshot;

use crate::recording::RecordWriter;
use crate::telemetry::Source;

/// Records queued before records are dropped: about 10 minutes at 50 Hz state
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

enum Job<T> {
    Write(T),
    Flush,
    Finish(oneshot::Sender<Written>),
}

struct RecordJob {
    rx: Duration,
    source: Source,
    bytes: Vec<u8>,
}

/// What one writer thread wrote.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
struct Written {
    items: u64,
    errors: u64,
}

/// What the sink wrote and dropped, reported when it closes.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct SinkReport {
    /// Records written to the recording.
    pub records: u64,
    /// Records dropped because the recording queue was full.
    pub records_dropped: u64,
    /// Command-history lines written.
    pub history_lines: u64,
    /// Command-history lines lost (only if the history thread died).
    pub history_dropped: u64,
    /// Write, flush or sync errors.
    pub errors: u64,
}

/// Handle to the writer threads.
#[derive(Debug)]
pub struct FileSink {
    records: Option<Writer<SyncSender<Job<RecordJob>>>>,
    history: Option<Writer<Sender<Job<String>>>>,
    records_dropped: u64,
    history_dropped: u64,
}

#[derive(Debug)]
struct Writer<S> {
    tx: S,
    thread: Option<JoinHandle<()>>,
}

/// Sending side of a writer queue.
trait Queue<T>: Send {
    /// Sends without blocking; gives the job back if the queue is full.
    fn offer(&self, job: Job<T>) -> Result<(), Option<Job<T>>>;
}

impl<T: Send> Queue<T> for SyncSender<Job<T>> {
    fn offer(&self, job: Job<T>) -> Result<(), Option<Job<T>>> {
        match self.try_send(job) {
            Ok(()) => Ok(()),
            Err(TrySendError::Full(j)) => Err(Some(j)),
            Err(TrySendError::Disconnected(_)) => Err(None),
        }
    }
}

impl<T: Send> Queue<T> for Sender<Job<T>> {
    fn offer(&self, job: Job<T>) -> Result<(), Option<Job<T>>> {
        self.send(job).map_err(|_| None)
    }
}

impl<S> Writer<S> {
    /// Queues `Finish`, waits for the thread's answer without blocking the
    /// async runtime, and joins it.
    async fn finish<T>(mut self) -> Written
    where
        S: Queue<T>,
    {
        let (tx, rx) = oneshot::channel();
        let mut job = Job::Finish(tx);
        loop {
            match self.tx.offer(job) {
                Ok(()) => break,
                Err(Some(j)) => {
                    job = j;
                    tokio::time::sleep(Duration::from_millis(5)).await;
                }
                Err(None) => return Written::default(),
            }
        }
        let written = rx.await.unwrap_or_default();
        if let Some(t) = self.thread.take() {
            // The thread has answered and is returning.
            let _ = tokio::task::spawn_blocking(move || t.join()).await;
        }
        written
    }
}

fn spawn_writer<T: Send + 'static, W: Durable>(
    name: &str,
    rx: Receiver<Job<T>>,
    out: W,
    what: &'static str,
    mut write: impl FnMut(&mut W, T) -> io::Result<()> + Send + 'static,
) -> Option<JoinHandle<()>> {
    std::thread::Builder::new()
        .name(name.into())
        .spawn(move || {
            let mut out = Some(out);
            let mut done = Written::default();
            while let Ok(job) = rx.recv() {
                let Some(w) = out.as_mut() else { break };
                match job {
                    Job::Write(item) => match write(w, item) {
                        Ok(()) => done.items += 1,
                        Err(e) => fail(what, "write", e, &mut done),
                    },
                    Job::Flush => {
                        if let Err(e) = w.flush() {
                            fail(what, "flush", e, &mut done);
                        }
                    }
                    Job::Finish(reply) => {
                        if let Some(mut w) = out.take() {
                            if let Err(e) = w.sync() {
                                fail(what, "close", e, &mut done);
                            }
                        }
                        let _ = reply.send(done);
                        return;
                    }
                }
            }
        })
        .ok()
}

/// Adapter so the recorder's own buffering is flushed and synced by the
/// generic writer loop.
struct Recorder<R: Durable>(RecordWriter<R>);

impl<R: Durable> Write for Recorder<R> {
    fn write(&mut self, _: &[u8]) -> io::Result<usize> {
        Err(io::Error::other("use RecordWriter::write"))
    }
    fn flush(&mut self) -> io::Result<()> {
        self.0.flush()
    }
}

impl<R: Durable> Durable for Recorder<R> {
    fn sync(&mut self) -> io::Result<()> {
        self.0.flush()?;
        self.0.get_mut().sync()
    }
}

impl FileSink {
    /// Starts the writer threads; the recording queue holds `capacity`
    /// records. Returns `None` if there is nothing to write.
    pub fn spawn<R: Durable, H: Durable>(
        recorder: Option<RecordWriter<R>>,
        history: Option<H>,
        capacity: usize,
    ) -> Option<Self> {
        if recorder.is_none() && history.is_none() {
            return None;
        }
        let records = recorder.and_then(|r| {
            let (tx, rx) = sync_channel(capacity);
            let thread = spawn_writer(
                "hs-ground-rec",
                rx,
                Recorder(r),
                "recording",
                |w: &mut Recorder<R>, j: RecordJob| w.0.write(j.rx, j.source, &j.bytes),
            )?;
            Some(Writer {
                tx,
                thread: Some(thread),
            })
        });
        let history = history.and_then(|h| {
            let (tx, rx) = channel();
            let thread = spawn_writer(
                "hs-ground-history",
                rx,
                h,
                "command history",
                |w: &mut H, line: String| writeln!(w, "{line}"),
            )?;
            Some(Writer {
                tx,
                thread: Some(thread),
            })
        });
        Some(Self {
            records,
            history,
            records_dropped: 0,
            history_dropped: 0,
        })
    }

    /// Queues one recorded datagram. Never blocks; drops (and counts) it if
    /// the disk is too slow.
    pub fn record(&mut self, rx: Duration, source: Source, bytes: &[u8]) {
        let Some(w) = &self.records else { return };
        let job = Job::Write(RecordJob {
            rx,
            source,
            bytes: bytes.to_vec(),
        });
        if w.tx.offer(job).is_err() {
            self.records_dropped += 1;
            if self.records_dropped.is_power_of_two() {
                tracing::error!(
                    "disk too slow: recording queue full, {} records dropped so far",
                    self.records_dropped
                );
            }
        }
    }

    /// Queues one command-history line (without the newline). Never blocks
    /// and never drops it while the history thread runs.
    pub fn history(&mut self, line: String) {
        let Some(w) = &self.history else { return };
        if w.tx.offer(Job::Write(line)).is_err() {
            self.history_dropped += 1;
            tracing::error!("command history writer stopped; line lost");
        }
    }

    /// Asks the threads to flush their buffers. Never blocks; a flush that
    /// does not fit in a full recording queue is skipped.
    pub fn flush(&mut self) {
        if let Some(w) = &self.records {
            let _ = w.tx.offer(Job::Flush);
        }
        if let Some(w) = &self.history {
            let _ = w.tx.offer(Job::Flush);
        }
    }

    /// Records dropped because the queue was full.
    pub fn records_dropped(&self) -> u64 {
        self.records_dropped
    }

    /// Writes everything queued, syncs and closes the files, and stops the
    /// threads. Waits without blocking the async runtime.
    pub async fn finish(mut self) -> SinkReport {
        let mut report = SinkReport {
            records_dropped: self.records_dropped,
            history_dropped: self.history_dropped,
            ..Default::default()
        };
        if let Some(w) = self.records.take() {
            let done = w.finish::<RecordJob>().await;
            report.records = done.items;
            report.errors += done.errors;
        }
        if let Some(w) = self.history.take() {
            let done = w.finish::<String>().await;
            report.history_lines = done.items;
            report.errors += done.errors;
        }
        report
    }
}

fn fail(what: &str, op: &str, e: io::Error, done: &mut Written) {
    done.errors += 1;
    if done.errors.is_power_of_two() {
        tracing::error!("{what} {op} failed: {e} ({} errors)", done.errors);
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
        let hist = Gate::default();
        hist.set(true);
        let mut sink = FileSink::spawn(Some(rec), Some(hist.clone()), 8).unwrap();

        // The recording disk is stalled: 100 records are queued or dropped,
        // but every call returns at once, and no history line is lost.
        let t0 = std::time::Instant::now();
        for i in 0..100u64 {
            sink.record(Duration::from_millis(i), Source::Telemetry, &[i as u8; 20]);
            sink.history(format!("line {i}"));
        }
        assert!(t0.elapsed() < Duration::from_millis(200));
        assert!(sink.records_dropped() > 85, "the 8-slot queue overflowed");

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
        assert_eq!(report.records_dropped, 100 - written);
        assert_eq!((report.history_lines, report.history_dropped), (100, 0));
        let lines = String::from_utf8(hist.data.lock().unwrap().clone()).unwrap();
        assert_eq!(lines.lines().count(), 100);
        assert_eq!(lines.lines().last(), Some("line 99"));
    }

    /// History lines are never dropped, even while their own disk stalls.
    #[tokio::test]
    async fn history_waits_for_a_stalled_disk() {
        let hist = Gate::default();
        let mut sink =
            FileSink::spawn(None::<RecordWriter<Vec<u8>>>, Some(hist.clone()), 1).unwrap();
        let t0 = std::time::Instant::now();
        for i in 0..1000 {
            sink.history(format!("{{\"cmd_seq\":{i}}}"));
        }
        assert!(t0.elapsed() < Duration::from_millis(200), "never blocks");
        hist.set(true);
        let report = sink.finish().await;
        assert_eq!((report.history_lines, report.history_dropped), (1000, 0));
        let newlines = hist
            .data
            .lock()
            .unwrap()
            .iter()
            .filter(|b| **b == b'\n')
            .count();
        assert_eq!(newlines, 1000);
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
