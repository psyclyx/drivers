//! A serial port model with partial FIFO service and a pluggable peer.
#![forbid(unsafe_code)]
use hw::{Diag, Kind, Sleep};
use std::collections::VecDeque;
use uart::{Flow, Line, Uart};

/// Device connected to the far end of a serial line.
pub trait Peer {
    /// The host changed the line settings.
    fn switched(&mut self, _line: Line, _rx: &mut VecDeque<u8>) {}
    /// A prefix reached the wire. Queue any replies on `rx`.
    fn receive(&mut self, line: Line, data: &[u8], rx: &mut VecDeque<u8>);
}

/// Return each transmitted byte to the sender.
#[derive(Debug, Default)]
pub struct Loopback;
impl Peer for Loopback {
    fn receive(&mut self, _line: Line, data: &[u8], rx: &mut VecDeque<u8>) {
        rx.extend(data);
    }
}

/// Initial wiring.
#[derive(Clone, Copy, Debug)]
pub struct ModelConfig {
    /// Initial settings.
    pub line: Line,
    /// Maximum number of characters moved by one FIFO call.
    pub width: usize,
}
impl Default for ModelConfig {
    fn default() -> Self {
        Self {
            line: Line::new(115_200, Flow::RtsCts),
            width: 16,
        }
    }
}

/// One-shot fault on the next port access.
#[derive(Debug, Clone, Copy)]
pub enum Fault {
    /// Adapter reports an I/O failure.
    Io,
    /// Report one more byte than requested.
    Count,
}

/// Single active port, ready for I/O.
pub struct Model<P = Loopback> {
    cfg: ModelConfig,
    line: Line,
    present: bool,
    fault: Option<Fault>,
    /// Peer state.
    pub peer: P,
    /// Input not yet delivered to the client.
    pub rx: VecDeque<u8>,
    /// Output on the wire in order.
    pub tx: Vec<u8>,
    /// Successful calls to set_line.
    pub changes: Vec<Line>,
    /// Block TX when CTS is sampled.
    pub cts_blocked: bool,
    /// Hold the last stop bit in progress.
    pub busy: bool,
    /// Suspend all FIFO progress.
    pub stalled: bool,
}
impl<P> Model<P> {
    /// Attach a peer.
    pub fn new(cfg: ModelConfig, peer: P) -> Self {
        Self {
            cfg,
            line: cfg.line,
            present: true,
            fault: None,
            peer,
            rx: VecDeque::new(),
            tx: Vec::new(),
            changes: Vec::new(),
            cts_blocked: false,
            busy: false,
            stalled: false,
        }
    }
    /// Initial wiring.
    pub const fn config(&self) -> &ModelConfig {
        &self.cfg
    }
    /// Current line.
    pub const fn line(&self) -> Line {
        self.line
    }
    /// Break the link permanently.
    pub fn vanish(&mut self) {
        self.present = false;
    }
    /// Arm a one-shot fault.
    pub fn inject(&mut self, f: Fault) {
        self.fault = Some(f);
    }
    fn access(&mut self) -> Result<bool, Kind> {
        if !self.present {
            return Err(Kind::Gone);
        }
        match self.fault.take() {
            Some(Fault::Io) => Err(Kind::Device),
            Some(Fault::Count) => Ok(true),
            None => Ok(false),
        }
    }
}
impl Default for Model {
    fn default() -> Self {
        Self::new(ModelConfig::default(), Loopback)
    }
}
impl<P: Peer> Model<P> {
    fn configure(&mut self, line: Line) -> Result<(), Kind> {
        self.access()?;
        if line.baud == 0 {
            return Err(Kind::Invalid);
        }
        if self.busy {
            return Err(Kind::Timeout);
        }
        self.changes.push(line);
        self.line = line;
        self.peer.switched(line, &mut self.rx);
        Ok(())
    }
}

impl<P: Peer> Uart for Model<P> {
    type Error = Kind;
    fn set_line<H: Sleep + Diag + ?Sized>(
        &mut self,
        _: &H,
        line: Line,
    ) -> impl Future<Output = Result<(), Kind>> {
        core::future::ready(self.configure(line))
    }
    fn write(&mut self, src: &[u8]) -> Result<usize, Kind> {
        if self.access()? {
            return Ok(src.len() + 1);
        }
        if self.stalled || (self.cts_blocked && self.line.flow == Flow::RtsCts) {
            return Ok(0);
        }
        let n = src.len().min(self.cfg.width);
        if n != 0 {
            self.tx.extend_from_slice(&src[..n]);
            self.peer.receive(self.line, &src[..n], &mut self.rx);
        }
        Ok(n)
    }
    fn read(&mut self, dst: &mut [u8]) -> Result<usize, Kind> {
        if self.access()? {
            return Ok(dst.len() + 1);
        }
        if self.stalled || self.line.flow == Flow::Hold {
            return Ok(0);
        }
        let n = dst.len().min(self.cfg.width).min(self.rx.len());
        for (b, v) in dst.iter_mut().zip(self.rx.drain(..n)) {
            *b = v;
        }
        Ok(n)
    }
    fn tx_idle(&mut self) -> Result<bool, Kind> {
        self.access()?;
        Ok(!self.busy)
    }
}
