//! IRQ translation and the force-stop indication.
use hw::{Barrier, Hal, error::BusError};
hw::flags! {
    /// Observed subsystem events.
    pub struct Signals(u8) {
        /// Error service is ready.
        READY = 0, "err-ready";
        /// Remote took control of temporary resources.
        HANDOVER = 1, "proxy-unvote";
        /// Fatal error.
        FATAL = 2, "err-fatal";
        /// Watchdog interrupt.
        WATCHDOG = 3, "wdog";
        /// Force-stop acknowledgment.
        STOP_ACK = 4, "stop-ack";
        /// Shutdown request acknowledgment.
        SHUTDOWN_ACK = 5, "shutdown-ack";
        /// Remote disabled memory dumps.
        DUMP_DISABLED = 6, "ramdump-disable";
        /// Answer to a ping.
        PONG = 7, "pong";
    }
}

/// Masks in a caller-selected SMP2P entry or IRQ register.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Lines {
    /// Ready inputs.
    pub ready: u32,
    /// Proxy release inputs.
    pub handover: u32,
    /// Fatal error inputs.
    pub fatal: u32,
    /// Watchdog inputs.
    pub watchdog: u32,
    /// Stop acknowledgment inputs.
    pub stop_ack: u32,
    /// Shutdown acknowledgment inputs.
    pub shutdown_ack: u32,
    /// Dump disabled inputs.
    pub dump_disabled: u32,
    /// Ping answer inputs.
    pub pong: u32,
}

impl Lines {
    /// Translate latched rising edges. Combine multiple interrupt sources
    /// with bitwise OR. A zero mask ignores the source.
    pub fn decode(self, pins: u32) -> Signals {
        let mut out = Signals::NONE;
        for (mask, signal) in [
            (self.ready, Signals::READY),
            (self.handover, Signals::HANDOVER),
            (self.fatal, Signals::FATAL),
            (self.watchdog, Signals::WATCHDOG),
            (self.stop_ack, Signals::STOP_ACK),
            (self.shutdown_ack, Signals::SHUTDOWN_ACK),
            (self.dump_disabled, Signals::DUMP_DISABLED),
            (self.pong, Signals::PONG),
        ] {
            if pins & mask != 0 {
                out |= signal;
            }
        }
        out
    }
    /// All physical subscriptions required by this entry.
    pub const fn mask(self) -> u32 {
        self.ready
            | self.handover
            | self.fatal
            | self.watchdog
            | self.stop_ack
            | self.shutdown_ack
            | self.dump_disabled
            | self.pong
    }
}
/// Per-subsystem sideband. A receiver returns each observed edge once.
/// A previously unconnected SMP2P service may use the first polls to
/// discover its peer while PAS is waiting for readiness.
pub trait Sideband {
    /// Link-specific fault.
    type Error: BusError;
    /// Service pending IRQs without waiting for another edge.
    fn take<H: Hal + ?Sized>(
        &mut self,
        h: &H,
    ) -> impl core::future::Future<Output = Result<Signals, Self::Error>>;
    /// Apply a masked write of the caller-configured force-stop output.
    fn force_stop<H: Barrier + ?Sized>(&mut self, h: &H, asserted: bool)
    -> Result<(), Self::Error>;
    /// Set the ping output. None without one.
    fn ping<H: Barrier + ?Sized>(&mut self, _: &H, _: bool) -> Option<Result<(), Self::Error>> {
        None
    }
}
/// Software latch for IRQs collected by an outer dispatcher. No direct
/// force-stop output is available in this configuration.
impl Sideband for Signals {
    type Error = hw::Kind;
    fn take<H: Hal + ?Sized>(
        &mut self,
        _: &H,
    ) -> impl core::future::Future<Output = Result<Signals, Self::Error>> {
        core::future::ready(Ok(core::mem::take(self)))
    }
    fn force_stop<H: Barrier + ?Sized>(&mut self, _: &H, _: bool) -> Result<(), Self::Error> {
        Err(hw::Kind::Unsupported)
    }
}

/// Translate one [`ipc::Signals`] port plus separately latched hardware
/// IRQs. Subscribe to rising edges of [`Lines::mask`] at the provider.
/// Output requests preserve neighboring bits in the same entry.
pub struct Smp2p<T> {
    port: T,
    inputs: Lines,
    output: u32,
    ping: u32,
    local: Signals,
}
impl<T> Smp2p<T> {
    /// Bind a caller-selected entry pair. Pass zero as the output mask for
    /// a processor without force-stop support.
    pub const fn new(port: T, inputs: Lines, output: u32) -> Self {
        Self {
            port,
            inputs,
            output,
            ping: 0,
            local: Signals::NONE,
        }
    }
    /// Name the ping output in the same entry.
    pub const fn with_ping(mut self, output: u32) -> Self {
        self.ping = output;
        self
    }
    /// Latch independent physical IRQs such as the watchdog.
    pub fn latch(&mut self, signals: Signals) {
        self.local |= signals;
    }
    /// Recover the underlying port or borrow.
    pub fn into_inner(self) -> T {
        self.port
    }
}
impl<T: ipc::Signals> Sideband for Smp2p<T> {
    type Error = hw::Kind;
    async fn take<H: Hal + ?Sized>(&mut self, h: &H) -> Result<Signals, Self::Error> {
        if !self.local.is_empty() {
            return Ok(core::mem::take(&mut self.local));
        }
        let edges = self.port.take(h).await.map_err(|e| e.bus_kind())?;
        Ok(self.inputs.decode(edges))
    }
    fn force_stop<H: Barrier + ?Sized>(&mut self, h: &H, on: bool) -> Result<(), Self::Error> {
        if self.output == 0 {
            return Err(hw::Kind::Unsupported);
        }
        self.port
            .update(h, self.output, if on { self.output } else { 0 })
            .map_err(|e| e.bus_kind())?;
        Ok(())
    }
    fn ping<H: Barrier + ?Sized>(&mut self, h: &H, on: bool) -> Option<Result<(), Self::Error>> {
        (self.ping != 0).then(|| {
            self.port
                .update(h, self.ping, if on { self.ping } else { 0 })
                .map(|_| ())
                .map_err(|e| e.bus_kind())
        })
    }
}
