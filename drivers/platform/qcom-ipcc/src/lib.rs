//! Qualcomm Inter-Processor Communication Controller (IPCC).
//!
//! ## Layers
//!
//! [Controller] owns a protocol window and routes. A bound [Doorbell]
//! publishes shared memory to a client. [IrqHandle] returns one pending
//! route at a time, suitable for a bounded interrupt dispatch loop.
//!
//! ## Who owns what
//!
//! The caller supplies the protocol window, interrupt wiring, and routes.
//! Clients own the memory their messages refer to. This family is shared
//! by GLINK and SMP2P. See `drivers/soc/qcom/qcom_ipcc.c` and
//! `drivers/mailbox/qcom-ipcc.c` in Linux.
//!
//! ## Lifecycle
//!
//! Attach with [Controller::new], switch to explicit acknowledgment in
//! [Controller::start], unmask receive routes with [Controller::enable].
//! Quiesce clients and IRQs before [Controller::stop]. After power loss
//! use [Controller::restore] to replay routing state.
//!
//! ## Concurrency contract
//!
//! One owner per protocol. Serialize changes to interrupt routing. One
//! reader drains the interrupt line. Transmit handles can be shared if
//! the underlying mapping supports concurrent writes. Discard all
//! handles before stopping or resetting the protocol.
//!
//! ## Wiring it into a kernel
//!
//! Map the protocol window and register each incoming client and signal
//! pair with one dispatch target. Drain the parent interrupt, forwarding
//! claimed signals to the corresponding shared-memory transport.
#![no_std]
#![forbid(unsafe_code)]
use hw::{Barrier, Diag, Fence, Mmio, lifecycle::enter};
use regs::{
    CLEAR_ON_RECV_RD, CONFIG, RECV_ID, RECV_SIGNAL_CLEAR, RECV_SIGNAL_DISABLE, RECV_SIGNAL_ENABLE,
    SEND_ID,
};
pub mod error;
#[cfg(kani)]
mod proofs;
pub mod regs;
pub use error::{Error, Fault, Invalid, Result};
/// Diagnostic label.
pub const DEVICE: &str = "qcom-ipcc";
/// MPROC client IDs from dt-bindings/soc/qcom,ipcc.h.
pub mod client {
    /// Always-on processor.
    pub const AOP: u16 = 0;
    /// Trusted world.
    pub const TZ: u16 = 1;
    /// Modem.
    pub const MPSS: u16 = 2;
    /// Low-power audio.
    pub const LPASS: u16 = 3;
    /// Sensor processor.
    pub const SLPI: u16 = 4;
    /// Sensor controller.
    pub const SDC: u16 = 5;
    /// Compute DSP.
    pub const CDSP: u16 = 6;
    /// Neural processor.
    pub const NPU: u16 = 7;
    /// Application processor.
    pub const APSS: u16 = 8;
    /// Vision processor.
    pub const CVP: u16 = 10;
    /// Camera.
    pub const CAM: u16 = 11;
    /// Video processor.
    pub const VPU: u16 = 12;
    /// PCIe controller zero.
    pub const PCIE0: u16 = 13;
    /// PCIe controller one.
    pub const PCIE1: u16 = 14;
    /// PCIe controller two.
    pub const PCIE2: u16 = 15;
    /// Secure processor.
    pub const SPSS: u16 = 16;
    /// Wireless processor.
    pub const WPSS: u16 = 24;
}
/// Client IDs of SM8850 (canoe). They count anew in each protocol.
/// linux: include/dt-bindings/mailbox/qcom-ipcc-canoe.h.
pub mod canoe {
    /// MPROC protocol, `qcom,ipcc@1106000`.
    pub mod mproc {
        /// Always-on processor.
        pub const AOP: u16 = 0;
        /// Trusted world.
        pub const TZ: u16 = 1;
        /// Modem.
        pub const MPSS: u16 = 2;
        /// Low-power audio.
        pub const LPASS: u16 = 3;
        /// Sensor controller.
        pub const SDC: u16 = 4;
        /// Compute DSP.
        pub const CDSP: u16 = 5;
        /// Application processor.
        pub const APSS: u16 = 6;
        /// SoC control processor.
        pub const SOCCP: u16 = 13;
        /// Display control processor.
        pub const DCP: u16 = 14;
        /// Secure processor.
        pub const SPSS: u16 = 15;
        /// Trust management engine.
        pub const TME: u16 = 16;
        /// Wireless processor.
        pub const WPSS: u16 = 17;
    }
    /// Compute L0 protocol, `qcom,ipcc_compute_l0@11c3000`.
    pub mod compute {
        /// Low-power audio.
        pub const LPASS: u16 = 1;
        /// Compute DSP.
        pub const CDSP: u16 = 2;
        /// Application processor.
        pub const APSS: u16 = 3;
        /// Graphics.
        pub const GPU: u16 = 4;
        /// Computer vision.
        pub const CVP: u16 = 8;
        /// Camera.
        pub const CAM: u16 = 9;
        /// Second camera client.
        pub const CAM1: u16 = 10;
        /// Display control processor.
        pub const DCP: u16 = 11;
        /// Video.
        pub const VPU: u16 = 12;
        /// SoC control processor.
        pub const SOCCP: u16 = 16;
    }
}
/// MPROC signal IDs.
pub mod signal {
    /// GLINK or QMP data.
    pub const GLINK_QMP: u16 = 0;
    /// Trusted message.
    pub const TZ: u16 = 1;
    /// Shared point-to-point state change.
    pub const SMP2P: u16 = 2;
    /// Loopback.
    pub const PING: u16 = 3;
}
/// IPCC route, independent of SMEM processor ID.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Route {
    /// Client number.
    pub client: u16,
    /// Signal number.
    pub signal: u16,
}

impl Route {
    /// One pair of IDs.
    pub const fn new(client: u16, signal: u16) -> Self {
        Self { client, signal }
    }
    /// linux: qcom_ipcc_get_packed_id.
    pub const fn packed(self) -> u32 {
        (self.client as u32) << 16 | self.signal as u32
    }
    /// Decode a present ID. All ones is the empty sentinel.
    pub const fn decode(id: u32) -> Option<Self> {
        if id == u32::MAX {
            None
        } else {
            Some(Self {
                client: (id >> 16) as u16,
                signal: id as u16,
            })
        }
    }
}
/// Protocol geometry.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Config {
    /// Exclusive client limit, up to 32.
    pub clients: u16,
    /// Exclusive signal limit, up to 32.
    pub signals: u16,
}

impl Config {
    /// Qualcomm MPROC binding.
    pub const MPROC: Self = Self {
        clients: 25,
        signals: 4,
    };
    /// Compute L0/L1 binding.
    pub const COMPUTE: Self = Self {
        clients: 25,
        signals: 32,
    };
    /// Test a route against the protocol.
    pub const fn supports(self, r: Route) -> bool {
        r.client < self.clients && r.signal < self.signals
    }
    fn validate(self, r: Route) -> Result<()> {
        if self.supports(r) {
            Ok(())
        } else {
            Err(Error::Invalid(Invalid::Route))
        }
    }
}
/// Controller lifecycle.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub enum State {
    /// Mapped.
    Attached,
    /// Explicit acknowledgment and transmit enabled.
    Ready,
    /// Claimed routes masked and original acknowledgment mode restored.
    Stopped,
}
hw::staged! {
    State {
        Attached => Attached,
        Ready => Running,
        Stopped => Stopped,
    }
}
fn config(m: &impl Mmio) -> Result<u32> {
    match m.read(CONFIG) {
        u32::MAX => Err(Error::Gone),
        v => Ok(v),
    }
}
fn mode(m: &impl Mmio, auto: bool) -> Result<()> {
    let old = config(m)?;
    let next = (old & !CLEAR_ON_RECV_RD) | u32::from(auto);
    if old != next {
        m.write(CONFIG, next);
        if config(m)? & CLEAR_ON_RECV_RD != u32::from(auto) {
            return Err(Error::Device(Fault::Config));
        }
    }
    Ok(())
}
fn pending(m: &impl Mmio) -> Result<Option<Route>> {
    let id = m.read(RECV_ID);
    if id == u32::MAX {
        // RECV_ID alone cannot distinguish an empty FIFO from removal.
        config(m)?;
    }
    Ok(Route::decode(id))
}
/// A validated sender. Each command is a single 32-bit store after
/// the DMA publication barrier. There is no transmit completion register.
#[derive(Clone)]
pub struct Doorbell<M> {
    regs: M,
    route: Route,
}
impl<M: Mmio> Doorbell<M> {
    /// Destination of subsequent writes.
    pub const fn route(&self) -> Route {
        self.route
    }
    /// Check the protocol mapping without reading or acknowledging an
    /// incoming interrupt. Clients can distinguish a quiet peer from a
    /// removed mailbox when polling for remote progress.
    #[inline]
    pub fn present(&self) -> bool {
        config(&self.regs).is_ok()
    }
    /// Publish preceding DMA writes and signal the peer.
    #[inline]
    pub fn notify(&self, h: &(impl Barrier + ?Sized)) {
        h.fence(Fence::DmaWrite);
        self.regs.write(SEND_ID, self.route.packed());
    }
}
/// Receive half of a protocol. Never drains an unbounded FIFO in IRQ context.
#[derive(Clone)]
pub struct IrqHandle<M> {
    regs: M,
    cfg: Config,
}
impl<M: Mmio> IrqHandle<M> {
    /// Read the wake source without consuming it.
    #[inline]
    pub fn pending(&self) -> Result<Option<Route>> {
        pending(&self.regs)
    }
    /// Acknowledge exactly one route. A malformed ID is acknowledged and
    /// reported separately so it cannot wedge the line.
    #[inline]
    pub fn take_irq(&self) -> Result<Option<Route>> {
        let Some(r) = self.pending()? else {
            return Ok(None);
        };
        self.regs.write(RECV_SIGNAL_CLEAR, r.packed());
        if !self.cfg.supports(r) {
            return Err(Error::Device(Fault::Signal(r.packed())));
        }
        Ok(Some(r))
    }
}
/// Owner of one protocol instance.
pub struct Controller<M> {
    regs: M,
    cfg: Config,
    state: State,
    auto: bool,
    enabled: [u32; 32],
}
impl<M: Mmio> Controller<M> {
    /// Validate supported dimensions without touching hardware.
    pub fn new(regs: M, cfg: Config) -> Result<Self> {
        if !(1..=32).contains(&cfg.clients) || !(1..=32).contains(&cfg.signals) {
            return Err(Error::Invalid(Invalid::Config));
        }
        Ok(Self {
            regs,
            cfg,
            state: State::Attached,
            auto: false,
            enabled: [0; 32],
        })
    }
    /// Current lifecycle state.
    pub const fn state(&self) -> State {
        self.state
    }
    fn ready(&self) -> Result<()> {
        if self.state != State::Ready {
            return Err(Error::Invalid(Invalid::State));
        }
        Ok(())
    }
    /// Select explicit acknowledgment. Preserve all unrelated config bits.
    pub fn start(&mut self, h: &(impl Diag + ?Sized)) -> Result<()> {
        if self.state == State::Ready {
            return Err(Error::Invalid(Invalid::State));
        }
        self.auto = config(&self.regs)? & CLEAR_ON_RECV_RD != 0;
        mode(&self.regs, false)?;
        enter(h, &mut self.state, State::Ready);
        Ok(())
    }
    /// Bind a sender for an already selected route.
    pub fn doorbell(&self, r: Route) -> Result<Doorbell<M>>
    where
        M: Clone,
    {
        self.ready()?;
        self.cfg.validate(r)?;
        Ok(Doorbell {
            regs: self.regs.clone(),
            route: r,
        })
    }
    /// Separate the IRQ reader from the owner.
    pub fn irq_handle(&self) -> Result<IrqHandle<M>>
    where
        M: Clone,
    {
        self.ready()?;
        Ok(IrqHandle {
            regs: self.regs.clone(),
            cfg: self.cfg,
        })
    }
    /// Change one mask bit. The hardware accepts packed IDs in the enable
    /// and disable registers, not a bitmap.
    pub fn enable(&mut self, r: Route, on: bool) -> Result<()> {
        self.ready()?;
        self.cfg.validate(r)?;
        config(&self.regs)?;
        let bits = &mut self.enabled[usize::from(r.client)];
        let mask = 1u32 << r.signal;
        if on {
            *bits |= mask;
        } else {
            *bits &= !mask;
        }
        self.regs.write(
            if on {
                RECV_SIGNAL_ENABLE
            } else {
                RECV_SIGNAL_DISABLE
            },
            r.packed(),
        );
        Ok(())
    }
    /// Whether the owner requested delivery for this route.
    pub fn enabled(&self, r: Route) -> bool {
        self.cfg.supports(r) && self.enabled[usize::from(r.client)] & (1 << r.signal) != 0
    }
    fn replay(&self, on: bool) {
        let reg = if on {
            RECV_SIGNAL_ENABLE
        } else {
            RECV_SIGNAL_DISABLE
        };
        for (client, &mask) in self.enabled.iter().enumerate() {
            let mut bits = mask;
            while bits != 0 {
                let signal = bits.trailing_zeros();
                bits &= bits - 1;
                self.regs
                    .write(reg, Route::new(client as u16, signal as u16).packed());
            }
        }
    }
    /// Restore explicit acknowledgment and all active routes after a
    /// protocol power cycle. Resume clients after this returns.
    pub fn restore(&self) -> Result<()> {
        self.ready()?;
        mode(&self.regs, false)?;
        self.replay(true);
        config(&self.regs).map(|_| ())
    }
    /// Mask the routes enabled through this owner and restore the receive mode.
    pub fn stop(&mut self, h: &(impl Diag + ?Sized)) -> Result<()> {
        self.ready()?;
        config(&self.regs)?;
        self.replay(false);
        mode(&self.regs, self.auto)?;
        self.enabled.fill(0);
        enter(h, &mut self.state, State::Stopped);
        Ok(())
    }
}
