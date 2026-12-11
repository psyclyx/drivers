//! # pure-bt-hci-model
//!
//! A software Bluetooth controller speaking HCI, for testing
//! `pure-bt-hci` directly and, wrapped by `pure-btusb-model`, as a USB
//! device on `pure-usb-model`'s bus.
//!
//! [`HciController`] is the controller: it answers every command of the
//! bring-up sequence from its [`ModelConfig`] (version, features,
//! supported commands, buffer sizes, address), runs inquiry and LE
//! scanning against configured remote devices ([`Peer`], [`LePeer`]),
//! creates and tears down connections, takes ACL data and returns Number
//! Of Completed Packets, and can echo ACL data back. Everything it sends
//! is scheduled at a virtual time. Faults: [`Fault`] via
//! [`ModelTransport::inject`], [`ModelTransport::vanish`].
//!
//! [`BtHciModel`] puts it inside a [`sim::Sim`] (virtual clock and
//! bus memory for outbound ACL segments), and [`ModelTransport`]
//! implements [`bt_hci::Transport`] over that: the "direct" transport
//! (an H:4 UART with no framing errors, in effect).

#![forbid(unsafe_code)]
#![warn(missing_docs)]
#![allow(clippy::std_instead_of_core, clippy::alloc_instead_of_core)]
#![allow(
    clippy::cast_possible_truncation,
    clippy::cast_sign_loss,
    clippy::missing_panics_doc,
    clippy::too_many_lines,
    clippy::unused_async_trait_impl
)]

pub mod controller;
pub mod harness;

use std::collections::VecDeque;

use bt_hci::transport::{Packet, Transport, XportError};
use bt_hci::wire::PacketType;
use hw::{Instant, Segment};
use sim::{Ctx, DMA_BASE, Device, Presence, Sim, Width};

pub use controller::{Fault, HciController, LePeer, ModelConfig, ModelConn, Outbound, Peer};
pub use harness::Harness;

/// The controller as a [`sim::Device`]: no registers, just time.
#[derive(Debug)]
pub struct BtHciModel {
    /// The controller.
    pub ctl: HciController,
    /// The transport is open.
    pub open: bool,
    /// On the bus, or vanished (no register window: presence only).
    pub presence: Presence,
    /// Transport calls so far (what [`ModelTransport::vanish_after`] counts).
    pub ops: u64,
    vanish_after: Option<u64>,
}

impl BtHciModel {
    /// A controller built from `cfg`.
    #[must_use]
    pub fn new(cfg: ModelConfig) -> Self {
        Self {
            ctl: HciController::new(cfg),
            open: false,
            presence: Presence::new(0),
            ops: 0,
            vanish_after: None,
        }
    }

    /// The controller's configuration.
    #[must_use]
    pub fn config(&self) -> &ModelConfig {
        self.ctl.config()
    }

    /// Queue `fault` at `cx`'s time.
    pub fn inject(&mut self, cx: &Ctx, fault: Fault) {
        self.ctl.inject(fault, cx.now().as_nanos());
    }

    /// The controller leaves the bus: every transport call reports
    /// [`XportError::Gone`].
    pub fn vanish(&mut self) {
        self.presence.vanish();
    }

    /// One transport call: counted, and the controller leaves the bus once
    /// the count set by [`ModelTransport::vanish_after`] is reached. Still
    /// present?
    pub fn transport_op(&mut self) -> bool {
        if self.vanish_after.is_some_and(|n| self.ops >= n) {
            self.presence.vanish();
        }
        self.ops += 1;
        self.presence.is_present()
    }

    /// Still on the bus?
    #[must_use]
    pub const fn is_present(&self) -> bool {
        self.presence.is_present()
    }
}

impl Device for BtHciModel {
    fn mmio_read(&mut self, _cx: &mut Ctx, _offset: usize, _width: Width) -> u64 {
        0
    }
    fn mmio_write(&mut self, _cx: &mut Ctx, _offset: usize, _width: Width, _value: u64) {}
    fn tick(&mut self, _cx: &mut Ctx) -> Option<Instant> {
        self.ctl.next_due().map(Instant::from_nanos)
    }
}

/// [`bt_hci::Transport`] straight into the model: commands and ACL
/// packets go in whole, events and ACL packets come out whole.
#[derive(Clone)]
pub struct ModelTransport {
    sim: Sim<BtHciModel>,
    rx: Vec<u8>,
    rx_kind: Option<PacketType>,
    sent: VecDeque<(u32, Result<(), XportError>)>,
    /// Packets received, by type (events, ACL, other), for assertions.
    pub received: [u32; 3],
}

impl ModelTransport {
    /// A transport over `sim`.
    #[must_use]
    pub fn new(sim: Sim<BtHciModel>) -> Self {
        Self {
            sim,
            rx: Vec::with_capacity(1028),
            rx_kind: None,
            sent: VecDeque::new(),
            received: [0; 3],
        }
    }

    /// A simulator around a fresh controller and the transport over it.
    #[must_use]
    pub fn world(cfg: ModelConfig) -> (Sim<BtHciModel>, Self) {
        let sim = Sim::new(BtHciModel::new(cfg), DMA_BASE);
        (sim.clone(), Self::new(sim))
    }

    /// Run `f` on the controller.
    pub fn with<R>(&self, f: impl FnOnce(&mut HciController) -> R) -> R {
        self.sim.with_device(|m, _| f(&mut m.ctl))
    }

    /// Queue a fault at the current virtual time.
    pub fn inject(&self, fault: Fault) {
        self.sim.with_device(|m, cx| m.inject(cx, fault));
    }

    /// The controller leaves the bus: every transport call reports
    /// [`XportError::Gone`].
    pub fn vanish(&self) {
        self.sim.with_device(|m, _| m.vanish());
    }

    /// The controller leaves the bus after `ops` more transport calls
    /// (`open`, `close`, `send_command`, `send_data`, `recv`): the
    /// transport's `probe::fault::GoneAfter`, for sweeping the host core
    /// over every point of removal.
    pub fn vanish_after(&self, ops: u64) {
        self.sim
            .with_device(|m, _| m.vanish_after = Some(m.ops + ops));
    }

    /// Transport calls made so far.
    #[must_use]
    pub fn ops(&self) -> u64 {
        self.sim.with_device(|m, _| m.ops)
    }

    fn gone(&self) -> bool {
        self.sim.with_device(|m, _| !m.transport_op())
    }
}

impl Transport for ModelTransport {
    async fn open<H: hw::Sleep + hw::Barrier + hw::Diag>(
        &mut self,
        _hal: &H,
    ) -> Result<(), XportError> {
        if self.gone() {
            return Err(XportError::Gone);
        }
        self.sim.with_device(|m, _| m.open = true);
        Ok(())
    }

    async fn close<H: hw::Sleep + hw::Barrier + hw::Diag>(
        &mut self,
        _hal: &H,
    ) -> Result<(), XportError> {
        self.rx_kind = None;
        self.sim.with_device(|m, _| m.open = false);
        if self.gone() {
            return Err(XportError::Gone);
        }
        Ok(())
    }

    async fn send_command<H: hw::Sleep + hw::Barrier + hw::Diag>(
        &mut self,
        _hal: &H,
        packet: &[u8],
    ) -> Result<(), XportError> {
        if self.gone() {
            return Err(XportError::Gone);
        }
        let now = self.sim.now().as_nanos();
        let p = packet.to_vec();
        self.with(|c| c.command(&p, now));
        Ok(())
    }

    fn send_data<H: hw::Barrier>(
        &mut self,
        _hal: &H,
        kind: PacketType,
        packet: Segment,
        token: u32,
    ) -> Result<(), XportError> {
        if self.gone() {
            return Err(XportError::Gone);
        }
        let mut b = vec![0u8; packet.len as usize];
        self.sim.with_bus(|bus| bus.read(packet.addr, &mut b));
        let now = self.sim.now().as_nanos();
        if kind == PacketType::Acl {
            self.with(|c| c.acl(&b, now));
        }
        self.sent.push_back((token, Ok(())));
        Ok(())
    }

    fn recv<H: hw::Barrier>(&mut self, _hal: &H) -> Result<Option<Packet<'_>>, XportError> {
        if self.gone() {
            return Err(XportError::Gone);
        }
        let now = self.sim.now().as_nanos();
        let Some(o) = self
            .sim
            .with_device(|m, _| if m.open { m.ctl.pop_due(now) } else { None })
        else {
            self.rx_kind = None;
            return Ok(None);
        };
        self.received[match o.kind {
            PacketType::Event => 0,
            PacketType::Acl => 1,
            _ => 2,
        }] += 1;
        self.rx = o.bytes;
        self.rx_kind = Some(o.kind);
        Ok(Some(Packet {
            kind: o.kind,
            bytes: &self.rx,
        }))
    }

    fn take_sent(&mut self) -> Option<(u32, Result<(), XportError>)> {
        self.sent.pop_front()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use bt_hci::{Config, Error, Opcode, State};

    #[test]
    fn harness_brings_up_and_vanish_is_gone() {
        let (sim, x) = ModelTransport::world(ModelConfig::dual_mode());
        assert_eq!(sim.with_device(|m, _| m.config().acl_pkts), 8);
        let mut h = Harness::new(x, Config::LINUX);
        sim.run(h.up(&sim)).unwrap();
        assert_eq!(h.state(), State::Up);
        h.transport().vanish();
        assert_eq!(
            sim.run(h.run(&sim, Opcode::READ_BD_ADDR, &[])),
            Err(Error::Gone)
        );
    }

    #[test]
    fn injected_hardware_error_reaches_poll() {
        let (sim, x) = ModelTransport::world(ModelConfig::dual_mode());
        let mut h = Harness::new(x, Config::LINUX);
        sim.run(h.up(&sim)).unwrap();
        h.transport().inject(Fault::HardwareError(9));
        let p = h.poll(&sim).unwrap();
        assert!(matches!(
            p,
            Some(bt_hci::Inbound::Event(bt_hci::Event::HardwareError {
                code: 9
            }))
        ));
    }
}
