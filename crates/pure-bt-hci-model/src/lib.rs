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
//! [`BtHciModel`] puts it inside a [`pure_sim::Sim`] (virtual clock and
//! bus memory for outbound ACL segments), and [`ModelTransport`]
//! implements [`pure_bt_hci::Transport`] over that: the "direct" transport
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

use std::collections::VecDeque;

use pure_bt_hci::transport::{Packet, Transport, XportError};
use pure_bt_hci::wire::PacketType;
use pure_hw::{BusAddr, Hal, Instant, Segment};
use pure_sim::{Bus, Device, Sim, Width};

pub use controller::{Fault, HciController, LePeer, ModelConfig, ModelConn, Outbound, Peer};

/// The controller as a [`pure_sim::Device`]: no registers, just time.
#[derive(Debug)]
pub struct BtHciModel {
    /// The controller.
    pub ctl: HciController,
    /// The transport is open.
    pub open: bool,
    /// The device left the bus.
    pub gone: bool,
}

impl BtHciModel {
    /// A controller built from `cfg`.
    #[must_use]
    pub fn new(cfg: ModelConfig) -> Self {
        Self {
            ctl: HciController::new(cfg),
            open: false,
            gone: false,
        }
    }

    /// The controller's configuration.
    #[must_use]
    pub fn config(&self) -> &ModelConfig {
        self.ctl.config()
    }
}

impl Device for BtHciModel {
    fn mmio_read(&mut self, _bus: &mut Bus, _offset: usize, _width: Width) -> u64 {
        0
    }
    fn mmio_write(&mut self, _bus: &mut Bus, _offset: usize, _width: Width, _value: u64) {}
    fn tick(&mut self, _bus: &mut Bus, _now: Instant) -> Option<Instant> {
        self.ctl.next_due().map(Instant::from_nanos)
    }
}

/// [`pure_bt_hci::Transport`] straight into the model: commands and ACL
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
        let sim = Sim::new(BtHciModel::new(cfg), BusAddr(0x2000_0000));
        (sim.clone(), Self::new(sim))
    }

    /// Run `f` on the controller.
    pub fn with<R>(&self, f: impl FnOnce(&mut HciController) -> R) -> R {
        self.sim.with_device(|m, _| f(&mut m.ctl))
    }

    /// Queue a fault at the current virtual time.
    pub fn inject(&self, fault: Fault) {
        let now = self.sim.now().as_nanos();
        self.with(|c| c.inject(fault, now));
    }

    /// The controller leaves the bus: every transport call reports
    /// [`XportError::Gone`].
    pub fn vanish(&self) {
        self.sim.with_device(|m, _| m.gone = true);
    }

    fn gone(&self) -> bool {
        self.sim.with_device(|m, _| m.gone)
    }
}

impl Transport for ModelTransport {
    async fn open<H: Hal>(&mut self, _hal: &H) -> Result<(), XportError> {
        if self.gone() {
            return Err(XportError::Gone);
        }
        self.sim.with_device(|m, _| m.open = true);
        Ok(())
    }

    async fn close<H: Hal>(&mut self, _hal: &H) -> Result<(), XportError> {
        self.rx_kind = None;
        self.sim.with_device(|m, _| m.open = false);
        if self.gone() {
            return Err(XportError::Gone);
        }
        Ok(())
    }

    async fn send_command<H: Hal>(&mut self, _hal: &H, packet: &[u8]) -> Result<(), XportError> {
        if self.gone() {
            return Err(XportError::Gone);
        }
        let now = self.sim.now().as_nanos();
        let p = packet.to_vec();
        self.with(|c| c.command(&p, now));
        Ok(())
    }

    fn send_data<H: Hal>(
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

    fn recv<H: Hal>(&mut self, _hal: &H) -> Result<Option<Packet<'_>>, XportError> {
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
