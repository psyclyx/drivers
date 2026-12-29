//! # halos-btusb-model
//!
//! A Bluetooth USB dongle for `halos-usb-model`'s bus: the HCI controller
//! of `halos-bt-hci-model` behind the interface layout of the Bluetooth
//! USB transport (HCI USB transport specification, Core Vol 4 Part B):
//!
//! * interface 0: interrupt IN `0x81` (events), bulk IN `0x82` and bulk
//!   OUT `0x02` (ACL); commands arrive as class (or vendor) control
//!   requests on endpoint 0;
//! * interface 1: the SCO interface, altsettings 0–5 with isochronous IN
//!   `0x83` / OUT `0x03` of 0, 9, 17, 25, 33 and 49 bytes;
//! * optionally altsetting 1 of interface 0 with only the bulk pair (Bulk
//!   Serialization Mode), and the Qualcomm `QCA_GET_TARGET_VERSION`
//!   vendor request.
//!
//! [`BtUsbFunction`] implements `usb_model::ClassFunction`; plug it
//! in with [`dongle`]. The controller and the USB function are written
//! independently of `halos-btusb`: events and ACL packets are cut into
//! transfers by [`UsbOptions`] (whole packets by default, split or
//! coalesced to exercise reassembly).

#![forbid(unsafe_code)]
#![warn(missing_docs)]
#![allow(clippy::std_instead_of_core, clippy::alloc_instead_of_core)]
#![allow(clippy::cast_possible_truncation, clippy::missing_panics_doc)]

use std::collections::VecDeque;

use bt_hci::wire::PacketType;
use bt_hci_model::HciController;
use sim::Presence;
use usb::wire::ch9::{SetupPacket, Speed};
use usb_model::{ClassFunction, Ctrl, Pkt, VirtualDevice};

pub use bt_hci_model::{LePeer, Peer};

/// The dongle: the controller, how its USB side behaves, its speed and ids.
#[derive(Debug, Clone)]
pub struct ModelConfig {
    /// The HCI controller behind the USB function.
    pub controller: bt_hci_model::ModelConfig,
    /// USB behaviour.
    pub usb: UsbOptions,
    /// Bus speed.
    pub speed: Speed,
    /// `idVendor`.
    pub vendor: u16,
    /// `idProduct`.
    pub product: u16,
}

impl ModelConfig {
    /// A full-speed dongle with a generic id (QEMU's old `usb-bt-dongle`
    /// ids, 0a12:0001, are the CSR row of `quirks_table`).
    #[must_use]
    pub fn new(controller: bt_hci_model::ModelConfig, usb: UsbOptions) -> Self {
        Self {
            controller,
            usb,
            speed: Speed::Full,
            vendor: 0x1d6b,
            product: 0x0b7e,
        }
    }

    /// The same dongle with other ids.
    #[must_use]
    pub fn with_ids(self, vendor: u16, product: u16) -> Self {
        Self {
            vendor,
            product,
            ..self
        }
    }
}

/// What [`BtUsbFunction::inject`] can make go wrong.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum Fault {
    /// A controller fault (`halos-bt-hci-model`'s).
    Hci(bt_hci_model::Fault),
    /// The next command control request is refused with a STALL.
    StallCommand,
    /// The next interrupt IN transfer babbles.
    BabbleEvent,
}

/// How the USB side behaves.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct UsbOptions {
    /// Largest piece of one event per interrupt transfer (260: whole
    /// events).
    pub event_chunk: usize,
    /// Largest piece of ACL data per bulk transfer.
    pub acl_chunk: usize,
    /// Pack several packets into one transfer (otherwise a transfer ends
    /// with its packet).
    pub coalesce: bool,
    /// `bmRequestType` the device accepts commands with (0x20 class,
    /// 0x40 vendor, 0x21 AMP).
    pub cmdreq_type: u8,
    /// `bRequest` for commands.
    pub cmdreq: u8,
    /// Offer Bulk Serialization Mode as altsetting 1 of interface 0.
    pub h4_alt: bool,
    /// Answer `QCA_GET_TARGET_VERSION` with this ROM version.
    pub qca_rom: Option<u32>,
    /// Include the SCO interface.
    pub isoc: bool,
}

impl Default for UsbOptions {
    fn default() -> Self {
        Self {
            event_chunk: 260,
            acl_chunk: 1028,
            coalesce: false,
            cmdreq_type: 0x20,
            cmdreq: 0x00,
            h4_alt: false,
            qca_rom: None,
            isoc: true,
        }
    }
}

/// Packets queued for one IN endpoint, as a byte stream with boundaries.
#[derive(Debug, Clone, Default)]
struct Stream {
    bytes: VecDeque<u8>,
    /// Bytes left in each queued packet, oldest first.
    sizes: VecDeque<usize>,
}

impl Stream {
    fn push(&mut self, p: &[u8]) {
        self.bytes.extend(p.iter().copied());
        self.sizes.push_back(p.len());
    }

    /// The next transfer's bytes.
    fn take(&mut self, max: usize, chunk: usize, coalesce: bool) -> Option<Vec<u8>> {
        let mut n = max.min(chunk).min(self.bytes.len());
        if !coalesce {
            n = n.min(*self.sizes.front()?);
        }
        if n == 0 && self.sizes.front().is_none_or(|&s| s != 0) {
            return None;
        }
        let mut left = n;
        while left > 0 {
            let s = self.sizes.front_mut()?;
            let k = left.min(*s);
            *s -= k;
            left -= k;
            if *s == 0 {
                self.sizes.pop_front();
            }
        }
        if self.sizes.front() == Some(&0) {
            self.sizes.pop_front();
        }
        Some(self.bytes.drain(..n).collect())
    }
}

/// The dongle's USB function.
#[derive(Debug, Clone)]
pub struct BtUsbFunction {
    /// The controller.
    pub ctl: HciController,
    /// USB behaviour.
    pub opts: UsbOptions,
    events: Stream,
    acl: Stream,
    /// Current altsetting of the SCO interface.
    pub sco_alt: u8,
    /// Current altsetting of interface 0.
    pub hci_alt: u8,
    /// Control requests refused (wrong request type for a command).
    pub refused: u32,
    /// Commands received over the control endpoint.
    pub commands: u32,
    cfg: ModelConfig,
    faults: Vec<Fault>,
    presence: Presence,
}

impl BtUsbFunction {
    /// A function built from `cfg`.
    #[must_use]
    pub fn new(cfg: ModelConfig) -> Self {
        Self {
            ctl: HciController::new(cfg.controller.clone()),
            opts: cfg.usb.clone(),
            cfg,
            faults: Vec::new(),
            presence: Presence::new(0),
            events: Stream::default(),
            acl: Stream::default(),
            sco_alt: 0,
            hci_alt: 0,
            refused: 0,
            commands: 0,
        }
    }

    /// The configuration it was built from.
    #[must_use]
    pub const fn config(&self) -> &ModelConfig {
        &self.cfg
    }

    /// Queue `fault` at `now_ns`: a controller fault is scheduled by the
    /// controller, a USB fault hits the next matching request.
    pub fn inject(&mut self, fault: Fault, now_ns: u64) {
        match fault {
            Fault::Hci(f) => self.ctl.inject(f, now_ns),
            f => self.faults.push(f),
        }
    }

    /// The function stops answering: every control request stalls and
    /// every transfer fails with three bus errors. (Surprise removal of
    /// the whole device is `usb_model::UsbModel::detach`.)
    pub fn vanish(&mut self) {
        self.presence.vanish();
    }

    fn take_fault(&mut self, f: &Fault) -> bool {
        let i = self.faults.iter().position(|x| x == f);
        i.map(|i| self.faults.remove(i)).is_some()
    }

    /// Move what the controller has made due into the endpoint streams.
    fn pump(&mut self, now: u64) {
        while let Some(o) = self.ctl.pop_due(now) {
            match o.kind {
                PacketType::Event => self.events.push(&o.bytes),
                _ => self.acl.push(&o.bytes),
            }
        }
    }

    fn descriptors_at(&self, speed: Speed) -> (Vec<u8>, u8) {
        let ss = speed >= Speed::Super;
        let hs = speed >= Speed::High;
        let bulk = if ss {
            1024
        } else if hs {
            512
        } else {
            64
        };
        let mut v = Vec::new();
        let ep = |v: &mut Vec<u8>, addr: u8, attr: u8, mps: u16, interval: u8| {
            let m = mps.to_le_bytes();
            v.extend_from_slice(&[7, 5, addr, attr, m[0], m[1], interval]);
            if ss {
                v.extend_from_slice(&[6, 0x30, 0, 0, 0, 0]);
            }
        };
        // Interface 0, altsetting 0: the HCI interface.
        v.extend_from_slice(&[9, 4, 0, 0, 3, 0xe0, 0x01, 0x01, 0]);
        ep(&mut v, 0x81, 0x03, 16, if hs { 4 } else { 1 });
        ep(&mut v, 0x82, 0x02, bulk, 0);
        ep(&mut v, 0x02, 0x02, bulk, 0);
        if self.opts.h4_alt {
            v.extend_from_slice(&[9, 4, 0, 1, 2, 0xe0, 0x01, 0x01, 0]);
            ep(&mut v, 0x82, 0x02, bulk, 0);
            ep(&mut v, 0x02, 0x02, bulk, 0);
        }
        let mut n = 1;
        if self.opts.isoc {
            for (alt, mps) in [0u16, 9, 17, 25, 33, 49].into_iter().enumerate() {
                v.extend_from_slice(&[9, 4, 1, alt as u8, 2, 0xe0, 0x01, 0x01, 0]);
                ep(&mut v, 0x83, 0x01, mps, 1);
                ep(&mut v, 0x03, 0x01, mps, 1);
            }
            n = 2;
        }
        (v, n)
    }
}

impl ClassFunction for BtUsbFunction {
    fn device_class(&self) -> (u8, u8, u8) {
        (0xe0, 0x01, 0x01)
    }

    fn descriptors(&self, speed: Speed) -> (Vec<u8>, u8) {
        self.descriptors_at(speed)
    }

    fn control(&mut self, setup: SetupPacket, out: &[u8], now_ns: u64) -> Ctrl {
        if !self.presence.is_present() {
            return Ctrl::Stall;
        }
        if setup.request_type == self.opts.cmdreq_type && setup.request == self.opts.cmdreq {
            if self.take_fault(&Fault::StallCommand) {
                self.refused += 1;
                return Ctrl::Stall;
            }
            self.commands += 1;
            self.ctl.command(out, now_ns);
            return Ctrl::Ok(Vec::new());
        }
        if setup.request_type == 0xc0
            && setup.request == 0x09
            && let Some(rom) = self.opts.qca_rom
        {
            let mut v = vec![0u8; 20];
            v[..4].copy_from_slice(&rom.to_le_bytes());
            return Ctrl::Ok(v);
        }
        self.refused += 1;
        Ctrl::Stall
    }

    fn set_interface(&mut self, interface: u8, alt: u8) -> bool {
        match (interface, alt) {
            (0, 0) => {
                self.hci_alt = 0;
                true
            }
            (0, 1) if self.opts.h4_alt => {
                self.hci_alt = 1;
                true
            }
            (1, a) if self.opts.isoc && a <= 5 => {
                self.sco_alt = a;
                true
            }
            _ => false,
        }
    }

    fn transfer(&mut self, ep: u8, _stream: u16, data: &[u8], max: usize, now_ns: u64) -> Pkt {
        if !self.presence.is_present() {
            return Pkt::TransactionError;
        }
        if ep == 0x81 && self.take_fault(&Fault::BabbleEvent) {
            return Pkt::Babble;
        }
        self.pump(now_ns);
        let o = self.opts.clone();
        match ep {
            0x81 => self
                .events
                .take(max, o.event_chunk, o.coalesce)
                .map_or(Pkt::Nak, Pkt::Data),
            0x82 => self
                .acl
                .take(max, o.acl_chunk, o.coalesce)
                .map_or(Pkt::Nak, Pkt::Data),
            0x02 => {
                self.ctl.acl(data, now_ns);
                Pkt::Data(Vec::new())
            }
            0x83 | 0x03 => Pkt::Nak,
            _ => Pkt::Stall,
        }
    }

    fn bus_reset(&mut self) {
        self.sco_alt = 0;
        self.hci_alt = 0;
    }

    fn clone_box(&self) -> Box<dyn ClassFunction> {
        Box::new(self.clone())
    }

    fn as_any_mut(&mut self) -> &mut dyn std::any::Any {
        self
    }
}

/// The dongle as a device for `usb_model`'s bus.
#[must_use]
pub fn dongle(cfg: ModelConfig) -> VirtualDevice {
    let (speed, vendor, product) = (cfg.speed, cfg.vendor, cfg.product);
    VirtualDevice::with_class(speed, vendor, product, Box::new(BtUsbFunction::new(cfg)))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn stream_whole_split_coalesced() {
        let mut s = Stream::default();
        s.push(&[1, 2, 3]);
        s.push(&[4, 5]);
        assert_eq!(s.take(260, 260, false), Some(vec![1, 2, 3]));
        assert_eq!(s.take(260, 1, false), Some(vec![4]));
        assert_eq!(s.take(260, 260, false), Some(vec![5]));
        assert_eq!(s.take(260, 260, false), None);
        s.push(&[1, 2, 3]);
        s.push(&[4, 5]);
        assert_eq!(s.take(4, 260, true), Some(vec![1, 2, 3, 4]));
        assert_eq!(s.take(4, 260, true), Some(vec![5]));
        assert!(s.sizes.is_empty());
    }
}
