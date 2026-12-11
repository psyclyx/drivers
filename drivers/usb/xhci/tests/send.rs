//! The main control futures are `Send` when the caller's types are
//! (cohesion D5.4), and how big they are (the README records the sizes).
//! Instantiated over `NopHal` and `HostDma`, with registers that are
//! `Sync` (unlike `ArrayMmio`): the futures borrow the controller, so they
//! are `Send` iff `M: Sync`.

#![allow(clippy::std_instead_of_core, clippy::missing_panics_doc)]

use std::mem::size_of_val;

use hw::dma::HostDma;
use hw::testing::assert_send;
use hw::{BusAddr, NopHal};
use xhci::ctrl::{CommandContext, CommandRing, Config, Controller};
use xhci::quirks::Quirks;
use xhci::wire::Command;

/// Registers that read zero and are `Sync`.
#[derive(Clone, Copy)]
struct SyncRegs;
impl hw::Mmio for SyncRegs {
    fn read32(&self, _: usize) -> u32 {
        0
    }
    fn write32(&self, _: usize, _: u32) {}
    fn read16(&self, _: usize) -> u16 {
        0
    }
    fn write16(&self, _: usize, _: u16) {}
    fn read8(&self, _: usize) -> u8 {
        0
    }
    fn write8(&self, _: usize, _: u8) {}
}

type Dma = HostDma<Vec<u8>>;

fn dma(len: usize) -> Dma {
    HostDma::new(vec![0; len], BusAddr(0x1000_0000))
}

#[test]
fn control_futures_are_send() {
    let ctrl = Controller::new(SyncRegs, Config::new(Quirks::NONE)).unwrap();
    let hal = NopHal::<SyncRegs, Dma>::new();
    let reset = ctrl.reset(&hal);
    assert_send(&reset);
    println!("reset future: {} bytes", size_of_val(&reset));
    let handoff = ctrl.bios_handoff(&hal, false);
    assert_send(&handoff);
    println!("bios_handoff future: {} bytes", size_of_val(&handoff));
    let mut ring = CommandRing::new(dma(64 * 16), 64, Quirks::NONE).unwrap();
    let mut events = || None;
    let mut cx = CommandContext {
        hal: &hal,
        ring: &mut ring,
        events: &mut events,
    };
    let cmd = ctrl.command(&mut cx, Command::NoOp);
    assert_send(&cmd);
    println!("command future: {} bytes", size_of_val(&cmd));
    assert!(size_of_val(&cmd) <= 1024, "{}", size_of_val(&cmd));
}

#[cfg(feature = "usb")]
#[test]
fn host_futures_are_send() {
    use usb::host::HostController;
    use usb::wire::ch9::SetupPacket;
    use xhci::hcd::{SlotMemory, XhciHost};
    use xhci::ring::EventRing;
    use xhci::xfer::Interrupter;
    let ctrl = Controller::new(SyncRegs, Config::new(Quirks::NONE)).unwrap();
    let hal = NopHal::<SyncRegs, Dma>::new();
    let commands = CommandRing::new(dma(64 * 16), 64, Quirks::NONE).unwrap();
    let ev = EventRing::new(dma(16 * 16), 16).unwrap();
    let intr = Interrupter::new(
        ctrl.interrupter_window(SyncRegs, 0),
        ev,
        dma(64),
        Quirks::NONE,
    )
    .unwrap();
    let dcbaa = xhci::Dcbaa::new(dma(8 * 256), 1).unwrap();
    let memory = [SlotMemory {
        output: dma(33 * 64),
        input: dma(33 * 64),
        ep0_ring: dma(64 * 16),
        rings: core::array::from_fn::<_, 2, _>(|_| dma(64 * 16)),
    }];
    let mut host =
        XhciHost::<SyncRegs, Dma, 1, 2>::new(ctrl, commands, intr, dcbaa, memory, 64).unwrap();
    let t = core::time::Duration::from_secs(1);
    let f = host.control(
        &hal,
        usb::host::DeviceHandle(1),
        SetupPacket::get_device_status(),
        None,
        t,
    );
    assert_send(&f);
    println!("XhciHost::control future: {} bytes", size_of_val(&f));
    drop(f);
    let f = host.configure_endpoints(&hal, usb::host::DeviceHandle(1), &[], t);
    assert_send(&f);
    println!(
        "XhciHost::configure_endpoints future: {} bytes",
        size_of_val(&f)
    );
    drop(f);
    let f = host.cancel_transfer(&hal, usb::host::DeviceHandle(1), 0x81, 1, t);
    assert_send(&f);
    println!(
        "XhciHost::cancel_transfer future: {} bytes",
        size_of_val(&f)
    );
}
