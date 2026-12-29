//! Ethernet through `halos-e1000e` against QEMU's
//! `-device e1000e` (an 82574L) on user-mode networking.
//!
//! Polled, no interrupts: reset, validate the NVM checksum, read the MAC
//! address, configure one Tx and one Rx ring, wait for the link through
//! the watchdog, ARP for the user-net gateway 10.0.2.2 and check that the
//! reply names it (52:55:0a:00:02:02), then bring the port down.

use core::fmt;
use core::time::Duration;
use halos::pure::drivers::{e1000e, hw};

use hal_baremetal::CoherentDma;
use halos::pure::drivers::e1000e::ctrl::{Config, Controller, LinkEvent, RxMode};
use halos::pure::drivers::e1000e::irq::IntMode;
use halos::pure::drivers::e1000e::rx::{Rx, RxQueue};
use halos::pure::drivers::e1000e::tx::{Segment, TxFlags, TxQueue};
use halos::pure::drivers::hw::pci::{PciKey, vendor};
use halos::pure::drivers::hw::{BusAddr, DmaBuffer, PciId, hal::block_on};

use crate::arp::{GATEWAY_IP, GATEWAY_MAC, MacFmt, OUR_IP, arp_reply, arp_request};
use crate::bus::FunctionConfig;
use crate::bus::bar0;
use crate::ctx::Ctx;
use crate::hal::QemuHal;
use crate::mmio::Mapped;
use crate::runner::{Failure, Result};
use crate::{ensure, fail, println, skip};

/// QEMU's `e1000e` is an 82574L.
const DEVICE_82574L: u16 = 0x10d3;
/// Descriptors per ring; small to keep the DMA footprint low.
const RING: u32 = 64;
/// Receive buffer size (`rx_buffer_len`).
const RX_BUF: usize = 2048;
/// Receive buffers posted.
const RX_BUFS: usize = 16;
/// Autonegotiation in QEMU takes 500 ms; allow for a slow host.
const LINK_WAIT: Duration = Duration::from_secs(10);
const WATCHDOG_POLL: Duration = Duration::from_millis(10);
const REPLY_WAIT: Duration = Duration::from_secs(5);
const POLL: Duration = Duration::from_micros(100);

fn err(e: impl fmt::Display) -> Failure {
    Failure::new(false, format_args!("{e}"))
}

fn alloc(ctx: &mut Ctx, len: usize) -> core::result::Result<CoherentDma, Failure> {
    ctx.dma.alloc_pages(len).ok_or_else(|| {
        Failure::new(
            false,
            format_args!("dma: out of memory allocating {len} bytes"),
        )
    })
}

/// Bring the 82574L up, ARP for the gateway, check the reply.
pub fn arp_roundtrip(ctx: &mut Ctx) -> Result {
    let Some(func) = ctx
        .pci
        .find(PciId::new(vendor::INTEL, DEVICE_82574L))
        .copied()
    else {
        skip!("no 82574L (QEMU e1000e) on the bus");
    };
    let regs = bar0(&func)?;
    let Some(mut cfg) =
        Config::for_pci(PciKey::read_from(&FunctionConfig::new(&ctx.cfg, func.bdf)))
    else {
        fail!("82574L not in e1000_pci_tbl");
    };
    // Polled: legacy interrupt mode keeps the MSI-X vector setup out of it.
    cfg.int_mode = IntMode::Legacy;
    println!(
        "  config: {:?} {:?} mtu {} rx {:?} buffers {:?} quirks {:?}",
        cfg.board.mac, cfg.pci_id, cfg.mtu, cfg.rx_format, cfg.rx_buffer_len, cfg.board.quirks
    );

    let mut ctrl = Controller::new(regs, None, cfg).map_err(err)?;
    let t0 = ctx.hal.now();
    block_on(ctrl.reset(&ctx.hal), || {}).map_err(err)?;
    println!(
        "  reset in {:?}: state {:?}, PHY {:?} id {:#010x} rev {}, NVM {:?} {} words, fc {:?}",
        ctx.hal.now() - t0,
        ctrl.state(),
        ctrl.phy().kind,
        ctrl.phy().id,
        ctrl.phy().revision,
        ctrl.nvm().kind,
        ctrl.nvm().word_size,
        ctrl.mac().fc.requested_mode
    );
    block_on(ctrl.validate_nvm_checksum(&ctx.hal), || {}).map_err(err)?;
    let mac = block_on(ctrl.read_mac_addr(&ctx.hal), || {}).map_err(err)?;
    let nvm_mac = block_on(ctrl.read_mac_addr_from_nvm(&ctx.hal), || {}).map_err(err)?;
    println!(
        "  nvm checksum valid; MAC {} (RAR[0]), {} (NVM words 0..3)",
        MacFmt(mac),
        MacFmt(nvm_mac)
    );
    ensure!(
        mac == nvm_mac,
        "RAR[0] and the NVM disagree on the MAC address"
    );
    ensure!(
        mac != [0; 6] && mac != [0xff; 6],
        "MAC address is not valid"
    );

    // Rings and receive buffers.
    let ring_bytes = Controller::<Mapped>::ring_bytes(RING);
    let tx_buf = alloc(ctx, ring_bytes)?;
    let rx_buf = alloc(ctx, ring_bytes)?;
    let pool = alloc(ctx, RX_BUFS * RX_BUF)?;
    let mut tx = TxQueue::new(tx_buf, regs, 0, RING).map_err(err)?;
    let mut rx = RxQueue::new(rx_buf, regs, 0, RING, ctrl.rx_options()).map_err(err)?;
    block_on(
        ctrl.configure(&ctx.hal, &mut tx, &mut rx, RxMode::default()),
        || {},
    )
    .map_err(err)?;
    // `posted[slot]` remembers which buffer sits in each descriptor.
    let mut posted = [BusAddr(0); RING as usize];
    for i in 0..RX_BUFS {
        let addr = pool.bus_addr().offset((i * RX_BUF) as u64);
        posted[rx.tail().0 as usize] = addr;
        ensure!(rx.post(addr), "rx ring full while posting buffer {i}");
    }
    rx.ring_doorbell(&ctx.hal).map_err(err)?;
    ctrl.up(&ctx.hal);
    println!(
        "  RCTL {:#010x} RFCTL {:#010x} RXDCTL {:#010x} RDLEN {} RDH {} RDT {} TCTL {:#010x} TXDCTL {:#010x} TDLEN {}",
        regs_read(&ctrl, e1000e::regs::RCTL.offset),
        regs_read(&ctrl, e1000e::regs::RFCTL.offset),
        regs_read(&ctrl, e1000e::regs::rxdctl(0).offset),
        regs_read(&ctrl, e1000e::regs::rdlen(0).offset),
        regs_read(&ctrl, e1000e::regs::rdh(0).offset),
        regs_read(&ctrl, e1000e::regs::rdt(0).offset),
        regs_read(&ctrl, e1000e::regs::TCTL.offset),
        regs_read(&ctrl, e1000e::regs::txdctl(0).offset),
        regs_read(&ctrl, e1000e::regs::tdlen(0).offset),
    );
    println!(
        "  rings: {RING} descriptors each, {} rx buffers of {RX_BUF} B posted, tx limits {:?}, state {:?}",
        rx.posted(),
        tx.limits(),
        ctrl.state()
    );

    // The link: e1000_watchdog_task, polled.
    let t0 = ctx.hal.now();
    loop {
        let (event, _next) =
            block_on(ctrl.watchdog(&ctx.hal, ctx.hal.now()), || {}).map_err(err)?;
        match event {
            LinkEvent::Up { speed, duplex } => {
                println!(
                    "  link up after {:?}: {} Mbps {:?} duplex, flow control {:?}",
                    ctx.hal.now() - t0,
                    speed.mbps(),
                    duplex,
                    ctrl.mac().fc.current_mode
                );
                break;
            }
            LinkEvent::ResetRequired => fail!("watchdog asked for a reset before link came up"),
            LinkEvent::NoChange | LinkEvent::Down => {}
        }
        if ctx.hal.now() - t0 > LINK_WAIT {
            fail!("link did not come up within {LINK_WAIT:?}");
        }
        block_on(ctx.hal.sleep(WATCHDOG_POLL), || {});
    }

    // ARP who-has 10.0.2.2.
    let request = arp_request(mac, OUR_IP, GATEWAY_IP);
    let mut fbuf = alloc(ctx, 4096)?;
    fbuf.write_bytes(0, &request);
    fbuf.sync_for_device(0, request.len());
    let seg = Segment::new(fbuf.bus_addr(), request.len() as u32);
    let t0 = ctx.hal.now();
    let h = tx
        .transmit(&ctx.hal, core::iter::once(seg), TxFlags::default())
        .map_err(|e| Failure::new(false, format_args!("transmit: {e:?}")))?;
    let hal = &ctx.hal;
    let Some(status) = poll_for(hal, REPLY_WAIT, || tx.reclaim(hal, &h)) else {
        fail!("ARP request never completed within {REPLY_WAIT:?}");
    };
    println!(
        "  ARP request sent: {} descriptor(s), status {status:?}, done in {:?}, {} in flight",
        h.count,
        ctx.hal.now() - t0,
        tx.in_flight()
    );

    // The reply (ignoring anything else user-net may send).
    let t0 = ctx.hal.now();
    let mut frame = [0u8; RX_BUF];
    let mut others = 0u32;
    let (sha, spa) = loop {
        let Some(got) = poll_for(hal, REPLY_WAIT, || rx.receive(hal)) else {
            fail!("no ARP reply within {REPLY_WAIT:?} ({others} other frames)");
        };
        let slot = got.slot();
        let addr = posted[slot.0 as usize];
        let found = match got {
            Rx::Frame(f) => {
                let off = (addr.0 - pool.bus_addr().0) as usize;
                let len = usize::from(f.len).min(RX_BUF);
                pool.sync_for_cpu(off, len);
                pool.read_bytes(off, &mut frame[..len]);
                arp_reply(&frame[..len], mac, OUR_IP).map(|r| (r, len, f))
            }
            Rx::Dropped { reason, .. } => {
                let mut d = [0u8; 16];
                rx.buffer().read_bytes(slot.offset(16), &mut d);
                let off = (addr.0 - pool.bus_addr().0) as usize;
                pool.sync_for_cpu(off, 64);
                pool.read_bytes(off, &mut frame[..64]);
                println!(
                    "  dropped descriptor {}: {reason:?} desc {:02x?} data {:02x?}",
                    slot.0,
                    d,
                    &frame[..64]
                );
                None
            }
        };
        // Re-post the buffer whatever it held.
        posted[rx.tail().0 as usize] = addr;
        ensure!(rx.post(addr), "rx ring full on re-post");
        rx.ring_doorbell(hal).map_err(err)?;
        match found {
            Some(((sha, spa), len, f)) => {
                println!(
                    "  ARP reply after {:?}: {len} bytes in slot {}, status {:?}, errors {:?}, checksum {:?}",
                    ctx.hal.now() - t0,
                    slot.0,
                    f.status,
                    f.errors,
                    f.checksum
                );
                break (sha, spa);
            }
            None => others += 1,
        }
    };
    println!(
        "  gateway {}.{}.{}.{} is at {} ({others} unrelated frames)",
        spa[0],
        spa[1],
        spa[2],
        spa[3],
        MacFmt(sha)
    );
    ensure!(
        spa == GATEWAY_IP,
        "reply names {spa:?}, expected {GATEWAY_IP:?}"
    );
    ensure!(
        sha == GATEWAY_MAC,
        "gateway MAC {} should be {} (QEMU user-net)",
        MacFmt(sha),
        MacFmt(GATEWAY_MAC)
    );

    // Statistics registers, cleared at reset: at least our one frame each way.
    let gptc = regs_read(&ctrl, e1000e::regs::stats::GPTC);
    let gprc = regs_read(&ctrl, e1000e::regs::stats::GPRC);
    println!("  stats: GPTC {gptc} GPRC {gprc}");
    ensure!(gptc >= 1, "GPTC should count the ARP request");
    ensure!(gprc >= 1, "GPRC should count the ARP reply");

    // Quiesce the way e1000e_down does, so a re-run finds a quiet device.
    block_on(ctrl.down(&ctx.hal), || {});
    tx.reset();
    rx.reset();
    println!("  port down: state {:?}", ctrl.state());
    Ok(())
}

/// Poll `probe` every `POLL` until it yields, for at most `limit`.
fn poll_for<T>(hal: &QemuHal, limit: Duration, mut probe: impl FnMut() -> Option<T>) -> Option<T> {
    let t0 = hal.now();
    loop {
        if let Some(v) = probe() {
            return Some(v);
        }
        if hal.now() - t0 > limit {
            return None;
        }
        block_on(hal.sleep(POLL), || {});
    }
}

fn regs_read(ctrl: &Controller<Mapped>, offset: usize) -> u32 {
    use halos::pure::drivers::hw::Mmio;
    ctrl.mmio().read(hw::Reg::<u32>::new(offset))
}
