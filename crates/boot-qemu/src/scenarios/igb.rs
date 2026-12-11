//! Milestone 2: Ethernet through `pure-igb` against QEMU's `-device igb`
//! (an 82576) on user-mode networking.
//!
//! Polled, no interrupts: reset (PHY identification, `igb_reset()`),
//! validate the NVM checksum, read the MAC address, configure one Tx and
//! one Rx ring of advanced descriptors, wait for the link through the
//! watchdog, ARP for the user-net gateway 10.0.2.2 and check that the
//! reply names it (52:55:0a:00:02:02), then bring the port down.

use core::fmt;
use core::time::Duration;

use hal_baremetal::CoherentDma;
use pure_hw::wait::wait_for;
use pure_hw::{BusAddr, DmaBuffer, Hal, hal::block_on};
use pure_igb::ctrl::{Config, Controller, LinkEvent, RxMode};
use pure_igb::irq::IntMode;
use pure_igb::rx::{Rx, RxQueue};
use pure_igb::tx::{Segment, TxFlags, TxQueue};

use crate::ctx::Ctx;
use crate::hal::QemuHal;
use crate::pci::FunctionConfig;
use crate::runner::{Failure, Result};
use crate::scenarios::arp::{GATEWAY_IP, GATEWAY_MAC, MacFmt, OUR_IP, arp_reply, arp_request};
use crate::scenarios::basics::bar0;
use crate::{ensure, fail, println, skip};

const VENDOR_INTEL: u16 = 0x8086;
/// QEMU's `igb` is an 82576.
const DEVICE_82576: u16 = 0x10c9;
/// Descriptors per ring (`IGB_MIN_TXD`); small to keep the DMA footprint low.
const RING: u32 = 64;
/// Receive buffer size (`IGB_RXBUFFER_2048`).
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

/// Bring the 82576 up, ARP for the gateway, check the reply.
pub fn arp_roundtrip(ctx: &mut Ctx) -> Result {
    let Some(func) = ctx.pci.find(VENDOR_INTEL, DEVICE_82576).copied() else {
        skip!("no 82576 (QEMU igb) on the bus");
    };
    let regs = bar0(&func)?;
    let pci = FunctionConfig::new(&ctx.cfg, func.bdf);
    let mut cfg = Config::for_pci_config(&pci).map_err(err)?;
    // Polled: legacy interrupt mode keeps the MSI-X vector setup out of it.
    cfg.int_mode = IntMode::Legacy;
    println!(
        "  config: {:?} {:?} mtu {} rx buffers {} quirks {:?}",
        cfg.board.mac, cfg.pci_id, cfg.mtu, cfg.rx_buffer_len, cfg.board.quirks
    );

    let mut ctrl = Controller::<QemuHal>::new(regs, cfg).map_err(err)?;
    ctrl.init_pci(&pci);
    let t0 = ctx.hal.now();
    block_on(ctrl.reset(&ctx.hal), || {}).map_err(err)?;
    println!(
        "  reset in {:?}: state {:?}, port {}, PHY {:?} id {:#010x} rev {}, NVM {:?} {} words, fc {:?}, PBA {} KiB",
        ctx.hal.now() - t0,
        ctrl.state(),
        ctrl.board().func,
        ctrl.phy().kind,
        ctrl.phy().id,
        ctrl.phy().revision,
        ctrl.nvm().kind,
        ctrl.nvm().word_size,
        ctrl.mac().fc.requested_mode,
        ctrl.pba_kb()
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
        mac != [0; 6] && mac != [0xff; 6] && mac[0] & 1 == 0,
        "MAC address is not valid"
    );

    // Rings and receive buffers.
    let ring_bytes = Controller::<QemuHal>::ring_bytes(RING);
    let tx_buf = alloc(ctx, ring_bytes)?;
    let rx_buf = alloc(ctx, ring_bytes)?;
    let pool = alloc(ctx, RX_BUFS * RX_BUF)?;
    let mut tx = TxQueue::<QemuHal>::new(tx_buf, regs, 0, RING).map_err(err)?;
    let mut rx = RxQueue::<QemuHal>::new(rx_buf, regs, 0, RING, ctrl.rx_options()).map_err(err)?;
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
    rx.ring_doorbell(&ctx.hal);
    ctrl.up(&ctx.hal);
    println!(
        "  RCTL {:#010x} SRRCTL {:#010x} RXDCTL {:#010x} RDLEN {} RDH {} RDT {} TCTL {:#010x} TXDCTL {:#010x} TDLEN {}",
        regs_read(&ctrl, pure_igb::regs::RCTL.offset),
        regs_read(&ctrl, pure_igb::regs::srrctl(0).offset),
        regs_read(&ctrl, pure_igb::regs::rxdctl(0).offset),
        regs_read(&ctrl, pure_igb::regs::rdlen(0).offset),
        regs_read(&ctrl, pure_igb::regs::rdh(0).offset),
        regs_read(&ctrl, pure_igb::regs::rdt(0).offset),
        regs_read(&ctrl, pure_igb::regs::TCTL.offset),
        regs_read(&ctrl, pure_igb::regs::txdctl(0).offset),
        regs_read(&ctrl, pure_igb::regs::tdlen(0).offset),
    );
    println!(
        "  rings: {RING} descriptors each, {} rx buffers of {RX_BUF} B posted, tx limits {:?}, state {:?}",
        rx.posted(),
        tx.limits(),
        ctrl.state()
    );

    // The link: igb_watchdog_task, polled.
    let t0 = ctx.hal.now();
    loop {
        match block_on(ctrl.watchdog(&ctx.hal), || {}).map_err(err)? {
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
    block_on(
        wait_for(hal, REPLY_WAIT, POLL, || tx.reclaim(hal, &h).then_some(())),
        || {},
    )
    .map_err(|t| Failure::new(false, format_args!("ARP request never completed: {t}")))?;
    println!(
        "  ARP request sent: {} descriptor(s), done in {:?}, {} in flight",
        h.count,
        ctx.hal.now() - t0,
        tx.in_flight()
    );

    // The reply (ignoring anything else user-net may send).
    let t0 = ctx.hal.now();
    let mut frame = [0u8; RX_BUF];
    let mut others = 0u32;
    let (sha, spa) = loop {
        let got =
            block_on(wait_for(hal, REPLY_WAIT, POLL, || rx.receive(hal)), || {}).map_err(|t| {
                Failure::new(
                    false,
                    format_args!("no ARP reply ({others} other frames): {t}"),
                )
            })?;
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
                println!("  dropped descriptor {}: {reason:?}", slot.0);
                None
            }
        };
        // Re-post the buffer whatever it held.
        posted[rx.tail().0 as usize] = addr;
        ensure!(rx.post(addr), "rx ring full on re-post");
        rx.ring_doorbell(hal);
        match found {
            Some(((sha, spa), len, f)) => {
                println!(
                    "  ARP reply after {:?}: {len} bytes in slot {}, status {:?}, checksum {:?}, rss {:?}",
                    ctx.hal.now() - t0,
                    slot.0,
                    f.status,
                    f.checksum,
                    f.rss_type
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
    let gptc = regs_read(&ctrl, pure_igb::regs::stats::GPTC);
    let gprc = regs_read(&ctrl, pure_igb::regs::stats::GPRC);
    println!("  stats: GPTC {gptc} GPRC {gprc}");
    ensure!(gptc >= 1, "GPTC should count the ARP request");
    ensure!(gprc >= 1, "GPRC should count the ARP reply");

    // Quiesce the way igb_down does, so a re-run finds a quiet device.
    block_on(ctrl.down(&ctx.hal), || {});
    tx.reset();
    rx.reset();
    println!("  port down: state {:?}", ctrl.state());
    Ok(())
}

fn regs_read(ctrl: &Controller<QemuHal>, offset: usize) -> u32 {
    use pure_hw::Mmio;
    ctrl.mmio().read(pure_hw::Reg::<u32>::new(offset))
}
