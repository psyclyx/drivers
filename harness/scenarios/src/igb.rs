//! Ethernet through `halos-igb` against QEMU's `-device igb`
//! (an 82576) on user-mode networking.
//!
//! Polled, no interrupts: reset (PHY identification, `igb_reset()`),
//! validate the NVM checksum, read the MAC address, configure one Tx and
//! one Rx ring of advanced descriptors, wait for the link through the
//! watchdog, ARP for the user-net gateway 10.0.2.2 and check that the
//! reply names it (52:55:0a:00:02:02), then bring the port down.

use core::fmt;
use core::time::Duration;
use halos::pure::drivers::{hw, igb};

use hal_baremetal::CoherentDma;
use halos::pure::drivers::hw::wait::{self, Bound};
use halos::pure::drivers::hw::{BusAddr, DmaBuffer, Label, Mmio, PciId, PciKey, hal::block_on};
use halos::pure::drivers::igb::ctrl::{Config, Controller, LinkEvent, RxMode};
use halos::pure::drivers::igb::irq::IntMode;
use halos::pure::drivers::igb::rx::{Rx, RxQueue};
use halos::pure::drivers::igb::tx::{Segment, TxFlags, TxQueue};

use crate::arp::{GATEWAY_IP, GATEWAY_MAC, MacFmt, OUR_IP, arp_reply, arp_request};
use crate::bus::FunctionConfig;
use crate::bus::bar0;
use crate::ctx::Ctx;
use crate::mmio::Mapped;
use crate::runner::{Failure, Result};
use crate::{ensure, fail, println, skip};

const VENDOR_INTEL: u16 = hw::pci::vendor::INTEL;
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
/// The ARP request to complete, then the reply to arrive.
const REPLY: Bound = Bound::new(Duration::from_secs(5), Duration::from_micros(100));

/// What this scenario waits for (the driver's own waits carry igb's labels).
#[derive(Debug, Clone, Copy)]
enum Step {
    TxDone,
    ArpReply,
}

impl Label for Step {
    const DEVICE: &'static str = igb::DEVICE;
    fn name(&self) -> &'static str {
        match self {
            Self::TxDone => "ARP request transmitted",
            Self::ArpReply => "ARP reply",
        }
    }
}

impl fmt::Display for Step {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(self.name())
    }
}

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
    let Some(func) = ctx
        .pci
        .find(PciId::new(VENDOR_INTEL, DEVICE_82576))
        .copied()
    else {
        skip!("no 82576 (QEMU igb) on the bus");
    };
    let regs = bar0(&func)?;
    let pci = FunctionConfig::new(&ctx.cfg, func.bdf);
    let Some(mut cfg) = Config::for_pci(PciKey::read_from(&pci)) else {
        fail!("82576 not in igb_pci_tbl");
    };
    // Polled: legacy interrupt mode keeps the MSI-X vector setup out of it.
    cfg.int_mode = IntMode::Legacy;
    // QEMU's 82576 (hw/net/igb_core.c) never sets EEMNGCTL.CFG_DONE, so
    // `igb_get_cfg_done_82575()`'s wait only ever times out (Linux logs
    // it and goes on, as the driver does): one look instead of 100 ms,
    // twice per run.
    cfg.timeouts.phy_cfg_done = Bound::new(Duration::ZERO, Duration::from_millis(1));
    // Nor does it set EECD.AUTO_RD after a reset (EECD reads 0x1110), so
    // `igb_get_auto_rd_done()`'s 10 ms always runs out (logged, ignored
    // by the caller as in Linux): one look here too.
    cfg.timeouts.auto_rd_done = Bound::new(Duration::ZERO, Duration::from_millis(1));
    println!(
        "  config: {:?} {:?} mtu {} rx buffers {} quirks {:?}",
        cfg.board.mac, cfg.key.id, cfg.mtu, cfg.rx_buffer_len, cfg.board.quirks
    );

    let mut ctrl = Controller::new(regs, cfg).map_err(err)?;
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
        ctrl.mac().fc.requested,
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
    rx.ring_doorbell(&ctx.hal);
    ctrl.up(&ctx.hal);
    println!(
        "  RCTL {:#010x} SRRCTL {:#010x} RXDCTL {:#010x} RDLEN {} RDH {} RDT {} TCTL {:#010x} TXDCTL {:#010x} TDLEN {}",
        regs_read(&ctrl, igb::regs::RCTL.offset),
        regs_read(&ctrl, igb::regs::srrctl(0).offset),
        regs_read(&ctrl, igb::regs::rxdctl(0).offset),
        regs_read(&ctrl, igb::regs::rdlen(0).offset),
        regs_read(&ctrl, igb::regs::rdh(0).offset),
        regs_read(&ctrl, igb::regs::rdt(0).offset),
        regs_read(&ctrl, igb::regs::TCTL.offset),
        regs_read(&ctrl, igb::regs::txdctl(0).offset),
        regs_read(&ctrl, igb::regs::tdlen(0).offset),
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
        match block_on(ctrl.watchdog(&ctx.hal), || {}).map_err(err)?.0 {
            LinkEvent::Up { speed, duplex } => {
                println!(
                    "  link up after {:?}: {} Mbps {:?} duplex, flow control {:?}",
                    ctx.hal.now() - t0,
                    speed.mbps(),
                    duplex,
                    ctrl.mac().fc.current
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
        wait::until(hal, Step::TxDone, REPLY, || {
            tx.reclaim(hal, &h).then_some(())
        }),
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
        let got = block_on(
            wait::until(hal, Step::ArpReply, REPLY, || rx.receive(hal)),
            || {},
        )
        .map_err(|t| {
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
    let gptc = regs_read(&ctrl, igb::regs::stats::GPTC);
    let gprc = regs_read(&ctrl, igb::regs::stats::GPRC);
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

fn regs_read<M: Mmio>(ctrl: &Controller<M>, offset: usize) -> u32 {
    ctrl.mmio().read(hw::Reg::<u32>::new(offset))
}
