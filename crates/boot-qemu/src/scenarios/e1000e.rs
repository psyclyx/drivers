//! Milestone 2: Ethernet through `pure-e1000e` against QEMU's
//! `-device e1000e` (an 82574L) on user-mode networking.
//!
//! Polled, no interrupts: reset, validate the NVM checksum, read the MAC
//! address, configure one Tx and one Rx ring, wait for the link through
//! the watchdog, ARP for the user-net gateway 10.0.2.2 and check that the
//! reply names it (52:55:0a:00:02:02), then bring the port down.

use core::fmt;
use core::time::Duration;

use hal_baremetal::CoherentDma;
use pure_e1000e::ctrl::{Config, Controller, LinkEvent, RxMode};
use pure_e1000e::irq::IntMode;
use pure_e1000e::rx::{Rx, RxQueue};
use pure_e1000e::tx::{Segment, TxFlags, TxQueue};
use pure_hw::wait::wait_for;
use pure_hw::{BusAddr, DmaBuffer, Hal, PciId, hal::block_on};

use crate::ctx::Ctx;
use crate::hal::QemuHal;
use crate::runner::{Failure, Result};
use crate::scenarios::basics::bar0;
use crate::{ensure, fail, println, skip};

const VENDOR_INTEL: u16 = 0x8086;
/// QEMU's `e1000e` is an 82574L.
const DEVICE_82574L: u16 = 0x10d3;
/// Descriptors per ring; small to keep the DMA footprint low.
const RING: u32 = 64;
/// Receive buffer size (`rx_buffer_len`).
const RX_BUF: usize = 2048;
/// Receive buffers posted.
const RX_BUFS: usize = 16;
/// QEMU user-net: guest 10.0.2.15, gateway 10.0.2.2 at 52:55:0a:00:02:02.
const OUR_IP: [u8; 4] = [10, 0, 2, 15];
const GATEWAY_IP: [u8; 4] = [10, 0, 2, 2];
const GATEWAY_MAC: [u8; 6] = [0x52, 0x55, 0x0a, 0x00, 0x02, 0x02];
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

struct MacFmt([u8; 6]);

impl fmt::Display for MacFmt {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let m = self.0;
        write!(
            f,
            "{:02x}:{:02x}:{:02x}:{:02x}:{:02x}:{:02x}",
            m[0], m[1], m[2], m[3], m[4], m[5]
        )
    }
}

/// An Ethernet ARP request for `target` from `sender`, padded to 60 bytes.
fn arp_request(sender_mac: [u8; 6], sender_ip: [u8; 4], target: [u8; 4]) -> [u8; 60] {
    let mut f = [0u8; 60];
    f[..6].copy_from_slice(&[0xff; 6]);
    f[6..12].copy_from_slice(&sender_mac);
    f[12..14].copy_from_slice(&0x0806u16.to_be_bytes());
    f[14..16].copy_from_slice(&1u16.to_be_bytes()); // Ethernet
    f[16..18].copy_from_slice(&0x0800u16.to_be_bytes()); // IPv4
    f[18] = 6;
    f[19] = 4;
    f[20..22].copy_from_slice(&1u16.to_be_bytes()); // request
    f[22..28].copy_from_slice(&sender_mac);
    f[28..32].copy_from_slice(&sender_ip);
    f[38..42].copy_from_slice(&target);
    f
}

/// Sender MAC and IP of an ARP reply to `us` for `our_ip`, if `f` is one.
fn arp_reply(f: &[u8], us: [u8; 6], our_ip: [u8; 4]) -> Option<([u8; 6], [u8; 4])> {
    if f.len() < 42 || f[12..14] != 0x0806u16.to_be_bytes() {
        return None;
    }
    if f[14..16] != 1u16.to_be_bytes()
        || f[16..18] != 0x0800u16.to_be_bytes()
        || f[18] != 6
        || f[19] != 4
    {
        return None;
    }
    if f[20..22] != 2u16.to_be_bytes() || f[32..38] != us || f[38..42] != our_ip {
        return None;
    }
    let mut sha = [0u8; 6];
    sha.copy_from_slice(&f[22..28]);
    let mut spa = [0u8; 4];
    spa.copy_from_slice(&f[28..32]);
    Some((sha, spa))
}

/// Bring the 82574L up, ARP for the gateway, check the reply.
pub fn arp_roundtrip(ctx: &mut Ctx) -> Result {
    let Some(func) = ctx.pci.find(VENDOR_INTEL, DEVICE_82574L).copied() else {
        skip!("no 82574L (QEMU e1000e) on the bus");
    };
    let regs = bar0(&func)?;
    let mut cfg = Config::for_pci(PciId::new(func.vendor, func.device)).map_err(err)?;
    // Polled: legacy interrupt mode keeps the MSI-X vector setup out of it.
    cfg.int_mode = IntMode::Legacy;
    println!(
        "  config: {:?} {:?} mtu {} rx {:?} buffers {:?} quirks {:?}",
        cfg.board.mac, cfg.pci_id, cfg.mtu, cfg.rx_format, cfg.rx_buffer_len, cfg.board.quirks
    );

    let mut ctrl = Controller::<QemuHal>::new(regs, None, cfg).map_err(err)?;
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
    rx.ring_doorbell(&ctx.hal).map_err(err)?;
    ctrl.up(&ctx.hal);
    println!(
        "  RCTL {:#010x} RFCTL {:#010x} RXDCTL {:#010x} RDLEN {} RDH {} RDT {} TCTL {:#010x} TXDCTL {:#010x} TDLEN {}",
        regs_read(&ctrl, pure_e1000e::regs::RCTL.offset),
        regs_read(&ctrl, pure_e1000e::regs::RFCTL.offset),
        regs_read(&ctrl, pure_e1000e::regs::rxdctl(0).offset),
        regs_read(&ctrl, pure_e1000e::regs::rdlen(0).offset),
        regs_read(&ctrl, pure_e1000e::regs::rdh(0).offset),
        regs_read(&ctrl, pure_e1000e::regs::rdt(0).offset),
        regs_read(&ctrl, pure_e1000e::regs::TCTL.offset),
        regs_read(&ctrl, pure_e1000e::regs::txdctl(0).offset),
        regs_read(&ctrl, pure_e1000e::regs::tdlen(0).offset),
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
    let status = block_on(
        wait_for(hal, REPLY_WAIT, POLL, || tx.reclaim(hal, &h)),
        || {},
    )
    .map_err(|t| Failure::new(false, format_args!("ARP request never completed: {t}")))?;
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
    let gptc = regs_read(&ctrl, pure_e1000e::regs::stats::GPTC);
    let gprc = regs_read(&ctrl, pure_e1000e::regs::stats::GPRC);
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

fn regs_read(ctrl: &Controller<QemuHal>, offset: usize) -> u32 {
    use pure_hw::Mmio;
    ctrl.mmio().read(pure_hw::Reg::<u32>::new(offset))
}
