//! The data path over the two newer register sets, without bring-up:
//! RTL8852C's HAXI layout (v1 address info) and RTL8922A's BE layout
//! (`rx_ring_eq_is_full`, RX tags, no `FS` bit, BE RX descriptors). The
//! rings are programmed with `Controller::program_rings` and DMA enabled
//! by hand, as the chips' pre-init would.

mod common;

use common::*;
use hw::{DmaBuffer, Mmio, Segment};
use rtw89::RxNext;
use rtw89::error::{Error, Fault};
use rtw89::wire::bd::TxStatus;
use rtw89::wire::rxdesc::RxType;
use rtw89_model::ModelConfig;

fn rtl8852c() -> ModelConfig {
    ModelConfig {
        chip: &rtw89::chip::RTL8852C,
        device_id: 0xc852,
        ..ModelConfig::rtl8852b()
    }
}

/// Program the rings and open DMA the way the chip's pre/post-init leave it.
fn open(sim: &S, ctrl: &mut Ctrl, rings: &Rings) {
    ctrl.program_rings(sim, &rings.plans());
    let p = ctrl.chip().pci;
    let regs = sim.mmio();
    let init = p.init_cfg_reg as usize;
    regs.write32(init, regs.read32(init) | p.txhci_en_bit | p.rxhci_en_bit);
}

fn round_trip(cfg: ModelConfig, frames: usize) {
    let (sim, mut ctrl, _pci, mut rings) = world(cfg);
    open(&sim, &mut ctrl, &rings);
    let mut buf = sim.alloc(3000, 8);
    let body = [0u8; 32];
    let mut sent = 0usize;
    let mut got = 0usize;
    let mut released = 0usize;
    for i in 0..frames {
        let len = 60 + (i * 97) % 2900;
        let bytes: Vec<u8> = (0..len).map(|b| (b + i) as u8).collect();
        buf.write_bytes(0, &bytes);
        buf.sync_for_device(0, len);
        let body_len = ctrl.chip().txwd.body_size();
        rings
            .ach0
            .transmit(&body[..body_len], Segment::new(buf.bus_addr(), len as u32))
            .unwrap();
        rings.ach0.kick(&sim);
        sent += 1;
        // Frames come back on RXQ, possibly over two 2 KiB buffers.
        rings.rxq.poll(&sim).unwrap();
        let mut frame = Vec::new();
        loop {
            match rings.rxq.next_buf().unwrap() {
                RxNext::Buf(b) => {
                    if b.fs {
                        assert_eq!(b.desc.unwrap().kind(), RxType::Wifi);
                        frame.clear();
                    }
                    let mut v = vec![0u8; usize::from(b.len)];
                    rings.rxq.read(&b, 0, &mut v);
                    frame.extend_from_slice(&v);
                    rings.rxq.release(&b);
                    if b.info.ls {
                        let want = &bytes[..];
                        // A two-buffer packet's last buffer may carry padding the
                        // descriptor's length excludes.
                        assert_eq!(&frame[..want.len()], want, "frame {i}");
                        got += 1;
                    }
                }
                RxNext::Empty => break,
                RxNext::NotYet => panic!("tags are written in order"),
            }
        }
        rings.rxq.publish(&sim);
        let rings = &mut rings;
        let (rpq, ach0) = (&mut rings.rpq, &mut rings.ach0);
        rpq.release_reports(&sim, |r| {
            let d = ach0.on_release(&r).unwrap();
            assert_eq!(d.status, TxStatus::Done);
            released += 1;
        })
        .unwrap();
    }
    assert_eq!((sent, got, released), (frames, frames, frames));
}

#[test]
fn rtl8852c_rings_round_trip_over_the_haxi_layout() {
    round_trip(rtl8852c(), 150);
}

#[test]
fn rtl8922a_rings_round_trip_with_eq_is_full_and_tags() {
    round_trip(ModelConfig::rtl8922a(), 150);
}

#[test]
fn rtl8922a_rx_starts_one_short_of_full() {
    let (sim, mut ctrl, _pci, rings) = world(ModelConfig::rtl8922a());
    assert_eq!(
        rings.rxq.index().wp(),
        31,
        "rx_ring_eq_is_full: wp = len - 1"
    );
    open(&sim, &mut ctrl, &rings);
    let idx = ctrl.chip().pci.dma.rx[0].idx as usize;
    assert_eq!(
        sim.mmio().read32(idx) & 0xfff,
        31,
        "the host index is published at programming"
    );
}

#[test]
fn a_tag_that_does_not_match_is_not_yet_then_a_fault() {
    let (sim, mut ctrl, _pci, mut rings) = world(ModelConfig::rtl8922a());
    open(&sim, &mut ctrl, &rings);
    sim.with_device(|m, cx| m.send_c2h(cx, 1, 5, 2, b"tagged"));
    // Corrupt the tag of the buffer the device just filled.
    let slot = rings.rxq.index().rx_next(true);
    rings.rxq.poll(&sim).unwrap();
    let plan = rings.rxq.plan();
    let bd_addr = hw::BusAddr(plan.addr.0 + u64::from(slot) * 8);
    let bufaddr = sim.with_bus(|b| {
        rtw89::wire::bd::RxBd::decode(&{
            let mut x = [0u8; 8];
            b.read(bd_addr, &mut x);
            x
        })
    });
    sim.with_bus(|b| {
        let w = b.read_u32_le(hw::BusAddr(bufaddr.addr));
        b.write_u32_le(hw::BusAddr(bufaddr.addr), w ^ (0x5 << 16));
    });
    let retries = ctrl.config().retries.rx_tag;
    for _ in 0..retries {
        assert_eq!(rings.rxq.next_buf(), Ok(RxNext::NotYet));
    }
    assert!(matches!(
        rings.rxq.next_buf(),
        Err(Error::Device(Fault::RxTag { want: 1, .. }))
    ));
}
