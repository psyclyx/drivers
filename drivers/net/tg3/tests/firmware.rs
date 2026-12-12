//! The firmware the driver loads into the chip's CPUs from the caller's
//! bytes: the 5701 A0 fix (both CPUs, the RX CPU started) and firmware
//! TSO (the TX CPU of a 5703/5704, the 5705's RX CPU from the MBUF pool),
//! checked by the model against a synthetic image at every reset.

#![allow(clippy::many_single_char_names)]

mod common;

use common::*;
use hw::DmaBuffer;
use sim::{DMA_BASE, Sim};
use tg3::chip::Tso;
use tg3::regs::{self, cpu, rdmac, sram};
use tg3::tx::Segment;
use tg3::wire::fw::{FwError, Header, Image, Need, mbuf_pool_5705};
use tg3::wire::tx::flag;
use tg3::{Error, Invalid, TxOffload};
use tg3_model::{Chip, ConfigSpace, ModelConfig, Tg3Model};

const WORDS: u32 = 96;

fn with_fw(chip: Chip, need: Need) -> (ModelConfig, &'static [u8]) {
    let fw = firmware(need, WORDS);
    (
        ModelConfig {
            firmware: Some(fw.to_vec()),
            pcix_mode: false,
            ..model(chip)
        },
        fw,
    )
}

/// One TSO frame of `len` bytes, its options from the controller.
fn send_tso(l: &mut Live, len: usize, tcp_opt_len: u32) -> tg3::TxOpts {
    let f = test_frame(len);
    let mut b = l.sim.alloc(f.len(), 64);
    b.write_bytes(0, &f);
    b.sync_for_device(0, f.len());
    let opts = l
        .ctrl
        .tx_opts(
            TxOffload::Tso {
                mss: 1448,
                hdr_len: 40 + tcp_opt_len,
                ihl: 5,
                tcp_opt_len,
                ipv6: false,
            },
            None,
            len as u32,
        )
        .expect("TSO available");
    l.tx.transmit(
        &l.sim,
        core::iter::once(Segment::new(b.bus_addr(), f.len() as u32)),
        opts,
    )
    .expect("transmit");
    opts
}

#[test]
fn the_5701_a0_is_not_opened_without_its_fix() {
    let sim = Sim::new(
        Tg3Model::new(ModelConfig {
            pcix_mode: false,
            ..model(Chip::Bcm5701A0)
        }),
        DMA_BASE,
    );
    let mut ctrl = world_with(&sim, config_for(&sim));
    assert_eq!(ctrl.firmware_needed(), Some(Need::Fix5701A0));
    bring_up(&sim, &mut ctrl);
    let (mut sb, mut tx, mut rx) = rings(&sim, &ctrl);
    let pci = ConfigSpace(&sim);
    let before = sim.records().len();
    assert_eq!(
        sim.run(ctrl.up(&sim, &pci, &mut sb, &mut tx, &mut rx)),
        Err(Error::Invalid(Invalid::NoFirmware(Need::Fix5701A0)))
    );
    assert_eq!(sim.records().len(), before, "refused before any access");
    // An image whose length does not cover its payload: "bogus length".
    let mut bad = tg3_model::synthetic_firmware(Need::Fix5701A0, 8);
    bad[8..12].copy_from_slice(&4u32.to_be_bytes());
    let bad: &'static [u8] = Box::leak(bad.into_boxed_slice());
    let mut ctrl = ctrl.with_firmware(bad);
    assert_eq!(
        ctrl.fw_error(),
        Some(FwError::BogusLength { len: 4, data: 32 })
    );
    assert_eq!(
        sim.run(ctrl.up(&sim, &pci, &mut sb, &mut tx, &mut rx)),
        Err(Error::Invalid(Invalid::Firmware(FwError::BogusLength {
            len: 4,
            data: 32
        })))
    );
}

#[test]
fn the_5701_a0_runs_with_its_fix_loaded_into_both_cpus() {
    let (cfg, fw) = with_fw(Chip::Bcm5701A0, Need::Fix5701A0);
    let mut l = live_with(cfg, |_| {}, Some(fw));
    let img = Image::parse(fw, Need::Fix5701A0).unwrap();
    l.sim.with_device(|m, _| {
        assert!(m.fix_running());
        for i in 0..img.words() {
            assert_eq!(
                m.scratch(cpu::RX_SCRATCH_BASE + img.word_offset(i)),
                img.word(i)
            );
            assert_eq!(
                m.scratch(cpu::TX_SCRATCH_BASE + img.word_offset(i)),
                img.word(i)
            );
        }
        // The rest of the scratch was cleared; the TX CPU stays halted.
        assert_eq!(m.scratch(cpu::RX_SCRATCH_BASE + 0x3ffc), 0);
        assert_ne!(m.reg(regs::TX_CPU_MODE.offset) & cpu::MODE_HALT, 0);
        assert_eq!(m.reg(regs::RX_CPU_MODE.offset) & cpu::MODE_HALT, 0);
        assert_eq!(m.reg(regs::RX_CPU_PC.offset), 0x0800_0000);
    });
    let g = udp_frame(64);
    let r = l.inject(&g).expect("received");
    assert_eq!(l.rx_bytes(&r), g);
    l.repost(&r);
    // tg3_reset_task(): the chip reset loses the fix; it is loaded again.
    l.rx.reset();
    l.rx.fill(l.bufs.iter().map(DmaBuffer::bus_addr));
    let pci = ConfigSpace(&l.sim);
    l.sim
        .run(
            l.ctrl
                .recover(&l.sim, &pci, &mut l.sb, &mut l.tx, &mut l.rx),
        )
        .expect("recover");
    assert!(l.sim.with_device(|m, _| m.fix_running()));
    assert_eq!(l.wait_link(), Ok(true));
    let r = l.inject(&g).expect("received after recovery");
    assert_eq!(l.rx_bytes(&r), g);
}

#[test]
fn the_5704_runs_tso_firmware_on_its_tx_cpu() {
    let (cfg, fw) = with_fw(Chip::Bcm5704, Need::Tso);
    let mut l = live_with(cfg, |_| {}, Some(fw));
    assert_eq!(l.ctrl.tso(), Tso::Firmware { a5705: false });
    assert!(l.sim.with_device(|m, _| m.tso_running()));
    let img = Image::parse(fw, Need::Tso).unwrap();
    assert_eq!(
        l.sim
            .with_device(|m, _| m.scratch(cpu::TX_SCRATCH_BASE + img.word_offset(5))),
        img.word(5)
    );
    // 12 option bytes: tsflags 3 in base_flags bits 15:12, no HW_TSO bits.
    send_tso(&mut l, 4000, 12);
    let sent = l.sim.with_device(|m, _| m.take_transmitted());
    assert_eq!(sent.len(), 1);
    let f = u32::from(sent[0].flags);
    assert_eq!(
        f & (flag::CPU_PRE_DMA | flag::CPU_POST_DMA),
        flag::CPU_PRE_DMA | flag::CPU_POST_DMA
    );
    assert_eq!(f >> 12, 3);
    assert_eq!(sent[0].mss, 1448);
    assert_eq!(l.sim.with_device(|m, _| m.tso_dropped()), 0);
}

#[test]
fn without_its_image_a_5704_has_no_tso() {
    let l = live(ModelConfig {
        pcix_mode: false,
        ..model(Chip::Bcm5704)
    });
    assert_eq!(l.ctrl.firmware_needed(), Some(Need::Tso));
    assert_eq!(l.ctrl.tso(), Tso::None);
    assert_eq!(
        l.ctrl.tx_opts(
            TxOffload::Tso {
                mss: 1448,
                hdr_len: 40,
                ihl: 5,
                tcp_opt_len: 0,
                ipv6: false
            },
            None,
            4000
        ),
        Err(Invalid::NoTso)
    );
    assert!(!l.sim.with_device(|m, _| m.tso_running()));
    // An image too large for the 16 KiB scratch is refused the same way.
    let big = Header {
        version: 0,
        base_addr: 0x0800_3f00,
        len: 0x400,
    }
    .encode()
    .iter()
    .copied()
    .chain(core::iter::repeat_n(0u8, 0x200))
    .collect::<Vec<u8>>();
    let big: &'static [u8] = Box::leak(big.into_boxed_slice());
    let l2 = live_with(
        ModelConfig {
            pcix_mode: false,
            ..model(Chip::Bcm5704)
        },
        |_| {},
        Some(big),
    );
    assert!(matches!(l2.ctrl.fw_error(), Some(FwError::TooBig { .. })));
    assert_eq!(l2.ctrl.tso(), Tso::None);
}

#[test]
fn with_asf_the_tso_firmware_is_not_loaded() {
    let (cfg, fw) = with_fw(Chip::Bcm5704, Need::Tso);
    let l = live_with(ModelConfig { asf: true, ..cfg }, |_| {}, Some(fw));
    assert!(l.ctrl.detected().fw_tso_off);
    assert_eq!(l.ctrl.tso(), Tso::None);
    assert!(!l.sim.with_device(|m, _| m.tso_running()));
}

#[test]
fn the_5705_runs_tso_firmware_from_the_mbuf_pool() {
    let (cfg, fw) = with_fw(Chip::Bcm5705, Need::Tso5705);
    assert_eq!(cfg.chip, Chip::Bcm5705);
    let mut l = live_with(cfg, |_| {}, Some(fw));
    assert_eq!(l.ctrl.tso(), Tso::Firmware { a5705: true });
    let img = Image::parse(fw, Need::Tso5705).unwrap();
    let (addr, size) = mbuf_pool_5705(img.hdr.len);
    l.sim.with_device(|m, _| {
        assert!(m.tso_running());
        assert_eq!(m.reg(regs::BUFMGR_MB_POOL_ADDR.offset), addr);
        assert_eq!(m.reg(regs::BUFMGR_MB_POOL_SIZE.offset), size);
        assert_eq!(
            m.sram(sram::MBUF_POOL_BASE5705 + img.word_offset(7)),
            img.word(7)
        );
        // TSO_CAPABLE: the 128-entry read FIFO.
        assert_ne!(m.reg(regs::RDMAC_MODE.offset) & rdmac::FIFO_SIZE_128, 0);
        assert_eq!(m.reg(regs::RX_CPU_PC.offset), 0x0801_0000);
    });
    // The 5705 puts the option dwords in MSS bits 15:11.
    send_tso(&mut l, 3000, 8);
    let sent = l.sim.with_device(|m, _| m.take_transmitted());
    assert_eq!(sent.len(), 1);
    assert_eq!(sent[0].mss, 0x5a8 | (2 << 11));
    assert_eq!(u32::from(sent[0].flags) >> 12, 0);
}

#[test]
fn a_tso_frame_without_firmware_running_is_dropped_by_the_model() {
    // The model's check: a 5704 told about firmware it never got.
    let (cfg, _) = with_fw(Chip::Bcm5704, Need::Tso);
    let mut other = tg3_model::synthetic_firmware(Need::Tso, WORDS);
    other[12 + 4 * 10] ^= 0x80;
    let other: &'static [u8] = Box::leak(other.into_boxed_slice());
    let mut l = live_with(cfg, |_| {}, Some(other));
    // The image differs from what the chip expects: it does not run, and
    // the TSO frame goes nowhere.
    assert_eq!(l.ctrl.tso(), Tso::Firmware { a5705: false });
    assert!(!l.sim.with_device(|m, _| m.tso_running()));
    send_tso(&mut l, 4000, 0);
    assert_eq!(l.sim.with_device(|m, _| m.take_transmitted()), []);
    assert_eq!(l.sim.with_device(|m, _| m.tso_dropped()), 1);
}
