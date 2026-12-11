//! Data-path scenarios: DMA and PIO round trips, NCQ with every tag in
//! flight and out-of-order completion, FLUSH, TRIM, FUA, PRDT shapes,
//! protocol exclusivity, interrupt plumbing, 4 KiB sectors.

mod common;

use ahci::error::IssueError;
use ahci::port::{Segment, Slot};
use ahci::regs::{PortIrq, port_base};
use ahci::wire::ata::{self, opcode};
use ahci::wire::identify::Identify;
use ahci::wire::{Status, Taskfile};
use ahci_model::{DiskConfig, ModelConfig};
use common::*;
use hw::ByteSource;
use sim::DmaBuffer;

#[test]
fn dma_write_read_roundtrip_lba28_and_lba48() {
    let (sim, _ctrl, mut port, _id, dev) = ready(ModelConfig::default());
    let mut wbuf = alloc(&sim, 4096);
    let rbuf = alloc(&sim, 4096);
    fill(&mut wbuf, 1);
    let seg_w = [Segment::new(wbuf.bus_addr(), 4096)];
    let seg_r = [Segment::new(rbuf.bus_addr(), 4096)];
    // LBA28 opcode for a small address
    let w = ata::write_dma(100, 8, dev.lba48).unwrap();
    assert_eq!(w.opcode(), opcode::WRITE);
    assert_ok(run_cmd(&sim, &mut port, &w, &seg_w));
    let r = ata::read_dma(100, 8, dev.lba48).unwrap();
    assert_ok(run_cmd(&sim, &mut port, &r, &seg_r));
    assert_eq!(read_all(&rbuf), read_all(&wbuf));
    assert_eq!(port.bytes_transferred(Slot(0)), 4096);
    // LBA48 opcode when forced by count > 256 is out of range for this
    // disk; use FUA to force the EXT form instead.
    fill(&mut wbuf, 2);
    let w = ata::read_write_dma(200, 8, true, true, true).unwrap();
    assert_eq!(w.opcode(), opcode::WRITE_FUA_EXT);
    assert_ok(run_cmd(&sim, &mut port, &w, &seg_w));
    let r = ata::read_dma(200, 8, true).unwrap();
    assert_ok(run_cmd(&sim, &mut port, &r, &seg_r));
    assert_eq!(read_all(&rbuf), read_all(&wbuf));
    let written = read_all(&wbuf);
    sim.with_device(|m, _| {
        let data = m.disk(0).unwrap().data();
        assert_eq!(&data[200 * 512..208 * 512], &written[..]);
    });
    // Out of range: IDNF. A non-NCQ task file error halts the engine with
    // PxCI still set (AHCI §5.3.12 ERR:FatalTaskfile), so there is no
    // completion to scan; the error shows in PxIS/PxTFD.
    let bad = ata::read_dma(16380, 8, true).unwrap();
    let s = issue(&sim, &mut port, &bad, &seg_r);
    assert_eq!(wait_completions(&sim, &mut port, 1, ms(5)), Vec::new());
    assert!(port.irq_status().is_set(PortIrq::TFES));
    let snap = port.error_snapshot();
    assert_eq!(snap.ci, s.bit());
    match ahci::ctrl::Recovery::analyze(&snap, port.config().quirks) {
        ahci::ctrl::Recovery::DeviceError { slot, error, .. } => {
            assert_eq!(slot, s);
            assert!(error.is_invalid_address());
        }
        other => panic!("unexpected recovery {other:?}"),
    }
    // Recover: kick the engine (drops the failed command), clear the bits.
    assert_eq!(sim.run(port.stop_engine(&sim)).unwrap(), s.bit());
    port.start_engine();
    port.ack_irq(port.irq_status());
    port.clear_serror(port.serror());
    let r = ata::read_dma(100, 8, true).unwrap();
    assert_ok(run_cmd(&sim, &mut port, &r, &seg_r));
}

#[test]
fn identify_through_the_data_path_uses_pio_setup_status() {
    let (sim, _ctrl, mut port, _id, _dev) = ready(ModelConfig::default());
    let buf = alloc(&sim, 512);
    let c = run_cmd(
        &sim,
        &mut port,
        &ata::identify_device(),
        &[Segment::new(buf.bus_addr(), 512)],
    );
    assert_ok(c);
    assert_eq!(c.status, Status(0x50));
    let id = Identify(hw::DmaBytes(&buf));
    assert_eq!(id.sectors(), 16384);
    assert!(port.irq_status().is_set(PortIrq::PSS));
    assert!(!port.irq_status().is_set(PortIrq::DHRS));
}

#[test]
fn ncq_all_32_tags_out_of_order() {
    let (sim, _ctrl, mut port, _id, dev) = ready(ModelConfig {
        ncq_reverse: true,
        ..ModelConfig::default()
    });
    assert!(dev.ncq);
    // 32 writes of one sector each with distinct patterns.
    let mut bufs = Vec::new();
    for i in 0..32u64 {
        let mut b = alloc(&sim, 512);
        fill(&mut b, 100 + i as u32);
        bufs.push(b);
    }
    let mut slots = Vec::new();
    for (i, b) in bufs.iter().enumerate() {
        let cmd = ata::write_fpdma(1000 + i as u64, 1, false).unwrap();
        slots.push(issue(
            &sim,
            &mut port,
            &cmd,
            &[Segment::new(b.bus_addr(), 512)],
        ));
    }
    assert_eq!(port.in_flight(), u32::MAX);
    assert_eq!(port.ncq_in_flight(), u32::MAX);
    assert_eq!(port.reserve(), None);
    // The model got all of them (CI cleared on acceptance, SACT held).
    sim.tick();
    assert_eq!(
        sim.mmio_read(port_base(0) + 0x38),
        0,
        "PxCI cleared for accepted NCQ commands"
    );
    assert_eq!(sim.mmio_read(port_base(0) + 0x34), u32::MAX);
    let done = wait_completions(&sim, &mut port, 32, ms(50));
    assert_eq!(done.len(), 32);
    assert!(done.iter().all(ahci::Completion::is_ok));
    // Completed in reverse order, all in one SDB FIS batch.
    let order: Vec<u8> = done.iter().map(|c| c.slot.0).collect();
    assert_eq!(
        order,
        (0..32u8).collect::<Vec<_>>(),
        "iterator yields ascending within a batch"
    );
    let written: Vec<Vec<u8>> = bufs.iter().map(read_all).collect();
    sim.with_device(|m, _| {
        assert_eq!(m.stats.sdb_fises, 1);
        assert_eq!(m.stats.ncq, 32);
        assert_eq!(m.stats.ncq_without_sact, 0);
        let data = m.disk(0).unwrap().data();
        for (i, w) in written.iter().enumerate() {
            let lba = 1000 + i;
            assert_eq!(&data[lba * 512..(lba + 1) * 512], &w[..], "lba {lba}");
        }
    });
    assert!(port.is_idle());
    assert!(port.irq_status().is_set(PortIrq::SDBS));

    // Read them back, two batches of 16 so the second SDB completes in
    // between: completions interleave with issues.
    let mut rbufs = Vec::new();
    for _ in 0..32 {
        rbufs.push(alloc(&sim, 512));
    }
    let mut got = Vec::new();
    for (i, b) in rbufs.iter().enumerate().take(16) {
        issue(
            &sim,
            &mut port,
            &ata::read_fpdma(1000 + i as u64, 1).unwrap(),
            &[Segment::new(b.bus_addr(), 512)],
        );
    }
    got.extend(wait_completions(&sim, &mut port, 16, ms(50)));
    for (i, b) in rbufs.iter().enumerate().skip(16) {
        issue(
            &sim,
            &mut port,
            &ata::read_fpdma(1000 + i as u64, 1).unwrap(),
            &[Segment::new(b.bus_addr(), 512)],
        );
    }
    got.extend(wait_completions(&sim, &mut port, 16, ms(50)));
    assert_eq!(got.len(), 32);
    for (w, r) in bufs.iter().zip(rbufs.iter()) {
        assert_eq!(read_all(w), read_all(r));
    }
}

#[test]
fn ncq_tags_are_slots_and_sact_before_ci() {
    let (sim, _ctrl, mut port, _id, _dev) = ready(ModelConfig::default());
    let buf = alloc(&sim, 512);
    sim.clear_trace();
    let s = issue(
        &sim,
        &mut port,
        &ata::read_fpdma(0, 1).unwrap(),
        &[Segment::new(buf.bus_addr(), 512)],
    );
    let t = sim.trace();
    let sact = find_write(&t, port_base(0) + 0x34, |v| v == s.bit() as u64).expect("SACT");
    let ci = find_write(&t, port_base(0) + 0x38, |v| v == s.bit() as u64).expect("CI");
    assert!(sact < ci);
    // The FIS in the command table carries the tag.
    sim.with_device(|_, bus| {
        let mut fis = [0u8; 20];
        bus.read(port.table_addr(s), &mut fis);
        assert_eq!(ahci::wire::H2dFis(fis).decode().ncq_tag(), s.0);
    });
    assert_eq!(first_fence(&t), Some(hw::Fence::DmaWrite));
    wait_completions(&sim, &mut port, 1, ms(50));
}

#[test]
fn protocol_mix_is_refused() {
    let (sim, _ctrl, mut port, _id, _dev) = ready(ModelConfig::default());
    let buf = alloc(&sim, 512);
    let seg = [Segment::new(buf.bus_addr(), 512)];
    issue(&sim, &mut port, &ata::read_fpdma(0, 1).unwrap(), &seg);
    let s = port.reserve().unwrap();
    assert_eq!(
        port.issue(&sim, s, &ata::flush_cache(true), &[]),
        Err(IssueError::ProtocolMix)
    );
    port.release(s);
    wait_completions(&sim, &mut port, 1, ms(50));
    // The other way round.
    issue(&sim, &mut port, &ata::read_dma(0, 1, true).unwrap(), &seg);
    let s = port.reserve().unwrap();
    assert_eq!(
        port.issue(&sim, s, &ata::read_fpdma(0, 1).unwrap(), &seg),
        Err(IssueError::ProtocolMix)
    );
    port.release(s);
    wait_completions(&sim, &mut port, 1, ms(50));
    assert!(port.is_idle());
}

#[test]
fn flush_and_fua() {
    let (sim, _ctrl, mut port, _id, dev) = ready(ModelConfig::default());
    assert!(dev.fua);
    let c = run_cmd(&sim, &mut port, &ata::flush_cache(dev.flush_ext), &[]);
    assert_ok(c);
    let mut buf = alloc(&sim, 512);
    fill(&mut buf, 9);
    let c = run_cmd(
        &sim,
        &mut port,
        &ata::write_fpdma(5, 1, true).unwrap(),
        &[Segment::new(buf.bus_addr(), 512)],
    );
    assert_ok(c);
    sim.with_device(|m, _| {
        let d = m.disk(0).unwrap();
        assert_eq!(d.flushes, 1);
        let last = d.executed.last().unwrap();
        assert_eq!(last.command, opcode::FPDMA_WRITE);
        assert!(last.device & 0x80 != 0, "FUA bit in the device register");
    });
    // Control-path flush with the flush timeouts.
    sim.run(port.flush(&sim, true)).unwrap();
    sim.with_device(|m, _| assert_eq!(m.disk(0).unwrap().flushes, 2));
}

#[test]
fn trim_zeroes_ranges() {
    let (sim, _ctrl, mut port, id, dev) = ready(ModelConfig::default());
    assert!(dev.trim && dev.zero_after_trim);
    let mut data = alloc(&sim, 4096);
    fill(&mut data, 3);
    assert_ok(run_cmd(
        &sim,
        &mut port,
        &ata::write_dma(300, 8, true).unwrap(),
        &[Segment::new(data.bus_addr(), 4096)],
    ));
    // Trim sectors 302..306 with one range entry.
    let mut page = alloc(&sim, 512);
    let mut bytes = [0u8; 512];
    let used = ata::encode_trim_ranges(&mut bytes, 302, 4).unwrap();
    assert_eq!(used, 1);
    page.write_bytes(0, &bytes);
    let pages = ata::trim_pages_for(4);
    assert!(id.dsm_max_pages == 0 || pages <= u64::from(id.dsm_max_pages));
    let c = run_cmd(
        &sim,
        &mut port,
        &ata::dsm_trim(pages as u16).unwrap(),
        &[Segment::new(page.bus_addr(), 512)],
    );
    assert_ok(c);
    let rbuf = alloc(&sim, 4096);
    assert_ok(run_cmd(
        &sim,
        &mut port,
        &ata::read_dma(300, 8, true).unwrap(),
        &[Segment::new(rbuf.bus_addr(), 4096)],
    ));
    let got = read_all(&rbuf);
    let want = read_all(&data);
    assert_eq!(&got[..2 * 512], &want[..2 * 512]);
    assert!(got[2 * 512..6 * 512].iter().all(|b| *b == 0));
    assert_eq!(&got[6 * 512..], &want[6 * 512..]);
}

#[test]
fn multi_segment_prdt_and_prdbc() {
    let (sim, _ctrl, mut port, _id, _dev) = ready(ModelConfig::default());
    let mut first = alloc(&sim, 1024);
    let mut second = alloc(&sim, 1024);
    fill(&mut first, 4);
    fill(&mut second, 5);
    // Write 4 sectors from two 1 KiB segments.
    let c = run_cmd(
        &sim,
        &mut port,
        &ata::write_dma(0, 4, true).unwrap(),
        &[
            Segment::new(first.bus_addr(), 1024),
            Segment::new(second.bus_addr(), 1024),
        ],
    );
    assert_ok(c);
    assert_eq!(port.bytes_transferred(c.slot), 2048);
    // Read back into three odd-sized segments (even lengths).
    let head = alloc(&sim, 512);
    let mid = alloc(&sim, 1024);
    let tail = alloc(&sim, 512);
    let c = run_cmd(
        &sim,
        &mut port,
        &ata::read_dma(0, 4, true).unwrap(),
        &[
            Segment::new(head.bus_addr(), 512),
            Segment::new(mid.bus_addr(), 1024),
            Segment::new(tail.bus_addr(), 512),
        ],
    );
    assert_ok(c);
    let mut got = read_all(&head);
    got.extend(read_all(&mid));
    got.extend(read_all(&tail));
    let mut want = read_all(&first);
    want.extend(read_all(&second));
    assert_eq!(got, want);
    // Too many segments for the 16-entry tables made by the harness.
    let segs: Vec<Segment> = (0..17)
        .map(|i| Segment::new(head.bus_addr().offset(i * 2), 2))
        .collect();
    let s = port.reserve().unwrap();
    assert_eq!(
        port.issue(&sim, s, &ata::read_dma(0, 1, true).unwrap(), &segs),
        Err(IssueError::TooManySegments)
    );
    port.release(s);
}

#[test]
fn interrupts_latch_and_clear() {
    let (sim, ctrl, mut port, _id, _dev) = ready(ModelConfig::default());
    ctrl.enable_interrupts();
    assert!(!sim.irq_asserted());
    let buf = alloc(&sim, 512);
    let s = issue(
        &sim,
        &mut port,
        &ata::read_dma(0, 1, true).unwrap(),
        &[Segment::new(buf.bus_addr(), 512)],
    );
    sim.advance(ms(1));
    assert!(sim.irq_asserted(), "D2H FIS raises PxIS.DHRS, IS bit 0");
    assert_eq!(ctrl.irq_status() & ctrl.port_map(), 1);
    // The interrupt context: read and acknowledge PxIS, then IS.
    let handle = ctrl.irq_handle();
    let irq = handle.take_irq();
    assert_eq!(irq.ports, 1);
    assert!(!sim.irq_asserted(), "take_irq acknowledged PxIS and IS");
    assert!(irq.port(0).is_set(PortIrq::DHRS) && !irq.port(0).has_error());
    assert_eq!(port.irq_status().raw(), 0);
    // The port's owner applies it: no error, so drain completions.
    assert_eq!(port.on_irq(irq.port(0)), None);
    let done: Vec<_> = port.completions(&sim).collect();
    assert_eq!(done.len(), 1);
    assert_eq!(done[0].slot, s);
    assert!(handle.take_irq().is_empty());
    // Frozen: PxIE = 0, so no IS bit.
    port.freeze();
    issue(
        &sim,
        &mut port,
        &ata::read_dma(0, 1, true).unwrap(),
        &[Segment::new(buf.bus_addr(), 512)],
    );
    sim.advance(ms(1));
    assert!(!sim.irq_asserted());
    assert_eq!(port.completions(&sim).count(), 1);
    port.thaw();
    assert!(!sim.irq_asserted(), "thaw acknowledged the pending bits");
    ctrl.disable_interrupts();
}

#[test]
fn four_kib_sectors_and_lba28_only_disk() {
    let (sim, _ctrl, mut port, id, dev) = ready(one_disk(DiskConfig {
        sector_size: 4096,
        sectors: 2048,
        lba48: false,
        ncq_depth: 0,
        ..DiskConfig::default()
    }));
    assert_eq!(id.logical_sector_size, 4096);
    assert!(!id.lba48 && !id.ncq);
    assert!(!dev.ncq && !dev.lba48 && !dev.fua);
    assert_eq!(dev.max_sectors, 256);
    assert_eq!(dev.queue_depth, 1);
    let mut w = alloc(&sim, 8192);
    fill(&mut w, 7);
    assert_ok(run_cmd(
        &sim,
        &mut port,
        &ata::write_dma(10, 2, dev.lba48).unwrap(),
        &[Segment::new(w.bus_addr(), 8192)],
    ));
    let r = alloc(&sim, 8192);
    assert_ok(run_cmd(
        &sim,
        &mut port,
        &ata::read_dma(10, 2, dev.lba48).unwrap(),
        &[Segment::new(r.bus_addr(), 8192)],
    ));
    assert_eq!(read_all(&r), read_all(&w));
    assert!(ata::write_dma(1 << 28, 1, dev.lba48).is_err());
}

#[test]
fn smart_and_power_commands() {
    let (sim, _ctrl, mut port, _id, _dev) = ready(ModelConfig::default());
    let buf = alloc(&sim, 512);
    assert_ok(run_cmd(
        &sim,
        &mut port,
        &ata::smart_read_data(),
        &[Segment::new(buf.bus_addr(), 512)],
    ));
    assert_eq!(hw::DmaBytes(&buf).u8_at(0), 0x10);
    assert_ok(run_cmd(&sim, &mut port, &ata::smart_return_status(), &[]));
    assert_ok(run_cmd(&sim, &mut port, &ata::check_power_mode(), &[]));
    assert_ok(run_cmd(&sim, &mut port, &ata::standby_immediate(), &[]));
    let tf: Taskfile = sim
        .run(port.exec_internal(&sim, &ata::check_power_mode(), &[], &[ms(20)]))
        .unwrap();
    assert_eq!(tf.nsect, 0x00, "standby");
}

trait MmioRead {
    fn mmio_read(&self, off: usize) -> u32;
}
impl MmioRead for S {
    fn mmio_read(&self, off: usize) -> u32 {
        use hw::Mmio;
        self.mmio().read32(off)
    }
}

/// An error interrupt through the IRQ context: `take_irq` acknowledges
/// `PxIS` and `IS`, `on_irq` freezes the port when the error needs it and
/// hands back the snapshot recovery decides on.
#[test]
fn error_interrupt_through_the_irq_handle() {
    let (sim, ctrl, mut port, _id, _dev) = ready(ModelConfig::default());
    ctrl.enable_interrupts();
    let handle = ctrl.irq_handle();
    sim.with_device(|m, _| m.disconnect(0));
    sim.tick();
    assert!(sim.irq_asserted());
    let irq = handle.take_irq();
    assert_eq!(irq.ports, 1);
    assert!(!sim.irq_asserted());
    let snap = port.on_irq(irq.port(0)).expect("an error");
    assert!(snap.irq.is_set(PortIrq::PRCS));
    assert!(port.is_frozen(), "PhyRdy change freezes the port");
    assert_eq!(
        ahci::ctrl::Recovery::analyze(&snap, ctrl.quirks()),
        ahci::ctrl::Recovery::LinkLost
    );
    // A vanished HBA: `gone`, nothing acknowledged.
    sim.with_device(|m, _| m.vanish());
    assert!(handle.take_irq().gone);
}
