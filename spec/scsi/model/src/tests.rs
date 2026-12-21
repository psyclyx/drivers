use proptest::prelude::*;
use scsi::cdb::Command;
use scsi::{CachingPage, Inquiry, Lun, ModeHeader, ReadCapacity10, ReadCapacity16, Sense};

use super::*;

/// A ready target without the power-on unit attention.
fn quiet(cfg: ModelConfig) -> ScsiModel {
    ScsiModel::new(ModelConfig {
        power_on_unit_attention: false,
        ..cfg
    })
}

fn run(m: &mut ScsiModel, lun: u64, cmd: Command, out: &[u8]) -> Response {
    m.execute(lun, cmd.cdb.as_bytes(), out)
        .expect("target present")
}

const BL: u32 = 512;

#[test]
fn power_on_unit_attention_is_reported_once_and_inquiry_passes() {
    let mut m = ScsiModel::new(ModelConfig::default());
    assert!(m.unit_attention_pending(0));
    // INQUIRY passes a pending unit attention and leaves it.
    let r = run(&mut m, 0, Command::inquiry(36), &[]);
    assert!(r.is_good());
    assert!(m.unit_attention_pending(0));
    // The next media command reports it, and that clears it.
    let r = run(&mut m, 0, Command::test_unit_ready(), &[]);
    assert_eq!(r.status, Status::CheckCondition);
    assert_eq!(r.sense_key(), Some(SenseKey::UnitAttention));
    assert_eq!(r.asc_ascq(), Some(ascq::RESET_OCCURRED));
    assert!(!m.unit_attention_pending(0));
    assert!(run(&mut m, 0, Command::test_unit_ready(), &[]).is_good());
    // A reset raises it again; REQUEST SENSE reports and clears it.
    m.reset();
    let r = run(&mut m, 0, Command::request_sense(18, false), &[]);
    assert!(r.is_good());
    let s = Sense::normalize(&r.data[..]).unwrap();
    assert_eq!(
        (s.sense_key, s.asc, s.ascq),
        (SenseKey::UnitAttention, 0x29, 0)
    );
    assert!(run(&mut m, 0, Command::test_unit_ready(), &[]).is_good());
}

#[test]
fn inquiry_standard_vpd_and_missing_lun() {
    let mut m = quiet(ModelConfig {
        removable: true,
        ..ModelConfig::default()
    });
    let r = run(&mut m, 0, Command::inquiry(96), &[]);
    let inq = Inquiry::parse(&r.data[..]).unwrap();
    assert_eq!(r.data.len(), Inquiry::SIZE);
    assert_eq!(inq.peripheral_type, PeripheralType::Disk);
    assert!(inq.removable);
    assert_eq!(&inq.vendor, b"PURE    ");
    assert_eq!(usize::from(inq.additional_length) + 5, Inquiry::SIZE);
    // Allocation length cuts the reply.
    assert_eq!(run(&mut m, 0, Command::inquiry(5), &[]).data.len(), 5);
    // VPD pages.
    let mut vpd = Command::inquiry(64);
    vpd.cdb.bytes[1] = 1;
    let r = run(&mut m, 0, vpd, &[]);
    assert_eq!(r.data, [0, 0x00, 0, 2, 0x00, 0x80]);
    vpd.cdb.bytes[2] = 0x80;
    let r = run(&mut m, 0, vpd, &[]);
    assert_eq!(&r.data[4..], b"PURE0000");
    vpd.cdb.bytes[2] = 0x83;
    let r = run(&mut m, 0, vpd, &[]);
    assert_eq!(r.asc_ascq(), Some((asc::INVALID_FIELD_IN_CDB, 0)));
    // A LUN that does not exist: qualifier 3, type 0x1f; other commands
    // are refused.
    let r = run(&mut m, 5, Command::inquiry(36), &[]);
    let inq = Inquiry::parse(&r.data[..]).unwrap();
    assert_eq!(
        (inq.peripheral_qualifier, inq.peripheral_type),
        (3, PeripheralType::NoLun)
    );
    let r = run(&mut m, 5, Command::test_unit_ready(), &[]);
    assert_eq!(r.asc_ascq(), Some((asc::LUN_NOT_SUPPORTED, 0)));
}

#[test]
fn capacity_both_forms() {
    let mut m = quiet(ModelConfig::default());
    let r = run(&mut m, 0, Command::read_capacity10(), &[]);
    let rc = ReadCapacity10::parse(&r.data[..]).unwrap();
    assert_eq!((rc.last_lba, rc.block_len), (2047, BL));
    let r = run(&mut m, 0, Command::read_capacity16(32), &[]);
    let rc = ReadCapacity16::parse(&r.data[..]).unwrap();
    assert_eq!((rc.last_lba, rc.block_len), (2047, BL));
    // Beyond 2^32 blocks, (10) says "ask (16)" (no store needed to see it:
    // a 0-byte block length keeps the test small).
    let mut big = quiet(ModelConfig {
        blocks: 1 << 33,
        block_len: 0,
        ..ModelConfig::default()
    });
    let r = run(&mut big, 0, Command::read_capacity10(), &[]);
    assert!(ReadCapacity10::parse(&r.data[..]).unwrap().needs_16());
    let r = run(&mut big, 0, Command::read_capacity16(32), &[]);
    assert_eq!(
        ReadCapacity16::parse(&r.data[..]).unwrap().last_lba,
        (1 << 33) - 1
    );
}

#[test]
fn mode_sense_both_forms() {
    let mut m = quiet(ModelConfig {
        read_only: true,
        ..ModelConfig::default()
    });
    for dbd in [false, true] {
        let r = run(&mut m, 0, Command::mode_sense6(0x08, 0, 0xff, dbd), &[]);
        let h = ModeHeader::parse6(&r.data[..]).unwrap();
        assert_eq!(usize::from(h.data_length) + 1, r.data.len());
        assert!(h.write_protected());
        assert_eq!(h.block_descriptor_length, if dbd { 0 } else { 8 });
        let page = CachingPage::find(&r.data[..], &h).unwrap();
        assert!(page.write_cache_enabled && page.dpofua);
        let r = run(&mut m, 0, Command::mode_sense10(0x3f, 0, 0xffff, dbd), &[]);
        let h = ModeHeader::parse10(&r.data[..]).unwrap();
        assert_eq!(usize::from(h.data_length) + 2, r.data.len());
        assert!(CachingPage::find(&r.data[..], &h).is_some());
    }
    // The block descriptor carries the geometry.
    let r = run(&mut m, 0, Command::mode_sense6(0x08, 0, 0xff, false), &[]);
    assert_eq!(&r.data[4..12], &[0, 0, 0x08, 0x00, 0, 0, 0x02, 0x00]);
    // Header only when the allocation length says so.
    let r = run(&mut m, 0, Command::mode_sense6(0x08, 0, 4, false), &[]);
    assert_eq!(r.data.len(), 4);
    // An unsupported page.
    let r = run(&mut m, 0, Command::mode_sense6(0x1c, 0, 0xff, false), &[]);
    assert_eq!(r.asc_ascq(), Some((asc::INVALID_FIELD_IN_CDB, 0)));
}

#[test]
fn report_luns_lists_every_unit_and_passes_unit_attention() {
    let mut m = ScsiModel::new(ModelConfig {
        luns: 3,
        blocks: 8,
        ..ModelConfig::default()
    });
    let r = run(&mut m, 0, Command::report_luns(256), &[]);
    assert!(r.is_good());
    assert_eq!(
        u32::from_be_bytes([r.data[0], r.data[1], r.data[2], r.data[3]]),
        24
    );
    let luns: Vec<u64> = r.data[8..]
        .chunks(8)
        .map(|c| Lun(c.try_into().unwrap()).to_u64())
        .collect();
    assert_eq!(luns, [0, 1, 2]);
    assert!(m.unit_attention_pending(0), "REPORT LUNS leaves it");
    // Through a LUN that does not exist too; too short an allocation is
    // refused.
    assert!(run(&mut m, 9, Command::report_luns(256), &[]).is_good());
    let r = run(&mut m, 0, Command::report_luns(8), &[]);
    assert_eq!(r.sense_key(), Some(SenseKey::IllegalRequest));
}

#[test]
fn reads_writes_and_their_errors() {
    let mut m = quiet(ModelConfig::default());
    let data: Vec<u8> = (0..2 * BL).map(|i| i as u8).collect();
    assert_eq!(
        m.data_out_len(Command::write10(5, 2, false, BL).cdb.as_bytes()),
        1024
    );
    assert!(run(&mut m, 0, Command::write10(5, 2, false, BL), &data).is_good());
    let r = run(&mut m, 0, Command::read16(5, 2, false, BL), &[]);
    assert_eq!(r.data, data);
    assert_eq!(&m.store(0)[5 * 512..7 * 512], &data[..]);
    // Past the end.
    let r = run(&mut m, 0, Command::read10(2047, 2, false, BL), &[]);
    assert_eq!(r.asc_ascq(), Some((asc::LBA_OUT_OF_RANGE, 0)));
    let r = run(&mut m, 0, Command::write16(u64::MAX, 1, false, BL), &data);
    assert_eq!(r.asc_ascq(), Some((asc::LBA_OUT_OF_RANGE, 0)));
    // Short data-out.
    let r = run(&mut m, 0, Command::write10(0, 4, false, BL), &data);
    assert_eq!(r.sense_key(), Some(SenseKey::IllegalRequest));
    // Write protect.
    m.inject(Fault::WriteProtect { lun: 0, on: true });
    let r = run(&mut m, 0, Command::write10(0, 1, false, BL), &data);
    assert_eq!(r.sense_key(), Some(SenseKey::DataProtect));
    // The sense is latched for REQUEST SENSE, once.
    let r = run(&mut m, 0, Command::request_sense(18, false), &[]);
    assert_eq!(
        Sense::normalize(&r.data[..]).unwrap().sense_key,
        SenseKey::DataProtect
    );
    let r = run(&mut m, 0, Command::request_sense(18, false), &[]);
    assert_eq!(
        Sense::normalize(&r.data[..]).unwrap().sense_key,
        SenseKey::NoSense
    );
    assert!(run(&mut m, 0, Command::synchronize_cache10(0, 0), &[]).is_good());
    assert_eq!(m.flushes(), 1);
    // Unknown opcode.
    let r = m.execute(0, &[0xc0, 0, 0, 0, 0, 0], &[]).unwrap();
    assert_eq!(r.asc_ascq(), Some((asc::INVALID_OPCODE, 0)));
}

#[test]
fn faults() {
    let mut m = quiet(ModelConfig::default());
    // Becoming ready for two media commands.
    m.inject(Fault::BecomingReady {
        lun: 0,
        commands: 2,
    });
    for _ in 0..2 {
        let r = run(&mut m, 0, Command::test_unit_ready(), &[]);
        assert_eq!(r.asc_ascq(), Some(ascq::BECOMING_READY));
    }
    assert!(run(&mut m, 0, Command::test_unit_ready(), &[]).is_good());
    // An unrecoverable read error names the LBA (fixed and descriptor).
    m.inject(Fault::MediumError { lun: 0, lba: 7 });
    assert!(run(&mut m, 0, Command::read10(0, 7, false, BL), &[]).is_good());
    let r = run(&mut m, 0, Command::read10(4, 8, false, BL), &[]);
    assert_eq!(r.sense_key(), Some(SenseKey::MediumError));
    assert_eq!(r.sense[0], 0xf0, "VALID");
    assert_eq!(&r.sense[3..7], &7u32.to_be_bytes());
    let mut d = quiet(ModelConfig {
        descriptor_sense: true,
        ..ModelConfig::default()
    });
    d.inject(Fault::MediumError { lun: 0, lba: 9 });
    let r = run(&mut d, 0, Command::read16(9, 1, false, BL), &[]);
    assert!(Sense::normalize(&r.sense[..]).unwrap().is_descriptor());
    assert_eq!(scsi::sense::desc_find(&r.sense[..], 0), Some(8));
    assert_eq!(&r.sense[12..20], &9u64.to_be_bytes());
    // BUSY, then normal.
    m.inject(Fault::Busy { commands: 1 });
    let r = run(&mut m, 0, Command::test_unit_ready(), &[]);
    assert_eq!((r.status, r.sense.len()), (Status::Busy, 0));
    assert!(run(&mut m, 0, Command::test_unit_ready(), &[]).is_good());
    // Medium removed, then inserted: NOT READY, then MEDIUM CHANGED.
    m.inject(Fault::Medium {
        lun: 0,
        present: false,
    });
    let r = run(&mut m, 0, Command::read_capacity10(), &[]);
    assert_eq!(r.asc_ascq(), Some(ascq::MEDIUM_NOT_PRESENT));
    m.inject(Fault::Medium {
        lun: 0,
        present: true,
    });
    let r = run(&mut m, 0, Command::test_unit_ready(), &[]);
    assert_eq!(r.asc_ascq(), Some(ascq::MEDIUM_CHANGED));
    // START STOP UNIT.
    assert!(run(&mut m, 0, Command::start_stop_unit(false, false), &[]).is_good());
    let r = run(&mut m, 0, Command::test_unit_ready(), &[]);
    assert_eq!(r.asc_ascq(), Some(ascq::INIT_REQUIRED));
    assert!(run(&mut m, 0, Command::start_stop_unit(true, false), &[]).is_good());
    assert!(run(&mut m, 0, Command::test_unit_ready(), &[]).is_good());
    // A queued unit attention on every unit.
    m.inject(Fault::UnitAttention {
        lun: None,
        code: ascq::MEDIUM_CHANGED,
    });
    assert!(m.unit_attention_pending(0));
    // The target leaves.
    m.vanish();
    assert!(!m.is_present());
    assert_eq!(m.execute(0, &[0; 6], &[]), None);
}

proptest! {
    #![proptest_config(ProptestConfig { cases: 128, failure_persistence: None, ..ProptestConfig::default() })]

    /// Any sequence of writes and reads behaves like a flat byte array.
    #[test]
    fn store_matches_a_flat_array(ops in prop::collection::vec((any::<bool>(), 0u64..70, 0u16..6, any::<u8>()), 1..40)) {
        let cfg = ModelConfig { blocks: 64, block_len: 16, ..ModelConfig::default() };
        let mut m = quiet(cfg);
        let mut flat = vec![0u8; 64 * 16];
        for (write, lba, n, fill) in ops {
            let len = usize::from(n) * 16;
            let in_range = lba + u64::from(n) <= 64;
            if write {
                let data = vec![fill; len];
                let r = run(&mut m, 0, Command::write10(lba as u32, n, false, 16), &data);
                prop_assert_eq!(r.is_good(), in_range);
                if in_range {
                    flat[lba as usize * 16..][..len].copy_from_slice(&data);
                }
            } else {
                let r = run(&mut m, 0, Command::read10(lba as u32, n, false, 16), &[]);
                prop_assert_eq!(r.is_good(), in_range);
                if in_range {
                    prop_assert_eq!(&r.data[..], &flat[lba as usize * 16..][..len]);
                }
            }
        }
        prop_assert_eq!(m.store(0), &flat[..]);
    }

    /// Every reply honours the allocation length, and every CHECK
    /// CONDITION's sense decodes.
    #[test]
    fn replies_fit_the_allocation(op: u8, alloc in 0u16..300, b1: u8, b2: u8) {
        let mut m = ScsiModel::new(ModelConfig { blocks: 16, ..ModelConfig::default() });
        let mut cdb = [0u8; 16];
        cdb[0] = op;
        cdb[1] = b1;
        cdb[2] = b2;
        cdb[3..5].copy_from_slice(&alloc.to_be_bytes());
        cdb[4] = alloc as u8;
        cdb[7..9].copy_from_slice(&alloc.to_be_bytes());
        let c = Cdb::from_bytes(&cdb);
        let r = m.execute(0, &cdb, &vec![0; m.data_out_len(&cdb)]).unwrap();
        if let Some(a) = c.allocation_length() {
            prop_assert!(r.data.len() <= a as usize);
        }
        if r.status == Status::CheckCondition {
            prop_assert!(Sense::normalize(&r.sense[..]).is_some());
        }
    }
}

#[test]
fn unmap_validates_all_descriptors_before_mutating_one_lun() {
    use scsi::unmap::{Extent, Plan};
    let mut m = quiet(ModelConfig {
        blocks: 8,
        block_len: 512,
        luns: 2,
        ..ModelConfig::default()
    });
    m.set_unmap(Some(scsi::unmap::Limits {
        blocks: 5,
        descriptors: 2,
        granularity: 1,
        alignment: Some(0),
    }));
    m.store_mut(0).fill(7);
    m.store_mut(1).fill(8);
    let ranges = [Extent { lba: 1, blocks: 3 }, Extent { lba: 6, blocks: 2 }];
    let plan = Plan::new(&ranges, 8).unwrap();
    let mut data = [0; 40];
    plan.encode(&mut data).unwrap();
    let cmd = plan.command();
    assert_eq!(m.data_out_len(cmd.cdb.as_bytes()), 40);
    data[31] = 7;
    assert_eq!(run(&mut m, 1, cmd, &data).status, Status::CheckCondition);
    assert_eq!(m.store(1), [8; 4096]);
    data[31] = 6;
    assert_eq!(run(&mut m, 1, cmd, &data).status, Status::Good);
    assert_eq!(m.store(0), [7; 4096]);
    for (i, sector) in m.store(1).as_chunks::<512>().0.iter().enumerate() {
        assert_eq!(sector, &[if matches!(i,1..=3|6..=7) { 0 } else { 8 }; 512]);
    }
}

#[test]
fn advertised_discard_limits_are_enforced_before_modifying_any_sector() {
    use scsi::{
        unmap::{Extent, Limits, Plan},
        vpd::{self, BlockLimits, Provisioning},
    };
    let mut m = quiet(ModelConfig {
        blocks: 6,
        ..ModelConfig::default()
    });
    let limits = Limits {
        blocks: 4,
        descriptors: 2,
        granularity: 2,
        alignment: Some(1),
    };
    let ranges = [Extent { lba: 0, blocks: 3 }, Extent { lba: 3, blocks: 2 }];
    let plan = Plan::new(&ranges, 6).unwrap();
    let mut data = [0; 40];
    plan.encode(&mut data).unwrap();
    assert_eq!(
        run(&mut m, 0, plan.command(), &data).status,
        Status::CheckCondition
    );
    m.set_unmap(Some(limits));
    let cap = run(&mut m, 0, Command::read_capacity16(32), &[]);
    let cap = ReadCapacity16::parse(&cap.data[..]).unwrap();
    assert!(cap.lbpme && cap.lbprz);
    let mut fetch = |page| run(&mut m, 0, Command::inquiry_page(page, 260), &[]).data;
    let list = fetch(vpd::SUPPORTED);
    assert_eq!(
        vpd::supported(&list[..], list.len(), vpd::BLOCK_LIMITS),
        Some(true)
    );
    let b0 = fetch(vpd::BLOCK_LIMITS);
    let b2 = fetch(vpd::PROVISIONING);
    let blk = BlockLimits::parse(&b0[..], b0.len()).unwrap();
    let p = Provisioning::parse(&b2[..], b2.len()).unwrap();
    assert_eq!(vpd::discard(cap, blk, Some(p)), Some(limits));
    assert_eq!(vpd::discard(cap, blk, None), Some(limits));
    assert_eq!(
        vpd::discard(cap, blk, Some(Provisioning { unmap: false, ..p })),
        None
    );
    m.store_mut(0).fill(8);
    assert_eq!(
        run(&mut m, 0, plan.command(), &data).status,
        Status::CheckCondition
    );
    assert!(m.store(0).iter().all(|b| *b == 8));
}

#[test]
fn maximum_read_and_write_length_is_independent_of_unmap() {
    use scsi::vpd::{self, BlockLimits};
    let mut m = quiet(ModelConfig {
        blocks: 8,
        ..ModelConfig::default()
    });
    m.set_max_blocks(2);
    let mut page = |p| run(&mut m, 0, Command::inquiry_page(p, 64), &[]).data;
    let list = page(vpd::SUPPORTED);
    assert_eq!(
        vpd::supported(&list[..], list.len(), vpd::BLOCK_LIMITS),
        Some(true)
    );
    assert_eq!(
        vpd::supported(&list[..], list.len(), vpd::PROVISIONING),
        Some(false)
    );
    let raw = page(vpd::BLOCK_LIMITS);
    let limits = BlockLimits::parse(&raw[..], raw.len()).unwrap();
    assert_eq!(limits.maximum, 2);
    assert_eq!(limits.unmap, None);
    let write = Command::write16(0, 3, false, BL);
    let read = Command::read10(0, 3, false, BL);
    let data = [4; 3 * BL as usize];
    for c in [read, write] {
        assert_eq!(
            run(&mut m, 0, c, &data).asc_ascq(),
            Some((asc::INVALID_FIELD_IN_CDB, 0))
        );
    }
    assert!(
        run(&mut m, 0, Command::read16(0, 2, false, BL), &[])
            .data
            .iter()
            .all(|&b| b == 0)
    );
    m.set_max_blocks(0);
    assert!(run(&mut m, 0, write, &data).is_good());
    assert_eq!(run(&mut m, 0, read, &[]).data, data);
}
