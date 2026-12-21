//! Lower-frequency SCSI operations, shared DMA leases and the actual
//! legacy and MCQ transfer paths.

mod common;
use common::*;
use rpmb::{Error as Wire, Frame, Geometry, Medium};
use rpmb_model::fixture_tag;
use scsi::{Command, Lun, unmap::Extent};
use ufs::{
    Error, Fault, Invalid, IssueError, Queue, Unsupported, Wait,
    service::{Data, Power, Regions, Slot, Transfer},
    wire::{desc::desc_idn, upiu::wlun},
};
use ufs_model::{Executed, Fault as Inject, ModelConfig};

fn regions() -> ModelConfig {
    ModelConfig {
        rpmb_units: [1, 0, 3, 8],
        rpmb_io_size: 16,
        ..ModelConfig::default()
    }
}
fn secure_commands(s: &S) -> Vec<u8> {
    s.with_device(|m, _| {
        m.executed()
            .iter()
            .filter_map(|event| match event {
                Executed::Scsi {
                    lun: wlun::RPMB,
                    opcode,
                    ..
                } => Some(*opcode),
                _ => None,
            })
            .collect()
    })
}

#[test]
fn report_luns_and_exact_discard_leave_other_lus_untouched() {
    let (s, c, mut q, mut dev, _, info) = ready(ModelConfig {
        lus: 4,
        lu0_blocks: 12,
        ..ModelConfig::default()
    });
    assert_eq!(info.device.num_lu, 4);
    assert_eq!(info.geometry.raw_capacity, 4 * 12 * 8);
    let mut slot = Slot::new(alloc(&s, 1024));
    let mut luns = [Lun::from_u64(99); 5];
    let too_small = s.run(slot.report_luns(&c, &s, &mut q, &mut luns[..2]));
    assert_eq!(
        too_small,
        Err(Error::Device(Fault::LunReport(
            scsi::lun::ReportError::Capacity(4)
        )))
    );
    assert_eq!(luns, [Lun::from_u64(99); 5]);
    assert_eq!(s.run(slot.report_luns(&c, &s, &mut q, &mut luns)), Ok(4));
    assert_eq!(luns.map(Lun::to_u64), [0, 1, 2, 3, 99]);
    assert_eq!(slot.last().unwrap().completion.residual, 8);
    let unit = s.run(c.read_unit_desc(&s, &mut dev, &mut q, 3)).unwrap();
    assert_eq!(unit.unit_index, 3);
    let disk = s
        .run(slot.probe_disk(&c, &s, &mut q, &info, &unit))
        .unwrap();
    assert_eq!(disk.discard(), ModelConfig::default().discard);
    assert!(disk.provisioning().unwrap().unmap && disk.capacity().lbprz);
    s.with_device(|m, _| {
        for lun in 0..4 {
            m.lu_mut(lun).unwrap().fill(lun + 1);
        }
    });
    let ranges = [Extent { lba: 1, blocks: 2 }, Extent { lba: 10, blocks: 2 }];
    s.run(slot.unmap(&c, &s, &mut q, &disk, &ranges)).unwrap();
    s.run(slot.flush(&c, &s, &mut q, 3)).unwrap();
    s.with_device(|m, _| {
        for lun in 0..4 {
            for (i, block) in m.lu(lun).unwrap().chunks(4096).enumerate() {
                let byte = if lun == 3 && matches!(i, 1 | 2 | 10 | 11) {
                    0
                } else {
                    lun + 1
                };
                assert!(block.iter().all(|b| *b == byte));
            }
        }
        m.clear_executed();
    });
    let invalid = [Extent { lba: 0, blocks: 1 }, Extent { lba: 11, blocks: 2 }];
    assert!(matches!(
        s.run(slot.unmap(&c, &s, &mut q, &disk, &invalid)),
        Err(Error::Invalid(Invalid::Unmap(_)))
    ));
    let mut small = Slot::new(alloc(&s, 39));
    assert_eq!(
        s.run(small.unmap(&c, &s, &mut q, &disk, &ranges)),
        Err(Error::Invalid(Invalid::BufferTooSmall {
            need: 40,
            have: 39
        }))
    );
    assert_eq!(
        s.run(slot.flush(&c, &s, &mut q, wlun::RPMB)),
        Err(Error::Invalid(Invalid::Unit(wlun::RPMB)))
    );
    s.with_device(|m, _| assert_eq!(m.executed(), []));
    assert!(slot.into_buffer().is_ok());
}

#[test]
fn mcq_regular_completions_are_preserved_and_power_requires_a_drained_queue() {
    let (s, c, mut qs, _, _, _) = ready_mcq(ModelConfig::mcq(), 2, 8);
    let q = &mut qs[1];
    let tag = q.reserve().unwrap();
    q.issue(&s, tag, 0, &Command::test_unit_ready(), false, &[])
        .unwrap();
    let mut slot = Slot::new(alloc(&s, 1024));
    assert_eq!(
        s.run(slot.set_power(&c, &s, q, Power::Sleep)),
        Err(Error::Device(Fault::Busy))
    );
    s.run(slot.flush(&c, &s, q, 0)).unwrap();
    assert!(q.take(&s, tag).unwrap().outcome(c.quirks()).is_good());
    assert!(q.outstanding().is_empty());
    s.run(slot.set_power(&c, &s, q, Power::PowerDown)).unwrap();
    s.with_device(|m, _| assert_eq!(m.power_mode(), 3));
    s.run(slot.set_power(&c, &s, q, Power::Active)).unwrap();
}

#[test]
fn device_sleep_is_distinct_from_link_hibernation() {
    let (s, mut c, mut q, _, _, _) = ready(ModelConfig {
        unit_attention: true,
        ..ModelConfig::default()
    });
    let mut slot = Slot::new(alloc(&s, 512));
    s.run(slot.set_power(&c, &s, &mut q, Power::Sleep)).unwrap();
    s.with_device(|m, _| {
        assert_eq!(m.power_mode(), 2);
        assert_eq!(
            m.executed()
                .iter()
                .filter(|e| matches!(
                    e,
                    Executed::Scsi {
                        lun: wlun::UFS_DEVICE,
                        ..
                    }
                ))
                .count(),
            2
        );
    });
    assert!(matches!(
        s.run(slot.flush(&c, &s, &mut q, 0)),
        Err(Error::Device(Fault::Scsi { key: 2, asc: 4, .. }))
    ));
    s.run(c.hibern8_enter(&s)).unwrap();
    assert_eq!(
        s.run(slot.set_power(&c, &s, &mut q, Power::Active)),
        Err(Error::Invalid(Invalid::LinkState))
    );
    s.run(c.hibern8_exit(&s)).unwrap();
    s.run(slot.set_power(&c, &s, &mut q, Power::Active))
        .unwrap();
    assert!(matches!(
        s.run(slot.flush(&c, &s, &mut q, 0)),
        Err(Error::Device(Fault::Scsi {
            key: 6,
            asc: 0x29,
            ..
        }))
    ));
    s.run(slot.flush(&c, &s, &mut q, 0)).unwrap();
    s.run(slot.set_power(&c, &s, &mut q, Power::DeepSleep))
        .unwrap();
    assert!(matches!(
        s.run(slot.set_power(&c, &s, &mut q, Power::Active)),
        Err(Error::Device(Fault::Scsi { key: 2, .. }))
    ));
}

#[test]
fn timed_out_or_cancelled_dma_stays_busy_until_abort_and_retirement() {
    let (s, c, mut q, _, mut tasks, _) = ready(ModelConfig::default());
    let mut slot = Slot::new(alloc(&s, 512));
    let mut luns = [Lun::default(); 3];
    for cancel in [true, false] {
        s.with_device(|m, _| m.inject(Inject::Hold));
        let command = slot.report_luns(&c, &s, &mut q, &mut luns);
        if cancel {
            assert!(s.run_within(ms(1), command).is_none());
        } else {
            assert!(matches!(
                s.run(command),
                Err(Error::Timeout {
                    waiting_for: Wait::Service { opcode: 0xa0, .. },
                    ..
                })
            ));
        }
        let tag = slot.pending().unwrap();
        assert!(q.outstanding().contains(tag));
        assert!(slot.last().is_none());
        let busy = Err(Error::Device(Fault::Issue(IssueError::TagBusy)));
        assert_eq!(slot.retire(&q), busy);
        assert_eq!(s.run(slot.flush(&c, &s, &mut q, 0)), busy);
        slot = slot.into_buffer().err().unwrap();
        s.run(c.abort_task(&s, &mut q, &mut tasks, tag, &mut |_| {}))
            .unwrap();
        slot.retire(&q).unwrap();
        assert_eq!(slot.pending(), None);
        assert_eq!(s.run(slot.report_luns(&c, &s, &mut q, &mut luns)), Ok(1));
    }
}

#[test]
fn old_new_advanced_and_malformed_rpmb_descriptors() {
    for version in [0x210, 0x220, 0x300, 0x400] {
        let (s, c, mut q, mut dev, _, info) = ready(ModelConfig {
            spec_version: version,
            ..regions()
        });
        let r = s.run(c.rpmb_regions(&s, &mut dev, &mut q, &info)).unwrap();
        assert_eq!(r.geometry(0), Some(Geometry::ufs(0, 512, 16)));
        assert_eq!(r.geometry(1), None);
        assert_eq!(
            r.geometry(2),
            (version > 0x220).then(|| Geometry::ufs(2, 3 * 512, 16))
        );
        assert_eq!(
            r.geometry(3),
            (version > 0x220).then(|| Geometry::ufs(3, 8 * 512, 16))
        );
        assert_eq!(r.geometry(4), None);
    }
    for cfg in [
        ModelConfig::default(),
        ModelConfig {
            advanced_rpmb: true,
            ..regions()
        },
        ModelConfig {
            rpmb_io_size: 0,
            ..regions()
        },
    ] {
        let (s, c, mut q, mut dev, _, info) = ready(cfg);
        assert_eq!(
            s.run(c.rpmb_regions(&s, &mut dev, &mut q, &info)),
            Err(Error::Unsupported(Unsupported::Rpmb))
        );
    }
    let mut bad = [0; 24];
    bad[..4].copy_from_slice(&[24, desc_idn::UNIT, wlun::RPMB, 1]);
    for shift in [0, 8, 31, 63, 64, 255] {
        bad[10] = shift;
        bad[11..19].copy_from_slice(&u64::MAX.to_be_bytes());
        assert_eq!(
            Regions::parse(&bad, 0x220, 16),
            Err(Error::Unsupported(Unsupported::Rpmb))
        );
    }
    for i in 0..bad.len() {
        assert!(Regions::parse(&bad[..i], 0x310, 16).is_err());
    }
}

#[test]
fn mcq_rpmb_uses_security_protocol_and_counts_only_committed_writes() {
    let (s, c, mut qs, mut dev, _, info) = ready_mcq(
        ModelConfig {
            mcq: true,
            version: 0x400,
            unit_attention: true,
            ..regions()
        },
        2,
        8,
    );
    let r = s
        .run(c.rpmb_regions(&s, &mut dev, &mut qs[0], &info))
        .unwrap();
    let geometry = r.geometry(2).unwrap();
    let q = &mut qs[1];
    s.with_device(|m, _| {
        for id in [0, 2, 3] {
            m.rpmb(id).unwrap().set_provider(fixture_tag);
        }
    });
    let mut slot = Slot::new(alloc(&s, 8192));
    let mut write = [
        Frame::write(513, 2, 0, &[35; 256]),
        Frame::write(513, 2, 0, &[92; 256]),
    ];
    write[1].set_mac(&fixture_tag(&write));
    let mut response = [Frame::EMPTY];
    let plan = s
        .run(slot.route_rpmb(&c, &s, q, geometry, &write, &mut response))
        .unwrap();
    assert_eq!(
        plan.verify(&response, |f, t| fixture_tag(f) == *t)
            .unwrap()
            .counter,
        Some(1)
    );
    // The first request reports UNIT ATTENTION. Retry once, then the
    // result request and the authenticated read of its status.
    assert_eq!(secure_commands(&s), [0xb5, 0xb5, 0xb5, 0xa2]);
    let plan = s
        .run(slot.route_rpmb(&c, &s, q, geometry, &write, &mut response))
        .unwrap();
    assert_eq!(
        plan.verify(&response, |f, t| fixture_tag(f) == *t),
        Err(Wire::Device(3))
    );
    let mut reply = vec![Frame::EMPTY; 2];
    let read = [Frame::read(geometry.medium, 513, 2, [19; 16])];
    for id in [2, 3] {
        let plan = s
            .run(slot.route_rpmb(&c, &s, q, r.geometry(id).unwrap(), &read, &mut reply))
            .unwrap();
        plan.verify(&reply, |f, t| fixture_tag(f) == *t).unwrap();
        assert_eq!(reply[0].data(), &[if id == 2 { 35 } else { 0 }; 256]);
        assert_eq!(reply[1].data(), &[if id == 2 { 92 } else { 0 }; 256]);
    }
    s.with_device(|m, _| {
        assert_eq!(m.rpmb(0).unwrap().counter(), 0);
        assert_eq!(m.rpmb(2).unwrap().counter(), 1);
        assert_eq!(m.rpmb(3).unwrap().counter(), 0);
        m.rpmb(2).unwrap().inject(rpmb_model::Fault::Mac);
    });
    let plan = s
        .run(slot.route_rpmb(&c, &s, q, geometry, &read, &mut reply))
        .unwrap();
    assert_eq!(
        plan.verify(&reply, |f, t| fixture_tag(f) == *t),
        Err(Wire::Authentication)
    );
}

#[test]
fn invalid_rpmb_frames_and_short_buffers_are_rejected_before_a_doorbell() {
    let (s, c, mut q, _, _, _) = ready(regions());
    let mut slot = Slot::new(alloc(&s, 512));
    let geometry = Geometry::ufs(0, 512, 16);
    let mut response = [Frame::EMPTY; 2];
    let read = [Frame::read(Medium::Ufs(0), 1, 2, [9; 16])];
    assert!(matches!(
        s.run(slot.route_rpmb(&c, &s, &mut q, geometry, &read, &mut response)),
        Err(Error::Invalid(Invalid::BufferTooSmall { need: 1024, .. }))
    ));
    let invalid = [Frame::read(Medium::Ufs(0), 511, 2, [9; 16])];
    assert!(matches!(
        s.run(slot.route_rpmb(&c, &s, &mut q, geometry, &invalid, &mut response)),
        Err(Error::Invalid(Invalid::Rpmb(Wire::Address)))
    ));
    assert_eq!(secure_commands(&s), []);
}

#[test]
fn non_reset_sense_is_never_retried_and_a_reset_storm_is_bounded() {
    let (s, c, mut q, _, _, _) = ready(regions());
    let mut slot = Slot::new(alloc(&s, 512));
    let geometry = Geometry::ufs(0, 512, 16);
    let mut response = [Frame::EMPTY];
    let request = [Frame::counter_request([1; 16])];
    for (asc, count) in [(0x28, 1), (0x29, 4)] {
        s.with_device(|m, _| {
            m.clear_executed();
            for _ in 0..count {
                m.inject(Inject::CheckCondition(6, asc, 1));
            }
        });
        assert!(matches!(
            s.run(slot.route_rpmb(&c, &s, &mut q, geometry, &request, &mut response)),
            Err(Error::Device(Fault::Scsi {
                status: 2,
                key: 6,
                ..
            }))
        ));
        let sense = slot.last().unwrap().sense.unwrap();
        assert_eq!((sense.asc, sense.ascq), (asc, 1));
        assert_eq!(secure_commands(&s).len(), count);
    }
}

#[test]
fn unmap_requires_probed_capacity_support_and_valid_protection() {
    let limits = scsi::unmap::Limits {
        blocks: 4,
        descriptors: 1,
        granularity: 8,
        alignment: None,
    };
    for advertised in [None, Some(limits)] {
        let (s, c, mut q, mut dev, _, mut info) = ready(ModelConfig {
            discard: advertised,
            unit_attention: true,
            ..ModelConfig::default()
        });
        let mut slot = Slot::new(alloc(&s, 512));
        let mut unit = s.run(c.read_unit_desc(&s, &mut dev, &mut q, 0)).unwrap();
        unit.logical_block_count += 1;
        assert_eq!(
            s.run(slot.probe_disk(&c, &s, &mut q, &info, &unit)),
            Err(Error::Device(Fault::Capacity(0)))
        );
        unit.logical_block_count -= 1;
        unit.lu_write_protect = 1;
        for enabled in [true, false] {
            info.power_on_wp = enabled;
            let disk = s
                .run(slot.probe_disk(&c, &s, &mut q, &info, &unit))
                .unwrap();
            assert_eq!(disk.protected(), enabled);
            assert_eq!(disk.discard(), if enabled { None } else { advertised });
            s.with_device(|m, _| m.clear_executed());
            let invalid = [Extent { lba: 1, blocks: 5 }];
            let result = s.run(slot.unmap(&c, &s, &mut q, &disk, &invalid));
            if enabled || advertised.is_none() {
                assert_eq!(result, Err(Error::Unsupported(Unsupported::Discard(0))));
            } else {
                assert_eq!(
                    result,
                    Err(Error::Invalid(Invalid::Unmap(scsi::unmap::Error::Limits)))
                );
            }
            s.with_device(|m, _| assert_eq!(m.executed(), []));
        }
    }
}

fn transfer(lba: u64, data: Data<'_>) -> Transfer<'_> {
    Transfer {
        lba,
        fua: false,
        data,
    }
}

#[test]
fn staged_read_write_use_vpd_limits_without_provisioning() {
    use scsi::transfer::Operation;
    let (s, c, mut qs, mut dev, _, info) = ready_mcq(
        ModelConfig {
            max_blocks: 2,
            discard: None,
            lus: 3,
            block_shift: 9,
            lu0_blocks: 12,
            ..ModelConfig::mcq()
        },
        2,
        8,
    );
    let unit = s
        .run(c.read_unit_desc(&s, &mut dev, &mut qs[0], 2))
        .unwrap();
    let q = &mut qs[1];
    let mut slot = Slot::new(alloc(&s, 4096));
    s.with_device(|m, _| m.clear_executed());
    let discard = s.run(slot.probe_disk(&c, &s, q, &info, &unit)).unwrap();
    assert!(!discard.limits_checked());
    assert_eq!(
        discard
            .plan(Operation::Read, 0, 512, 4096, false)
            .unwrap_err(),
        Error::Invalid(Invalid::TransferLimits(2))
    );
    s.with_device(|m, _| {
        assert!(matches!(
            m.executed(),
            [Executed::Scsi { opcode: 0x9e, .. }]
        ));
    });
    let disk = s.run(slot.probe_io(&c, &s, q, &info, &unit)).unwrap();
    assert!(!disk.capacity().lbpme);
    assert_eq!(disk.limits().unwrap().maximum, 2);
    assert_eq!(disk.provisioning(), None);

    let data: Vec<_> = (0u32..5 * 512).map(|i| (i / 509) as u8 + 5).collect();
    let mut bytes = vec![0xff; data.len()];
    let plan = disk
        .plan(Operation::Write, 7, data.len() as u64, 4096, true)
        .unwrap();
    assert_eq!(
        plan.map(|c| (c.cdb.lba().unwrap(), c.cdb.blocks().unwrap(), c.cdb.fua()))
            .collect::<Vec<_>>(),
        [(7, 2, true), (9, 2, true), (11, 1, true)]
    );
    s.with_device(|m, _| m.clear_executed());
    let tag = q.reserve().unwrap();
    q.issue(&s, tag, 0, &Command::test_unit_ready(), false, &[])
        .unwrap();
    let mut req = transfer(7, Data::Write(&data));
    req.fua = true;
    s.run(slot.transfer(&c, &s, q, &disk, req)).unwrap();
    assert_eq!(slot.confirmed(), data.len());
    s.run(slot.transfer(&c, &s, q, &disk, transfer(7, Data::Read(&mut bytes))))
        .unwrap();
    assert_eq!(bytes, data);
    assert_eq!(slot.confirmed(), data.len());
    assert!(q.take(&s, tag).unwrap().outcome(c.quirks()).is_good());
    s.with_device(|m, _| {
        let codes: Vec<_> = m
            .executed()
            .iter()
            .filter_map(|x| match x {
                Executed::Scsi {
                    lun: 2,
                    opcode,
                    queue: Some(1),
                    ..
                } => Some(*opcode),
                _ => None,
            })
            .collect();
        assert_eq!(codes, [0x2a, 0x2a, 0x2a, 0x28, 0x28, 0x28]);
        assert!(m.lu(0).unwrap().iter().all(|&x| x == 0));
        assert!(m.lu(1).unwrap().iter().all(|&x| x == 0));
        let media = m.lu(2).unwrap();
        assert!(media[..7 * 512].iter().all(|&x| x == 0));
        assert_eq!(media[7 * 512..], data);
    });
}

#[test]
fn staged_io_preflight_rejects_the_entire_extent_and_write_protection() {
    use scsi::transfer::Error as Bad;
    let (s, c, mut q, mut dev, _, info) = ready(ModelConfig {
        lu0_blocks: 4,
        ..ModelConfig::default()
    });
    let mut unit = s.run(c.read_unit_desc(&s, &mut dev, &mut q, 0)).unwrap();
    let mut slot = Slot::new(alloc(&s, 4096));
    let disk = s.run(slot.probe_io(&c, &s, &mut q, &info, &unit)).unwrap();
    unit.lu_write_protect = 2;
    let locked = s.run(slot.probe_io(&c, &s, &mut q, &info, &unit)).unwrap();
    s.with_device(|m, _| m.clear_executed());
    let data = vec![9; 8192];
    for (start, n, why) in [
        (3, 8192, Bad::Range),
        (0, 1, Bad::Length),
        (u64::MAX, 4096, Bad::Range),
        (0, 0, Bad::Length),
    ] {
        let req = transfer(start, Data::Write(&data[..n]));
        assert_eq!(
            s.run(slot.transfer(&c, &s, &mut q, &disk, req)),
            Err(Error::Invalid(Invalid::Transfer(why)))
        );
    }
    let req = || transfer(1, Data::Write(&data));
    let mut tiny = Slot::new(alloc(&s, 4095));
    assert_eq!(
        s.run(tiny.transfer(&c, &s, &mut q, &disk, req())),
        Err(Error::Invalid(Invalid::Transfer(Bad::Transport)))
    );
    assert_eq!(
        s.run(slot.transfer(&c, &s, &mut q, &locked, req())),
        Err(Error::Unsupported(Unsupported::WriteProtected(0)))
    );
    assert_eq!(slot.confirmed(), 0);
    assert!(s.with_device(|m, _| m.executed().is_empty()));
    s.run(slot.transfer(&c, &s, &mut q, &disk, req())).unwrap();
    let mut bytes = vec![0; 8192];
    s.run(slot.transfer(&c, &s, &mut q, &locked, transfer(1, Data::Read(&mut bytes))))
        .unwrap();
    assert_eq!(bytes, data);
}

#[test]
fn staged_short_read_does_not_expose_stale_or_partial_bytes() {
    let (s, c, mut q, mut dev, _, info) = ready(ModelConfig {
        block_shift: 9,
        lu0_blocks: 10,
        ..ModelConfig::default()
    });
    let unit = s.run(c.read_unit_desc(&s, &mut dev, &mut q, 0)).unwrap();
    let mut slot = Slot::new(alloc(&s, 1296));
    let disk = s.run(slot.probe_io(&c, &s, &mut q, &info, &unit)).unwrap();
    s.with_device(|m, _| {
        m.lu0_mut().fill(11);
        m.inject(Inject::ShortRead(u32::MAX));
        m.inject(Inject::ShortRead(512));
    });
    let mut bytes = vec![0xaa; 2560];
    let req = transfer(0, Data::Read(&mut bytes));
    assert_eq!(
        s.run(slot.transfer(&c, &s, &mut q, &disk, req)),
        Err(Error::Device(Fault::ServiceResponse))
    );
    assert_eq!(slot.confirmed(), 1024);
    assert_eq!(slot.last().unwrap().completion.resid(), 512);
    assert!(bytes[..1024].iter().all(|&x| x == 11));
    assert!(bytes[1024..].iter().all(|&x| x == 0xaa));
    assert!(q.outstanding().is_empty());
}

#[test]
fn staged_cancel_retains_dma_until_retirement_and_never_replays_writes() {
    let (s, c, mut q, mut dev, mut tasks, info) = ready(ModelConfig {
        block_shift: 9,
        lu0_blocks: 10,
        ..ModelConfig::default()
    });
    let unit = s.run(c.read_unit_desc(&s, &mut dev, &mut q, 0)).unwrap();
    let mut slot = Slot::new(alloc(&s, 512));
    let disk = s.run(slot.probe_io(&c, &s, &mut q, &info, &unit)).unwrap();
    s.with_device(|m, _| m.inject(Inject::Hold));
    let bytes = [2; 1024];
    let req = || transfer(1, Data::Write(&bytes));
    assert!(
        s.run_within(ms(1), slot.transfer(&c, &s, &mut q, &disk, req()))
            .is_none()
    );
    assert_eq!(slot.confirmed(), 0);
    let tag = slot.pending().unwrap();
    assert_eq!(
        s.run(slot.transfer(&c, &s, &mut q, &disk, transfer(1, Data::Write(&[3; 512])))),
        Err(Error::Device(Fault::Issue(IssueError::TagBusy)))
    );
    s.run(c.abort_task(&s, &mut q, &mut tasks, tag, &mut |_| {}))
        .unwrap();
    slot.retire(&q).unwrap();
    s.with_device(|m, _| {
        m.clear_executed();
        m.inject(Inject::CheckCondition(6, 0x29, 0));
    });
    assert!(matches!(
        s.run(slot.transfer(&c, &s, &mut q, &disk, req())),
        Err(Error::Device(Fault::Scsi {
            key: 6,
            asc: 0x29,
            ..
        }))
    ));
    assert_eq!(s.with_device(|m, _| m.executed().len()), 1);
    assert_eq!(slot.confirmed(), 0);
}

#[test]
fn fresh_io_probe_blocks_writes_before_dispatch_and_refreshes_limits() {
    use ufs::wire::desc::{flag_idn, query_opcode as op, query_result};
    let mut cfg = ModelConfig {
        max_blocks: 1,
        lu0_blocks: 8,
        ..ModelConfig::default()
    };
    cfg.features.write_protect[0] = 1;
    let (s, c, mut q, mut dev, _, info) = ready(cfg);
    let mut slot = Slot::new(alloc(&s, 8192));
    assert!(!info.power_on_wp);
    s.with_device(|m, _| {
        assert!(m.set_device_flag(flag_idn::PWR_ON_WPE, true));
        m.clear_executed();
        m.inject(Inject::RejectQuery {
            opcode: op::READ_FLAG,
            idn: flag_idn::PWR_ON_WPE,
            response: query_result::INVALID_IDN,
        });
    });
    let mut path = c.maintenance(&s, &mut dev, &mut q, &info).unwrap();
    assert!(s.run(path.probe_io(&mut slot, 0)).is_err());
    s.with_device(|m, _| {
        assert!(
            m.executed()
                .iter()
                .all(|e| matches!(e, Executed::Query { .. }))
        );
    });
    let disk = s.run(path.probe_io(&mut slot, 0)).unwrap();
    assert!(disk.protected());
    assert!(disk.discard().is_none());
    assert_eq!(disk.limits().unwrap().maximum, 1);
    let data = [5; 8192];
    s.with_device(|m, _| m.clear_executed());
    let request = || transfer(0, Data::Write(&data));
    assert_eq!(
        s.run(slot.transfer(&c, &s, &mut q, &disk, request())),
        Err(Error::Unsupported(Unsupported::WriteProtected(0)))
    );
    s.with_device(|m, _| {
        assert_eq!(m.executed(), []);
        assert!(m.set_device_flag(flag_idn::PWR_ON_WPE, false));
    });
    let disk = s
        .run(
            c.maintenance(&s, &mut dev, &mut q, &info)
                .unwrap()
                .probe_io(&mut slot, 0),
        )
        .unwrap();
    assert!(!disk.protected());
    s.with_device(|m, _| m.clear_executed());
    s.run(slot.transfer(&c, &s, &mut q, &disk, request()))
        .unwrap();
    assert_eq!(s.with_device(|m, _| m.executed().len()), 2);
}

#[test]
fn probe_preflight_keeps_malformed_units_away_from_scsi() {
    let mut cfg = ModelConfig::default();
    cfg.features.write_protect[0] = 0xf1;
    let (s, c, mut q, mut dev, _, info) = ready(cfg);
    let mut path = c.maintenance(&s, &mut dev, &mut q, &info).unwrap();
    let mut slot = Slot::new(alloc(&s, 512));
    let mut tiny = Slot::new(alloc(&s, 259));
    s.with_device(|m, _| m.clear_executed());
    for lun in [8, 31, wlun::BOOT, wlun::RPMB] {
        assert_eq!(
            s.run(path.probe_io(&mut slot, lun)),
            Err(Invalid::Unit(lun).into())
        );
    }
    assert_eq!(
        s.run(path.probe_io(&mut tiny, 0)),
        Err(Invalid::BufferTooSmall {
            need: 260,
            have: 259
        }
        .into())
    );
    assert!(s.with_device(|m, _| m.executed().is_empty()));
    assert_eq!(
        s.run(path.probe_io(&mut slot, 1)),
        Err(Invalid::Unit(1).into())
    );
    assert_eq!(
        s.run(path.probe_io(&mut slot, 0)),
        Err(Fault::Protection {
            lun: 0,
            value: 0xf1
        }
        .into())
    );
    s.with_device(|m, _| {
        assert!(
            m.executed()
                .iter()
                .all(|e| matches!(e, Executed::Query { .. }))
        );
    });
}

#[test]
fn mcq_probe_accepts_upper_lun_and_reads_permanent_media() {
    let mut cfg = ModelConfig {
        lus: 32,
        lu0_blocks: 2,
        ..ModelConfig::mcq()
    };
    cfg.features.write_protect[31] = 2;
    let (s, c, mut qs, mut dev, _, info) = ready_mcq(cfg, 2, 8);
    s.with_device(|m, _| m.lu_mut(31).unwrap().fill(9));
    let mut slot = Slot::new(alloc(&s, 4096));
    let disk = s
        .run(
            c.maintenance(&s, &mut dev, &mut qs[0], &info)
                .unwrap()
                .probe_io(&mut slot, 31),
        )
        .unwrap();
    assert!(disk.protected());
    let mut data = [0; 4096];
    s.run(slot.transfer(
        &c,
        &s,
        &mut qs[1],
        &disk,
        transfer(1, Data::Read(&mut data)),
    ))
    .unwrap();
    assert_eq!(data, [9; 4096]);
}

#[test]
fn cancelled_probe_preserves_the_owning_slot_in_both_phases() {
    use hw::time::us;
    let (s, c, mut q, mut dev, mut tasks, info) = ready(ModelConfig::default());
    let mut slot = Slot::new(alloc(&s, 512));
    let t = s.now();
    s.run(c.read_unit_desc(&s, &mut dev, &mut q, 0)).unwrap();
    let query = s.now().since(t);
    for (pause, device) in [(us(1), true), (query + us(1), false)] {
        let mut path = c.maintenance(&s, &mut dev, &mut q, &info).unwrap();
        assert!(s.run_within(pause, path.probe_io(&mut slot, 0)).is_none());
        assert_eq!(dev.pending().is_some(), device);
        assert_eq!(slot.pending().is_some(), !device);
        if let Some(tag) = slot.pending() {
            s.run(c.abort_task(&s, &mut q, &mut tasks, tag, &mut |_| {}))
                .unwrap();
            slot.retire(&q).unwrap();
        } else {
            s.run(c.clear_device_command(&s, &mut dev, &mut q)).unwrap();
        }
        assert!(q.outstanding().is_empty());
    }
    let mut path = c.maintenance(&s, &mut dev, &mut q, &info).unwrap();
    assert!(s.run(path.probe_io(&mut slot, 0)).unwrap().limits_checked());
    let trace = s.records();
    assert!(
        probe::audit::fences(&trace, ufs::regs::UFS)
            .next()
            .is_none()
    );
    assert!(probe::audit::sync(&trace, ufs::regs::UFS).next().is_none());
}
