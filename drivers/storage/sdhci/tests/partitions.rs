//! eMMC non-user access with independent partition contents and an
//! authenticated partition protocol target behind the SDHCI DMA engine.
mod common;
use common::*;
use hw::{DmaBuffer, Segment};
use rpmb::{Error as Wire, Frame, Medium};
use rpmb_model::fixture_tag;
use sdhci::{
    Error, Fault, Invalid, Unsupported,
    card::{
        erase, io, mmc, ops,
        partition::{self, Area, Transfer},
    },
    wire::{Direction, ext_csd::PartitionArea},
};
use sdhci_model::{CardConfig, FaultRule};

fn partitioned() -> CardConfig {
    CardConfig {
        mmc_part_config: 0x48, // Boot acknowledgement and boot selection must survive.
        mmc_boot_mult: 1,
        mmc_gp_mult: [0, 2, 0, 1],
        mmc_rpmb_mult: 1,
        mmc_enhanced_rpmb: true,
        ..CardConfig::mmc(1024)
    }
}
fn write_frames(counter: u32) -> [Frame; 2] {
    let mut frames = [
        Frame::write(10, 2, counter, &[0xaf; 256]),
        Frame::write(10, 2, counter, &[0xdf; 256]),
    ];
    frames[1].set_mac(&fixture_tag(&frames));
    frames
}
fn user(s: &S, c: &Ctrl) {
    assert!(!c.partition_pending());
    s.with_device(|m, _| assert_eq!(m.card().unwrap().ext_csd()[179], 0x48));
    assert_eq!(card_bytes(s, 0, 2), vec![0; 1024]);
}

#[test]
fn boot_area_reads_are_isolated_and_writes_are_refused() {
    let (s, mut c, card) = emmc_ready(with_card(partitioned()));
    let buf = alloc(&s, 512);
    let segments = [Segment::new(buf.bus_addr(), 512)];
    let mut t = Transfer {
        area: Area::Boot(0),
        direction: Direction::Read,
        lba: 255,
        blocks: 1,
        segments: &segments,
    };
    assert_eq!(
        card.partition(PartitionArea::Boot, 0).unwrap().size,
        128 << 10
    );
    for i in 0..2 {
        s.with_device(|m, _| assert!(m.card_mut().unwrap().load_sector(i + 1, 255, [i + 27; 512])));
        t.area = Area::Boot(i);
        s.run(partition::transfer(&mut c, &s, &card, &t)).unwrap();
        buf.sync_for_cpu(0, 512);
        assert_eq!(read_all(&buf), vec![i + 27; 512]);
        user(&s, &c);
    }
    t.direction = Direction::Write;
    assert_eq!(
        s.run(partition::transfer(&mut c, &s, &card, &t)),
        Err(Unsupported::ReadOnly.into())
    );
    t.area = Area::Boot(2);
    assert_eq!(
        s.run(partition::transfer(&mut c, &s, &card, &t)),
        Err(Unsupported::Partition.into())
    );
}

#[test]
fn provisioned_gp_area_uses_its_own_geometry_and_flushes() {
    let (s, mut c, card) = emmc_ready(with_card(partitioned()));
    let mut src = alloc(&s, 1024);
    let dst = alloc(&s, 1024);
    let expected = fill(&mut src, 17);
    src.sync_for_device(0, 1024);
    let write = [Segment::new(src.bus_addr(), 1024)];
    let read = [Segment::new(dst.bus_addr(), 1024)];
    let t = Transfer {
        area: Area::General(1),
        direction: Direction::Write,
        lba: 2046,
        blocks: 2,
        segments: &write,
    };
    s.run(partition::transfer(&mut c, &s, &card, &t)).unwrap();
    user(&s, &c);
    let t = Transfer {
        direction: Direction::Read,
        segments: &read,
        ..t
    };
    s.run(partition::transfer(&mut c, &s, &card, &t)).unwrap();
    dst.sync_for_cpu(0, 1024);
    assert_eq!(read_all(&dst), expected);
    let t = Transfer {
        area: Area::General(3),
        ..t
    };
    assert_eq!(
        s.run(partition::transfer(&mut c, &s, &card, &t)),
        Err(Invalid::Address.into())
    );
    let t = Transfer { lba: 0, ..t };
    s.run(partition::transfer(&mut c, &s, &card, &t)).unwrap();
    dst.sync_for_cpu(0, 1024);
    assert_eq!(read_all(&dst), vec![0; 1024]);
    user(&s, &c);
}

#[test]
fn validation_precedes_the_partition_switch() {
    let (s, mut c, card) = emmc_ready(with_card(partitioned()));
    let mut b = scratch(&s);
    let mut response = [Frame::EMPTY];
    let count = |s: &S| s.with_device(|m, _| m.card().unwrap().seen[6]);
    let before = count(&s);
    let t = Transfer {
        area: Area::General(3),
        direction: Direction::Write,
        lba: 10,
        blocks: 1,
        segments: &[],
    };
    assert!(matches!(
        s.run(partition::transfer(&mut c, &s, &card, &t)),
        Err(Error::Invalid(Invalid::SegmentsMismatch { .. }))
    ));
    let writes = write_frames(0);
    assert_eq!(
        s.run(partition::route(
            &mut c,
            &s,
            &card,
            &mut b,
            &writes,
            &mut response
        ))
        .err(),
        Some(
            Invalid::BufferTooSmall {
                need: 1024,
                have: 512
            }
            .into()
        )
    );
    let bad = [Frame::read(Medium::Ufs(0), 2, 1, [1; 16])];
    assert_eq!(
        s.run(partition::route(
            &mut c,
            &s,
            &card,
            &mut b,
            &bad,
            &mut response
        ))
        .err(),
        Some(Invalid::Rpmb(Wire::Header).into())
    );
    assert_eq!(count(&s), before);
    user(&s, &c);
}

#[test]
fn cmd23_and_result_read_even_for_single_frame_transfers() {
    let (s, mut c, card) = emmc_ready(with_card(partitioned()));
    assert_eq!(card.rpmb_geometry().unwrap().write, 2);
    let mut b = alloc(&s, 1024);
    let mut response = [Frame::EMPTY];
    s.with_device(|m, _| {
        m.card_mut()
            .unwrap()
            .rpmb_mut()
            .unwrap()
            .set_provider(fixture_tag);
    });
    let writes = write_frames(0);
    let plan = s
        .run(partition::route(
            &mut c,
            &s,
            &card,
            &mut b,
            &writes,
            &mut response,
        ))
        .unwrap();
    assert_eq!(
        plan.verify(&response, |f, tag| fixture_tag(f) == *tag)
            .unwrap()
            .counter,
        Some(1)
    );
    user(&s, &c);
    let mut reply = vec![Frame::EMPTY; 2];
    let read = [Frame::read(Medium::Emmc, 10, 2, [9; 16])];
    let plan = s
        .run(partition::route(
            &mut c, &s, &card, &mut b, &read, &mut reply,
        ))
        .unwrap();
    plan.verify(&reply, |f, tag| fixture_tag(f) == *tag)
        .unwrap();
    assert_eq!(reply[0].data(), &[0xaf; 256]);
    assert_eq!(reply[1].data(), &[0xdf; 256]);
    user(&s, &c);
    let plan = s
        .run(partition::route(
            &mut c,
            &s,
            &card,
            &mut b,
            &writes,
            &mut response,
        ))
        .unwrap();
    assert_eq!(
        plan.verify(&response, |f, tag| fixture_tag(f) == *tag),
        Err(Wire::Device(3))
    );
    s.with_device(|m, _| {
        let target = m.card().unwrap();
        assert_eq!(target.rpmb().unwrap().counter(), 1);
        assert_eq!(
            (target.seen[23], target.seen[25], target.seen[18]),
            (8, 5, 3)
        );
    });
    user(&s, &c);
}

#[test]
fn transport_error_does_not_replay_a_completed_write() {
    let (s, mut c, card) = emmc_ready(with_card(partitioned()));
    let mut b = alloc(&s, 1024);
    let mut response = [Frame::EMPTY];
    s.with_device(|m, _| {
        m.card_mut()
            .unwrap()
            .rpmb_mut()
            .unwrap()
            .set_provider(fixture_tag);
        m.inject(FaultRule {
            opcode: Some(18),
            times: 1,
            fault: sdhci_model::Fault::DataCrc,
        });
    });
    let writes = write_frames(0);
    assert!(matches!(
        s.run(partition::route(
            &mut c,
            &s,
            &card,
            &mut b,
            &writes,
            &mut response
        )),
        Err(Error::Device(Fault::Data(_)))
    ));
    s.with_device(|m, _| {
        let card = m.card().unwrap();
        assert_eq!(card.rpmb().unwrap().counter(), 1);
        assert_eq!(card.seen[25], 2);
    });
    user(&s, &c);
    assert!(c.retune_needed(s.now()));
    let query = [Frame::counter_request([33; 16])];
    let plan = s
        .run(partition::route(
            &mut c,
            &s,
            &card,
            &mut b,
            &query,
            &mut response,
        ))
        .unwrap();
    assert_eq!(
        plan.verify(&response, |f, tag| fixture_tag(f) == *tag)
            .unwrap()
            .counter,
        Some(1)
    );
}

#[test]
fn failed_restoration_blocks_user_io_until_reidentification() {
    let (s, mut c, card) = emmc_ready(with_card(partitioned()));
    let mut b = scratch(&s);
    let seg = [Segment::new(b.bus_addr(), 512)];
    s.with_device(|m, _| m.card_mut().unwrap().reject_partition_restore(true));
    let t = Transfer {
        area: Area::Boot(1),
        direction: Direction::Read,
        lba: 0,
        blocks: 1,
        segments: &seg,
    };
    assert!(matches!(
        s.run(partition::transfer(&mut c, &s, &card, &t)),
        Err(Error::Device(Fault::CardStatus(_)))
    ));
    assert!(c.partition_pending());
    assert_eq!(
        s.run(io::write(&mut c, &s, &card, 0, 1, &seg)),
        Err(Invalid::PartitionState.into())
    );
    let mut progress = erase::Progress::default();
    assert_eq!(
        s.run(erase::execute(
            &mut c,
            &s,
            &card,
            erase::Method::Trim,
            4,
            3,
            &mut progress
        ))
        .err(),
        Some(Invalid::PartitionState.into())
    );
    s.with_device(|m, _| m.card_mut().unwrap().reject_partition_restore(false));
    s.run(ops::power_off(&mut c, &s)).unwrap();
    let card = s.run(mmc::attach(&mut c, &s, &mut b)).unwrap();
    user(&s, &c);
    s.run(io::read(&mut c, &s, &card, 0, 1, &seg)).unwrap();
}

#[test]
fn cancellation_between_select_and_data_never_exposes_the_wrong_area() {
    let cfg = CardConfig {
        switch_busy: ms(10),
        ..partitioned()
    };
    let (s, mut c, card) = emmc_ready(with_card(cfg));
    let b = scratch(&s);
    let seg = [Segment::new(b.bus_addr(), 512)];
    let t = Transfer {
        area: Area::Boot(0),
        direction: Direction::Read,
        lba: 0,
        blocks: 1,
        segments: &seg,
    };
    assert!(
        s.run_within(ms(2), partition::transfer(&mut c, &s, &card, &t))
            .is_none()
    );
    assert!(c.partition_pending());
    assert_eq!(
        s.run(io::read(&mut c, &s, &card, 0, 1, &seg)),
        Err(Invalid::PartitionState.into())
    );
}
