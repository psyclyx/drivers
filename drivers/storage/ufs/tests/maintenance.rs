//! Device maintenance over live DMA query slots. Validate side-effect
//! order and recover from targeted query failures.

mod common;
use common::*;
use ufs::{
    DevQuirks, DeviceInfo, Error, Fault, Invalid, Queue, Unsupported, Wait,
    ctrl::Idn,
    maintenance::{
        ABSOLUTE_BASE, Background, BoosterAction, BoosterControl, BootId, BufferMode, Events,
        FLUSH_THRESHOLD, Resize, ResizeStatus, Rtc, Temperature, Urgency,
    },
    wire::{
        desc::{attr_idn as attr, flag_idn as flag, query_opcode as op, query_result as code},
        power::{Currents, Health, microamps},
    },
};
use ufs_model::{Booster, Executed, Fault as Inject, Features, ModelConfig};

fn capable(features: Features) -> ModelConfig {
    ModelConfig {
        spec_version: 0x410,
        features,
        lu0_blocks: 8,
        ..ModelConfig::default()
    }
}
fn booster(lun: Option<u8>, preserve: bool) -> Features {
    Features {
        booster: Some(Booster {
            lun,
            units: 12,
            preserve,
            resize: true,
        }),
        ..Features::default()
    }
}
fn managed(cfg: ModelConfig) -> (S, Ctrl, List, Dev, DeviceInfo) {
    let mut options = config();
    options.board.write_booster = true;
    let (s, mut c) = world_with(cfg, options);
    let mut list = make_list(&s, &c);
    let mut dev = make_dev(&s, &c);
    let mut tasks = make_tasks(&s, &c);
    let info = bring_up(&s, &mut c, &mut list, &mut dev, &mut tasks);
    (s, c, list, dev, info)
}

fn writes_to_device(s: &S) -> Vec<(u8, u8, u8, u32)> {
    s.with_device(|m, _| {
        m.executed()
            .iter()
            .filter_map(|event| match event {
                Executed::Query { query: x, .. }
                    if matches!(x.opcode, op::SET_FLAG | op::CLEAR_FLAG | op::WRITE_ATTR) =>
                {
                    Some((x.opcode, x.idn, x.index, x.value))
                }
                _ => None,
            })
            .collect()
    })
}

#[test]
fn current_selection_checks_every_rail_even_for_nonmonotonic_tables() {
    assert_eq!(
        [
            microamps(999),
            microamps(1023),
            microamps(0x4001),
            microamps(0x8001),
            microamps(0xc001)
        ],
        [1, 2, 1, 1000, 1_000_000]
    );
    let mut raw = [[0x8001; 16]; 3];
    raw[0][15] = 0x8003;
    raw[1][14] = 0x8004;
    raw[2][13] = 0x8005;
    raw[0][12] = 0x8002;
    let (s, c, mut q, mut dev, info) = managed(capable(Features {
        power: Some(Box::new(raw)),
        health: [2, 4, 8, 11],
        ..Features::default()
    }));
    let mut path = c.maintenance(&s, &mut dev, &mut q, &info).unwrap();
    let limits = Currents {
        vcc: 2000,
        vccq: 3000,
        vccq2: 4000,
    };
    let level = s.run(path.set_active_icc(limits)).unwrap();
    assert_eq!(level.level, 12);
    assert_eq!(
        level.current,
        Currents {
            vcc: 2000,
            vccq: 1000,
            vccq2: 1000
        }
    );
    assert_eq!(
        s.run(path.set_active_icc(Currents::default())),
        Err(Error::Unsupported(Unsupported::Icc))
    );
    s.with_device(|m, _| assert_eq!(m.attr(attr::ACTIVE_ICC_LVL), 12));
    assert_eq!(
        s.run(path.health()),
        Ok(Health {
            pre_eol: 2,
            lifetime_a: 4,
            lifetime_b: 8,
            vendor_24: Some(11)
        })
    );
}

#[test]
fn incomplete_typed_descriptors_and_wrong_query_echo_are_rejected() {
    let (s, c, mut q, mut dev, _, _) = ready(ModelConfig::default());
    s.with_device(|m, _| m.inject(Inject::BadQueryEcho));
    assert_eq!(
        s.run(c.read_device_desc(&s, &mut dev, &mut q)),
        Err(Error::Device(Fault::QueryEcho))
    );
    for n in [0, 1, 8, 0x24, 0x55, 0x58] {
        s.with_device(|m, _| m.inject(Inject::ShortDescriptor(n)));
        assert!(matches!(
            s.run(c.read_device_desc(&s, &mut dev, &mut q)),
            Err(Error::Device(Fault::Descriptor(_)))
        ));
        assert_eq!(dev.pending(), None);
    }
    assert!(s.run(c.read_device_desc(&s, &mut dev, &mut q)).is_ok());
}

#[test]
fn event_activation_and_readback_preserve_unrelated_bits() {
    let (s, c, mut q, mut dev, info) = managed(capable(Features {
        extended: 0x1030,
        ..Features::default()
    }));
    let sensors = Events::temperatures(&info);
    let device = Events::device_level(&info);
    assert_eq!(sensors, Events::HIGH_TEMP | Events::LOW_TEMP);
    assert_eq!(device, Events::DEVICE);
    s.with_device(|m, _| {
        assert!(m.set_attribute(attr::EE_CONTROL, 0x2450_1000));
        assert!(m.set_attribute(attr::EE_STATUS, 0x8c));
        assert!(m.set_attribute(attr::DEV_LVL_EXCEPTION_ID, 0x4030));
        assert!(m.set_attribute(attr::CASE_ROUGH_TEMP, 111));
        assert!(m.set_attribute(attr::LOW_TEMP_BOUND, 68));
    });
    let mut path = c.maintenance(&s, &mut dev, &mut q, &info).unwrap();
    assert_eq!(
        s.run(path.set_events(sensors, sensors)),
        Err(Error::Invalid(Invalid::EventMask))
    );
    assert_eq!(
        s.run(path.set_events(sensors | device, Events::NONE)),
        Ok(Events(0x1098))
    );
    let e = s.run(path.exceptions()).unwrap();
    assert_eq!(e.active(), Events::HIGH_TEMP | Events::DEVICE);
    assert_eq!(s.run(path.exception_id()), Ok(Some(0x4030)));
    assert_eq!(s.run(path.temperature(Temperature::Case)), Ok(Some(31_000)));
    assert_eq!(s.run(path.temperature(Temperature::Low)), Ok(Some(-12_000)));
    assert_eq!(s.run(path.temperature(Temperature::High)), Ok(None));
    s.with_device(|m, _| assert_eq!(m.attr(attr::EE_CONTROL), 0x2450_1098));
    let tag = q.reserve().unwrap();
    q.issue(&s, tag, 0, &scsi::Command::test_unit_ready(), false, &[])
        .unwrap();
    assert!(
        wait_tag(&s, &mut q, tag, ms(1))
            .unwrap()
            .header
            .exception_event()
    );
}

#[test]
fn auto_bkops_transitions_never_leave_a_notification_gap() {
    let (s, c, mut q, mut dev, info) = managed(capable(Features::default()));
    s.with_device(|m, _| {
        m.clear_executed();
        assert!(m.set_attribute(attr::EE_CONTROL, 0x104));
        assert!(m.set_attribute(attr::BKOPS_STATUS, 1));
    });
    let mut state = Background::default();
    let mut path = c.maintenance(&s, &mut dev, &mut q, &info).unwrap();
    assert_eq!(
        s.run(path.service_bkops(&mut state, Events::URGENT_BKOPS)),
        Ok(true)
    );
    assert_eq!(state.threshold(), Urgency::NonCritical);
    assert_eq!(
        writes_to_device(&s),
        [
            (op::SET_FLAG, flag::BKOPS_EN, 0, 0),
            (op::WRITE_ATTR, attr::EE_CONTROL, 0, 0x100)
        ]
    );
    s.with_device(|m, _| m.clear_executed());
    assert_eq!(
        s.run(path.service_bkops(&mut state, Events::NONE)),
        Ok(true)
    );
    assert_eq!(writes_to_device(&s), []);
    s.with_device(|m, _| {
        assert!(m.set_attribute(attr::BKOPS_STATUS, 0));
        m.inject(Inject::RejectQuery {
            opcode: op::CLEAR_FLAG,
            idn: flag::BKOPS_EN,
            response: code::INVALID_IDN,
        });
    });
    assert!(s.run(path.service_bkops(&mut state, Events::NONE)).is_err());
    assert_eq!(
        writes_to_device(&s),
        [
            (op::WRITE_ATTR, attr::EE_CONTROL, 0, 0x104),
            (op::CLEAR_FLAG, flag::BKOPS_EN, 0, 0)
        ]
    );
    s.with_device(|m, _| {
        assert_eq!(m.attr(attr::EE_CONTROL), 0x104);
        assert!(m.flag(flag::BKOPS_EN));
    });
    assert_eq!(
        s.run(path.service_bkops(&mut state, Events::NONE)),
        Ok(false)
    );
    assert_eq!(state, Background::default());
    s.with_device(|m, _| assert!(m.set_attribute(attr::BKOPS_STATUS, 4)));
    assert!(matches!(
        s.run(path.urgency()),
        Err(Error::Device(Fault::Attribute { value: 4, .. }))
    ));
}

#[test]
fn ambiguous_relative_time_update_cannot_be_replayed() {
    let (s, c, mut q, mut dev, info) = managed(capable(Features::default()));
    let mut clock = Rtc::relative_since(100);
    let mut path = c.maintenance(&s, &mut dev, &mut q, &info).unwrap();
    assert_eq!(
        s.run(path.update_rtc(&mut clock, 98)),
        Err(Error::Invalid(Invalid::Rtc))
    );
    assert_eq!(s.run(path.update_rtc(&mut clock, 105)), Ok(5));
    s.with_device(|m, _| assert!(m.set_device_flag(flag::BUSY_RTC, true)));
    assert_eq!(
        s.run(path.update_rtc(&mut clock, 110)),
        Err(Error::Device(Fault::Busy))
    );
    assert_eq!(clock.baseline(), Some(105));
    s.with_device(|m, _| {
        assert!(m.set_device_flag(flag::BUSY_RTC, false));
        m.inject(Inject::LoseAttributeAck(attr::SECONDS_PASSED));
        m.clear_executed();
    });
    assert!(matches!(
        s.run(path.update_rtc(&mut clock, 117)),
        Err(Error::Timeout {
            waiting_for: Wait::DeviceCommand { .. },
            ..
        })
    ));
    assert_eq!(clock.baseline(), None);
    assert_eq!(
        s.run(path.update_rtc(&mut clock, 121)),
        Err(Error::Device(Fault::RtcAmbiguous))
    );
    assert_eq!(
        writes_to_device(&s),
        [(op::WRITE_ATTR, attr::SECONDS_PASSED, 0, 12)]
    );
    s.with_device(|m, _| assert_eq!(m.rtc_seconds(), 17));
    let mut resolved = Rtc::relative_since(117);
    assert_eq!(s.run(path.update_rtc(&mut resolved, 120)), Ok(3));
    s.with_device(|m, _| assert_eq!(m.rtc_seconds(), 20));
}

#[test]
fn absolute_time_and_quad_word_use_distinct_epochs_and_widths() {
    let (s, c, mut q, mut dev, mut info) = managed(capable(Features {
        rtc: 0x200,
        ..Features::default()
    }));
    let mut clock = Rtc::new(&info);
    let mut path = c.maintenance(&s, &mut dev, &mut q, &info).unwrap();
    assert_eq!(clock.baseline(), Some(ABSOLUTE_BASE));
    for t in [42, 90] {
        assert_eq!(
            s.run(path.update_rtc(&mut clock, ABSOLUTE_BASE + t)),
            Ok(t as u32)
        );
    }
    assert_eq!(clock.baseline(), Some(ABSOLUTE_BASE));
    assert_eq!(
        clock.interval(ABSOLUTE_BASE + (1 << 32)),
        Err(Error::Invalid(Invalid::Rtc))
    );
    let ns = 0xfedc_ba98_7654_3210;
    s.run(path.set_timestamp(ns)).unwrap();
    s.with_device(|m, _| {
        assert_eq!(m.rtc_seconds(), 90);
        assert_eq!(m.timestamp(), ns);
    });
    assert_eq!(
        s.run(c.query_attr_qword(&s, &mut dev, &mut q, Idn::new(attr::TIMESTAMP), None)),
        Ok(ns)
    );
    info.quirks |= DevQuirks::NO_TIMESTAMP_SUPPORT;
    let mut path = c.maintenance(&s, &mut dev, &mut q, &info).unwrap();
    assert_eq!(
        s.run(path.set_timestamp(0)),
        Err(Error::Unsupported(Unsupported::Timestamp))
    );
    s.with_device(|m, _| assert_eq!(m.timestamp(), ns));
}

const ON: BoosterControl = BoosterControl::Enabled {
    manual: true,
    hibern8: true,
};

#[test]
fn dedicated_buffer_uses_its_lu_for_every_flag_and_attribute() {
    let (s, c, mut q, mut dev, info) = managed(ModelConfig {
        lus: 4,
        ..capable(booster(Some(3), true))
    });
    let mut path = c.maintenance(&s, &mut dev, &mut q, &info).unwrap();
    let buffer = s.run(path.write_booster()).unwrap().unwrap();
    assert_eq!(buffer.mode(), BufferMode::Dedicated(3));
    assert_eq!(buffer.units(), 12);
    assert!(buffer.preserve() && buffer.resizable());
    s.with_device(|m, _| m.clear_executed());
    s.run(path.set_booster(buffer, ON)).unwrap();
    let status = s.run(path.booster_status(buffer)).unwrap();
    assert!(status.enabled && status.hibern8 && status.manual.unwrap());
    assert_eq!((status.current_units, status.available), (12, 10));
    assert_eq!(
        s.run(path.service_booster(buffer, FLUSH_THRESHOLD)),
        Ok(BoosterAction::Idle)
    );
    s.with_device(|m, _| {
        assert!(m.set_attribute(attr::AVAIL_WB_BUFF_SIZE, 3));
        assert!(m.set_attribute(attr::WB_BUF_RESIZE_HINT, 2));
    });
    assert_eq!(
        s.run(path.service_booster(buffer, FLUSH_THRESHOLD)),
        Ok(BoosterAction::Flush)
    );
    s.with_device(|m, _| assert!(m.set_attribute(attr::CURR_WB_BUFF_SIZE, 0)));
    assert_eq!(
        s.run(path.service_booster(buffer, FLUSH_THRESHOLD)),
        Ok(BoosterAction::Idle)
    );
    assert_eq!(
        s.run(path.resize_status(buffer)),
        Ok((Resize::Increase, ResizeStatus::Idle))
    );
    s.run(path.request_resize(buffer, Resize::Increase))
        .unwrap();
    assert_eq!(
        s.run(path.request_resize(buffer, Resize::Increase)),
        Err(Error::Device(Fault::Busy))
    );
    s.with_device(|m, _| assert!(m.set_attribute(attr::WB_BUF_RESIZE_STATUS, 2)));
    assert_eq!(
        s.run(path.resize_status(buffer)),
        Ok((Resize::Increase, ResizeStatus::Success))
    );
    s.with_device(|m, _| {
        for e in m.executed() {
            if let Executed::Query { query, .. } = e {
                assert_eq!(query.index, 3);
            }
        }
    });
}

#[test]
fn shared_buffer_wear_out_clears_flush_flags_then_enable() {
    let (s, c, mut q, mut dev, info) = managed(capable(booster(None, false)));
    let mut path = c.maintenance(&s, &mut dev, &mut q, &info).unwrap();
    let buffer = s.run(path.write_booster()).unwrap().unwrap();
    assert_eq!(buffer.mode(), BufferMode::Shared);
    s.run(path.set_booster(buffer, ON)).unwrap();
    for (n, expected) in [
        (2, BoosterAction::Idle),
        (1, BoosterAction::Flush),
        (0, BoosterAction::Flush),
    ] {
        s.with_device(|m, _| assert!(m.set_attribute(attr::AVAIL_WB_BUFF_SIZE, n)));
        assert_eq!(
            s.run(path.service_booster(buffer, FLUSH_THRESHOLD)),
            Ok(expected)
        );
    }
    s.with_device(|m, _| {
        assert!(m.set_attribute(attr::WB_BUFF_LIFE_TIME_EST, 11));
        m.clear_executed();
    });
    assert_eq!(
        s.run(path.service_booster(buffer, FLUSH_THRESHOLD)),
        Ok(BoosterAction::Worn)
    );
    assert_eq!(
        writes_to_device(&s),
        [
            (op::CLEAR_FLAG, flag::WB_BUFF_FLUSH_EN, 0, 0),
            (op::CLEAR_FLAG, flag::WB_BUFF_FLUSH_DURING_HIBERN8, 0, 0),
            (op::CLEAR_FLAG, flag::WB_EN, 0, 0),
        ]
    );
    assert_eq!(
        s.run(path.set_booster(buffer, ON)),
        Err(Error::Device(Fault::BoosterWorn))
    );
    let status = s.run(path.booster_status(buffer)).unwrap();
    assert!(!status.enabled && !status.hibern8 && !status.manual.unwrap());
}

#[test]
fn version_quirk_and_host_capability_are_independent() {
    let (s, c, mut q, mut dev, _, mut info) = ready(ModelConfig {
        spec_version: 0x300,
        features: booster(None, false),
        ..ModelConfig::default()
    });
    let mut path = c.maintenance(&s, &mut dev, &mut q, &info).unwrap();
    assert_eq!(s.run(path.write_booster()), Ok(None));
    info.quirks |= DevQuirks::SUPPORT_EXTENDED_FEATURES;
    let mut path = c.maintenance(&s, &mut dev, &mut q, &info).unwrap();
    let buffer = s.run(path.write_booster()).unwrap().unwrap();
    assert_eq!(
        s.run(path.set_booster(buffer, ON)),
        Err(Error::Unsupported(Unsupported::WriteBooster))
    );
    let (s, c, mut q, mut dev, info) = managed(ModelConfig {
        spec_version: 0x220,
        features: booster(None, false),
        ..ModelConfig::default()
    });
    let mut path = c.maintenance(&s, &mut dev, &mut q, &info).unwrap();
    let buffer = s.run(path.write_booster()).unwrap().unwrap();
    assert_eq!(s.run(path.set_booster(buffer, ON)), Ok(()));
}

fn bootable(selected: u8, assignments: &[(u8, u8)]) -> ModelConfig {
    let mut boot = ufs_model::Boot {
        selected,
        ..ufs_model::Boot::default()
    };
    for &(lun, id) in assignments {
        boot.ids[usize::from(lun)] = id;
    }
    ModelConfig {
        features: Features {
            boot: Some(boot),
            ..Features::default()
        },
        lus: 21,
        lu0_blocks: 2,
        ..ModelConfig::default()
    }
}

#[test]
fn boot_selection_is_index_zero_and_does_not_assume_lu_numbers() {
    let (s, c, mut q, mut dev, info) = managed(bootable(1, &[(20, 1), (0, 2)]));
    s.with_device(|m, _| m.clear_executed());
    let mut path = c.maintenance(&s, &mut dev, &mut q, &info).unwrap();
    let boot = s.run(path.boot_luns()).unwrap().unwrap();
    assert_eq!(boot.active().unwrap().unit_index, 20);
    assert_eq!(boot.unit(BootId::B).unwrap().unit_index, 0);
    assert_eq!(
        s.run(path.select_boot(None, BootId::B)),
        Err(Error::Invalid(Invalid::BootSelection))
    );
    let prior = boot.selected();
    assert_eq!(
        s.run(path.select_boot(prior, BootId::A))
            .unwrap()
            .unit_index,
        20
    );
    assert_eq!(writes_to_device(&s), []);
    let next = s.run(path.select_boot(prior, BootId::B)).unwrap();
    assert_eq!(next.unit_index, 0);
    assert_eq!(
        s.run(path.boot_luns()).unwrap().unwrap().active(),
        Some(&next)
    );
    assert_eq!(
        writes_to_device(&s),
        [(op::WRITE_ATTR, attr::BOOT_LU_EN, 0, 2)]
    );
}

#[test]
fn boot_disabled_unprovisioned_and_ambiguous_are_distinct() {
    let (s, c, mut q, mut dev, info) = managed(ModelConfig::default());
    s.with_device(|m, _| m.clear_executed());
    let mut path = c.maintenance(&s, &mut dev, &mut q, &info).unwrap();
    assert_eq!(s.run(path.boot_luns()), Ok(None));
    assert_eq!(
        s.run(path.select_boot(None, BootId::B)),
        Err(Error::Unsupported(Unsupported::Boot))
    );
    assert!(s.with_device(|m, _| m.executed().is_empty()));

    let (s, c, mut q, mut dev, info) = managed(bootable(0, &[(3, 2), (22, 1)]));
    let mut path = c.maintenance(&s, &mut dev, &mut q, &info).unwrap();
    let map = s.run(path.boot_luns()).unwrap().unwrap();
    assert_eq!(map.active(), None);
    assert_eq!(map.unit(BootId::A), None);
    assert_eq!(
        s.run(path.select_boot(None, BootId::A)),
        Err(Error::Unsupported(Unsupported::Boot))
    );
    assert_eq!(
        s.run(path.select_boot(None, BootId::B)).unwrap().unit_index,
        3
    );
    for ids in [&[(0, 1), (4, 1)], &[(2, 2), (4, 0)], &[(2, 1), (4, 3)]] {
        let (s, c, mut q, mut dev, info) = managed(bootable(1, ids));
        s.with_device(|m, _| m.clear_executed());
        let mut path = c.maintenance(&s, &mut dev, &mut q, &info).unwrap();
        assert_eq!(
            s.run(path.select_boot(Some(BootId::A), BootId::B)),
            Err(Error::Device(Fault::BootConfiguration))
        );
        assert_eq!(writes_to_device(&s), []);
    }
}

#[test]
fn boot_selector_requires_a_drained_queue_and_readback() {
    let (s, c, mut q, mut dev, info) = managed(bootable(1, &[(1, 1), (5, 2)]));
    let tag = q.reserve().unwrap();
    q.issue(&s, tag, 0, &scsi::Command::test_unit_ready(), false, &[])
        .unwrap();
    let prior = Some(BootId::A);
    let mut path = c.maintenance(&s, &mut dev, &mut q, &info).unwrap();
    assert_eq!(
        s.run(path.select_boot(prior, BootId::B)),
        Err(Error::Device(Fault::Busy))
    );
    wait_tag(&s, &mut q, tag, ms(1)).unwrap();
    let mut path = c.maintenance(&s, &mut dev, &mut q, &info).unwrap();
    s.with_device(|m, _| {
        m.clear_executed();
        assert!(m.set_attribute(attr::BOOT_LU_EN, 0x101));
    });
    assert_eq!(
        s.run(path.select_boot(prior, BootId::B)),
        Err(Error::Device(Fault::Attribute {
            idn: 0,
            value: 0x101
        }))
    );
    assert_eq!(writes_to_device(&s), []);
    s.with_device(|m, _| {
        assert!(m.set_attribute(attr::BOOT_LU_EN, 1));
        m.inject(Inject::IgnoreAttributeWrite(attr::BOOT_LU_EN));
    });
    assert_eq!(
        s.run(path.select_boot(prior, BootId::B)),
        Err(Error::Device(Fault::BootReadback {
            requested: 2,
            observed: 1
        }))
    );
    assert_eq!(
        writes_to_device(&s),
        [(op::WRITE_ATTR, attr::BOOT_LU_EN, 0, 2)]
    );
}

#[test]
fn boot_write_lost_ack_requires_fresh_discovery() {
    let (s, c, mut q, mut dev, info) = managed(bootable(2, &[(15, 1), (1, 2)]));
    let mut path = c.maintenance(&s, &mut dev, &mut q, &info).unwrap();
    s.with_device(|m, _| {
        m.clear_executed();
        m.inject(Inject::LoseAttributeAck(attr::BOOT_LU_EN));
    });
    assert!(matches!(
        s.run(path.select_boot(Some(BootId::B), BootId::A)),
        Err(Error::Timeout {
            waiting_for: Wait::DeviceCommand { .. },
            ..
        })
    ));
    assert_eq!(
        s.run(path.boot_luns()).unwrap().unwrap().selected(),
        Some(BootId::A)
    );
    assert_eq!(
        writes_to_device(&s),
        [(op::WRITE_ATTR, attr::BOOT_LU_EN, 0, 1)]
    );
}
