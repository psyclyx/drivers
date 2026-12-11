//! When UAS is not used: a host without streams, a device without
//! streams, `IGNORE_UAS`, missing Pipe Usage descriptors (and the
//! fixed-order fallback), a UAS-only interface with nothing to fall back
//! to. The Bulk-Only fallback is driven end to end on altsetting 0.

#![allow(clippy::many_single_char_names)]

mod common;

use common::*;
use hw::{DmaBuffer, Segment};
use scsi::Command;
use usb::wire::ch9::Speed;
use usb::{BulkOnly, Data, HostController};
use usb_model::uas::UasConfig;
use usb_model::{ModelConfig, ModelHost};
use usb_uas::detect::PipeSource;
use usb_uas::{Bound, Config, Decline, Error, UasFlags};

fn inquiry_over_bot<HC: HostController>(w: &mut World<HC>, mut bo: BulkOnly) {
    let sim = w.sim.clone();
    let dev = w.device();
    let mut iobuf = w.alloc(BulkOnly::IOBUF_SIZE);
    let data = w.alloc(36);
    let s = sim
        .run(bo.command(
            &mut w.host,
            &sim,
            &w.usb,
            &dev,
            &mut iobuf,
            0,
            Command::inquiry(36).cdb.as_bytes(),
            Data::In(Segment::new(data.bus_addr(), 36)),
        ))
        .unwrap();
    assert_eq!(s.transferred, 36);
    assert_eq!(&bytes(&data, 36)[8..16], b"PUREUAS ");
    assert_eq!(w.disk(|d| (d.alt, d.bot_commands)), (0, 1));
}

#[test]
fn host_without_streams_falls_back_to_bulk_only() {
    let mut w = world_with(
        ModelConfig::default(),
        Speed::Super,
        UasConfig::default(),
        NoStreams,
    );
    w.bring_up().unwrap();
    let b = w.bind::<32>(Config::LINUX).unwrap();
    let Bound::BulkOnly(bo, why) = b else {
        panic!("{b:?}")
    };
    assert_eq!(why, Decline::NoStreams);
    // It tried UAS first, then went back to altsetting 0.
    let sets: Vec<u16> = w.model.with(|m, _| {
        m.device_mut(5)
            .unwrap()
            .requests
            .iter()
            .filter(|r| r.request == 0x0b)
            .map(|r| r.value)
            .collect()
    });
    assert_eq!(sets, vec![1, 0]);
    inquiry_over_bot(&mut w, bo);
}

#[test]
fn device_without_streams_falls_back_too() {
    let mut w = world(
        Speed::Super,
        UasConfig {
            max_streams_exp: 0,
            ..UasConfig::default()
        },
    );
    w.bring_up().unwrap();
    let b = w.bind::<32>(Config::LINUX).unwrap();
    assert!(matches!(b, Bound::BulkOnly(_, Decline::NoStreams)), "{b:?}");
    let Bound::BulkOnly(bo, _) = b else {
        unreachable!()
    };
    inquiry_over_bot(&mut w, bo);
}

#[test]
fn ignore_uas_quirk_binds_bulk_only_without_touching_altsettings() {
    let mut w = world(Speed::Super, UasConfig::default());
    w.bring_up().unwrap();
    let b = w
        .bind::<32>(Config {
            flags: UasFlags::IGNORE_UAS,
            ..Config::LINUX
        })
        .unwrap();
    let Bound::BulkOnly(bo, why) = b else {
        panic!("{b:?}")
    };
    assert_eq!(why, Decline::IgnoreUas);
    assert!(w.model.with(|m, _| {
        !m.device_mut(5)
            .unwrap()
            .requests
            .iter()
            .any(|r| r.request == 0x0b)
    }));
    inquiry_over_bot(&mut w, bo);
    // Config::for_usb picks the flags from unusual_uas.h.
    assert_eq!(
        Config::for_usb(0x0781, 0x55e8, 0x0100).flags,
        UasFlags::IGNORE_UAS
    );
}

#[test]
fn missing_pipe_usage_uses_fixed_order_only_when_asked() {
    let mc = UasConfig {
        pipe_usage: false,
        ..UasConfig::default()
    };
    let mut w = world(Speed::Super, mc.clone());
    w.bring_up().unwrap();
    let b = w.bind::<32>(Config::LINUX).unwrap();
    assert!(matches!(b, Bound::BulkOnly(_, Decline::NoPipes)), "{b:?}");

    let mut w = world(Speed::Super, mc);
    let mut u = w.uas::<32>(Config {
        fixed_order_fallback: true,
        ..Config::LINUX
    });
    assert_eq!(u.interface().source, PipeSource::FixedOrder);
    assert_eq!(u.interface().pipes.addresses(), [0x01, 0x81, 0x82, 0x02]);
    let mut io = w.alloc(usb_uas::Uas::<32>::IOBUF_SIZE);
    let buf = w.alloc(512);
    let f = w
        .command(
            &mut u,
            &mut io,
            &req(&Command::read10(12, 1, false, 512), &buf),
        )
        .unwrap();
    assert!(f.is_good());
    assert!(bytes(&buf, 512).iter().all(|&x| x == 12));
}

#[test]
fn uas_only_interface_binds_at_altsetting_zero_or_not_at_all() {
    let mc = UasConfig {
        bot_alt: false,
        ..UasConfig::default()
    };
    let mut w = world(Speed::High, mc.clone());
    let mut u = w.uas::<32>(Config::LINUX);
    assert_eq!(u.interface().alt, 0);
    let mut io = w.alloc(usb_uas::Uas::<32>::IOBUF_SIZE);
    let buf = w.alloc(36);
    assert!(
        w.command(&mut u, &mut io, &req(&Command::inquiry(36), &buf))
            .unwrap()
            .is_good()
    );

    let mut w: World<ModelHost> = world(Speed::High, mc);
    w.bring_up().unwrap();
    let r = w.bind::<32>(Config {
        flags: UasFlags::IGNORE_UAS,
        ..Config::LINUX
    });
    assert_eq!(
        r,
        Err(Error::Unsupported(usb_uas::Unsupported::Declined(Some(
            Decline::IgnoreUas
        ))))
    );
}
