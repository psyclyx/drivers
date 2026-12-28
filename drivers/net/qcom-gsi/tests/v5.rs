//! GSI 5.x register layout, the generation used by IPA 5.0 to 5.5.
mod common;
use common::{bytes, config, ring};
use hw::{DmaBuffer, Segment, time::ms};
use probe::{Faulty, Removal, audit};
use qcom_gsi::{
    Buffers, Channel, ChannelKind, Controller, Error, EventRing, Invalid, Offload, Part, Prefetch,
    Queues, Remote, RemoteOp, RemoteReply, RingBuffers, Slot, Version,
    offload::{Link, Peer, Wdi2, Xdci},
    regs::{
        self,
        v5::{self, GSI5},
    },
};
use qcom_gsi_model::{Model, ModelConfig};
use sim::{DMA_BASE, Sim};
fn device(enabled: bool) -> Sim<Model> {
    Sim::new(
        Model::v5(ModelConfig {
            enabled,
            channels: 26,
            events: 27,
            ..ModelConfig::default()
        }),
        DMA_BASE,
    )
}
fn controller(s: &Sim<Model>) -> common::Ap {
    let mut c = Controller::versioned(s.mmio(), config(), Version::V5);
    s.run(c.handoff(s)).unwrap();
    c
}
fn run(plan: &Removal) -> (Sim<Model>, Result<(), Error>) {
    let s = device(false);
    let mmio = Faulty::new(s.mmio(), plan);
    let result = s
        .run_within(ms(100), async {
            let mut c = Controller::versioned(&mmio, config(), Version::V5);
            c.prepare(&s, 0x4_0000)?;
            c.enable(&s)?;
            let caps = c.handoff(&s).await?;
            assert_eq!((caps.channels, caps.events), (26, 27));
            c.remote(&s, Remote::new(1, 12, RemoteOp::Allocate)).await?;
            let mut rx = [Slot::new(); 8];
            let mut tx = [Slot::new(); 8];
            let mut coal = [Slot::new(); 8];
            let mut q = Queues::versioned(
                &mmio,
                EventRing::new(20),
                Buffers {
                    events: s.alloc(512, 512),
                    update: Some(s.alloc(8, 8)),
                    channels: [
                        ring(&s, 1, ChannelKind::Receive, &mut rx),
                        ring(&s, 25, ChannelKind::Transmit, &mut tx),
                        ring(&s, 4, ChannelKind::Coalescing, &mut coal),
                    ],
                },
                Version::V5,
            )?;
            q.low_latency(1)?;
            c.setup(&s, &mut q).await?;
            c.start(&s, &mut q).await?;
            let output = bytes(&s, b"frame");
            let input = s.alloc(16, 16);
            input.sync_for_device(0, 16);
            q.submit(
                &s,
                2,
                &[Part::Data(Segment::new(input.bus_addr(), 16))],
                7,
                true,
            )?;
            q.submit(&s, 1, &[Part::Data(output)], 8, true)?;
            c.service()?;
            s.with_device(|m, cx| {
                if let Some(packet) = m.tx.pop_front() {
                    assert!(m.deliver(cx, 4, 0, &packet.packet, 0));
                }
            });
            c.service()?;
            let mut lanes = 0;
            let count = q.drain(&s, 8, |done| {
                assert!(done.code.success());
                lanes |= 1u32 << done.transaction.channel;
            })?;
            c.stop(&s, &mut q).await?;
            c.start(&s, &mut q).await?;
            c.release(&s, &mut q).await?;
            c.remote(&s, Remote::new(1, 12, RemoteOp::Halt)).await?;
            c.shutdown(&s)?;
            assert_eq!((count, lanes), (2, 1 << 25 | 1 << 4));
            Ok(())
        })
        .expect("bounded GSI shutdown");
    (s, result)
}
#[test]
fn duplex_with_removal_at_every_access() {
    let plan = Removal::after(u64::MAX);
    let (s, r) = run(&plan);
    r.unwrap();
    let trace = s.records();
    assert_eq!(audit::fences(&trace, GSI5).next(), None);
    assert_eq!(audit::sync(&trace, GSI5).next(), None);
    s.with_device(|m, _| {
        assert_eq!(m.wide(v5::IRAM_PTR_INT_NOTIFY_MCS), Some(19));
        assert_eq!(m.get(regs::IRAM_PTR_MSI_DB), 18);
        assert_eq!(m.get(regs::GSI_PERIPH_BASE_ADDR_LSB), 0x4_0000);
        assert_eq!(m.wide(v5::CNTXT_MSI_BASE_LSB), Some(0));
        assert_eq!(m.wide(v5::CNTXT_INTSET), Some(1));
    });
    println!("duplex removal over {} accesses", plan.accesses());
    assert!(plan.accesses() > 200);
    for k in 0..=plan.accesses() {
        let lost = Removal::after(k);
        match run(&lost).1 {
            Ok(()) => assert_eq!(lost.lost_reads(), 0, "after {k}"),
            Err(e) => assert_eq!(e, Error::Gone, "after {k}"),
        }
    }
}
#[test]
fn context_words_use_the_wider_fields() {
    let s = device(true);
    let mut c = controller(&s);
    let mut slots = [Slot::new(); 128];
    let ring = RingBuffers {
        // IPA 5.5 APPS_WAN_PROD.
        channel: Channel::new(11, ChannelKind::Transmit, 25).managed(Prefetch::Smart, 3),
        ring: s.alloc(2048, 2048),
        slots: &mut slots,
    };
    let base = ring.ring.bus_addr();
    let mut q = Queues::versioned(
        s.mmio(),
        EventRing::new(26),
        Buffers {
            events: s.alloc(1024, 1024),
            update: None,
            channels: [ring],
        },
        Version::V5,
    )
    .unwrap();
    s.run(c.setup(&s, &mut q)).unwrap();
    s.with_device(|m, _| {
        let at = |r: hw::Reg<u32>| m.wide(r.at(11, 128)).unwrap();
        // GPI out of memory, sixteen byte elements, no state from the host.
        assert_eq!(at(v5::CH_C_CNTXT_0), 0x1000_0082);
        assert_eq!(at(v5::CH_C_CNTXT_1), 26 << 24 | 2048);
        assert_eq!(at(v5::CH_C_CNTXT_2), base.0 as u32);
        assert_eq!(at(v5::CH_C_QOS), 1 | 2 << 10 | 3 << 16 | 1 << 24);
        let ev = |r: hw::Reg<u32>| m.wide(r.at(26, 128)).unwrap();
        assert_eq!(ev(v5::EV_CH_E_CNTXT_0), 0x1000_0082);
        assert_eq!(ev(v5::EV_CH_E_CNTXT_1), 1024);
        assert_eq!(ev(v5::EV_CH_E_CNTXT_8), 32 | 1 << 16);
    });
    q.low_latency(0).unwrap();
    assert_eq!(q.low_latency(1), Err(Invalid::Index.into()));
    s.run(c.reset(&s, &mut q)).unwrap();
    s.with_device(|m, _| {
        assert_eq!(m.wide(v5::CH_C_QOS.at(11, 128)).unwrap() >> 25, 1);
    });
}
#[test]
fn generic_command_fields_and_limits() {
    let s = device(true);
    let mut c = controller(&s);
    let mut r = Remote::new(1, 25, RemoteOp::QueryFlow);
    r.secondary = true;
    assert!(matches!(s.run(c.remote(&s, r)), Ok(RemoteReply::Flow(_))));
    s.with_device(|m, _| {
        assert_eq!(
            m.wide(v5::GENERIC_CMD),
            Some(5 | 25 << 5 | 1 << 13 | 1 << 24)
        );
    });
    assert_eq!(
        c.submit_remote(&s, Remote::new(1, 26, RemoteOp::Halt)),
        Err(Invalid::Index.into())
    );
    c.shutdown(&s).unwrap();
}
#[test]
fn generations_do_not_mix() {
    let s = device(true);
    let mut c = controller(&s);
    assert_eq!(c.version(), Version::V5);
    let mut slots = [Slot::new(); 8];
    let buffers = Buffers {
        events: s.alloc(128, 128),
        update: None,
        channels: [ring(&s, 3, ChannelKind::Transmit, &mut slots)],
    };
    let mut q = Queues::new(s.mmio(), EventRing::new(1), buffers).unwrap();
    assert_eq!(q.low_latency(0), Err(Invalid::Protocol.into()));
    assert_eq!(s.run(c.setup(&s, &mut q)), Err(Invalid::Protocol.into()));
    let link = Link {
        channel: 6,
        event: 6,
        prefetch: Prefetch::Free,
        threshold: 3,
    };
    let trbs = s.alloc(256, 256);
    let mut usb = Offload::new(
        link,
        Peer::Usb(Xdci {
            trbs: Segment::new(trbs.bus_addr(), 256),
            producer: true,
            command: hw::BusAddr(0xa60_c70c),
            count: hw::BusAddr(0xa60_c40c),
            kilobytes: 16,
            resource: 1,
        }),
    )
    .unwrap();
    let db = usb
        .doorbells_for(Version::V5, hw::BusAddr(0x3e0_4000))
        .unwrap();
    assert_eq!(db.transfer.0, 0x3e2_8030);
    assert_eq!(db.event.0, 0x3e2_8830);
    s.run(usb.setup(&mut c, &s)).unwrap();
    s.with_device(|m, _| {
        // xDCI into IPA, sixteen byte TRBs.
        assert_eq!(m.wide(v5::CH_C_CNTXT_0.at(6, 128)), Some(0x1000_0083));
        assert_eq!(m.wide(v5::CH_C_CNTXT_1.at(6, 128)), Some(6 << 24 | 256));
        assert_eq!(m.wide(v5::EV_CH_E_SCRATCH_0.at(6, 128)), Some(0xa60_c40c));
    });
    s.run(usb.start(&mut c, &s)).unwrap();
    s.run(usb.release(&mut c, &s)).unwrap();
    let mut wifi = Offload::new(
        Link {
            channel: 7,
            event: 7,
            ..link
        },
        Peer::Wifi(Wdi2 {
            transfers: Segment::new(hw::BusAddr(0x1000), 256),
            events: Segment::new(hw::BusAddr(0x2000), 256),
            write_index: hw::BusAddr(0x3000),
            rx: None,
            moderation: 8,
        }),
    )
    .unwrap();
    assert_eq!(s.run(wifi.setup(&mut c, &s)), Err(Invalid::Protocol.into()));
}
