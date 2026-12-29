//! Trigger filtering, CTM propagation and a TMC hardware flush.
use coresight::regs::{CLAIMCLR, CLAIMSET};
use coresight_cti::{
    Caps, Controller,
    Direction::{Input, Output},
    Drive, Fault, Invalid, Routes, State, Unsupported, Wiring,
    regs::CTIOUTEN,
};
use coresight_cti_model::{Fault as Event, Model, ModelConfig};
use coresight_tmc::{Config as SinkConfig, Controller as Sink, Kind, Storage};
use coresight_tmc_model::{Model as Buffer, ModelConfig as SinkModel};
use hw::AmbaId;
use probe::query;
use proptest::prelude::*;
use sim::{DMA_BASE, Sim};
const WIRE: Wiring = Wiring {
    inputs: 0x55,
    outputs: 0xae,
    filtered: 0x80,
    channels: 7,
};
proptest! {
    #[test]fn signal_filter(inputs in any::<u32>(),outputs in any::<u32>(),filtered in any::<u32>(),channels in any::<u16>(),trig in 0u8..41,ch in 0u8..22,tx in any::<bool>()){
        let w=Wiring{inputs,outputs,filtered,channels};
        let r=Routes::new(w);
        let d=if tx{Output}else{Input};
        let usable=if tx{outputs&!filtered}else{inputs};
        let allowed=trig<32&&ch<16&&(usable>>trig)&1!=0&&(channels>>ch)&1!=0;
        prop_assert_eq!(r.assignment(d,trig,ch,true).is_ok(),allowed);
    }
    #[test]fn fields(t in 1u8..=32,n in 1u8..16){
        let m=Caps::decode(AmbaId(0x000b_b906),0,0,(u32::from(t)<<8)|(u32::from(n)<<16)).unwrap();
        prop_assert_eq!(m.trigger_mask().count_ones(),u32::from(t));
        prop_assert_eq!(m.channel_mask().count_ones(),u32::from(n));
    }
}
#[test]
fn identity() {
    assert_eq!(
        Caps::decode(AmbaId(0x000b_b966), 0, 0, 0),
        Ok(Caps {
            triggers: 32,
            channels: 4
        })
    );
    for pid in [0x000b_b9da, 0x000b_b9ed] {
        let id = AmbaId(pid);
        assert_eq!(
            Caps::decode(id, 0, 0x14, 0x40800),
            Err(Unsupported::Identity.into())
        );
        assert_eq!(
            Caps::decode(id, 0x4770_1a14, 0x13, 0x40800),
            Err(Unsupported::Identity.into())
        );
        assert_eq!(
            Caps::decode(id, 0x4772_1a14, 0x14, 0x40800),
            Ok(Caps {
                triggers: 8,
                channels: 4
            })
        );
    }
    let id = AmbaId(0x000b_b906);
    for d in [0, 0x100, 0x40000, 0x42100] {
        assert_eq!(Caps::decode(id, 0, 0, d), Err(Unsupported::Geometry.into()));
    }
}
#[test]
fn associations() {
    let s = Sim::new(Model::default(), DMA_BASE);
    let mut c = Controller::new(s.mmio(), WIRE);
    assert_eq!(c.status(), Err(Invalid::State.into()));
    c.start(&s).unwrap();
    assert_eq!(c.connect(&s, Input, 1, 0), Err(Invalid::Trigger(1).into()));
    assert_eq!(c.connect(&s, Output, 7, 0), Err(Invalid::Trigger(7).into()));
    assert_eq!(c.acknowledge(&s, 7), Err(Invalid::Trigger(7).into()));
    assert_eq!(
        c.drive(&s, 3, Drive::Pulse),
        Err(Invalid::Channel(3).into())
    );
    assert!(c.connect(&s, Input, 2, 1).unwrap());
    assert!(!c.connect(&s, Input, 2, 1).unwrap());
    c.connect(&s, Input, 2, 2).unwrap();
    c.connect(&s, Output, 3, 2).unwrap();
    c.connect(&s, Output, 1, 1).unwrap();
    s.with_device(|m, _| m.triggers(4));
    let status = c.status().unwrap();
    assert_eq!((status.inputs, status.outputs, status.outgoing), (4, 10, 6));
    c.gate(&s, 1, false).unwrap();
    let status = c.status().unwrap();
    assert_eq!((status.outputs, status.outgoing), (10, 4));
    assert!(c.disconnect(&s, Input, 2, 2).unwrap());
    assert!(!c.disconnect(&s, Input, 2, 2).unwrap());
    assert_eq!(c.status().unwrap().outputs, 2);
    c.stop(&s).unwrap();
    assert_eq!(c.routes().channels(Input, 2), Ok(0));
}
#[test]
fn pending() {
    let s = Sim::new(
        Model::new(ModelConfig {
            latched: 8,
            ..ModelConfig::default()
        }),
        DMA_BASE,
    );
    let mut c = Controller::new(s.mmio(), WIRE);
    c.start(&s).unwrap();
    c.connect(&s, Output, 3, 0).unwrap();
    c.drive(&s, 0, Drive::Pulse).unwrap();
    assert!(s.irq_asserted());
    assert_eq!(s.with_device(|m, _| m.take_matrix_pulses()), 1);
    assert_eq!(s.with_device(|m, _| m.take_pulses()), 8);
    c.acknowledge(&s, 3).unwrap();
    assert!(!s.irq_asserted());
    c.drive(&s, 0, Drive::Set).unwrap();
    c.acknowledge(&s, 3).unwrap();
    assert!(s.irq_asserted());
    assert_eq!(c.drive(&s, 0, Drive::Pulse), Err(Invalid::Held.into()));
    c.drive(&s, 0, Drive::Clear).unwrap();
    c.acknowledge(&s, 3).unwrap();
    assert!(!s.irq_asserted());
    c.stop(&s).unwrap();
}
#[test]
fn restore() {
    let s = Sim::new(Model::default(), DMA_BASE);
    let mut c = Controller::new(s.mmio(), WIRE);
    c.start(&s).unwrap();
    c.connect(&s, Output, 5, 2).unwrap();
    c.gate(&s, 1, false).unwrap();
    c.drive(&s, 2, Drive::Set).unwrap();
    c.drive(&s, 0, Drive::Pulse).unwrap();
    let saved = c.routes().clone();
    c.suspend(&s).unwrap();
    s.with_device(|m, _| {
        assert!(!m.enabled());
        assert_eq!(m.block.tags(), 0);
        m.inject(Event::PowerLoss);
    });
    c.resume(&s).unwrap();
    assert_eq!(c.routes(), &saved);
    assert_eq!(c.status().unwrap().outputs, 32);
    assert_eq!(c.status().unwrap().outgoing, 4);
    assert_eq!(s.with_device(|m, _| m.take_matrix_pulses()), 0);
    c.stop(&s).unwrap();
}
#[test]
fn reset_event_flushes_etr() {
    let a = Sim::new(Model::default(), DMA_BASE);
    let b = Sim::new(Model::default(), DMA_BASE);
    let sink = Sim::new(Buffer::new(SinkModel::new(Kind::Etr)), DMA_BASE);
    let mut rx = Controller::new(b.mmio(), WIRE);
    let mut tx = Controller::new(a.mmio(), WIRE);
    let mut c = Sink::external(
        sink.mmio(),
        SinkConfig::QDSS,
        Storage::Flat(sink.alloc(128, 16)),
    )
    .unwrap();
    sink.run(c.start(&sink)).unwrap();
    rx.start(&b).unwrap();
    tx.start(&a).unwrap();
    rx.connect(&b, Output, 1, 2).unwrap();
    tx.connect(&a, Input, 4, 2).unwrap();
    tx.gate(&a, 2, false).unwrap();
    let propagate = || a.with_device(|m, _| m.triggers(16));
    propagate();
    let relay = |out| b.with_device(|m, _| m.matrix(out));
    relay(tx.status().unwrap().outgoing);
    assert_eq!(rx.status().unwrap().outputs, 0);
    assert_eq!(sink.with_device(|m, cx| m.offer(cx, &[10, 20, 30, 40])), 4);
    tx.gate(&a, 2, true).unwrap();
    relay(tx.status().unwrap().outgoing);
    assert_eq!(rx.status().unwrap().outputs, 2);
    if rx.status().unwrap().outputs & 2 != 0 {
        assert!(sink.with_device(|m, _| m.flush_in()));
    }
    assert_eq!(sink.with_device(|m, cx| m.offer(cx, &[50, 60, 70, 80])), 0);
    tx.stop(&a).unwrap();
    rx.stop(&b).unwrap();
    let capture = sink.run(c.freeze(&sink)).unwrap();
    assert_eq!(capture.bytes, Some(16));
    let mut bytes = [0; 16];
    assert_eq!(c.drain(&sink, &mut bytes), Ok(16));
    assert_eq!(u32::from_le_bytes(bytes[12..].try_into().unwrap()), 40);
    sink.run(c.stop(&sink)).unwrap();
}
#[test]
fn dropped_write() {
    let s = Sim::new(Model::default(), DMA_BASE);
    let mut c = Controller::new(s.mmio(), WIRE);
    c.start(&s).unwrap();
    s.with_device(|m, _| m.inject(Event::Ignore(CTIOUTEN.at(1, 4).offset)));
    assert!(c.connect(&s, Output, 1, 0).is_err());
    assert_eq!(c.routes().channels(Output, 1), Ok(0));
    assert_eq!(c.state(), State::Failed);
    c.stop(&s).unwrap();
    assert!(s.with_device(|m, _| m.block.locked()));
}
#[test]
fn no_takeover() {
    let s = Sim::new(Model::default(), DMA_BASE);
    s.with_device(|m, _| m.inject(Event::Busy));
    let mut c = Controller::new(s.mmio(), WIRE);
    assert_eq!(c.start(&s), Err(Fault::Busy.into()));
    c.stop(&s).unwrap();
    assert!(s.with_device(|m, _| m.enabled()));
}

/// Lines from SM8850: inputs 4 and 24 and output 1 of `cti@11300000`, and
/// output 27 of `cti@10010000`, the highest any interface there connects.
const EXTENDED_WIRE: Wiring = Wiring {
    inputs: 1 << 4 | 1 << 24,
    outputs: 1 << 1 | 1 << 27,
    filtered: 0,
    channels: 15,
};
fn extended(triggers: u32) -> Sim<Model> {
    let mut cfg = ModelConfig {
        latched: 1 << 27,
        extended: true,
        ..ModelConfig::default()
    };
    cfg.management.pid = AmbaId(0x000b_b922);
    cfg.management.devid[0] = 4 << 16 | triggers << 8;
    // No driver looks at the claim tags of this interface.
    cfg.management.tags = 0xf;
    Sim::new(Model::new(cfg), DMA_BASE)
}
#[test]
fn extended_registers() {
    let s = extended(128);
    let mut c = Controller::extended(s.mmio(), EXTENDED_WIRE, None);
    // A route past the wired lines, left by a boot stage, must go.
    s.with_device(|m, _| m.inject(Event::Stale(127, 1)));
    let caps = c.start(&s).unwrap();
    assert_eq!((caps.triggers, caps.channels), (128, 4));
    assert_eq!(s.with_device(|m, _| m.output(127)), 0);
    assert!(c.connect(&s, Input, 24, 1).unwrap());
    assert!(c.connect(&s, Output, 27, 1).unwrap());
    assert_eq!(
        c.connect(&s, Output, 32, 1),
        Err(Invalid::Trigger(32).into())
    );
    s.with_device(|m, _| m.triggers(1 << 24));
    let status = c.status().unwrap();
    assert_eq!(
        (status.inputs, status.outputs, status.outgoing),
        (1 << 24, 1 << 27, 2)
    );
    s.with_device(|m, _| m.triggers(0));
    assert!(s.irq_asserted());
    c.acknowledge(&s, 27).unwrap();
    assert!(!s.irq_asserted());
    c.gate(&s, 1, false).unwrap();
    c.drive(&s, 1, Drive::Set).unwrap();
    assert_eq!(c.status().unwrap().outgoing, 0);
    c.suspend(&s).unwrap();
    s.with_device(|m, _| m.inject(Event::PowerLoss));
    c.resume(&s).unwrap();
    assert_eq!(c.status().unwrap().outputs, 1 << 27);
    c.drive(&s, 1, Drive::Clear).unwrap();
    c.drive(&s, 1, Drive::Pulse).unwrap();
    assert_eq!(s.with_device(|m, _| m.take_pulses()), 1 << 27);
    c.stop(&s).unwrap();
    let trace = s.trace();
    let offsets = |o: usize| query::writes(&trace, o).count() + query::reads(&trace, o).count();
    assert_eq!(offsets(CLAIMSET.offset) + offsets(CLAIMCLR.offset), 0);
    // Where the ARM component has its application and gate registers.
    for o in [0x010, 0x014, 0x018, 0x01c, 0x140] {
        assert_eq!(offsets(o), 0, "{o:#x}");
    }
    assert_eq!(query::writes(&trace, 0x800 + 4 * 127).count(), 2);
}
#[test]
fn extended_identity() {
    let id = AmbaId(0x000b_b922);
    assert_eq!(
        Caps::extended(id, 0x42000),
        Ok(Caps {
            triggers: 32,
            channels: 4
        })
    );
    for devid in [0, 0x100, 0x40000, 0x48100, 0x4ff00] {
        assert_eq!(Caps::extended(id, devid), Err(Unsupported::Geometry.into()));
    }
    assert_eq!(
        Caps::extended(AmbaId(0x000b_b966), 0x40800),
        Err(Unsupported::Identity.into())
    );
    // The same component read as the ARM one has too many triggers.
    let s = extended(64);
    let mut c = Controller::with_identity(s.mmio(), EXTENDED_WIRE, Some(id));
    assert_eq!(c.start(&s), Err(Unsupported::Geometry.into()));
    let s = extended(24);
    let mut c = Controller::extended(s.mmio(), EXTENDED_WIRE, Some(id));
    assert_eq!(c.start(&s), Err(Invalid::Wiring.into()));
}
