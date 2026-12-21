//! DMA envelopes, peer contexts and independent telemetry ownership.
mod common;
use common::{alloc, bring_up, world, world_with};
use gcip::{
    kci::{Buffer, Request},
    telemetry::Level,
};
use gcip_mailbox::{
    Config, Endpoint, External, Fault, Invalid, Peer, Port, State, Telemetry, regs::rio as t,
};
use gcip_mailbox_model::{Model, ModelConfig};
use hw::{BusAddr, DmaBuffer, Segment};
use probe::audit;
use proptest::prelude::*;
use sim::Sim;

#[test]
fn firmware_presets_and_bounds() {
    assert_eq!(Config::dsp_kci().commands, 1024);
    assert_eq!(Config::iif().responses, 0);
    assert_eq!(Config::tpu_kci().commands, 1023);
    assert_eq!(Config::vii(15).commands, 120);
    assert_eq!(
        Config::uci(256).layout(30).unwrap().bytes(),
        64 + 65536 + 32768 + 30 * 256
    );
    for config in [
        Config::uci(15),
        Config::uci(81),
        Config::vii(0),
        Config::vii(128),
        Config::new(Port::DspKci, 32768),
    ] {
        assert_eq!(config.layout(1), Err(Invalid::Capacity.into()));
    }
    for cfg in [Config::dsp_kci(), Config::tpu_kci()] {
        let l = cfg.layout(1).unwrap();
        let size = l.bytes();
        let end = if cfg.port == Port::DspKci {
            1 << 32
        } else {
            1 << 36
        };
        let upper = BusAddr(end - size as u64);
        assert_eq!(l.check(upper, size).unwrap().end(), end);
        assert!(l.check(upper.offset(64), size).is_err());
        assert!(l.check(upper, size - 1).is_err());
        assert!(l.check(BusAddr(u64::MAX), size).is_err());
        assert!(l.check(BusAddr(1), size).is_err());
    }
}

#[test]
fn peer_context_uses_all_four_high_address_bits() {
    let s = Sim::new(Model::new(ModelConfig::external()), BusAddr(0xf_0000_0000));
    let a = alloc(&s, 4096);
    let b = alloc(&s, 4096);
    let command = Endpoint::new(Segment::new(a.bus_addr(), 4096), 48).unwrap();
    let response = Endpoint::new(Segment::new(b.bus_addr(), 4096), 24).unwrap();
    let peer = Peer {
        command,
        response,
        priority: 7,
        automatic: true,
    };
    let mut external = External::new(s.mmio(), peer).unwrap();
    external.start(&s).unwrap();
    assert_eq!(external.state(), State::Running);
    assert_eq!(external.errors(), Ok((0, 0)));
    s.with_device(|m, _| {
        assert_eq!(m.violation(), None);
        assert_eq!((m.reg(t::COMMAND_HIGH), m.reg(t::RESPONSE_HIGH)), (15, 15));
        assert_eq!((m.reg(t::COMMAND_SIZE), m.reg(t::RESPONSE_SIZE)), (85, 170));
        assert_eq!(m.reg(t::COMMAND_AUTO), 1);
        assert_eq!(m.reg(t::PRIORITY), 7);
        assert!(m.enabled());
    });
    external.stop(&s).unwrap();
    assert!(!s.with_device(|m, _| m.enabled()));
}

#[test]
fn peer_validates_distinct_grants_before_hardware_access() {
    let s = world_with(ModelConfig::external());
    let a = alloc(&s, 4096);
    let seg = Segment::new(a.bus_addr(), 4096);
    let ring = Endpoint::new(seg, 64).unwrap();
    assert!(
        External::new(
            s.mmio(),
            Peer {
                command: ring,
                response: ring,
                priority: 0,
                automatic: false
            }
        )
        .is_err()
    );
    for stride in [0, 1, 4, 8192] {
        assert_eq!(Endpoint::new(seg, stride), Err(Invalid::Capacity.into()));
    }
    assert_eq!(s.trace(), []);
}

#[test]
fn telemetry_mapping_log_transfer_and_consumer_ownership() {
    let s = world(Port::TpuKci);
    let mut c = bring_up::<_, 1>(&s, s.mmio(), Port::TpuKci).unwrap();
    let mut logs = Telemetry::new(alloc(&s, 256)).unwrap();
    let base = logs.mapping().addr;
    assert_eq!(logs.snapshot(&s), Err(Invalid::State.into()));
    logs.initialize(&s).unwrap();
    let r = s
        .run(c.control(&s, Request::Map(Buffer::Log, logs.mapping()), |_| {}))
        .unwrap();
    assert_eq!(r.code, 0);
    s.with_bus(|b| {
        b.write(base.offset(128), &[255, 255, 4, 0]);
        b.write(base.offset(142), b"warn");
        b.write_u32_le(base.offset(64), 18);
        b.write_u32_le(base.offset(68), 22);
    });
    assert_eq!(logs.snapshot(&s).unwrap().dropped(), 22);
    assert_eq!(logs.log(&s, &mut [0; 1]), Err(Invalid::Space.into()));
    assert_eq!(s.with_bus(|b| b.read_u32_le(base)), 0);
    let mut out = [0; 4];
    let r = logs.log(&s, &mut out).unwrap().unwrap();
    assert_eq!(out, *b"warn");
    assert_eq!(Level::from_raw(r.code), Some(Level::Warn));
    assert_eq!(s.with_bus(|b| b.read_u32_le(base)), 18);
    assert_eq!(logs.log(&s, &mut out), Ok(None));
    s.with_bus(|b| b.write_u32_le(base, 17));
    assert_eq!(logs.snapshot(&s), Err(Fault::Ownership.into()));
    s.run(c.control(&s, Request::Shutdown, |_| {})).unwrap();
    c.stop(&s).unwrap();
    let records = s.records();
    assert_eq!(audit::fences(&records, t::RIO).count(), 0);
    assert_eq!(audit::sync(&records, t::RIO).count(), 0);
}
#[test]
fn trace_consumer_advances_partial_packets_and_wraps() {
    let s = world(Port::DspKci);
    let mut trace = Telemetry::new(alloc(&s, 256)).unwrap();
    trace.initialize(&s).unwrap();
    let p = trace.mapping().addr;
    s.with_bus(|b| b.write_u32_le(p.offset(64), 126));
    trace.discard(&s).unwrap();
    s.with_bus(|b| {
        b.write(p.offset(254), b"ab");
        b.write(p.offset(128), b"cde");
        b.write_u32_le(p.offset(64), 259);
    });
    let mut buf = [0; 3];
    assert_eq!(trace.read(&s, &mut buf), Ok(3));
    assert_eq!(&buf, b"abc");
    assert_eq!(trace.snapshot(&s).unwrap().head(), 257);
    assert_eq!(trace.read(&s, &mut buf), Ok(2));
    assert_eq!(&buf[..2], b"de");
    assert_eq!(trace.read(&s, &mut buf), Ok(0));
}
proptest! {
    #[test]
    fn layout_respects_ownership_boundaries(depth in 1u16..1024,extra in 0u16..4096,n in 1usize..128,dsp in any::<bool>()){
        let mut cfg=Config::new(if dsp{Port::Uci}else{Port::Vii},depth);
        if dsp{cfg.extra=extra*16;}
        if let Ok(l)=cfg.layout(n){
            let tx=l.command();
            let rx=l.response().unwrap();
            prop_assert_eq!(tx.offset()%64,0);
            prop_assert_eq!(rx.offset()%64,0);
            prop_assert!(rx.offset()>=tx.offset()+tx.bytes());
            prop_assert!(l.bytes()>=rx.offset()+rx.bytes()+n*usize::from(cfg.extra));
            prop_assert_eq!(l.bytes()%64,0);
        }
    }
}
