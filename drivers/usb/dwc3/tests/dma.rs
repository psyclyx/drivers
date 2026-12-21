//! DMA aperture checks before the device can observe a TRB or event address.
mod common;

use common::{
    Function, World, bring_up, config_for, configured_with, enumerate, events, plug, settle, world,
};
use dwc3::wire::hwparams::HwParams;
use dwc3::{Controller, Endpoint, Error, EventBuffer, Gadget, Handled, Invalid, Reply, Request};
use dwc3_model::{Dwc3Model, ModelConfig};
use hw::{BusAddr, DmaBuffer, Segment, dma::HostDma, time::us};
use proptest::prelude::*;
use sim::Sim;
use usb::wire::ch9::{EndpointDescriptor, SetupPacket, Speed};

fn width(bits: u8) -> ModelConfig {
    let mut cfg = ModelConfig::default();
    cfg.hwparams[0] = (cfg.hwparams[0] & 0x00ff_ffff) | (u32::from(bits) << 24);
    cfg
}

#[test]
fn setup_event_and_payload_rings_must_fit_the_bus() {
    let mut w = world(width(32));
    let top = BusAddr(0xffff_fc00);
    let mut ev = EventBuffer::new(w.sim.mmio(), HostDma::new([0; 4096], top), 0).unwrap();
    assert_eq!(
        w.sim.run(w.ctrl.init(&w.sim, &mut ev)),
        Err(Invalid::DmaRange.into())
    );
    let ep0 = Gadget::new(
        w.sim.mmio(),
        HostDma::new([0; 2048], top),
        w.ctrl.gadget_info(),
    );
    assert!(matches!(ep0, Err(Error::Invalid(Invalid::DmaRange))));
    let mut g = bring_up(&mut w);
    let desc = EndpointDescriptor::bulk(Speed::High, 3).unwrap();
    let mut out = Endpoint::<_, 4>::new(HostDma::new([0; 4096], top), desc, 1).unwrap();
    assert_eq!(
        w.sim.run(g.enable(&w.sim, &mut out)),
        Err(Invalid::DmaRange.into())
    );
    let wrapping = Endpoint::<_, 1>::new(HostDma::new([0; 4096], BusAddr(u64::MAX - 15)), desc, 1);
    assert!(matches!(wrapping, Err(Error::Invalid(Invalid::DmaRange))));
    let mut bad = desc;
    bad.max_packet_size = 1025;
    assert!(Endpoint::<_, 4>::new(w.sim.alloc(4096, 64), bad, 1).is_err());
}

#[test]
fn payload_list_validation_precedes_the_first_hwo() {
    let cfg = width(36);
    let config = config_for(&cfg);
    let (w, _, mut f) = configured_with(cfg, &config, Speed::High);
    let ep = f.out.as_mut().unwrap();
    let first = Segment::new(f.out_buf.bus_addr(), 32);
    let top = BusAddr((1u64 << 36) - 32);
    let indices = ep.indices();
    for bad in [Segment::new(top, 33), Segment::new(first.addr, 1 << 24)] {
        assert_eq!(
            ep.queue(&w.sim, &Request::new(&[first, bad], 3)),
            Err(Invalid::DmaRange.into())
        );
        assert_eq!(indices, ep.indices());
        assert_eq!(ep.in_flight(), 0);
    }
}

#[test]
fn bad_control_reply_can_be_corrected_before_publication() {
    let cfg = width(32);
    let config = config_for(&cfg);
    let (mut w, mut g, mut f) = configured_with(cfg, &config, Speed::High);
    w.sim
        .with_device(|m, _| m.control(SetupPacket::new(0x40, 0x42, 0, 0, 7), &[3; 7]));
    w.sim.tick();
    let hs = events(&w.sim, &mut g, &mut w.ev);
    assert!(matches!(hs.as_slice(), [Handled::Setup(_)]));
    let short = Reply::Out {
        buf: Segment::new(f.out_buf.bus_addr(), 6),
    };
    assert_eq!(
        w.sim.run(g.reply(&w.sim, short)),
        Err(Invalid::BufferTooSmall { have: 6, need: 7 }.into())
    );
    let bad = Reply::Out {
        buf: Segment::new(BusAddr(0xffff_fffc), 7),
    };
    assert_eq!(
        w.sim.run(g.reply(&w.sim, bad)),
        Err(Invalid::DmaRange.into())
    );
    assert!(g.awaiting_reply().is_some());
    f.route(&w.sim, &mut g, hs[0]);
    settle(&mut w, &mut g, &mut f);
    assert_eq!(f.ep0_done.last().unwrap().actual, 7);
}

#[test]
fn high_dma_and_frame_counter_across_wrap() {
    let cfg = width(40);
    let config = config_for(&cfg);
    let sim = Sim::new(Dwc3Model::new(cfg), BusAddr(0xa_0000_0000));
    let ctrl = Controller::new(sim.mmio(), config).unwrap();
    let ev = EventBuffer::new(
        sim.mmio(),
        sim.alloc(4096, 64),
        ctrl.detected().imod_interval,
    )
    .unwrap();
    let mut w = World { sim, ctrl, ev };
    let mut g = bring_up(&mut w);
    let mut f = Function::new(&w.sim);
    for h in plug(&mut w, &mut g, Speed::High) {
        f.route(&w.sim, &mut g, h);
    }
    enumerate(&mut w, &mut g, &mut f);
    f.receive(&w.sim, &mut g, 512, 7);
    w.sim.with_device(|m, _| m.bulk_out(2, &[3; 99], false));
    settle(&mut w, &mut g, &mut f);
    assert_eq!(f.done[0].actual, 99);
    let old = g.frame().unwrap();
    w.sim.advance(us(125 * (16384 + 17)));
    assert_eq!(g.frame().unwrap(), (old + 17) & 0x3fff);
    w.sim.with_device(|m, _| m.vanish());
    assert_eq!(g.frame(), Err(Error::Gone));
}

proptest! {
    #[test]
    fn awidth_covers_every_byte(bits in any::<u8>(),addr in any::<u64>(),len in any::<u32>()){
        let hw=HwParams(width(bits).hwparams);
        let width=if (32..=64).contains(&bits){bits}else{32};
        prop_assert_eq!(hw.can_dma(addr,len),u128::from(addr)+u128::from(len.max(1))<=1u128<<width);
    }
}
