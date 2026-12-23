//! Frame generation, embedded DMA and repeated maximum-return reads.
use dsi::{Dsi, Traffic, dcs, link::Lanes};
use dsi_model::{CHANNEL, CLIENT, LINK, Panel};
use hw::{Bound, Mmio, time::us};
use proptest::prelude::*;
use qcom_dsi::{
    Config, Controller, Error, Fault, Invalid, State, Unsupported, Wait,
    regs::{
        FIFO_STATUS, LANE_SWAP_CTRL, STREAM_TOTAL, VIDEO_COMPRESSION, VIDEO_MODE_ACTIVE_H,
        VIDEO_MODE_TOTAL,
    },
    wire::{Frame, swap},
};
use qcom_dsi_model::{Fault as Injection, Host, ModelConfig};
use sim::{DMA_BASE, Sim};
const CFG: Config = Config::new(LINK, 12, 8);
#[test]
fn link_and_irq() {
    let s = Sim::new(Host::default(), DMA_BASE);
    let mut cfg = CFG;
    cfg.pads = Lanes::new([2, 0, 3, 1]).unwrap();
    let mut c = Controller::new(s.mmio(), cfg).unwrap();
    assert_eq!(c.start(&s), Err(Error::Invalid(Invalid::State)));
    s.run(c.stop(&s)).unwrap();
    c.start(&s).unwrap();
    s.with_device(|host, _| {
        assert_eq!(host.get(LANE_SWAP_CTRL), 0x2814);
        assert_eq!(host.get(VIDEO_MODE_ACTIVE_H), (1016 << 16) | 0xd8);
        assert_eq!(host.get(VIDEO_MODE_TOTAL), (524 << 16) | 0x41f);
    });
    c.interrupts(true).unwrap();
    c.stream(&s, true).unwrap();
    s.with_device(|host, _| host.vblank());
    assert!(s.irq_asserted());
    s.run(CLIENT.write(&mut c, &s, &[dcs::DISPLAY_ON])).unwrap();
    assert_eq!(c.state(), State::Streaming);
    assert!(s.irq_asserted());
    assert!(c.take_irq().unwrap().unwrap().video);
    assert!(!s.irq_asserted());
    assert_eq!(c.take_irq(), Ok(None));
    s.with_device(|host, _| host.error(FIFO_STATUS, 1 << 31));
    assert_eq!(c.take_irq(), Err(Error::Device(Fault::Fifo(1 << 31))));
    assert!(!s.irq_asserted());
}
#[test]
fn dsc_slices_per_packet() {
    let mut cfg = CFG;
    cfg.link.compression = Some(dsc::Config {
        geometry: dsc::Geometry {
            width: 800,
            height: 480,
            slice_width: 400,
            slice_height: 40,
        },
        id: 0,
        profile: dsc::Profile::Rgb444,
        version: dsc::Version::V1_1,
    });
    let s = Sim::new(Host::default(), DMA_BASE);
    for (slices, compress) in [(1, 0x0190_0b61), (2, 0x0320_0b21)] {
        let cfg = Config { slices, ..cfg };
        let mut c = Controller::new(s.mmio(), cfg).unwrap();
        s.run(c.stop(&s)).unwrap();
        c.start(&s).unwrap();
        assert_eq!(s.mmio().read(VIDEO_COMPRESSION), compress);
    }
    for slices in [0, 3, 4] {
        let cfg = Config { slices, ..cfg };
        assert!(matches!(
            Controller::new(s.mmio(), cfg).map(|_| ()),
            Err(Error::Unsupported(_))
        ));
    }
}
#[test]
fn dsc_command_frames() {
    let mut cfg = CFG;
    cfg.link.traffic = Traffic::Command;
    let pps = dsc::Config {
        geometry: dsc::Geometry {
            width: 800,
            height: 480,
            slice_width: 400,
            slice_height: 40,
        },
        id: 0,
        profile: dsc::Profile::Rgb444,
        version: dsc::Version::V1_2,
    };
    cfg.link.compression = Some(pps);
    let s = Sim::new(Host::default(), DMA_BASE);
    let mut c = Controller::with_dma(s.mmio(), cfg, s.alloc(256, 8), s.clone()).unwrap();
    s.run(c.stop(&s)).unwrap();
    c.start(&s).unwrap();
    s.run(CLIENT.pps(&mut c, &s, &pps.pack().unwrap())).unwrap();
    s.with_device(|host, _| {
        assert_eq!(
            host.link.bus.target::<Panel>(CHANNEL).unwrap().pps,
            Some(pps.pack().unwrap())
        );
        assert_eq!(host.get(STREAM_TOTAL), 480 << 16 | 0x10b);
    });
    c.stream(&s, true).unwrap();
    c.frame().unwrap();
    let frame = c.take_irq().unwrap().unwrap();
    let mut more = CLIENT;
    more.flags.last = false;
    s.run(more.write(&mut c, &s, &[0x29])).unwrap();
    assert_eq!(c.frame(), Err(Error::Invalid(Invalid::Busy)));
    s.run(c.flush(&s)).unwrap();
    assert!(frame.command);
    assert_eq!(frame.streams, 1);
}
#[test]
fn limits_no_partial() {
    let s = Sim::new(Host::default(), DMA_BASE);
    let mut c = Controller::new(s.mmio(), CFG).unwrap();
    s.run(c.stop(&s)).unwrap();
    c.start(&s).unwrap();
    s.run(CLIENT.write(&mut c, &s, &[42; 60])).unwrap();
    let n = s.records().len();
    assert_eq!(
        s.run(CLIENT.write(&mut c, &s, &[42; 61])),
        Err(Error::Unsupported(Unsupported::Size))
    );
    assert_eq!(
        s.run(CLIENT.read(&mut c, &s, 4, &mut [])),
        Err(Error::Invalid(Invalid::Message))
    );
    assert_eq!(n, s.records().len());
    assert_eq!(c.state(), State::Running);
    let mut cfg = CFG;
    cfg.clock_pre = 64;
    assert_eq!(Frame::new(cfg), Err(Error::Invalid(Invalid::Timing)));
}
#[test]
fn reply_errors() {
    let s = Sim::new(Host::default(), DMA_BASE);
    let mut c = Controller::new(s.mmio(), CFG).unwrap();
    s.run(c.stop(&s)).unwrap();
    c.start(&s).unwrap();
    for bytes in [
        vec![],
        vec![0x21],
        vec![0x61, 1, 0, 0],
        vec![0x1c, 5, 0, 0, 0, 0, 0],
        vec![0x11, 0, 0, 0],
    ] {
        s.with_device(|host, _| host.inject(Injection::Response(bytes)));
        assert_eq!(
            s.run(CLIENT.read(&mut c, &s, dcs::GET_POWER, &mut [0; 4])),
            Err(Error::Device(Fault::Response))
        );
    }
    s.with_device(|host, _| host.inject(Injection::Response(vec![2, 0x56, 0x34, 0])));
    assert_eq!(
        s.run(CLIENT.read(&mut c, &s, dcs::GET_POWER, &mut [0; 1])),
        Err(Error::Device(Fault::Ack(0x3456)))
    );
}
#[test]
fn custom_identity_and_removal() {
    let cfg = ModelConfig {
        version: 0x2004_0001,
        ..ModelConfig::default()
    };
    let sim = Sim::new(Host::with_config(dsi_model::bus(), cfg), DMA_BASE);
    let c = Controller::new(sim.mmio(), CFG).unwrap();
    assert_eq!(sim.trace().len(), 0);
    assert_eq!(c.version(), Ok(cfg.version));
    sim.with_device(|host, _| {
        assert_eq!(host.config(), &cfg);
        host.inject(Injection::Acknowledge(2));
        host.vanish();
    });
    assert!(!sim.irq_asserted());
    assert_eq!(c.version(), Err(Error::Gone));
}

#[test]
fn timeout_and_recovery() {
    let s = Sim::new(Host::default(), DMA_BASE);
    let mut cfg = CFG;
    cfg.timeouts.command = Bound::new(us(10), us(2));
    let mut c = Controller::new(s.mmio(), cfg).unwrap();
    s.run(c.stop(&s)).unwrap();
    c.start(&s).unwrap();
    s.with_device(|host, _| host.inject(Injection::Stall));
    assert!(matches!(
        s.run(CLIENT.brightness(&mut c, &s, 5)),
        Err(Error::Timeout {
            waiting_for: Wait::Command,
            ..
        })
    ));
    assert_eq!(c.state(), State::Failed);
    s.run(c.stop(&s)).unwrap();
    c.start(&s).unwrap();
    s.run(CLIENT.brightness(&mut c, &s, 4)).unwrap();
    s.with_device(|host, _| assert_eq!(host.link.bus.log.len(), 1));
}
#[test]
fn white() {
    let s = Sim::new(Host::default(), DMA_BASE);
    let mut c = Controller::new(s.mmio(), CFG).unwrap();
    s.run(c.stop(&s)).unwrap();
    c.start(&s).unwrap();
    s.with_device(|host, _| {
        host.link
            .bus
            .target::<Panel>(CHANNEL)
            .unwrap()
            .replies
            .insert(0xda, vec![255; 39]);
    });
    let mut rx = [0; 60];
    assert_eq!(s.run(CLIENT.read(&mut c, &s, 0xda, &mut rx)), Ok(39));
    assert_eq!(&rx[..39], &[255; 39]);
    assert_eq!(&rx[39..], &[0; 21]);
}
proptest! {
#[test]
fn long_reads(data in prop::collection::vec(any::<u8>(),1..120)){
let s=Sim::new(Host::default(),DMA_BASE);
let mut c=Controller::new(s.mmio(),CFG).unwrap();
s.run(c.stop(&s)).unwrap();
c.start(&s).unwrap();
s.with_device(|host,_|{host.link.bus.target::<Panel>(CHANNEL).unwrap().replies.insert(0xa4,data.clone());});
let mut rx=vec![0;data.len()];
let n=s.run(CLIENT.read(&mut c,&s,0xa4,&mut rx)).unwrap();
prop_assert_eq!(n,data.len());
prop_assert_eq!(rx,data);
}
#[test]
fn bitmaps(input in any::<[u8;4]>()){
if let Ok(map)=Lanes::new(input){
let value=swap(map);
for (i,pad) in input.into_iter().enumerate(){
prop_assert_eq!(value>>(4*i)&15,1<<pad);
}
}
}
}
#[test]
fn futures() {
    let s = hw::NopHal::new();
    let mut c = Controller::with_dma(
        hw::testing::ZeroMmio,
        CFG,
        hw::dma::HostDma::new([0; 256], hw::BusAddr(4096)),
        hw::NopHal,
    )
    .unwrap();
    let mut rx = [0; 64];
    {
        let f = c.stop(&s);
        hw::testing::assert_send(&f);
        println!("stop {}", size_of_val(&f));
    }
    {
        let f = c.flush(&s);
        hw::testing::assert_send(&f);
        println!("flush {}", size_of_val(&f));
    }
    {
        let f = c.transfer(&s, CLIENT.message(dsi::ty::DCS_READ, &[0x0a]), &mut rx);
        hw::testing::assert_send(&f);
        println!("transfer {}", size_of_val(&f));
    }
}

#[test]
fn interrupted_resets_restore_clock_ownership() {
    use hw::Mmio;
    use qcom_dsi::regs::{CLK_CTRL, PHY_SW_RESET, SOFT_RESET};
    let s = Sim::new(Host::default(), DMA_BASE);
    let mut c = Controller::new(s.mmio(), CFG).unwrap();
    s.mmio().write(CLK_CTRL, 0x40);
    for _ in 0..2 {
        let mut reset = core::pin::pin!(c.stop(&s));
        assert!(hw::exec::step(reset.as_mut()).is_pending());
    }
    assert_eq!(c.state(), State::Reset);
    assert_ne!(s.mmio().read(CLK_CTRL), 0x40);
    s.run(c.stop(&s)).unwrap();
    assert_eq!(s.mmio().read(CLK_CTRL), 0x40);
    assert_eq!(s.mmio().read(SOFT_RESET), 0);
    for released in [false, true] {
        let start = s.now();
        {
            let mut reset = core::pin::pin!(c.reset_phy(&s));
            assert!(hw::exec::step(reset.as_mut()).is_pending());
            if released {
                s.advance(CFG.timeouts.phy);
                assert!(hw::exec::step(reset.as_mut()).is_pending());
            }
        }
        assert_eq!(c.state(), State::Reset);
        assert_eq!(s.mmio().read(PHY_SW_RESET) == 0, released);
        assert_eq!(c.start(&s), Err(Error::Invalid(Invalid::State)));
        s.advance(us(9));
        {
            let mut stopped = core::pin::pin!(c.stop(&s));
            assert!(hw::exec::step(stopped.as_mut()).is_pending());
        }
        assert_eq!(s.mmio().read(PHY_SW_RESET) == 0, released);
        s.run(c.stop(&s)).unwrap();
        assert!(s.now().since(start) >= CFG.timeouts.phy + CFG.timeouts.settle);
        assert_eq!(s.mmio().read(PHY_SW_RESET), 0);
        assert_eq!(s.mmio().read(CLK_CTRL), 0x40);
    }
}

#[test]
fn cancel_command_during_completion_and_fifo_reset() {
    use qcom_dsi::regs::TPG_DMA_FIFO_RESET;
    let s = Sim::new(Host::default(), DMA_BASE);
    let mut host = Controller::new(s.mmio(), CFG).unwrap();
    s.run(host.stop(&s)).unwrap();
    for stall in [false, true] {
        host.start(&s).unwrap();
        if stall {
            s.with_device(|d, _| d.inject(Injection::Stall));
        }
        {
            let mut command = core::pin::pin!(CLIENT.write(&mut host, &s, &[dcs::DISPLAY_ON]));
            assert!(hw::exec::step(command.as_mut()).is_pending());
        }
        s.with_device(|d, _| assert_eq!(d.get(TPG_DMA_FIFO_RESET), u32::from(!stall)));
        assert_eq!(host.state(), State::Busy);
        assert_eq!(s.run(host.flush(&s)), Err(Error::Invalid(Invalid::State)));
        assert_eq!(host.stream(&s, true), Err(Error::Invalid(Invalid::State)));
        s.run(host.stop(&s)).unwrap();
        s.with_device(|d, _| assert_eq!(d.get(TPG_DMA_FIFO_RESET), 0));
    }
    host.start(&s).unwrap();
    s.run(CLIENT.write(&mut host, &s, &[dcs::DISPLAY_ON]))
        .unwrap();
}

#[test]
fn reset_and_stopped_ignore_late_interrupts() {
    let s = Sim::new(Host::default(), DMA_BASE);
    let mut c = Controller::new(s.mmio(), CFG).unwrap();
    s.run(c.stop(&s)).unwrap();
    c.start(&s).unwrap();
    c.interrupts(true).unwrap();
    for reset in [true, false] {
        if reset {
            let mut stop = core::pin::pin!(c.stop(&s));
            assert!(hw::exec::step(stop.as_mut()).is_pending());
        } else {
            s.run(c.stop(&s)).unwrap();
        }
        s.with_device(|host, _| host.error(FIFO_STATUS, 1 << 31));
        let n = s.records().len();
        assert_eq!(c.take_irq(), Ok(None));
        assert_eq!(s.records().len(), n);
    }
    c.start(&s).unwrap();
    assert_eq!(c.take_irq(), Ok(None));
}
