//! A DWC3 MSM bridge exports both real rings and publishes their cursors
//! after the local producer reaches FLOW_CONTROL.
use super::{
    Delay, ENDP_INIT_CFG, ENDP_INIT_HOL_BLOCK_EN, ENDP_INIT_HOL_BLOCK_TIMER, ENDP_INIT_RSRC_GRP,
    ENDP_INIT_SEQ, External, GSI, Peer, Xdci, commands, down, enable, fixture, link, pipes, up,
};
use dwc3_msm::{
    self as msm,
    gsi::{Buffers, Channel, Config, Gsi, Layout},
};
use dwc3_msm_model::{ModelConfig, MsmModel, resources};
use hw::{BusAddr, DmaBuffer, Mmio, Segment, Window};
use qcom_gsi::regs::CH_C_SCRATCH_0;
use sim::{Sim, SimDma, SimMmio};

const LAYOUT: Layout = Layout {
    control: 0x300,
    doorbell_lo: 0x380,
    doorbell_hi: 0x400,
    ring_lo: 0x480,
    ring_hi: 0x500,
    status: 0x580,
};

fn usb() -> (Sim<MsmModel>, msm::Controller<SimMmio<MsmModel>>) {
    let s = Sim::new(
        MsmModel::new(ModelConfig {
            gsi: Some(LAYOUT),
            ..Default::default()
        }),
        BusAddr(0x2_0000_0000),
    );
    let mut c = msm::Controller::new(
        s.mmio(),
        msm::Config {
            revision: msm::Revision::Usb31A170,
            quirks: msm::Quirks::DIS_U3_SUSPHY,
            dbm: true,
            timeouts: msm::Timeouts::LINUX,
        },
    );
    s.run(c.start(
        &s,
        &mut resources(&s),
        msm::Session {
            role: msm::Role::Device,
            route: msm::Route::Usb3(msm::Orientation::Normal),
        },
    ))
    .unwrap();
    (s, c)
}

fn bridge(s: &Sim<MsmModel>, dummy: BusAddr) -> Gsi<SimMmio<MsmModel>, SimDma<MsmModel>, 2> {
    let mut bridge = Gsi::new(
        s.mmio(),
        Config {
            layout: LAYOUT,
            core: BusAddr(0x3_0000_0000),
            dummy,
            timeouts: msm::Timeouts::LINUX,
        },
        core::array::from_fn(|_| Buffers {
            events: s.alloc(64, 64),
            trbs: s.alloc(256, 256),
        }),
    )
    .unwrap();
    bridge.setup(s).unwrap();
    bridge
}

#[test]
fn paired_usb_rings_reach_local_channel_doorbells_with_modem_owned_headers() {
    let (s, mut wrapper) = usb();
    let dummy = s.alloc(8, 8);
    let mut bridge = bridge(&s, dummy.bus_addr());
    let aperture = BusAddr(0x5_0000_0000);
    fixture(Delay::UsbFlow, |ap, c, g| {
        let mut channels = vec![];
        for slot in 1..=2 {
            let memory = s.alloc(4096, 4096);
            let ch = Channel {
                interrupt: slot,
                endpoint: slot + 1,
                buffers: 4,
                kib: 1,
                payload: Segment::new(memory.bus_addr(), 4096),
            };
            let info = bridge.configure(&s, ch).unwrap();
            let peer = Peer::Usb(Xdci {
                trbs: Segment::new(info.ring, u32::from(info.len)),
                producer: !ch.is_in(),
                command: info.depcmd,
                count: info.count,
                kilobytes: ch.kib,
                resource: 0,
            });
            let pipe = pipes()[usize::from(slot + 1)];
            let mut ext = External::new(c, pipe.id, link(pipe), peer).unwrap();
            ap.run(ext.connect(ap, c, g)).unwrap();
            let db = ext.doorbells(aperture).unwrap().transfer;
            bridge.connect(&s, slot, db).unwrap();
            channels.push((memory, info, ext, db));
        }
        bridge.enable(&s).unwrap();
        assert_eq!(ap.mmio().read(up(ENDP_INIT_SEQ)), 4);
        assert_eq!(ap.mmio().read(down(ENDP_INIT_CFG)), 0);
        assert_eq!(ap.mmio().read(up(ENDP_INIT_RSRC_GRP)), 1);
        assert_eq!(ap.mmio().read(down(ENDP_INIT_RSRC_GRP)), 2);
        let timer = down(ENDP_INIT_HOL_BLOCK_TIMER);
        let en = down(ENDP_INIT_HOL_BLOCK_EN);
        assert_eq!(ap.mmio().read(timer), 0x11f);
        for (_, info, ext, db) in &mut channels {
            let slot = info.channel.interrupt;
            let resource = slot + 3;
            ext.resource(g, resource).unwrap();
            ap.run(ext.start(ap, c, g)).unwrap();
            if !info.channel.is_in() {
                assert!(g.flow_controlled(ext.pipe().channel).unwrap());
                bridge.arm_out(&s, slot).unwrap();
            }
            let window = Window::new(ap.mmio(), GSI + (db.0 - aperture.0) as usize);
            bridge.ring(ap, slot, &window).unwrap();
            assert_eq!(ext.pointers(g).unwrap().write, info.last);
            let reg = CH_C_SCRATCH_0.at(usize::from(ext.pipe().channel), 128);
            assert_eq!(
                ap.with_device(|m, _| m.gsi.get(reg) >> 20 & 127),
                u32::from(resource)
            );
        }
        assert_eq!(commands(ap), [enable().encode().unwrap()]);
        let writes: Vec<_> = ap.with_device(|m, _| {
            m.writes
                .iter()
                .copied()
                .filter(|(r, _)| *r == en.offset || *r == timer.offset)
                .collect()
        });
        let sequence = [
            (en.offset, 0),
            (timer.offset, 0x11f),
            (en.offset, 1),
            (en.offset, 1),
        ];
        assert_eq!(writes, sequence.repeat(2));
        s.run(bridge.suspend(&s)).unwrap();
        for (_, _, ext, _) in &mut channels {
            ap.run(ext.stop(ap, c, g)).unwrap();
            ap.run(ext.release(ap, g)).unwrap();
        }
        assert_eq!(ap.mmio().read(timer), 0);
        assert_eq!(ap.mmio().read(en), 1);
        s.run(bridge.stop(&s)).unwrap();
    });
    s.run(wrapper.stop(&s, &mut resources(&s))).unwrap();
    s.with_device(|m, _| {
        assert!(m.violations().is_empty(), "{:?}", m.violations());
        assert_eq!(m.held(), []);
    });
}
