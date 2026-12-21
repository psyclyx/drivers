//! A real DWC3 gadget and MSM wrapper export TRBs and DEPCMD resources
//! to GSI, then write the programmed AP channel doorbells.
mod common;
use dwc3::{DrMode, EventBuffer, Properties, Quirks};
use dwc3_msm::{
    self as msm,
    gsi::{Buffers, Channel, Config, Gsi, Layout},
};
use dwc3_msm_model::{MsmModel, resources};
use hw::{BusAddr, DmaBuffer, Segment, Window};
use qcom_gsi::{
    Offload, Prefetch,
    offload::{Link, Peer, Xdci},
    regs,
};
use qcom_gsi_model::Model;
use sim::{DMA_BASE, Sim};
const LAYOUT: Layout = Layout {
    control: 0x200,
    doorbell_lo: 0x300,
    doorbell_hi: 0x340,
    ring_lo: 0x380,
    ring_hi: 0x3c0,
    status: 0x400,
};
#[test]
fn usb_gadget_export_and_channel_doorbells() {
    let mut core = dwc3_model::ModelConfig::default();
    core.hwparams[1] = (core.hwparams[1] & !(0x3f << 15)) | (3 << 15);
    let usb = Sim::new(
        MsmModel::with_core(
            dwc3_msm_model::ModelConfig {
                gsi: Some(LAYOUT),
                ..Default::default()
            },
            core,
        ),
        BusAddr(0x2_0000_0000),
    );
    let mut wrapper = msm::Controller::new(
        usb.mmio(),
        msm::Config {
            revision: msm::Revision::Usb31A170,
            quirks: msm::Quirks::DIS_U3_SUSPHY,
            dbm: true,
            timeouts: msm::Timeouts::LINUX,
        },
    );
    usb.run(wrapper.start(
        &usb,
        &mut resources(&usb),
        msm::Session {
            role: msm::Role::Device,
            route: msm::Route::Usb3(msm::Orientation::Normal),
        },
    ))
    .unwrap();
    let props = Properties::LINUX
        .dr_mode(DrMode::Peripheral)
        .with(Quirks::DISABLE_CLK_GATING | Quirks::DIS_U3_SUSPHY | Quirks::DIS_U2_SUSPHY);
    let mut child = dwc3::Controller::new(usb.mmio(), dwc3::Config::new(props)).unwrap();
    let mut ev =
        EventBuffer::new(usb.mmio(), usb.alloc(dwc3::regs::EVENT_BUFFERS_SIZE, 64), 0).unwrap();
    usb.run(child.init(&usb, &mut ev)).unwrap();
    usb.run(child.start(&usb, &mut ev)).unwrap();
    let mut gadget = child.gadget(usb.mmio(), usb.alloc(2048, 64)).unwrap();
    usb.run(gadget.connect(&usb, &mut ev)).unwrap();
    let cfg = Config {
        layout: LAYOUT,
        core: BusAddr(0x3_0000_0000),
        dummy: usb.alloc(8, 8).bus_addr(),
        timeouts: msm::Timeouts::LINUX,
    };
    let mut bridge = Gsi::new(
        usb.mmio(),
        cfg,
        core::array::from_fn::<_, 2, _>(|_| Buffers {
            events: usb.alloc(64, 64),
            trbs: usb.alloc(256, 256),
        }),
    )
    .unwrap();
    bridge.setup(&usb).unwrap();
    let ap = Sim::new(Model::default(), DMA_BASE);
    let mut c = common::boot(&ap);
    let aperture = BusAddr(0x5_0000_0000);
    let mut channels = vec![];
    for slot in 1u8..=2 {
        let number = slot + 1;
        let ch = Channel {
            interrupt: slot,
            endpoint: number,
            buffers: 4,
            kib: 1,
            payload: Segment::new(usb.alloc(4096, 4096).bus_addr(), 4096),
        };
        let info = bridge.configure(&usb, ch).unwrap();
        let params = Xdci {
            trbs: Segment::new(info.ring, u32::from(info.len)),
            producer: !ch.is_in(),
            command: info.depcmd,
            count: info.count,
            kilobytes: ch.kib,
            resource: 0,
        };
        let mut link = Offload::new(
            Link {
                channel: slot + 3,
                event: slot,
                prefetch: Prefetch::Smart,
                threshold: 2,
            },
            Peer::Usb(params),
        )
        .unwrap();
        ap.run(link.setup(&mut c, &ap)).unwrap();
        usb.run(gadget.enable_offload(
            &usb,
            dwc3::Offload {
                number,
                max_packet: 512,
                max_burst: 1,
                streams: false,
                interrupt: slot,
            },
        ))
        .unwrap();
        let address = link.doorbells(aperture).unwrap().transfer;
        bridge.connect(&usb, slot, address).unwrap();
        channels.push((info, link, address));
    }
    bridge.enable(&usb).unwrap();
    for (info, link, address) in &mut channels {
        let num = info.channel.endpoint;
        let slot = info.channel.interrupt;
        let done = usb
            .run(gadget.start_offload(&usb, num, info.start, false))
            .unwrap();
        link.set_resource(&mut c, done.resource).unwrap();
        ap.run(link.start(&mut c, &ap)).unwrap();
        if !info.channel.is_in() {
            bridge.arm_out(&usb, slot).unwrap();
            gadget.update_offload(&usb, num).unwrap();
        }
        let db = Window::new(ap.mmio(), (address.0 - aperture.0) as usize);
        bridge.ring(&ap, slot, &db).unwrap();
        let cursors = link.pointers(&c).unwrap();
        assert_eq!(cursors.write, info.last);
        ap.with_device(|m, _| {
            let id = usize::from(slot + 3);
            assert_eq!(m.get(regs::CH_C_CNTXT_1.at(id, 128)), u32::from(info.len));
            assert_eq!(
                m.get(regs::EV_CH_E_CNTXT_1.at(slot as usize, 128)),
                u32::from(info.len) - 16
            );
            let scratch = m.get(regs::CH_C_SCRATCH_0.at(id, 128));
            assert_eq!((scratch >> 20) & 127, u32::from(done.resource));
            assert_eq!(scratch as u16, info.last.0 as u16);
            assert_eq!(
                m.get(regs::CH_C_SCRATCH_1.at(id, 128)),
                info.depcmd.0 as u32
            );
        });
    }
    usb.run(bridge.suspend(&usb)).unwrap();
    for (info, mut link, _) in channels {
        ap.run(link.stop(&mut c, &ap, false)).unwrap();
        usb.run(gadget.disable_offload(&usb, info.channel.endpoint))
            .unwrap();
        ap.run(link.release(&mut c, &ap)).unwrap();
    }
    c.shutdown(&ap).unwrap();
    usb.run(bridge.stop(&usb)).unwrap();
    usb.run(gadget.disconnect(&usb, &mut ev, &mut |_| {}))
        .unwrap();
    ev.cleanup().unwrap();
    child.exit(&usb);
    usb.run(wrapper.stop(&usb, &mut resources(&usb))).unwrap();
    usb.with_device(|m, _| {
        assert_eq!(m.violations().len(), 0);
        assert_eq!(m.core().unwrap().violations().len(), 0);
        assert_eq!(m.held(), []);
    });
}
