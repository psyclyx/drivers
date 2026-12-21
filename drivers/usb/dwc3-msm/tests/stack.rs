//! The wrapper, Synopsys core and xHCI share a register mapping. The
//! caller connects the two independent PHY owners through requests.
mod common;
use common::{GADGET, HOST, SLEEP, config, model};
use dwc3::{DrMode, EventBuffer, Properties, Quirks, RoleChange};
use dwc3_msm::{Controller, Request, Resource as R, Role, Route};
use dwc3_msm_model::{MsmModel, resources};
use qmp_usbdp as qmp;
use sim::{DMA_BASE, Sim};

#[test]
fn real_children_change_data_role_and_restore_the_phys() {
    let s = Sim::new(
        MsmModel::with_core(model(), dwc3_model::ModelConfig::default()),
        DMA_BASE,
    );
    let mut wrapper = Controller::new(s.mmio(), config());
    let utmi = Sim::new(
        qusb2_model::Qusb2Model::new(qusb2_model::ModelConfig::default()),
        DMA_BASE,
    );
    let pipe = Sim::new(
        qmp_usbdp_model::QmpModel::new(qmp_usbdp_model::ModelConfig::default()),
        DMA_BASE,
    );
    let mut hs = qusb2::Controller::new(utmi.mmio(), qusb2::Config::new(&[])).unwrap();
    let mut ss = qmp::Controller::new(pipe.mmio(), qmp::Config::V3).unwrap();
    let mut events =
        EventBuffer::new(s.mmio(), s.alloc(dwc3::regs::EVENT_BUFFERS_SIZE, 64), 0).unwrap();
    let mut core = None;
    let mut gadget = None;
    let mut provider = resources(&s);
    let mut hs_ops = qusb2_model::resources(&utmi);
    let mut ss_ops = qmp_usbdp_model::resources(&pipe);
    let mut roles = Vec::new();
    let mut op = async |req: Request| {
        assert!(provider(req).await);
        let host = req.session.role == Role::Host;
        match (req.resource, req.enable) {
            (R::HsPhy, true) => {
                let role = if host {
                    qusb2::Role::Host
                } else {
                    qusb2::Role::Device
                };
                utmi.run(hs.start(&utmi, &mut hs_ops, role, qusb2::Inputs::default()))
                    .unwrap();
            }
            (R::HsPhy, false) => utmi.run(hs.stop(&utmi, &mut hs_ops)).unwrap(),
            (R::HsSleep, true) => utmi
                .run(hs.suspend(&utmi, &mut hs_ops, qusb2::Line::Idle))
                .unwrap(),
            (R::HsSleep, false) => utmi.run(hs.resume(&utmi, &mut hs_ops)).unwrap(),
            (R::SsPhy, true) => {
                let route = match req.session.route {
                    Route::Usb3(_) => qmp::Route {
                        mode: qmp::Mode::UsbCombo,
                        orientation: qmp::Orientation::Normal,
                    },
                    Route::Split(_) => qmp::Route {
                        mode: qmp::Mode::UsbDp,
                        orientation: qmp::Orientation::Reverse,
                    },
                    Route::Usb2 => unreachable!(),
                };
                pipe.run(ss.start(&pipe, &mut ss_ops, route)).unwrap();
            }
            (R::SsPhy, false) => pipe.run(ss.stop(&pipe, &mut ss_ops)).unwrap(),
            (R::SsSleep, true) => pipe
                .run(ss.suspend(&pipe, &mut ss_ops, qmp::Wake::SuperSpeed))
                .unwrap(),
            (R::SsSleep, false) => {
                assert_eq!(pipe.run(ss.resume(&pipe, &mut ss_ops)).unwrap().0, 0);
            }
            (R::Dwc3, true) => {
                let props = Properties::LINUX
                    .dr_mode(DrMode::Otg)
                    .with(Quirks::DIS_U2_SUSPHY | Quirks::DIS_U3_SUSPHY | Quirks::EXTCON);
                let mut child = dwc3::Controller::new(s.mmio(), dwc3::Config::new(props)).unwrap();
                child.init(&s, &mut events).await.unwrap();
                core = Some(child);
            }
            (R::Dwc3, false) => {
                events.cleanup().unwrap();
                core.take().unwrap().exit_checked(&s).unwrap();
            }
            (R::Port, true) => {
                let role = if host {
                    dwc3::Role::Host
                } else {
                    dwc3::Role::Device
                };
                let child = core.as_mut().unwrap();
                let change = child.set_role(&s, role, &mut events).await.unwrap();
                assert!(matches!(
                    (change, role),
                    (RoleChange::Device, dwc3::Role::Device)
                        | (RoleChange::Host(_), dwc3::Role::Host)
                ));
                assert_eq!(child.current_mode(), Some(role));
                roles.push(role);
            }
            (R::Transport, true) if host => {
                let child = core.as_ref().unwrap();
                let flags = xhci::Quirks::WRITE_64_HI_LO | xhci::Quirks::SG_TRB_CACHE_SIZE_QUIRK;
                let xhci =
                    xhci::Controller::new(child.xhci_window(), xhci::Config::new(flags)).unwrap();
                assert_eq!(xhci.capabilities().max_ports(), 2);
                xhci.halt(&s).await.unwrap();
                xhci.reset(&s).await.unwrap();
                child.host_started_checked().unwrap();
            }
            (R::Transport, true) => {
                let mut dev = core
                    .as_ref()
                    .unwrap()
                    .gadget(s.mmio(), s.alloc(2048, 64))
                    .unwrap();
                dev.connect(&s, &mut events).await.unwrap();
                gadget = Some(dev);
            }
            (R::Transport, false) if !host => {
                gadget
                    .take()
                    .unwrap()
                    .disconnect(&s, &mut events, &mut |_| {})
                    .await
                    .unwrap();
            }
            _ => {}
        }
        true
    };
    s.run(wrapper.start(&s, &mut op, GADGET)).unwrap();
    wrapper.connected().unwrap();
    s.run(wrapper.switch(&s, &mut op, Some(HOST))).unwrap();
    s.run(wrapper.suspend(&s, &mut op, SLEEP)).unwrap();
    s.run(wrapper.resume(&s, &mut op)).unwrap();
    s.run(wrapper.switch(&s, &mut op, Some(GADGET))).unwrap();
    s.run(wrapper.stop(&s, &mut op)).unwrap();
    assert_eq!(
        roles,
        [dwc3::Role::Device, dwc3::Role::Host, dwc3::Role::Device]
    );
    s.with_device(|m, _| {
        assert!(m.violations().is_empty(), "{:?}", m.violations());
        assert!(
            m.core().unwrap().violations().is_empty(),
            "{:?}",
            m.core().unwrap().violations()
        );
    });
    assert_eq!(ss.state(), qmp::State::Stopped);
    assert_eq!(hs.state(), qusb2::State::Stopped);
}

#[test]
fn offload_bridge_and_device_commands_share_interrupters() {
    use common::{buffers, channel, gsi_cfg};
    use dwc3_msm::gsi::Gsi;
    use hw::{BusAddr, Mmio};
    let mut model_core = dwc3_model::ModelConfig::default();
    model_core.hwparams[1] = (model_core.hwparams[1] & !(0x3f << 15)) | (3 << 15);
    let s = Sim::new(MsmModel::with_core(model(), model_core), DMA_BASE);
    let mut wrapper = Controller::new(s.mmio(), config());
    s.run(wrapper.start(&s, &mut resources(&s), GADGET))
        .unwrap();
    let props = Properties::LINUX
        .dr_mode(DrMode::Peripheral)
        .with(Quirks::DISABLE_CLK_GATING | Quirks::DIS_U3_SUSPHY | Quirks::DIS_U2_SUSPHY);
    let mut child = dwc3::Controller::new(s.mmio(), dwc3::Config::new(props)).unwrap();
    let mut ev =
        EventBuffer::new(s.mmio(), s.alloc(dwc3::regs::EVENT_BUFFERS_SIZE, 64), 0).unwrap();
    s.run(child.init(&s, &mut ev)).unwrap();
    s.run(child.start(&s, &mut ev)).unwrap();
    let mut gadget = child.gadget(s.mmio(), s.alloc(2048, 64)).unwrap();
    s.run(gadget.connect(&s, &mut ev)).unwrap();
    let normal = s.mmio().read(dwc3::regs::GEVNTADRLO);
    let mut bridge = Gsi::new(s.mmio(), gsi_cfg(), [buffers(&s), buffers(&s)]).unwrap();
    bridge.setup(&s).unwrap();
    let mut starts = [0; 2];
    for slot in [1u8, 2] {
        let ch = channel(slot);
        let info = bridge.configure(&s, ch).unwrap();
        starts[usize::from(slot) - 1] = info.start;
        let cfg = dwc3::Offload {
            number: ch.endpoint,
            max_packet: 512,
            max_burst: 1,
            streams: false,
            interrupt: slot,
        };
        s.run(gadget.enable_offload(&s, cfg)).unwrap();
        bridge
            .connect(&s, slot, BusAddr(0x3000 + 8 * u64::from(slot)))
            .unwrap();
    }
    bridge.enable(&s).unwrap();
    for (i, start) in starts.into_iter().enumerate() {
        let ep = 2 + i as u8;
        s.run(gadget.start_offload(&s, ep, start, false)).unwrap();
        if ep & 1 == 0 {
            bridge.arm_out(&s, 1).unwrap();
            gadget.update_offload(&s, ep).unwrap();
        }
        assert!(s.with_device(|m, _| m.core().unwrap().started(ep)));
    }
    s.run(bridge.suspend(&s)).unwrap();
    for ep in [2, 3] {
        s.run(gadget.disable_offload(&s, ep)).unwrap();
    }
    s.run(bridge.stop(&s)).unwrap();
    assert_eq!(s.mmio().read(dwc3::regs::GEVNTADRLO), normal);
    s.run(gadget.disconnect(&s, &mut ev, &mut |_| {})).unwrap();
    ev.cleanup().unwrap();
    child.exit_checked(&s).unwrap();
    common::clean(&s, &mut wrapper);
    s.with_device(|m, _| {
        assert!(
            m.core().unwrap().violations().is_empty(),
            "{:?}",
            m.core().unwrap().violations()
        );
    });
}
