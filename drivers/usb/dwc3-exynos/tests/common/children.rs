//! DWC3, xHCI, gadget and USB/DP PHY owners for a simulated Exynos wrapper.
use crate::common::S;
use dwc3::{DrMode, EventBuffer, Properties, Quirks};
use dwc3_exynos::{Host, Request, Resource as R, Role};
use dwc3_exynos_model::ExynosModel;
use exynos_usbdrd as phy;
use exynos_usbdrd_model::{ModelConfig, PhyModel, windows};
use hw::DmaBuffer;
use sim::{DMA_BASE, Sim, SimDma, SimMmio};
use xhci::{CommandRing, Dcbaa, EventRing, Interrupter, SavedState, SuspendedPorts};
type M = SimMmio<ExynosModel>;
type D = SimDma<ExynosModel>;
struct Child {
    ctrl: xhci::Controller<M>,
    _dcbaa: Dcbaa<D>,
    _scratch: xhci::Scratchpad<D>,
    _pages: Vec<D>,
    cmd: CommandRing<D>,
    intr: Interrupter<M, D>,
    ports: SuspendedPorts,
    saved: SavedState<1>,
}
impl Child {
    async fn start(s: &S, host: Host) -> Self {
        let mut flags = xhci::Quirks::WRITE_64_HI_LO;
        if host.broken_port_ped {
            flags |= xhci::Quirks::BROKEN_PORT_PED;
        }
        if host.usb3_lpm {
            flags |= xhci::Quirks::LPM_SUPPORT;
        }
        let ctrl = xhci::Controller::new(s.mmio(), xhci::Config::new(flags)).unwrap();
        ctrl.halt(s).await.unwrap();
        ctrl.reset(s).await.unwrap();
        let caps = ctrl.capabilities();
        let mut dcbaa = Dcbaa::new(s.alloc(2048, 64), caps.max_slots()).unwrap();
        let n = caps.max_scratchpad_buffers();
        let mut scratch = xhci::Scratchpad::new(s.alloc(n as usize * 8, 64), n).unwrap();
        let mut pages = Vec::new();
        let page = ctrl.page_size();
        for i in 0..n {
            let buf = s.alloc(page as usize, u64::from(page));
            scratch.set(i, buf.bus_addr()).unwrap();
            pages.push(buf);
        }
        dcbaa.set_scratchpad(scratch.bus_addr());
        let cmd = CommandRing::new(s.alloc(512, 64), 16, flags).unwrap();
        let ev = EventRing::new(s.alloc(512, 64), 16).unwrap();
        let intr = Interrupter::new(
            ctrl.interrupter_window(s.mmio(), 0),
            ev,
            s.alloc(32, 64),
            flags,
        )
        .unwrap();
        ctrl.program_checked(s, &dcbaa, &cmd).unwrap();
        intr.program(s, true);
        ctrl.run(s, &intr, 40_000).await.unwrap();
        Self {
            ctrl,
            _dcbaa: dcbaa,
            _scratch: scratch,
            _pages: pages,
            cmd,
            intr,
            ports: SuspendedPorts::default(),
            saved: SavedState::empty(),
        }
    }
    async fn sleep(&mut self, s: &S, enable: bool) {
        if enable {
            self.ctrl
                .suspend_ports(s, &mut self.ports, |_| true)
                .await
                .unwrap();
            self.ctrl
                .suspend(s, &mut self.cmd, &mut self.saved)
                .await
                .unwrap();
        } else {
            assert_eq!(
                self.ctrl.resume(s, &mut self.saved, false).await,
                Ok(xhci::Resume::Retained)
            );
            self.ctrl.resume_ports(s, &mut self.ports).await.unwrap();
        }
    }
}

pub(super) type Combo = phy::Controller<'static, hw::Window<SimMmio<PhyModel>>>;
pub(super) fn combo() -> (Sim<PhyModel>, Combo) {
    let p = Sim::new(PhyModel::new(ModelConfig::default()), DMA_BASE);
    let phy = phy::Controller::new(
        windows(p.mmio()),
        phy::Config::new(phy::Revision::V701, phy::Reference::Mhz19_2, phy::Boot::Rom),
    )
    .unwrap();

    (p, phy)
}

pub(super) struct Children {
    core: Option<dwc3::Controller<M>>,
    ev: EventBuffer<M, D>,
    gadget: Option<dwc3::Gadget<M, D>>,
    xhci: Option<Child>,
    pub(super) roles: Vec<dwc3::Role>,
    pending: Vec<phy::Capture>,
    pub(super) wakeups: Vec<phy::Wakeup>,
}
impl Children {
    pub(super) fn new(s: &S) -> Self {
        let ev =
            EventBuffer::new(s.mmio(), s.alloc(dwc3::regs::EVENT_BUFFERS_SIZE, 64), 0).unwrap();

        Self {
            ev,
            core: None,
            gadget: None,
            xhci: None,
            roles: vec![],
            pending: vec![],
            wakeups: vec![],
        }
    }
    /// Display requests reserve the wrapper vote. The link owner applies
    /// the mux, training and link startup after this callback.
    pub(super) async fn apply(&mut self, s: &S, p: &Sim<PhyModel>, phy: &mut Combo, req: Request) {
        assert!(s.with_device(|m, _| m.resource(req)));
        let mut votes = exynos_usbdrd_model::resources(p);
        let Self {
            ev,
            core,
            gadget,
            xhci,
            roles,
            pending,
            wakeups,
        } = self;
        let role = req.route.effective().map(|u| u.role);
        match (req.resource, req.enable) {
            (R::Phy, true) => p
                .run(phy.start(p, req.route.orientation, false, &mut votes))
                .unwrap(),
            (R::Phy, false) => p.run(phy.stop(p, &mut votes)).unwrap(),
            (R::Pipe, true) => p.run(phy.enable_pipe(p, &mut votes)).unwrap(),
            (R::Pipe, false) => p.run(phy.disable_pipe(p, &mut votes)).unwrap(),
            (R::Core, true) => {
                let mut props = Properties::LINUX
                    .dr_mode(DrMode::Otg)
                    .with(Quirks::EXTCON | Quirks::DIS_U2_FREECLK_EXISTS);
                props.maximum_speed = Some(req.route.effective().unwrap().maximum);
                let mut dut = dwc3::Controller::new(s.mmio(), dwc3::Config::new(props)).unwrap();
                dut.init(s, ev).await.unwrap();
                *core = Some(dut);
            }
            (R::Port, true) => {
                let select = if role == Some(Role::Host) {
                    dwc3::Role::Host
                } else {
                    dwc3::Role::Device
                };
                let dut = core.as_mut().unwrap();
                dut.set_role(s, select, ev).await.unwrap();
                assert_eq!(dut.current_mode(), Some(select));
                roles.push(select);
            }
            (R::Core, false) => {
                ev.cleanup().unwrap();
                core.take().unwrap().exit_checked(s).unwrap();
            }
            (R::Transport, true) if role == Some(Role::Host) => {
                *xhci = Some(Child::start(s, req.host.unwrap()).await);
                core.as_ref().unwrap().host_started_checked().unwrap();
            }
            (R::Transport, true) => {
                phy.set_pullup(true).unwrap();
                let mut dev = core
                    .as_ref()
                    .unwrap()
                    .gadget(s.mmio(), s.alloc(2048, 64))
                    .unwrap();
                dev.connect(s, ev).await.unwrap();
                *gadget = Some(dev);
            }
            (R::Transport, false) if role == Some(Role::Host) => {
                let child = xhci.take().unwrap();
                child.ctrl.stop(s, &child.intr, true).await.unwrap();
            }
            (R::Transport, false) => {
                gadget
                    .take()
                    .unwrap()
                    .disconnect(s, ev, &mut |_| {})
                    .await
                    .unwrap();
                phy.set_pullup(false).unwrap();
            }
            (R::TransportSleep, on) => xhci.as_mut().unwrap().sleep(s, on).await,
            (R::CoreSleep, true) => core.as_mut().unwrap().suspend_host(s).await.unwrap(),
            (R::CoreSleep, false) => core.as_mut().unwrap().resume_host(s).unwrap(),
            (R::Assist, true) => {
                let w = req.wake.unwrap();
                p.run(phy.suspend(p, phy::Wake { hs: w.hs, u3: w.u3 }))
                    .unwrap();
            }
            (R::WakeIrq, false) => {
                // Mask and drain the dedicated vectors. Both HS lines
                // share one handoff. A connection event takes precedence.
                let handle = phy.irq_handle();
                for line in [
                    phy::Line::Connection,
                    phy::Line::Wake,
                    phy::Line::SuperSpeed,
                ] {
                    if p.asserted_vectors()
                        .contains(&exynos_usbdrd_model::vector(line))
                    {
                        pending.push(handle.capture(line).unwrap());
                    }
                }
                assert!(!p.irq_asserted());
            }
            (R::Assist, false) => {
                if req.abort {
                    pending.clear();
                    phy.cancel_suspend(p).unwrap();
                } else {
                    for capture in pending.drain(..) {
                        wakeups.push(p.run(phy.on_capture(p, capture)).unwrap().unwrap());
                    }
                    p.run(phy.resume(p)).unwrap();
                }
            }
            _ => {}
        }
    }
}
