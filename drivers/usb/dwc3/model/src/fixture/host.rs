//! Enumerate a loopback peripheral and carry it across retention.
use super::{Access, Page};
use hw::{
    DmaBuffer, Segment,
    time::{ms, us},
};
use sim::{Sim, SimMmio};
use usb::{
    ctrl::Config,
    enumerate::{self, Connect, Device, DeviceState},
    host::{HostController, Transfer, transfer_msg},
    hub::Hub,
    wire::ch9::Speed,
};
use xhci::{
    CommandRing, Controller, Dcbaa, EventRing, Interrupter, Quirks, Resume, Scratchpad,
    hcd::{SlotMemory, XhciHost},
};
use xhci_model::{DeviceSpeed, VirtualDevice};

type Hcd<D> = XhciHost<SimMmio<D>, Page<D>, 1, 2, 8>;
const TRBS: u32 = 256;
pub(super) struct Host<D: sim::Device> {
    hcd: Hcd<D>,
    _scratchpad: Option<Scratchpad<Page<D>>>,
    _pages: Vec<Page<D>>,
    root: Hub,
    device: Option<Device>,
    control: Page<D>,
    tx: Page<D>,
    rx: Page<D>,
}
impl<D: sim::Device> Host<D> {
    pub(super) async fn start(s: &Sim<D>, pages: &mut Vec<Page<D>>, flags: Quirks) -> Self {
        let mut alloc = || pages.pop().unwrap();
        let ctrl = Controller::new(s.mmio(), xhci::Config::new(flags)).unwrap();
        ctrl.halt(s).await.unwrap();
        ctrl.reset(s).await.unwrap();
        let caps = *ctrl.capabilities();
        assert_eq!(
            xhci_model::audit::bar_map(&caps).len(),
            xhci_model::audit::BAR.len()
        );
        let mut dcbaa = Dcbaa::new(alloc(), caps.max_slots()).unwrap();
        let n = caps.max_scratchpad_buffers();
        let mut retained = Vec::new();
        let scratch = if n != 0 {
            let mut sp = Scratchpad::new(alloc(), n).unwrap();
            for i in 0..n {
                let page = alloc();
                assert_eq!(page.len(), ctrl.page_size() as usize);
                sp.set(i, page.bus_addr()).unwrap();
                retained.push(page);
            }
            dcbaa.set_scratchpad(sp.bus_addr());
            Some(sp)
        } else {
            None
        };
        let cmd = CommandRing::new(alloc(), TRBS, flags).unwrap();
        let events = EventRing::new(alloc(), TRBS).unwrap();
        let intr =
            Interrupter::new(ctrl.interrupter_window(s.mmio(), 0), events, alloc(), flags).unwrap();
        ctrl.program(s, &dcbaa, &cmd);
        intr.program(s, true);
        ctrl.run(s, &intr, 40000).await.unwrap();
        let slot = SlotMemory {
            output: alloc(),
            input: alloc(),
            ep0_ring: alloc(),
            rings: [alloc(), alloc()],
        };
        let hcd = Hcd::new(ctrl, cmd, intr, dcbaa, [slot], TRBS).unwrap();
        let root = Hub::root(&hcd);
        Self {
            hcd,
            _scratchpad: scratch,
            _pages: retained,
            root,
            device: None,
            control: alloc(),
            tx: alloc(),
            rx: alloc(),
        }
    }
    pub(super) async fn sleep(&mut self, s: &Sim<D>, on: bool) {
        if on {
            self.hcd.suspend(s, |_| true).await.unwrap();
        } else {
            assert_eq!(self.hcd.resume(s, false).await, Ok(Resume::Retained));
        }
    }
    async fn connect(&mut self, s: &Sim<D>, access: Access<D>, speed: Speed) {
        let (port, wire) = match speed {
            Speed::High => (1, DeviceSpeed::High),
            Speed::Super => (2, DeviceSpeed::Super),
            _ => panic!("expected high speed or SuperSpeed"),
        };
        s.with_device(|d, _| access(d).xhci_mut().attach(port, VirtualDevice::new(wire)));
        s.tick();
        s.sleep(ms(200)).await;
        let cfg = Config::LINUX;
        let changes = self
            .root
            .activate(&mut self.hcd, s, &cfg, &mut self.control)
            .await
            .unwrap();
        assert_ne!(
            (u64::from(changes) | self.hcd.take_port_changes()) & (1 << port),
            0
        );
        let event = self
            .root
            .port_event(&mut self.hcd, s, &cfg, &mut self.control, port, true)
            .await
            .unwrap();
        assert!(event.connect_change);
        let Connect::Device(mut dev) = enumerate::port_connect(
            &mut self.root,
            &mut self.hcd,
            s,
            &cfg,
            &mut self.control,
            port,
            event.status,
            event.change,
        )
        .await
        .unwrap() else {
            panic!("disconnected during enumeration")
        };
        let config = enumerate::configure::<_, _, _, 2, 4, { usb::config::RAW_DEFAULT }>(
            &mut self.hcd,
            s,
            &cfg,
            &mut dev,
            &mut self.control,
        )
        .await
        .unwrap();
        assert_eq!(config.endpoints().len(), 2);
        assert_eq!(dev.state, DeviceState::Configured);
        self.device = Some(dev);
    }
    pub(super) async fn traffic(&mut self, s: &Sim<D>, access: Access<D>, speed: Speed, tag: u8) {
        if self.device.is_none() {
            self.connect(s, access, speed).await;
        }
        let d = self.device.as_ref().unwrap();
        assert_eq!(d.speed, speed);
        let bytes = [tag; 1551];
        let len = bytes.len();
        self.tx.write_bytes(0, &bytes);
        self.tx.sync_for_device(0, len);
        self.rx.sync_for_device(0, len);
        for (endpoint, buf) in [(1, &self.tx), (0x81, &self.rx)] {
            let transfer = Transfer {
                endpoint,
                data: Segment::new(buf.bus_addr(), len as u32),
                token: u32::from(endpoint),
                flags: usb::TransferFlags::NONE,
            };
            let sent = transfer_msg(&mut self.hcd, s, d.handle, transfer, ms(100), us(50))
                .await
                .unwrap();
            assert_eq!(sent as usize, len);
        }
        let mut got = [0; 1551];
        self.rx.sync_for_cpu(0, len);
        self.rx.read_bytes(0, &mut got);
        assert_eq!(got, bytes);
    }
    pub(super) async fn stop(mut self, s: &Sim<D>, access: Access<D>) {
        if let Some(mut d) = self.device.take() {
            let port = if d.speed == Speed::Super { 2 } else { 1 };
            s.with_device(|m, cx| access(m).xhci_mut().detach(port, cx));
            s.tick();
            self.hcd.poll(s);
            enumerate::disconnect(&mut self.root, &mut self.hcd, s, &Config::LINUX, &mut d)
                .await
                .unwrap();
            assert_eq!(
                s.with_device(|m, _| access(m).xhci().slot_state(d.handle.0)),
                None
            );
        }
        let parts = self.hcd.into_parts();
        parts.ctrl.stop(s, &parts.intr, true).await.unwrap();
    }
}
