//! Shared test host for DWC3 integrations behind a translating IOMMU.
//! Supply the wrapper's core access function and install the model-side
//! translation snapshot before enabling either child. These helpers
//! assert each expected transition. They deliberately exercise the real
//! USB core, xHCI and gadget drivers rather than emulating a software HCD.
mod gadget;
mod host;

use crate::Dwc3Model;
use dwc3::{Controller, EventBuffer, Gadget, Properties, Role};
use host::Host;
use hw::{DmaBuffer, dma::Remap};
use iommu::{
    Domain, Prot,
    lease::{Lease, Mapping},
};
use sim::{Device, Sim, SimDma, SimMmio};
use usb::wire::ch9::Speed;

type Page<D> = Remap<SimDma<D>>;
type Access<D> = fn(&mut D) -> &mut Dwc3Model;
type Events<D> = EventBuffer<SimMmio<D>, Page<D>>;
type Peripheral<D> = Gadget<SimMmio<D>, Page<D>>;

const PAGE: usize = 4096;

/// Combined DWC3 and xHCI register map for the shared controller
/// window. The fixture checks the xHCI geometry on each host start.
pub const REGISTERS: hw::regmap::RegMap = {
    const N: usize = dwc3::regs::DWC3.len() + xhci_model::audit::BAR.len();
    const ROWS: [hw::regmap::RegInfo; N] = {
        let mut rows = [dwc3::regs::DWC3[0]; N];
        let mut i = 0;
        while i < xhci_model::audit::BAR.len() {
            rows[i] = xhci_model::audit::BAR[i];
            i += 1;
        }
        let offset = i;
        while i < N {
            rows[i] = dwc3::regs::DWC3[i - offset];
            i += 1;
        }
        rows
    };
    &ROWS
};
/// A pool of page-sized physical allocations. Default models fit a
/// gadget, host and another gadget without reusing any ring memory.
pub struct Memory<D> {
    pages: Vec<SimDma<D>>,
    mapping: Mapping,
}
impl<D: Device> Memory<D> {
    /// Allocate backing memory and plan a disjoint device address space.
    pub fn reserve(s: &Sim<D>, iova: u64) -> Self {
        let pages: Vec<_> = (0..32).map(|_| s.alloc(PAGE, PAGE as u64)).collect();
        let pa = pages[0].bus_addr().0;
        for (i, p) in pages.iter().enumerate() {
            assert_eq!(p.bus_addr().0, pa + (i * PAGE) as u64);
        }
        let len = (pages.len() * PAGE) as u64;
        assert!(pa.abs_diff(iova) >= len);
        Self {
            pages,
            mapping: Mapping {
                iova,
                pa,
                len,
                prot: Prot::RW,
            },
        }
    }
    /// Install this mapping in the endpoint domain.
    pub const fn mapping(&self) -> Mapping {
        self.mapping
    }
    /// Bind the pages to the activated lease. Obtain a device-side
    /// translation snapshot from the model for the same stream.
    pub fn bind<T: Domain>(
        self,
        s: &Sim<D>,
        d: &T,
        lease: &Lease<'_, T::Flush>,
        index: usize,
    ) -> Stack<D> {
        assert_eq!(lease.mappings()[index], self.mapping);
        let mut pages: Vec<_> = self
            .pages
            .into_iter()
            .rev()
            .map(|p| lease.remap(d, index, p).ok().unwrap())
            .collect();
        let events = EventBuffer::new(s.mmio(), pages.pop().unwrap(), 0).unwrap();
        Stack {
            pages,
            events,
            core: None,
            host: None,
            peripheral: None,
        }
    }
}

/// Child owners for one simulated dual-role port.
pub struct Stack<D: Device> {
    pages: Vec<Page<D>>,
    events: Events<D>,
    core: Option<Controller<SimMmio<D>>>,
    host: Option<Box<Host<D>>>,
    peripheral: Option<Peripheral<D>>,
}
impl<D: Device> Stack<D> {
    /// Start the DWC3 core or unwind once both transports are stopped.
    pub async fn core(&mut self, s: &Sim<D>, props: Properties, on: bool) {
        assert!(self.host.is_none() && self.peripheral.is_none());
        if on {
            assert!(self.core.is_none());
            let mut ctrl = Controller::new(s.mmio(), dwc3::Config::new(props)).unwrap();
            ctrl.init(s, &mut self.events).await.unwrap();
            self.core = Some(ctrl);
        } else {
            self.events.cleanup().unwrap();
            self.core.take().unwrap().exit_checked(s).unwrap();
        }
    }
    /// Program the DWC3 role before starting a transport.
    pub async fn select(&mut self, s: &Sim<D>, role: Role) {
        let c = self.core.as_mut().unwrap();
        c.set_role(s, role, &mut self.events).await.unwrap();
        assert_eq!(c.current_mode(), Some(role));
    }
    /// Establish the selected child and its DMA rings.
    pub async fn start(&mut self, s: &Sim<D>, quirks: xhci::Quirks) {
        assert!(self.host.is_none() && self.peripheral.is_none());
        let c = self.core.as_ref().unwrap();
        match c.current_mode().unwrap() {
            Role::Host => {
                self.host = Some(Box::new(Host::start(s, &mut self.pages, quirks).await));
                c.host_started_checked().unwrap();
            }
            Role::Device => {
                let mut g = c.gadget(s.mmio(), self.pages.pop().unwrap()).unwrap();
                g.connect(s, &mut self.events).await.unwrap();
                self.peripheral = Some(g);
            }
        }
    }
    /// Save and restore the xHCI owner with a configured device.
    pub async fn host_sleep(&mut self, s: &Sim<D>, on: bool) {
        self.host.as_mut().unwrap().sleep(s, on).await;
    }
    /// Save and restore the DWC3 host registers around clock gating.
    pub async fn core_sleep(&mut self, s: &Sim<D>, on: bool) {
        let c = self.core.as_mut().unwrap();
        if on {
            c.suspend_host(s).await.unwrap();
        } else {
            c.resume_host(s).unwrap();
        }
    }
    /// Exercise endpoint zero, the bulk pair and event DMA. In host
    /// mode attach once and keep the device configured until stop.
    pub async fn traffic(&mut self, s: &Sim<D>, access: Access<D>, speed: Speed, tag: u8) {
        if let Some(host) = &mut self.host {
            host.traffic(s, access, speed, tag).await;
        } else {
            gadget::traffic(
                s,
                access,
                self.peripheral.as_mut().unwrap(),
                &mut self.events,
                &mut self.pages,
                speed,
                tag,
            )
            .await;
        }
    }
    /// Disconnect and stop the active child before the next role.
    pub async fn stop(&mut self, s: &Sim<D>, access: Access<D>) {
        if let Some(host) = self.host.take() {
            Box::pin(host.stop(s, access)).await;
        } else {
            self.peripheral
                .take()
                .unwrap()
                .disconnect(s, &mut self.events, &mut |_| {
                    panic!("pending gadget transfer")
                })
                .await
                .unwrap();
        }
    }
    /// Both child and core have returned all DMA ownership.
    pub fn stopped(&self) -> bool {
        self.core.is_none() && self.peripheral.is_none() && self.host.is_none()
    }
}
