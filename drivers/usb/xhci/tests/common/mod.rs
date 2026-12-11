//! Test harness: a `Sim` around the xHCI model, the driver's values, and
//! the mailboxes a kernel would provide between its interrupt handler and
//! the owners of the rings.
#![allow(
    dead_code,
    unreachable_pub,
    clippy::missing_panics_doc,
    clippy::must_use_candidate,
    clippy::std_instead_of_core
)]

use std::collections::{HashMap, VecDeque};
use std::time::Duration;

use hw::{BusAddr, DmaBuffer};
use sim::{Sim, SimDma, SimMmio};
use xhci::ctrl::{CommandContext, CommandRing, Config, Controller, Timeouts};
use xhci::mem::{Dcbaa, DeviceContext, InputContext, Scratchpad};
use xhci::quirks::Quirks;
use xhci::regs::Speed;
use xhci::ring::EventRing;
use xhci::wire::context::HostInfo;
use xhci::wire::usb::{
    self, DescriptorIter, DeviceDescriptor, EndpointDescriptor, SetupPacket, SsEndpointCompanion,
};
use xhci::wire::{Command, CommandCompletionEvent, EndpointContext, Event, TransferEvent};
use xhci::xfer::{BulkRequest, Completion, ControlRequest, Interrupter, TdDone, TransferRing};
use xhci::{Irq, Result};
use xhci_model::{DeviceSpeed, ModelConfig, VirtualDevice, XhciModel};

pub type M = SimMmio<XhciModel>;
pub type D = SimDma<XhciModel>;

/// Where the "interrupt handler" (the pump) puts events for their owners.
#[derive(Default)]
pub struct Mailbox {
    pub commands: VecDeque<CommandCompletionEvent>,
    pub transfers: HashMap<(u8, u8), VecDeque<TransferEvent>>,
    pub ports: Vec<u8>,
    pub other: Vec<Event>,
    pub irqs: usize,
}

pub struct SlotMem {
    pub out: DeviceContext<D>,
    pub input: InputContext<D>,
    pub eps: HashMap<u8, TransferRing<D>>,
}

/// Everything about a device the harness enumerated.
#[derive(Debug, Clone, Copy)]
pub struct Enumerated {
    pub slot: u8,
    pub port: u8,
    pub speed: Speed,
    pub bulk_out: u8,
    pub bulk_in: u8,
    pub bulk_maxp: u16,
    pub ep0_maxp: u16,
}

pub struct Harness {
    pub sim: Sim<XhciModel>,
    pub ctrl: Controller<M>,
    pub intr: Interrupter<M, D>,
    pub cmd_ring: CommandRing<D>,
    pub dcbaa: Dcbaa<D>,
    pub scratchpad: Option<Scratchpad<D>>,
    pub mailbox: Mailbox,
    pub slots: HashMap<u8, SlotMem>,
    pub quirks: Quirks,
    pub ring_segments: usize,
    pub trbs_per_segment: u32,
    pub next_token: u32,
}

/// Service the interrupter the way an interrupt handler would and route
/// events to their owners' mailboxes.
pub fn pump(
    sim: &Sim<XhciModel>,
    ctrl: &Controller<M>,
    intr: &mut Interrupter<M, D>,
    mailbox: &mut Mailbox,
) {
    sim.tick();
    let route = |mailbox: &mut Mailbox, ev: Event| match ev {
        Event::CommandCompletion(c) => mailbox.commands.push_back(c),
        Event::Transfer(t) => mailbox
            .transfers
            .entry((t.slot_id, t.ep_id))
            .or_default()
            .push_back(t),
        Event::PortStatusChange { port_id, .. } => mailbox.ports.push(port_id),
        other => mailbox.other.push(other),
    };
    match ctrl.irq_handle(sim.mmio(), false).take_irq() {
        Irq::Events => {
            mailbox.irqs += 1;
            for ev in intr.events(sim) {
                route(mailbox, ev);
            }
        }
        Irq::NotOurs => {
            // Pure polling fallback: events may be waiting without EINT (a
            // host with MSI auto-clear). Drain anyway if the ring has one.
            if intr.peek_raw().is_some() {
                for ev in intr.events(sim) {
                    route(mailbox, ev);
                }
            }
        }
        Irq::ControllerError | Irq::Gone => {}
    }
}

impl Harness {
    /// A controller per `cfg` with `quirks`, memory allocated, not yet
    /// initialised. Rings use `trbs_per_segment` TRBs per segment and
    /// `segments` segments (small values exercise links and wraps).
    pub fn new(cfg: ModelConfig, quirks: Quirks, segments: usize, trbs_per_segment: u32) -> Self {
        // Keep the tests fast: Linux's 10 s reset / 5 s command timeouts
        // stay, but polling can be coarser than real hardware needs.
        Self::with_timeouts(cfg, quirks, segments, trbs_per_segment, &fast())
    }

    /// [`Harness::new`] with the driver's wait bounds given.
    pub fn with_timeouts(
        cfg: ModelConfig,
        quirks: Quirks,
        segments: usize,
        trbs_per_segment: u32,
        timeouts: &Timeouts,
    ) -> Self {
        let model = XhciModel::new(cfg);
        let sim = Sim::new(model, sim::DMA_BASE);
        let config = Config {
            timeouts: *timeouts,
            ..Config::new(quirks)
        };
        let ctrl = Controller::new(sim.mmio(), config).expect("probe");
        let caps = *ctrl.capabilities();
        let dcbaa = Dcbaa::new(sim.alloc(8 * 256, 64), caps.max_slots()).unwrap();
        let cmd_ring = CommandRing::new(
            sim.alloc(segments * trbs_per_segment as usize * 16, 64),
            trbs_per_segment,
            quirks,
        )
        .unwrap();
        let ev_segs = 2usize;
        let ev_per = 16u32;
        let event_ring =
            EventRing::new(sim.alloc(ev_segs * ev_per as usize * 16, 64), ev_per).unwrap();
        let erst = sim.alloc(16 * ev_segs, 64);
        let intr = Interrupter::new(
            ctrl.interrupter_window(sim.mmio(), 0),
            event_ring,
            erst,
            quirks,
        )
        .unwrap();
        Self {
            sim,
            ctrl,
            intr,
            cmd_ring,
            dcbaa,
            scratchpad: None,
            mailbox: Mailbox::default(),
            slots: HashMap::new(),
            quirks,
            ring_segments: segments,
            trbs_per_segment,
            next_token: 1,
        }
    }

    /// Default model, no quirks, Linux-sized rings.
    pub fn default() -> Self {
        Self::new(ModelConfig::default(), Quirks::NONE, 1, 256)
    }

    pub fn token(&mut self) -> u32 {
        self.next_token += 1;
        self.next_token
    }

    /// Full bring-up: BIOS handoff, halt, reset, program, run (the probe
    /// path a kernel takes).
    pub async fn bring_up(&mut self) -> Result<()> {
        let sim = self.sim.clone();
        self.ctrl.bios_handoff(&sim, false).await?;
        self.init_and_run().await
    }

    /// Let virtual time pass, ticking the model before and after so work a
    /// register write scheduled is seen (`Sim::advance` alone only runs
    /// ticks the model asked for at its last tick).
    pub fn advance(&self, d: Duration) {
        self.sim.tick();
        self.sim.advance(d);
        self.sim.tick();
    }

    /// Halt, reset, program and run (`xhci_gen_setup` after the handoff).
    pub async fn init_and_run(&mut self) -> Result<()> {
        let sim = self.sim.clone();
        self.ctrl.halt(&sim).await?;
        self.ctrl.reset(&sim).await?;
        let caps = *self.ctrl.capabilities();
        let n = caps.max_scratchpad_buffers();
        if n > 0 {
            let page = self.ctrl.page_size() as usize;
            let mut sp = Scratchpad::new(self.sim.alloc(8 * n as usize, 64), n).unwrap();
            for i in 0..n {
                let buf = self.sim.alloc(page, page as u64);
                sp.set(i, buf.bus_addr()).unwrap();
            }
            self.dcbaa.set_scratchpad(sp.bus_addr());
            self.scratchpad = Some(sp);
        }
        self.ctrl.program(&sim, &self.dcbaa, &self.cmd_ring);
        self.intr
            .program(&sim, self.quirks.contains(Quirks::WRITE_64_HI_LO));
        self.ctrl.run(&sim, &self.intr, 40_000).await
    }

    pub fn pump(&mut self) {
        pump(&self.sim, &self.ctrl, &mut self.intr, &mut self.mailbox);
    }

    pub fn attach(&mut self, port: u8, speed: DeviceSpeed) {
        self.sim
            .with_device(|m, _| m.attach(port, VirtualDevice::new(speed)));
        self.sim.tick();
    }

    pub fn detach(&mut self, port: u8) {
        self.sim.with_device(|m, bus| m.detach(port, bus));
        self.sim.tick();
    }

    /// Wait (virtual time) for a Port Status Change Event on `port`.
    pub async fn wait_port_event(&mut self, port: u8) -> Result<()> {
        let sim = self.sim.clone();
        let Harness {
            ctrl,
            intr,
            mailbox,
            ..
        } = self;
        let bound = hw::Bound::new(Duration::from_secs(2), Duration::from_millis(1));
        hw::wait::until(&sim, xhci::Wait::PortReset, bound, || {
            pump(&sim, ctrl, intr, mailbox);
            let pos = mailbox.ports.iter().position(|&p| p == port)?;
            mailbox.ports.remove(pos);
            Some(())
        })
        .await?;
        Ok(())
    }

    pub async fn command(&mut self, cmd: Command) -> Result<CommandCompletionEvent> {
        let sim = self.sim.clone();
        let Harness {
            ctrl,
            intr,
            mailbox,
            cmd_ring,
            ..
        } = self;
        let mut events = || {
            pump(&sim, ctrl, intr, mailbox);
            mailbox.commands.pop_front()
        };
        let mut cx = CommandContext {
            hal: &sim,
            ring: cmd_ring,
            events: &mut events,
        };
        ctrl.command(&mut cx, cmd).await
    }

    /// Run one typed command through the command context plumbing.
    pub async fn enable_slot(&mut self, slot_type: u8) -> Result<u8> {
        let ev = self.command(Command::EnableSlot { slot_type }).await?;
        if ev.slot_id == 0 {
            return Err(xhci::Fault::Protocol.into());
        }
        Ok(ev.slot_id)
    }
    pub async fn disable_slot(&mut self, slot: u8) -> Result<()> {
        self.command(Command::DisableSlot { slot_id: slot })
            .await
            .map(drop)
    }
    pub async fn address_device(&mut self, slot: u8, input: BusAddr, bsr: bool) -> Result<()> {
        let sim = self.sim.clone();
        let Harness {
            ctrl,
            intr,
            mailbox,
            cmd_ring,
            ..
        } = self;
        let mut events = || {
            pump(&sim, ctrl, intr, mailbox);
            mailbox.commands.pop_front()
        };
        let mut cx = CommandContext {
            hal: &sim,
            ring: cmd_ring,
            events: &mut events,
        };
        ctrl.address_device(&mut cx, slot, input, bsr).await
    }
    pub async fn configure_endpoint(
        &mut self,
        slot: u8,
        input: BusAddr,
        deconfigure: bool,
    ) -> Result<()> {
        self.command(Command::ConfigureEndpoint {
            input_context: input.0,
            slot_id: slot,
            deconfigure,
        })
        .await
        .map(drop)
    }
    pub async fn evaluate_context(&mut self, slot: u8, input: BusAddr) -> Result<()> {
        self.command(Command::EvaluateContext {
            input_context: input.0,
            slot_id: slot,
        })
        .await
        .map(drop)
    }
    pub async fn reset_endpoint(&mut self, slot: u8, dci: u8, tsp: bool) -> Result<()> {
        let sim = self.sim.clone();
        let Harness {
            ctrl,
            intr,
            mailbox,
            cmd_ring,
            ..
        } = self;
        let mut events = || {
            pump(&sim, ctrl, intr, mailbox);
            mailbox.commands.pop_front()
        };
        let mut cx = CommandContext {
            hal: &sim,
            ring: cmd_ring,
            events: &mut events,
        };
        ctrl.reset_endpoint(&mut cx, slot, dci, tsp).await
    }
    pub async fn stop_endpoint(&mut self, slot: u8, dci: u8, suspend: bool) -> Result<()> {
        self.command(Command::StopEndpoint {
            slot_id: slot,
            ep_id: dci,
            suspend,
        })
        .await
        .map(drop)
    }
    pub async fn set_tr_dequeue(
        &mut self,
        slot: u8,
        dci: u8,
        ptr: BusAddr,
        dcs: bool,
    ) -> Result<()> {
        let sim = self.sim.clone();
        let Harness {
            ctrl,
            intr,
            mailbox,
            cmd_ring,
            ..
        } = self;
        let mut events = || {
            pump(&sim, ctrl, intr, mailbox);
            mailbox.commands.pop_front()
        };
        let mut cx = CommandContext {
            hal: &sim,
            ring: cmd_ring,
            events: &mut events,
        };
        ctrl.set_tr_dequeue(&mut cx, slot, dci, ptr, dcs).await
    }
    pub async fn reset_device(&mut self, slot: u8) -> Result<()> {
        self.command(Command::ResetDevice { slot_id: slot })
            .await
            .map(drop)
    }

    /// Allocate a slot's contexts and EP0 ring after Enable Slot.
    pub fn alloc_slot(&mut self, slot: u8) {
        let csz = self.ctrl.context_size();
        let out = DeviceContext::new(self.sim.alloc(32 * 64, 64), csz).unwrap();
        let input = InputContext::new(self.sim.alloc(33 * 64, 64), csz).unwrap();
        self.dcbaa.set(slot, out.bus_addr()).unwrap();
        let mut eps = HashMap::new();
        eps.insert(1, self.new_ring());
        self.slots.insert(slot, SlotMem { out, input, eps });
    }

    pub fn new_ring(&self) -> TransferRing<D> {
        TransferRing::new(
            self.sim
                .alloc(self.ring_segments * self.trbs_per_segment as usize * 16, 64),
            self.trbs_per_segment,
            self.ctrl.quirks(),
            self.ctrl.hci_version(),
        )
        .unwrap()
    }

    /// A control transfer on EP0 with the data stage in `buf`.
    pub async fn control(&mut self, slot: u8, setup: SetupPacket, buf: BusAddr) -> Result<TdDone> {
        let token = self.token();
        let sim = self.sim.clone();
        let superspeed = self.slot_speed(slot).is_superspeed();
        let Harness {
            ctrl,
            intr,
            mailbox,
            slots,
            ..
        } = self;
        let ep0 = slots.get_mut(&slot).unwrap().eps.get_mut(&1).unwrap();
        let mut events = || {
            pump(&sim, ctrl, intr, mailbox);
            mailbox
                .transfers
                .get_mut(&(slot, 1))
                .and_then(VecDeque::pop_front)
        };
        let req = ControlRequest {
            setup,
            buffer: buf,
            token,
            interrupter: 0,
        };
        ctrl.control_transfer(&sim, slot, ep0, &req, superspeed, &mut events)
            .await
    }

    pub fn slot_speed(&self, slot: u8) -> Speed {
        let s = self.slots.get(&slot).unwrap().out.slot();
        Speed::from_default_psiv(s.speed)
    }

    /// Queue a bulk TD and ring the doorbell; returns the token.
    pub fn queue_bulk(
        &mut self,
        slot: u8,
        dci: u8,
        buf: BusAddr,
        len: u32,
        dir_in: bool,
        event_data: bool,
    ) -> Result<u32> {
        let token = self.token();
        let maxp = self.slots[&slot].out.endpoint(dci).max_packet_size;
        let ring = self
            .slots
            .get_mut(&slot)
            .unwrap()
            .eps
            .get_mut(&dci)
            .unwrap();
        ring.queue_bulk(
            &self.sim,
            &BulkRequest {
                buffer: buf,
                len,
                dir_in,
                max_packet: maxp,
                token,
                event_data: event_data.then_some(u64::from(token) << 8 | 0xED),
                zero_packet: false,
                interrupter: 0,
            },
        )?;
        self.ctrl.doorbells().ring(&self.sim, slot, dci, 0);
        Ok(token)
    }

    /// Feed forwarded events to an endpoint until `token` completes (or
    /// something else notable happens).
    pub async fn wait_transfer(
        &mut self,
        slot: u8,
        dci: u8,
        token: u32,
        timeout: Duration,
    ) -> Result<Completion> {
        let sim = self.sim.clone();
        let Harness {
            ctrl,
            intr,
            mailbox,
            slots,
            ..
        } = self;
        let ring = slots.get_mut(&slot).unwrap().eps.get_mut(&dci).unwrap();
        let bound = hw::Bound::new(timeout, Duration::from_micros(100));
        let r = hw::wait::until(&sim, xhci::Wait::ControlTransfer, bound, || {
            pump(&sim, ctrl, intr, mailbox);
            while let Some(ev) = mailbox
                .transfers
                .get_mut(&(slot, dci))
                .and_then(VecDeque::pop_front)
            {
                match ring.complete(&ev) {
                    Completion::Done(d) if d.token == token => return Some(Completion::Done(d)),
                    Completion::Stopped {
                        token: t,
                        transferred,
                    } if t == token => {
                        return Some(Completion::Stopped {
                            token: t,
                            transferred,
                        });
                    }
                    Completion::SoftRetry { token: t } if t == token => {
                        return Some(Completion::SoftRetry { token: t });
                    }
                    Completion::Done(_)
                    | Completion::Partial
                    | Completion::Ignored
                    | Completion::Stopped { .. }
                    | Completion::SoftRetry { .. }
                    | Completion::Skipped(_) => {}
                    Completion::Unmatched => return Some(Completion::Unmatched),
                }
            }
            None
        })
        .await?;
        Ok(r)
    }

    /// Bulk loopback: write `data` out, read it back, compare.
    pub async fn loopback(
        &mut self,
        dev: &Enumerated,
        data: &[u8],
        event_data: bool,
    ) -> Result<()> {
        let mut out = self.sim.alloc(data.len().max(1) + 4096, 4096);
        out.write_bytes(0, data);
        // A block layer's dma_map: the payload is the device's now.
        out.sync_for_device(0, data.len());
        let inb = self.sim.alloc(data.len().max(1) + 4096, 4096);
        let t_out = self.queue_bulk(
            dev.slot,
            dev.bulk_out,
            out.bus_addr(),
            data.len() as u32,
            false,
            event_data,
        )?;
        let t_in = self.queue_bulk(
            dev.slot,
            dev.bulk_in,
            inb.bus_addr(),
            data.len() as u32,
            true,
            event_data,
        )?;
        let c = self
            .wait_transfer(dev.slot, dev.bulk_out, t_out, Duration::from_secs(1))
            .await?;
        let Completion::Done(d) = c else {
            panic!("out: {c:?}")
        };
        assert_eq!(d.transferred, data.len() as u32, "out length");
        let c = self
            .wait_transfer(dev.slot, dev.bulk_in, t_in, Duration::from_secs(1))
            .await?;
        let Completion::Done(d) = c else {
            panic!("in: {c:?}")
        };
        assert_eq!(d.transferred, data.len() as u32, "in length");
        let mut got = vec![0u8; data.len()];
        inb.sync_for_cpu(0, data.len());
        inb.read_bytes(0, &mut got);
        assert!(got == data, "loopback data mismatch");
        Ok(())
    }

    /// Enumerate the device on `port` the way Linux's hub code drives the
    /// xHCI driver (the "new scheme": Address Device with BSR, 8-byte
    /// descriptor read, Address Device, EP0 max packet fix-up, descriptors,
    /// Configure Endpoint, SET_CONFIGURATION).
    pub async fn enumerate(&mut self, port: u8) -> Result<Enumerated> {
        let sim = self.sim.clone();
        let portsc = self.ctrl.port(port).reset(&sim).await?;
        assert!(
            portsc.is_enabled(),
            "port not enabled after reset: {portsc:?}"
        );
        let slot_type = self.ctrl.slot_type(port);
        let slot = self.enable_slot(slot_type).await?;
        self.alloc_slot(slot);
        let ep0_deq = self.slots[&slot].eps[&1].dequeue_pointer();
        let (slot_ctx, ep0_ctx, speed) = self.ctrl.new_device_contexts(port, portsc, ep0_deq);
        let input_addr = {
            let mem = self.slots.get_mut(&slot).unwrap();
            mem.input.prepare_address(&slot_ctx, &ep0_ctx);
            mem.input.bus_addr()
        };
        self.address_device(slot, input_addr, true).await?;
        // First 8 bytes of the device descriptor on the default address.
        let dbuf = self.sim.alloc(4096, 4096);
        let done = self
            .control(
                slot,
                SetupPacket::get_descriptor(usb::descriptor::DEVICE, 0, 0, 8),
                dbuf.bus_addr(),
            )
            .await?;
        assert_eq!(done.transferred, 8);
        let mut b = [0u8; 8];
        dbuf.sync_for_cpu(0, 8);
        dbuf.read_bytes(0, &mut b);
        let dd = DeviceDescriptor::parse(&b).unwrap();
        let ep0_maxp = dd.ep0_max_packet(speed.is_superspeed());
        // The EP0 ring moved: refresh its dequeue pointer before addressing
        // for real (Linux xhci_copy_ep0_dequeue_into_input_ctx).
        {
            let mem = self.slots.get_mut(&slot).unwrap();
            let deq = mem.eps[&1].dequeue_pointer();
            mem.input.prepare_address_update(deq);
        }
        self.address_device(slot, input_addr, false).await?;
        // EP0 max packet fix-up (Linux xhci_check_ep0_maxpacket).
        let hw = self.slots[&slot].out.endpoint(1);
        if hw.max_packet_size != ep0_maxp {
            let mem = self.slots.get_mut(&slot).unwrap();
            mem.input.prepare_ep0_max_packet(&hw, ep0_maxp);
            self.evaluate_context(slot, input_addr).await?;
            assert_eq!(self.slots[&slot].out.endpoint(1).max_packet_size, ep0_maxp);
        }
        // Full descriptors.
        let done = self
            .control(
                slot,
                SetupPacket::get_descriptor(usb::descriptor::DEVICE, 0, 0, 18),
                dbuf.bus_addr(),
            )
            .await?;
        assert_eq!(done.transferred, 18);
        let done = self
            .control(
                slot,
                SetupPacket::get_descriptor(usb::descriptor::CONFIG, 0, 0, 9),
                dbuf.bus_addr(),
            )
            .await?;
        assert_eq!(done.transferred, 9);
        let mut hdr = [0u8; 9];
        dbuf.sync_for_cpu(0, 9);
        dbuf.read_bytes(0, &mut hdr);
        let cfg = usb::ConfigDescriptor::parse(&hdr).unwrap();
        let done = self
            .control(
                slot,
                SetupPacket::get_descriptor(usb::descriptor::CONFIG, 0, 0, cfg.total_length),
                dbuf.bus_addr(),
            )
            .await?;
        assert_eq!(done.transferred, u32::from(cfg.total_length));
        let mut blob = vec![0u8; cfg.total_length as usize];
        dbuf.sync_for_cpu(0, blob.len());
        dbuf.read_bytes(0, &mut blob);
        // Endpoints and their companions.
        let mut eps: Vec<(EndpointDescriptor, Option<SsEndpointCompanion>)> = Vec::new();
        for (ty, d) in DescriptorIter::new(&blob) {
            if ty == usb::descriptor::ENDPOINT {
                eps.push((EndpointDescriptor::parse(d).unwrap(), None));
            } else if ty == usb::descriptor::SS_ENDPOINT_COMPANION
                && let Some(last) = eps.last_mut()
            {
                last.1 = SsEndpointCompanion::parse(d);
            }
        }
        assert_eq!(eps.len(), 2);
        let host = HostInfo {
            hci_version: self.ctrl.hci_version(),
            lec: self
                .ctrl
                .capabilities()
                .hccparams2
                .is_set(xhci::regs::Hccparams2::LEC),
            limits: self.quirks.interval_limits(),
        };
        let mut add = Vec::new();
        let (mut bulk_out, mut bulk_in, mut bulk_maxp) = (0u8, 0u8, 0u16);
        for (ed, comp) in &eps {
            let dci = ed.dci();
            let ring = self.new_ring();
            let (deq, dcs) = ring.dequeue_pointer();
            let ctx = EndpointContext::from_descriptor(ed, comp.as_ref(), speed, host, deq.0, dcs);
            self.slots.get_mut(&slot).unwrap().eps.insert(dci, ring);
            if ed.is_in() {
                bulk_in = dci;
            } else {
                bulk_out = dci;
            }
            bulk_maxp = ctx.max_packet_size;
            add.push((dci, ctx));
        }
        {
            let mem = self.slots.get_mut(&slot).unwrap();
            let slot_out = mem.out.slot();
            mem.input.prepare_configure(&slot_out, &add, 0);
        }
        self.configure_endpoint(slot, input_addr, false).await?;
        let done = self
            .control(
                slot,
                SetupPacket::set_configuration(cfg.configuration_value),
                BusAddr(0),
            )
            .await?;
        assert_eq!(done.transferred, 0);
        Ok(Enumerated {
            slot,
            port,
            speed,
            bulk_out,
            bulk_in,
            bulk_maxp,
            ep0_maxp,
        })
    }

    /// Enumerate and verify with a probe transfer.
    pub async fn enumerate_checked(&mut self, port: u8) -> Result<Enumerated> {
        let dev = self.enumerate(port).await?;
        assert_eq!(self.sim.with_device(|m, _| m.slot_state(dev.slot)), Some(3));
        Ok(dev)
    }
}

/// Deterministic pseudo-random bytes.
pub fn pattern(len: usize, seed: u32) -> Vec<u8> {
    let mut x = seed.wrapping_mul(2_654_435_761).wrapping_add(1);
    (0..len)
        .map(|_| {
            x ^= x << 13;
            x ^= x >> 17;
            x ^= x << 5;
            (x >> 8) as u8
        })
        .collect()
}

/// The test timeouts: Linux's limits (10 s reset, 5 s commands stay),
/// polled every 100 µs instead of every 50 µs or 10 µs so virtual time
/// moves in coarser steps.
pub fn fast() -> Timeouts {
    let p = Duration::from_micros(100);
    let t = Timeouts::LINUX;
    let poll = |b: hw::Bound| hw::Bound::new(b.limit, p);
    Timeouts {
        halt: poll(t.halt),
        reset: poll(t.reset),
        bios_handoff: poll(t.bios_handoff),
        handoff_ready: poll(t.handoff_ready),
        abort: poll(t.abort),
        event_poll: p,
        ..t
    }
}

/// The four `regs!` maps placed where this controller's capability
/// registers put them: one map for the whole BAR, as the trace sees it.
pub fn bar_map(caps: &xhci::regs::Capabilities) -> hw::regmap::RegMap {
    use hw::regmap::{RegInfo, Shape};
    use xhci::regs::{XHCI_CAP, XHCI_DB, XHCI_OP, XHCI_RT};
    let mut rows = Vec::new();
    // Arrays sized to this controller, so a port array cannot swallow the
    // extended capabilities that follow the ports in the BAR.
    for (map, base, count) in [
        (XHCI_CAP, 0, 0),
        (XHCI_OP, caps.op_base(), usize::from(caps.max_ports())),
        (
            XHCI_RT,
            caps.rt_base(),
            usize::from(caps.max_interrupters()),
        ),
        (XHCI_DB, caps.db_base(), usize::from(caps.max_slots()) + 1),
    ] {
        rows.extend(map.iter().map(|r| RegInfo {
            offset: r.offset + base,
            shape: match r.shape {
                Shape::Array { stride, .. } => Shape::Array { count, stride },
                s => s,
            },
            ..*r
        }));
    }
    Box::leak(rows.into_boxed_slice())
}

/// `probe`'s fence and sync auditors over everything `sim` recorded,
/// printing each finding with the decoded records it spans.
pub fn assert_audit_clean(sim: &Sim<XhciModel>, caps: &xhci::regs::Capabilities) {
    use probe::{audit, decode};
    let t = sim.records();
    let map = bar_map(caps);
    let unfenced: Vec<_> = audit::fences(&t, map).collect();
    for f in &unfenced {
        eprintln!(
            "{f}\n{}",
            decode::with(map).span(&t, f.dma.saturating_sub(2), f.write)
        );
    }
    let unsynced: Vec<_> = audit::sync(&t, map).collect();
    for u in &unsynced {
        let (from, to) = match *u {
            audit::Unsynced::Write { write, fence, .. } => (write, fence),
            audit::Unsynced::Read { read, .. } => (read.saturating_sub(4), read),
        };
        eprintln!("{u}\n{}", decode::with(map).span(&t, from, to));
    }
    assert_eq!(
        unfenced,
        [],
        "xhci: register writes not ordered after DMA writes"
    );
    assert_eq!(unsynced, [], "xhci: DMA accesses without cache maintenance");
}
