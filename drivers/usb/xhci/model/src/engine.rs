//! The moving parts: timers, the command ring consumer, transfer ring
//! consumers, the event ring producer and the root hub ports.

mod isoch;

use sim::{Bus, BusAddr};

use crate::layout::*;
use crate::usbdev::{BulkResult, ControlResult};
use crate::{Record, XhciModel};

#[inline]
fn rd(bus: &Bus, addr: u64) -> [u32; 4] {
    let mut b = [0u8; 16];
    bus.read(BusAddr(addr), &mut b);
    [
        u32::from_le_bytes([b[0], b[1], b[2], b[3]]),
        u32::from_le_bytes([b[4], b[5], b[6], b[7]]),
        u32::from_le_bytes([b[8], b[9], b[10], b[11]]),
        u32::from_le_bytes([b[12], b[13], b[14], b[15]]),
    ]
}

#[inline]
fn wr(bus: &mut Bus, addr: u64, dw: [u32; 4]) {
    let mut b = [0u8; 16];
    for (i, d) in dw.iter().enumerate() {
        b[i * 4..i * 4 + 4].copy_from_slice(&d.to_le_bytes());
    }
    bus.write(BusAddr(addr), &b);
}

#[inline]
fn rd32(bus: &Bus, addr: u64) -> u32 {
    bus.read_u32_le(BusAddr(addr))
}

#[inline]
fn wr32(bus: &mut Bus, addr: u64, v: u32) {
    bus.write_u32_le(BusAddr(addr), v);
}

/// Result of executing one command.
struct CmdResult {
    code: u32,
    slot: u8,
    param: u32,
}

impl XhciModel {
    // ------------------------------------------------------------------
    // Timers.
    // ------------------------------------------------------------------

    pub(crate) fn run_timers(&mut self, bus: &mut Bus) {
        let now = self.now;
        if self.faults.raise_hce {
            self.faults.raise_hce = false;
            self.usbsts |= STS_HCE | STS_HCH;
            self.usbcmd &= !CMD_RS;
            self.crcr_running = false;
            self.cmd_work_at = None;
            self.xfer_work_at = None;
        }
        if let Some(t) = self.reset_at.filter(|t| *t <= now) {
            // HCRST clears a Host Controller Error, so it runs even then.
            self.reset_at = None;
            self.complete_reset(bus);
            self.cnr_at = Some(t + self.cfg.cnr_delay);
        }
        if self.usbsts & STS_HCE != 0 {
            return;
        }
        if self.legacy_release_at.is_some_and(|t| t <= now) {
            self.legacy_release_at = None;
            self.legsup &= !LEGSUP_BIOS_OWNED;
            // SMI on OS ownership change (RW1C event bit 29).
            self.legctl |= 1 << 29;
        }
        if self.cnr_at.is_some_and(|t| t <= now) {
            self.cnr_at = None;
            self.usbsts &= !STS_CNR;
        }
        if self.context_at.is_some_and(|t| t <= now) {
            self.context_at = None;
            if self.usbsts & STS_SSS != 0 {
                self.usbsts &= !STS_SSS;
                self.saved = Some(self.register_image());
                self.records.push(Record::Saved);
            } else {
                self.usbsts &= !STS_RSS;
                if self.faults.fail_restore || self.saved.take() != Some(self.register_image()) {
                    self.usbsts |= STS_SRE;
                } else {
                    self.records.push(Record::Restored);
                }
            }
        }
        if self.halt_at.is_some_and(|t| t <= now) {
            self.halt_at = None;
            self.usbsts |= STS_HCH;
            self.crcr_running = false;
            self.cmd_work_at = None;
            self.xfer_work_at = None;
        }
        if self.start_at.is_some_and(|t| t <= now) {
            self.start_at = None;
            if self.usbcmd & CMD_RS != 0 {
                self.usbsts &= !STS_HCH;
            }
        }
        for i in 0..self.ports.len() {
            let port = (i + 1) as u8;
            if self.ports[i].train_end.is_some_and(|t| t <= now) {
                self.ports[i].train_end = None;
                self.link_trained(port);
            }
            if self.ports[i].reset_end.is_some_and(|t| t <= now) {
                self.ports[i].reset_end = None;
                self.port_reset_done(port);
            }
        }
        if self.is_running() {
            let pending = std::mem::take(&mut self.port_event_pending);
            for port in pending {
                self.push_event(
                    bus,
                    [
                        u32::from(port) << 24,
                        0,
                        CC_SUCCESS << 24,
                        TRB_PORT_STATUS_CHANGE << 10,
                    ],
                );
                self.usbsts |= STS_PCD;
            }
        }
        if self.cmd_work_at.is_some_and(|t| t <= now) {
            self.cmd_work_at = None;
            if self.is_running() && !self.faults.stall_command_ring {
                self.run_commands(bus);
            }
        }
        if self.xfer_work_at.is_some_and(|t| t <= now) {
            self.xfer_work_at = None;
            if self.is_running() {
                self.run_transfers(bus);
            }
        }
    }

    fn complete_reset(&mut self, bus: &mut Bus) {
        let _ = bus;
        self.usbcmd = 0;
        self.usbsts = STS_HCH | STS_CNR;
        self.context_at = None;
        self.saved = None;
        self.dnctrl = 0;
        self.crcr_ptr = 0;
        self.crcr_rcs = false;
        self.crcr_running = false;
        self.dcbaap = 0;
        self.config = 0;
        for ir in &mut self.irs {
            *ir = crate::Interrupter::default();
        }
        self.reset_slots();
        self.cmd_deq = 0;
        self.cmd_ccs = true;
        self.cmd_work_at = None;
        self.xfer_work_at = None;
        self.port_event_pending.clear();
        // Ports go back to their power-on state; attached devices are
        // re-detected (CSC set) like a fresh connect.
        for i in 0..self.ports.len() {
            let port = (i + 1) as u8;
            let has_dev = self.ports[i].device.is_some();
            self.ports[i].portsc = PORT_PP | (PLS_RXDETECT << PORT_PLS_SHIFT);
            self.ports[i].reset_end = None;
            self.ports[i].train_end = None;
            self.ports[i].pmsc = 0;
            self.ports[i].hlpmc = 0;
            if let Some(d) = self.ports[i].device.as_mut() {
                d.reset();
            }
            if has_dev {
                if self.is_usb3_port(port) {
                    self.ports[i].train_end = Some(self.now + self.cfg.link_training);
                } else {
                    self.ports[i].portsc |= PORT_CCS | (PLS_POLLING << PORT_PLS_SHIFT);
                    self.port_change(port, PORT_CSC);
                }
            }
        }
        self.records.push(Record::Reset);
    }

    fn link_trained(&mut self, port: u8) {
        let idx = port as usize - 1;
        let Some(psiv) = self.ports[idx].device.as_ref().map(|d| d.speed.psiv()) else {
            return;
        };
        let p = &mut self.ports[idx];
        p.portsc = (p.portsc & !(PORT_PLS_MASK | PORT_SPEED_MASK))
            | PORT_CCS
            | PORT_PED
            | (PLS_U0 << PORT_PLS_SHIFT)
            | (psiv << PORT_SPEED_SHIFT);
        self.port_change(port, PORT_CSC);
    }

    fn port_reset_done(&mut self, port: u8) {
        let idx = port as usize - 1;
        let warm = self.ports[idx].warm;
        let speed = self.ports[idx].device.as_mut().map(|d| {
            d.reset();
            d.speed.psiv()
        });
        let p = &mut self.ports[idx];
        p.portsc &= !(PORT_PR | PORT_PLS_MASK | PORT_SPEED_MASK | PORT_PED);
        let mut change = PORT_PRC;
        if let Some(psiv) = speed {
            p.portsc |= PORT_PED | (PLS_U0 << PORT_PLS_SHIFT) | (psiv << PORT_SPEED_SHIFT);
        } else {
            p.portsc |= PLS_RXDETECT << PORT_PLS_SHIFT;
        }
        if warm {
            change |= PORT_WRC;
        }
        self.port_change(port, change);
    }

    // ------------------------------------------------------------------
    // Event ring.
    // ------------------------------------------------------------------

    fn load_erst(&mut self, bus: &Bus, n: usize) {
        let ir = &mut self.irs[n];
        if ir.loaded_from == (ir.erstba, ir.erstsz) && !ir.segments.is_empty() {
            return;
        }
        ir.segments.clear();
        for i in 0..ir.erstsz.min(64) as u64 {
            let e = ir.erstba + i * 16;
            let base = bus.read_u64_le(BusAddr(e)) & !0x3f;
            let size = rd32(bus, e + 8) & 0xffff;
            if base != 0 && size >= 16 {
                ir.segments.push((base, size));
            }
        }
        ir.seg = 0;
        ir.idx = 0;
        ir.pcs = true;
        ir.full = false;
        ir.loaded_from = (ir.erstba, ir.erstsz);
    }

    fn enq_addr(ir: &crate::Interrupter) -> Option<u64> {
        ir.segments
            .get(ir.seg)
            .map(|(b, _)| b + u64::from(ir.idx) * 16)
    }

    fn advance_enq(ir: &mut crate::Interrupter) {
        ir.idx += 1;
        if ir.idx >= ir.segments[ir.seg].1 {
            ir.idx = 0;
            ir.seg += 1;
            if ir.seg >= ir.segments.len() {
                ir.seg = 0;
                ir.pcs = !ir.pcs;
            }
        }
    }

    pub(crate) fn erdp_moved(&mut self, n: usize, bus: &mut Bus) {
        self.load_erst(bus, n);
        let ir = &mut self.irs[n];
        if ir.full {
            let mut probe = ir.clone();
            Self::advance_enq(&mut probe);
            if Self::enq_addr(&probe) != Some(ir.erdp & !0xf) {
                ir.full = false;
            }
        }
    }

    /// Write an event TRB to interrupter 0 (4.9.4), raising the interrupt.
    pub(crate) fn push_event(&mut self, bus: &mut Bus, trb: [u32; 4]) {
        self.push_event_n(bus, 0, trb, true);
    }

    fn push_event_n(&mut self, bus: &mut Bus, n: usize, mut trb: [u32; 4], interrupt: bool) {
        if n >= self.irs.len() {
            self.records.push(Record::EventDropped);
            return;
        }
        self.load_erst(bus, n);
        let ir = &mut self.irs[n];
        if ir.segments.is_empty() || ir.full {
            self.records.push(Record::EventDropped);
            return;
        }
        let Some(addr) = Self::enq_addr(ir) else {
            self.records.push(Record::EventDropped);
            return;
        };
        let mut probe = ir.clone();
        Self::advance_enq(&mut probe);
        let next = Self::enq_addr(&probe).unwrap_or(0);
        let dequeue = ir.erdp & !0xf;
        if next == dequeue {
            // One slot left: the ring is about to be full. Write Event Ring
            // Full Error as the last entry and stop until ERDP moves.
            trb = [0, 0, CC_EVENT_RING_FULL << 24, TRB_HC_EVENT << 10];
            ir.full = true;
        }
        trb[3] = (trb[3] & !TRB_C) | u32::from(ir.pcs);
        wr(bus, addr, trb);
        Self::advance_enq(ir);
        if interrupt || ir.full {
            ir.iman |= IMAN_IP;
            ir.erdp |= ERDP_EHB;
            self.usbsts |= STS_EINT;
        }
        self.records.push(Record::Event(trb_type(trb[3])));
    }

    // ------------------------------------------------------------------
    // Doorbells.
    // ------------------------------------------------------------------

    pub(crate) fn doorbell(&mut self, slot: u8, value: u32, bus: &mut Bus) {
        let _ = bus;
        if !self.is_running() || self.usbsts & STS_CNR != 0 {
            return;
        }
        let target = (value & 0xff) as u8;
        self.records.push(Record::Doorbell(slot, target));
        if slot == 0 {
            self.crcr_running = true;
            if self.cmd_work_at.is_none() {
                self.cmd_work_at = Some(self.now + self.cfg.command_latency);
            }
            return;
        }
        if slot as usize >= self.slots.len() || !self.slots[slot as usize].enabled {
            return;
        }
        if target == 0 || target > 31 {
            return;
        }
        let ep = &mut self.slots[slot as usize].eps[target as usize];
        // DB Stream ID (bits 31:16) selects the stream to serve (4.12.2).
        let stream = (value >> 16) as u16;
        if ep.max_pstreams > 0 {
            let entries = 1u32 << (ep.max_pstreams + 1);
            if stream == 0 || u32::from(stream) >= entries {
                return;
            }
            if !ep.pending_streams.contains(&stream) {
                ep.pending_streams.push(stream);
            }
        }
        if !ep.pending && matches!(ep.ep_type, 1 | 5) {
            let ist = self.cfg.isoch_threshold;
            let offset = u64::from(ist & 7) * if ist & 8 == 0 { 1 } else { 8 };
            ep.iso_next = ep.iso_next.max(self.now.as_nanos() / 125_000 + offset);
        }
        match ep.state {
            EP_RUNNING => ep.pending = true,
            EP_STOPPED => {
                ep.state = EP_RUNNING;
                ep.pending = true;
            }
            _ => return,
        }
        self.schedule_xfer(self.now + self.cfg.transfer_latency);
    }

    fn schedule_xfer(&mut self, at: sim::Instant) {
        if self.xfer_work_at.is_none_or(|old| at < old) {
            self.xfer_work_at = Some(at);
        }
    }

    // ------------------------------------------------------------------
    // Command ring.
    // ------------------------------------------------------------------

    pub(crate) fn abort_command_ring(&mut self, bus: &mut Bus) {
        self.crcr_running = false;
        self.cmd_work_at = None;
        self.faults.stall_command_ring = false;
        self.records.push(Record::CommandAbort);
        if !self.faults.drop_command_stop_event {
            self.push_event(
                bus,
                [
                    self.cmd_deq as u32,
                    (self.cmd_deq >> 32) as u32,
                    CC_COMMAND_RING_STOPPED << 24,
                    TRB_CMD_COMPLETION << 10,
                ],
            );
        }
    }

    pub(crate) fn stop_command_ring(&mut self, bus: &mut Bus) {
        self.abort_command_ring(bus);
    }

    fn run_commands(&mut self, bus: &mut Bus) {
        let mut guard = 0;
        loop {
            guard += 1;
            if guard > 4096 {
                break;
            }
            let trb = rd(bus, self.cmd_deq);
            if (trb[3] & TRB_C != 0) != self.cmd_ccs {
                break; // ring empty
            }
            let ty = trb_type(trb[3]);
            if ty == TRB_LINK {
                let target = u64::from(trb[0]) | (u64::from(trb[1]) << 32);
                if trb[3] & TRB_TC != 0 {
                    self.cmd_ccs = !self.cmd_ccs;
                }
                self.cmd_deq = target & !0xf;
                continue;
            }
            let addr = self.cmd_deq;
            let res = if let Some(code) = self.faults.force_next_command_code.take() {
                CmdResult {
                    code: u32::from(code),
                    slot: trb_slot(trb[3]) as u8,
                    param: 0,
                }
            } else {
                self.execute(bus, trb)
            };
            self.records.push(Record::Command {
                trb_type: ty,
                slot: res.slot,
                code: res.code,
            });
            self.cmd_deq += 16;
            if self.faults.drop_next_command_event {
                self.faults.drop_next_command_event = false;
            } else {
                self.push_event(
                    bus,
                    [
                        addr as u32,
                        (addr >> 32) as u32,
                        (res.param & 0xff_ffff) | (res.code << 24),
                        (TRB_CMD_COMPLETION << 10) | (u32::from(res.slot) << 24),
                    ],
                );
            }
            if !self.crcr_running {
                break;
            }
        }
    }

    fn slot_ok(&self, slot: u8) -> Result<(), u32> {
        if slot == 0 || slot as usize >= self.slots.len() || !self.slots[slot as usize].enabled {
            return Err(CC_SLOT_NOT_ENABLED);
        }
        Ok(())
    }

    fn out_ctx(&self, bus: &Bus, slot: u8) -> u64 {
        bus.read_u64_le(BusAddr(self.dcbaap + 8 * u64::from(slot))) & !0x3f
    }

    /// The four raw dwords at the start of a slot's current output
    /// context, read via DCBAA. Disabled slots have no context.
    pub fn slot_context(&self, bus: &Bus, slot: u8) -> Option<[u32; 4]> {
        let s = self.slots.get(usize::from(slot))?;
        if !s.enabled || self.dcbaap == 0 {
            return None;
        }
        let base = self.out_ctx(bus, slot);
        (base != 0).then(|| rd(bus, base))
    }

    fn write_slot_ctx(&self, bus: &mut Bus, slot: u8) {
        let base = self.out_ctx(bus, slot);
        if base == 0 {
            return;
        }
        let s = &self.slots[slot as usize];
        let dw3 = u32::from(s.address) | (s.state << 27);
        wr32(bus, base + 12, dw3);
    }

    fn write_ep_ctx(&self, bus: &mut Bus, slot: u8, dci: u8) {
        let base = self.out_ctx(bus, slot);
        if base == 0 {
            return;
        }
        let e = &self.slots[slot as usize].eps[dci as usize];
        let off = base + u64::from(dci) * self.csz();
        let dw0 = (rd32(bus, off) & !0x7) | e.state;
        wr32(bus, off, dw0);
        let dw1 = (rd32(bus, off + 4) & !(0xffff << 16 | 0x7 << 3))
            | (u32::from(e.max_packet) << 16)
            | (e.ep_type << 3);
        wr32(bus, off + 4, dw1);
        if e.max_pstreams > 0 {
            // With streams the context keeps the array; each stream's
            // dequeue lives in its Stream Context.
            bus.write_u64_le(BusAddr(off + 8), e.stream_array);
            if e.stream != 0 {
                self.store_stream(bus, slot, dci);
            }
            return;
        }
        let deq = (e.deq & !0xf) | u64::from(e.ccs);
        bus.write_u64_le(BusAddr(off + 8), deq);
    }

    /// Write the loaded stream's dequeue back to its Stream Context
    /// (6.2.4.1: TR Dequeue | SCT primary ring | DCS).
    fn store_stream(&self, bus: &mut Bus, slot: u8, dci: u8) {
        let e = &self.slots[slot as usize].eps[dci as usize];
        let at = e.stream_array + 16 * u64::from(e.stream);
        let v = (e.deq & !0xf) | (1 << 1) | u64::from(e.ccs);
        bus.write_u64_le(BusAddr(at), v);
    }

    /// Load stream `stream`'s ring into the endpoint's dequeue state.
    fn load_stream(&mut self, bus: &Bus, slot: u8, dci: u8, stream: u16) {
        let e = &mut self.slots[slot as usize].eps[dci as usize];
        let v = bus.read_u64_le(BusAddr(e.stream_array + 16 * u64::from(stream)));
        e.stream = stream;
        e.deq = v & !0xf;
        e.ccs = v & 1 != 0;
    }

    fn execute(&mut self, bus: &mut Bus, trb: [u32; 4]) -> CmdResult {
        let ty = trb_type(trb[3]);
        let slot = trb_slot(trb[3]) as u8;
        let dci = trb_ep(trb[3]) as u8;
        let ptr = (u64::from(trb[0]) | (u64::from(trb[1]) << 32)) & !0xf;
        let ok = |slot| CmdResult {
            code: CC_SUCCESS,
            slot,
            param: 0,
        };
        let err = |code, slot| CmdResult {
            code,
            slot,
            param: 0,
        };
        match ty {
            TRB_NOOP_CMD => ok(0),
            TRB_ENABLE_SLOT => {
                let max = {
                    let m = (self.config & 0xff) as usize;
                    if m == 0 {
                        self.cfg.max_slots as usize
                    } else {
                        m.min(self.cfg.max_slots as usize)
                    }
                };
                match (1..=max).find(|&i| !self.slots[i].enabled) {
                    Some(i) => {
                        let s = &mut self.slots[i];
                        s.enabled = true;
                        s.state = SLOT_ENABLED;
                        s.port = 0;
                        s.route = [0; 5];
                        s.address = 0;
                        for e in &mut s.eps {
                            *e = crate::Endpoint::default();
                        }
                        ok(i as u8)
                    }
                    None => err(CC_NO_SLOTS, 0),
                }
            }
            TRB_DISABLE_SLOT => {
                if let Err(c) = self.slot_ok(slot) {
                    return err(c, slot);
                }
                self.slots[slot as usize].enabled = false;
                ok(slot)
            }
            TRB_ADDRESS_DEVICE => {
                if let Err(c) = self.slot_ok(slot) {
                    return err(c, slot);
                }
                let bsr = trb[3] & TRB_BSR != 0;
                let state = self.slots[slot as usize].state;
                if !(state == SLOT_ENABLED || (state == SLOT_DEFAULT && !bsr)) {
                    return err(CC_CONTEXT_STATE_ERROR, slot);
                }
                let csz = self.csz();
                let add = rd32(bus, ptr + 4);
                if add & 0x3 != 0x3 {
                    return err(CC_TRB_ERROR, slot);
                }
                let s_dw0 = rd32(bus, ptr + csz);
                let s_dw1 = rd32(bus, ptr + csz + 4);
                let port = ((s_dw1 >> 16) & 0xff) as u8;
                if port == 0 || port > self.num_ports() {
                    return err(CC_PARAMETER_ERROR, slot);
                }
                let s_dw2 = rd32(bus, ptr + csz + 8);
                let Some(route) = self.resolve(bus, port, s_dw0, s_dw2) else {
                    return err(CC_PARAMETER_ERROR, slot);
                };
                let e0 = ptr + 2 * csz;
                let e_dw0 = rd32(bus, e0);
                let e_dw1 = rd32(bus, e0 + 4);
                let e_deq = bus.read_u64_le(BusAddr(e0 + 8));
                if (e_dw1 >> 3) & 0x7 != 4 {
                    return err(CC_PARAMETER_ERROR, slot);
                }
                let out = self.out_ctx(bus, slot);
                if out == 0 {
                    return err(CC_PARAMETER_ERROR, slot);
                }
                let Some(device) = self.routed_target(port, route, 4) else {
                    return err(CC_USB_TRANSACTION_ERROR, slot);
                };
                let speed = (s_dw0 >> 20) & 15;
                if (device.speed().psiv() != speed && !(speed >= 4 && device.speed().is_usb3()))
                    || device.address() != 0
                {
                    return err(CC_USB_TRANSACTION_ERROR, slot);
                }
                if !bsr {
                    let mut setup = [0u8; 8];
                    setup[1] = 0x05;
                    setup[2] = slot;
                    if let ControlResult::Stall = device.control(setup, &[]) {
                        return err(CC_USB_TRANSACTION_ERROR, slot);
                    }
                    self.records.push(Record::SetAddress(port, slot));
                }
                {
                    let s = &mut self.slots[slot as usize];
                    s.port = port;
                    s.route = route;
                    s.state = if bsr { SLOT_DEFAULT } else { SLOT_ADDRESSED };
                    if !bsr {
                        s.address = slot;
                    }
                    let ep0 = &mut s.eps[1];
                    ep0.state = EP_RUNNING;
                    ep0.ep_type = 4;
                    ep0.max_packet = (e_dw1 >> 16) as u16;
                    ep0.deq = e_deq & !0xf;
                    ep0.ccs = e_deq & 1 != 0;
                    ep0.setup = None;
                    ep0.in_data = None;
                    ep0.out_data.clear();
                }
                // Output slot context: copy dwords 0..2 from the input, state/address in dword 3.
                wr32(bus, out, s_dw0);
                wr32(bus, out + 4, s_dw1);
                wr32(bus, out + 8, rd32(bus, ptr + csz + 8));
                self.write_slot_ctx(bus, slot);
                // Output EP0 context.
                wr32(bus, out + csz, e_dw0 & !0x7);
                wr32(bus, out + csz + 4, e_dw1);
                wr32(bus, out + csz + 16, rd32(bus, e0 + 16));
                self.write_ep_ctx(bus, slot, 1);
                ok(slot)
            }
            TRB_CONFIGURE_EP => {
                if let Err(c) = self.slot_ok(slot) {
                    return err(c, slot);
                }
                let state = self.slots[slot as usize].state;
                if state != SLOT_ADDRESSED && state != SLOT_CONFIGURED {
                    return err(CC_CONTEXT_STATE_ERROR, slot);
                }
                let csz = self.csz();
                let out = self.out_ctx(bus, slot);
                if trb[3] & TRB_DC != 0 {
                    for dci in 2..32u8 {
                        self.slots[slot as usize].eps[dci as usize] = crate::Endpoint::default();
                        self.write_ep_ctx(bus, slot, dci);
                    }
                    self.slots[slot as usize].state = SLOT_ADDRESSED;
                    let dw0 = (rd32(bus, out) & !(0x1f << 27)) | (1 << 27);
                    wr32(bus, out, dw0);
                    self.write_slot_ctx(bus, slot);
                    return ok(slot);
                }
                let drop = rd32(bus, ptr);
                let add = rd32(bus, ptr + 4);
                // Validate first. Context Entries includes the highest
                // retained DCI even when a command updates only the hub.
                let limit = if add & 1 != 0 {
                    rd32(bus, ptr + csz) >> 27
                } else {
                    rd32(bus, out) >> 27
                };
                for dci in 2..32u8 {
                    let active = self.slots[slot as usize].eps[dci as usize].state != 0;
                    if u32::from(dci) > limit
                        && (add & (1 << dci) != 0 || (active && drop & (1 << dci) == 0))
                    {
                        return err(CC_PARAMETER_ERROR, slot);
                    }
                    if add & (1 << dci) != 0 {
                        let e = ptr + (u64::from(dci) + 1) * csz;
                        let ty = (rd32(bus, e + 4) >> 3) & 0x7;
                        if ty == 0 {
                            return err(CC_PARAMETER_ERROR, slot);
                        }
                    }
                }
                for dci in 2..32u8 {
                    let bit = 1u32 << dci;
                    if drop & bit != 0 {
                        self.slots[slot as usize].eps[dci as usize] = crate::Endpoint::default();
                        let off = out + u64::from(dci) * csz;
                        for k in 0..8u64 {
                            wr32(bus, off + k * 4, 0);
                        }
                    }
                    if add & bit != 0 {
                        let e = ptr + (u64::from(dci) + 1) * csz;
                        let dw0 = rd32(bus, e);
                        let dw1 = rd32(bus, e + 4);
                        let deq = bus.read_u64_le(BusAddr(e + 8));
                        let dw4 = rd32(bus, e + 16);
                        let ep = &mut self.slots[slot as usize].eps[dci as usize];
                        // MaxPStreams (bits 14:10) with LSA (bit 15): the
                        // dequeue field is a Stream Context Array (6.2.3).
                        let max_pstreams = ((dw0 >> 10) & 0x1f) as u8;
                        let streams = max_pstreams > 0 && dw0 & (1 << 15) != 0;
                        *ep = crate::Endpoint {
                            state: EP_RUNNING,
                            ep_type: (dw1 >> 3) & 0x7,
                            max_packet: (dw1 >> 16) as u16,
                            interval: (dw0 >> 16) as u8,
                            deq: if streams { 0 } else { deq & !0xf },
                            ccs: deq & 1 != 0,
                            max_pstreams: if streams { max_pstreams } else { 0 },
                            stream_array: if streams { deq & !0xf } else { 0 },
                            ..crate::Endpoint::default()
                        };
                        let off = out + u64::from(dci) * csz;
                        wr32(bus, off, dw0 & !0x7);
                        wr32(bus, off + 4, dw1);
                        wr32(bus, off + 16, dw4);
                        self.write_ep_ctx(bus, slot, dci);
                    }
                }
                if add & 1 != 0 {
                    let in_dw0 = rd32(bus, ptr + csz);
                    // xHCI Table 6-8. MTT, Hub, Context Entries,
                    // Number of Ports and TT Think Time are writable.
                    let dw0 = (rd32(bus, out) & !(0x7f << 25)) | (in_dw0 & (0x7f << 25));
                    wr32(bus, out, dw0);
                    let dw1 = (rd32(bus, out + 4) & 0x00ff_ffff)
                        | (rd32(bus, ptr + csz + 4) & 0xff00_0000);
                    wr32(bus, out + 4, dw1);
                    let dw2 =
                        (rd32(bus, out + 8) & !(3 << 16)) | (rd32(bus, ptr + csz + 8) & (3 << 16));
                    wr32(bus, out + 8, dw2);
                }
                let entries = rd32(bus, out) >> 27;
                self.slots[slot as usize].state = if entries > 1 {
                    SLOT_CONFIGURED
                } else {
                    SLOT_ADDRESSED
                };
                self.write_slot_ctx(bus, slot);
                ok(slot)
            }
            TRB_EVALUATE_CTX => {
                if let Err(c) = self.slot_ok(slot) {
                    return err(c, slot);
                }
                if self.slots[slot as usize].state == SLOT_ENABLED {
                    return err(CC_CONTEXT_STATE_ERROR, slot);
                }
                let csz = self.csz();
                let out = self.out_ctx(bus, slot);
                let add = rd32(bus, ptr + 4);
                if add & 1 != 0 {
                    if self.cfg.hci_version <= 0x95 {
                        let dw0 =
                            (rd32(bus, out) & !(3 << 25)) | (rd32(bus, ptr + csz) & (3 << 25));
                        wr32(bus, out, dw0);
                    }
                    // Interrupter target and max exit latency.
                    let in_dw1 = rd32(bus, ptr + csz + 4);
                    let in_dw2 = rd32(bus, ptr + csz + 8);
                    let dw1 = (rd32(bus, out + 4) & !0xffff) | (in_dw1 & 0xffff);
                    wr32(bus, out + 4, dw1);
                    let dw2 = (rd32(bus, out + 8) & !(0x3ff << 22)) | (in_dw2 & (0x3ff << 22));
                    wr32(bus, out + 8, dw2);
                }
                if add & 2 != 0 {
                    let in_dw1 = rd32(bus, ptr + 2 * csz + 4);
                    self.slots[slot as usize].eps[1].max_packet = (in_dw1 >> 16) as u16;
                    self.write_ep_ctx(bus, slot, 1);
                }
                ok(slot)
            }
            TRB_RESET_EP => {
                if let Err(c) = self.slot_ok(slot) {
                    return err(c, slot);
                }
                if dci == 0 {
                    return err(CC_TRB_ERROR, slot);
                }
                let ep = &mut self.slots[slot as usize].eps[dci as usize];
                if ep.state != EP_HALTED {
                    return err(CC_CONTEXT_STATE_ERROR, slot);
                }
                ep.state = EP_STOPPED;
                self.write_ep_ctx(bus, slot, dci);
                ok(slot)
            }
            TRB_STOP_EP => {
                if let Err(c) = self.slot_ok(slot) {
                    return err(c, slot);
                }
                if dci == 0 {
                    return err(CC_TRB_ERROR, slot);
                }
                if self.slots[slot as usize].eps[dci as usize].state != EP_RUNNING {
                    return err(CC_CONTEXT_STATE_ERROR, slot);
                }
                // Stop: if a TRB is pending at the dequeue pointer, report where
                // the endpoint stopped (4.6.9).
                let (deq, ccs) = {
                    let ep = &self.slots[slot as usize].eps[dci as usize];
                    (ep.deq, ep.ccs)
                };
                // A streams endpoint can be stopped before the first
                // doorbell has loaded a stream into the dequeue cache.
                if let Some(cur) = (deq != 0).then(|| rd(bus, deq))
                    && (cur[3] & TRB_C != 0) == ccs
                {
                    let t = trb_type(cur[3]);
                    let (code, residual) = if t == TRB_LINK || t == TRB_NOOP {
                        (CC_STOPPED_LENGTH_INVALID, 0)
                    } else {
                        (CC_STOPPED, trb_len(cur[2]))
                    };
                    self.transfer_event(bus, slot, dci, deq, residual, code, false);
                }
                let ep = &mut self.slots[slot as usize].eps[dci as usize];
                ep.state = EP_STOPPED;
                ep.retry = None;
                ep.pending = false;
                self.write_ep_ctx(bus, slot, dci);
                ok(slot)
            }
            TRB_SET_TR_DEQ => {
                if let Err(c) = self.slot_ok(slot) {
                    return err(c, slot);
                }
                if dci == 0 {
                    return err(CC_TRB_ERROR, slot);
                }
                let ep = &mut self.slots[slot as usize].eps[dci as usize];
                if ep.state != EP_STOPPED && ep.state != 4 {
                    return err(CC_CONTEXT_STATE_ERROR, slot);
                }
                let raw = u64::from(trb[0]) | (u64::from(trb[1]) << 32);
                if ep.max_pstreams > 0 {
                    // Stream ID in dword 2 bits 31:16: that stream's context.
                    let stream = (trb[2] >> 16) as u16;
                    let entries = 1u32 << (ep.max_pstreams + 1);
                    if stream == 0 || u32::from(stream) >= entries {
                        return err(CC_INVALID_STREAM_ID, slot);
                    }
                    ep.stream = stream;
                    ep.deq = raw & !0xf;
                    ep.ccs = raw & 1 != 0;
                    ep.edtla = 0;
                    self.write_ep_ctx(bus, slot, dci);
                    return ok(slot);
                }
                ep.deq = raw & !0xf;
                ep.ccs = raw & 1 != 0;
                ep.setup = None;
                ep.iso_next = 0;
                ep.iso_failed = false;
                ep.retry = None;
                ep.in_data = None;
                ep.out_data.clear();
                ep.edtla = 0;
                self.write_ep_ctx(bus, slot, dci);
                ok(slot)
            }
            TRB_RESET_DEVICE => {
                if let Err(c) = self.slot_ok(slot) {
                    return err(c, slot);
                }
                let state = self.slots[slot as usize].state;
                if state != SLOT_ADDRESSED && state != SLOT_CONFIGURED {
                    return err(CC_CONTEXT_STATE_ERROR, slot);
                }
                for dci in 2..32u8 {
                    self.slots[slot as usize].eps[dci as usize] = crate::Endpoint::default();
                    self.write_ep_ctx(bus, slot, dci);
                }
                let s = &self.slots[slot as usize];
                if let Some(d) = self.routed_target(s.port, s.route, 4) {
                    d.reset();
                }
                let s = &mut self.slots[slot as usize];
                s.state = SLOT_DEFAULT;
                s.address = 0;
                let out = self.out_ctx(bus, slot);
                let dw0 = (rd32(bus, out) & !(0x1f << 27)) | (1 << 27);
                wr32(bus, out, dw0);
                self.write_slot_ctx(bus, slot);
                ok(slot)
            }
            TRB_FORCE_EVENT | TRB_NEGOTIATE_BW => err(CC_TRB_ERROR, slot),
            TRB_SET_LTV | TRB_GET_PORT_BW | TRB_FORCE_HEADER => ok(slot),
            _ => err(CC_TRB_ERROR, slot),
        }
    }

    // ------------------------------------------------------------------
    // Transfer rings.
    // ------------------------------------------------------------------

    pub(crate) fn transfer_event(
        &mut self,
        bus: &mut Bus,
        slot: u8,
        dci: u8,
        trb_addr: u64,
        residual: u32,
        code: u32,
        event_data: bool,
    ) {
        if self.faults.drop_next_transfer_event {
            self.faults.drop_next_transfer_event = false;
            return;
        }
        // Event Data returns its payload instead of the originating TRB.
        let origin = if event_data {
            self.slots[slot as usize].eps[dci as usize].deq
        } else {
            trb_addr
        };
        let target = (rd32(bus, origin + 8) >> 22) as usize;
        let interrupt =
            !matches!(code, CC_SUCCESS | CC_SHORT_PACKET) || rd32(bus, origin + 12) & TRB_BEI == 0;
        self.push_event_n(
            bus,
            target,
            [
                trb_addr as u32,
                (trb_addr >> 32) as u32,
                (residual & 0xff_ffff) | (code << 24),
                (TRB_TRANSFER_EVENT << 10)
                    | (u32::from(event_data) << 2)
                    | (u32::from(dci) << 16)
                    | (u32::from(slot) << 24),
            ],
            interrupt,
        );
    }

    fn run_transfers(&mut self, bus: &mut Bus) {
        for slot in 1..self.slots.len() {
            if !self.slots[slot].enabled {
                continue;
            }
            for dci in 1..32usize {
                let ep = &self.slots[slot].eps[dci];
                if ep.state != EP_RUNNING || !ep.pending {
                    continue;
                }
                if let Some(at) = ep.retry
                    && at > self.now
                {
                    self.schedule_xfer(at);
                    continue;
                }
                self.slots[slot].eps[dci].retry = None;
                if self.slots[slot].eps[dci].max_pstreams > 0 {
                    self.run_streams(bus, slot as u8, dci as u8);
                } else {
                    self.run_endpoint(bus, slot as u8, dci as u8);
                }
                // A status-change endpoint must run again even when no
                // other doorbell arrives (xHCI 4.14.2.1). Do not let
                // unrelated traffic shorten its interval.
                let ep = &mut self.slots[slot].eps[dci];
                if ep.pending && ep.state == EP_RUNNING {
                    if matches!(ep.ep_type, 3 | 7) {
                        let interval = std::time::Duration::from_micros(125 << ep.interval.min(15));
                        let at = self.now + interval;
                        ep.retry = Some(at);
                        self.schedule_xfer(at);
                    } else if ep.in_data.is_some() {
                        self.schedule_xfer(self.now + self.cfg.transfer_latency);
                    }
                }
            }
        }
    }

    /// Serve each rung stream of a stream endpoint in turn (4.12.2: the
    /// device selects a stream, the xHC loads its Stream Context, runs the
    /// ring, and saves the dequeue back). A stream the device NAKs stays
    /// pending.
    fn run_streams(&mut self, bus: &mut Bus, slot: u8, dci: u8) {
        let streams = self.slots[slot as usize].eps[dci as usize]
            .pending_streams
            .clone();
        for stream in streams {
            if self.slots[slot as usize].eps[dci as usize].state != EP_RUNNING {
                break;
            }
            self.load_stream(bus, slot, dci, stream);
            self.slots[slot as usize].eps[dci as usize].pending = true;
            self.run_endpoint(bus, slot, dci);
            self.store_stream(bus, slot, dci);
            let ep = &mut self.slots[slot as usize].eps[dci as usize];
            if !ep.pending {
                ep.pending_streams.retain(|&s| s != stream);
            }
        }
        let ep = &mut self.slots[slot as usize].eps[dci as usize];
        ep.pending = !ep.pending_streams.is_empty();
    }

    fn ep_address(ep_type: u32, dci: u8) -> u8 {
        let num = dci / 2;
        match ep_type {
            4 => 0,
            5..=7 => 0x80 | num,
            _ => num,
        }
    }

    /// Skip the rest of a TD after a short packet or error: advance past
    /// chained TRBs (following links) to the TRB with CH = 0. Returns the
    /// address and control word of that last TRB.
    fn skip_td(&mut self, bus: &Bus, slot: u8, dci: u8, mut control: u32) -> (u64, u32) {
        let mut last_addr = self.slots[slot as usize].eps[dci as usize].deq;
        let mut guard = 0;
        while control & TRB_CH != 0 && guard < 4096 {
            guard += 1;
            self.advance_deq(bus, slot, dci);
            let ep = &self.slots[slot as usize].eps[dci as usize];
            let t = rd(bus, ep.deq);
            if (t[3] & TRB_C != 0) != ep.ccs {
                break;
            }
            last_addr = ep.deq;
            control = t[3];
        }
        (last_addr, control)
    }

    /// Advance the dequeue pointer one TRB, following Link TRBs.
    fn advance_deq(&mut self, bus: &Bus, slot: u8, dci: u8) {
        let ep = &mut self.slots[slot as usize].eps[dci as usize];
        ep.deq += 16;
        let mut guard = 0;
        loop {
            let t = rd(bus, ep.deq);
            if trb_type(t[3]) != TRB_LINK || (t[3] & TRB_C != 0) != ep.ccs {
                break;
            }
            if t[3] & TRB_TC != 0 {
                ep.ccs = !ep.ccs;
            }
            ep.deq = (u64::from(t[0]) | (u64::from(t[1]) << 32)) & !0xf;
            guard += 1;
            if guard > 8 {
                break;
            }
        }
    }

    fn halt_ep(&mut self, bus: &mut Bus, slot: u8, dci: u8) {
        let ep = &mut self.slots[slot as usize].eps[dci as usize];
        ep.state = EP_HALTED;
        ep.pending = false;
        self.write_ep_ctx(bus, slot, dci);
    }

    pub(crate) fn fail_slot_transfers(&mut self, port: u8, bus: &mut Bus) {
        for slot in 1..self.slots.len() {
            if !self.slots[slot].enabled || self.slots[slot].port != port {
                continue;
            }
            for dci in 1..32u8 {
                let ep = &self.slots[slot].eps[dci as usize];
                if ep.state != EP_RUNNING {
                    continue;
                }
                let t = rd(bus, ep.deq);
                if (t[3] & TRB_C != 0) == ep.ccs && !matches!(trb_type(t[3]), TRB_LINK | TRB_NOOP) {
                    let deq = ep.deq;
                    self.transfer_event(
                        bus,
                        slot as u8,
                        dci,
                        deq,
                        trb_len(t[2]),
                        CC_USB_TRANSACTION_ERROR,
                        false,
                    );
                    self.halt_ep(bus, slot as u8, dci);
                }
            }
        }
    }

    fn run_endpoint(&mut self, bus: &mut Bus, slot: u8, dci: u8) {
        let mut guard = 0;
        loop {
            guard += 1;
            if guard > 4096 {
                break;
            }
            let (deq, ccs, ep_type) = {
                let ep = &self.slots[slot as usize].eps[dci as usize];
                (ep.deq, ep.ccs, ep.ep_type)
            };
            let t = rd(bus, deq);
            if (t[3] & TRB_C != 0) != ccs {
                // Ring empty: nothing more to do.
                self.slots[slot as usize].eps[dci as usize].pending = false;
                break;
            }
            let ty = trb_type(t[3]);
            let ioc = t[3] & TRB_IOC != 0;
            let isp = t[3] & TRB_ISP != 0;
            let len = trb_len(t[2]);
            let buf = u64::from(t[0]) | (u64::from(t[1]) << 32);
            match ty {
                TRB_LINK => {
                    let ep = &mut self.slots[slot as usize].eps[dci as usize];
                    if t[3] & TRB_TC != 0 {
                        ep.ccs = !ep.ccs;
                    }
                    ep.deq = buf & !0xf;
                    continue;
                }
                TRB_NOOP => {
                    if ioc {
                        self.transfer_event(bus, slot, dci, deq, 0, CC_SUCCESS, false);
                    }
                    self.advance_deq(bus, slot, dci);
                }
                TRB_EVENT_DATA => {
                    let edtla = self.slots[slot as usize].eps[dci as usize].edtla;
                    if ioc {
                        self.transfer_event(bus, slot, dci, buf, edtla, CC_SUCCESS, true);
                    }
                    self.slots[slot as usize].eps[dci as usize].edtla = 0;
                    self.advance_deq(bus, slot, dci);
                }
                TRB_SETUP => {
                    let ep = &mut self.slots[slot as usize].eps[dci as usize];
                    ep.setup = Some(buf.to_le_bytes());
                    ep.out_data.clear();
                    ep.in_data = None;
                    ep.control_done = false;
                    ep.edtla = 0;
                    if ioc {
                        self.transfer_event(bus, slot, dci, deq, 0, CC_SUCCESS, false);
                    }
                    self.advance_deq(bus, slot, dci);
                }
                TRB_DATA | TRB_NORMAL | TRB_ISOCH if ep_type == 4 => {
                    // Control data stage.
                    let Some(setup) = self.slots[slot as usize].eps[dci as usize].setup else {
                        self.transfer_event(bus, slot, dci, deq, len, CC_TRB_ERROR, false);
                        self.halt_ep(bus, slot, dci);
                        break;
                    };
                    let dir_in = setup[0] & 0x80 != 0;
                    if dir_in {
                        if self.slots[slot as usize].eps[dci as usize]
                            .in_data
                            .is_none()
                        {
                            let Some(dev) = self.device_for_slot(slot, ep_type) else {
                                self.transfer_event(
                                    bus,
                                    slot,
                                    dci,
                                    deq,
                                    len,
                                    CC_USB_TRANSACTION_ERROR,
                                    false,
                                );
                                self.halt_ep(bus, slot, dci);
                                break;
                            };
                            match dev.control(setup, &[]) {
                                ControlResult::Ok(data) => {
                                    let ep = &mut self.slots[slot as usize].eps[dci as usize];
                                    ep.in_data = Some(data);
                                    ep.control_done = true;
                                }
                                ControlResult::Stall => {
                                    self.transfer_event(bus, slot, dci, deq, len, CC_STALL, false);
                                    self.halt_ep(bus, slot, dci);
                                    break;
                                }
                            }
                        }
                        let ep = &mut self.slots[slot as usize].eps[dci as usize];
                        let data = ep.in_data.as_mut().unwrap();
                        let n = (len as usize).min(data.len());
                        let chunk: Vec<u8> = data.drain(..n).collect();
                        if n > 0 {
                            bus.write(BusAddr(buf), &chunk);
                        }
                        ep.edtla += n as u32;
                        let residual = len - n as u32;
                        // A short packet ends the data stage: skip to the last TRB of the TD.
                        if residual > 0 {
                            let (last, last_ctl) = self.skip_td(bus, slot, dci, t[3]);
                            if isp || ioc {
                                self.transfer_event(
                                    bus,
                                    slot,
                                    dci,
                                    deq,
                                    residual,
                                    CC_SHORT_PACKET,
                                    false,
                                );
                            }
                            if last != deq && last_ctl & TRB_IOC != 0 && self.cfg.spurious_success {
                                self.transfer_event(bus, slot, dci, last, 0, CC_SUCCESS, false);
                            }
                            self.advance_deq(bus, slot, dci);
                        } else {
                            if ioc {
                                self.transfer_event(bus, slot, dci, deq, 0, CC_SUCCESS, false);
                            }
                            self.advance_deq(bus, slot, dci);
                        }
                    } else {
                        let mut chunk = vec![0u8; len as usize];
                        if len > 0 {
                            bus.read(BusAddr(buf), &mut chunk);
                        }
                        let ep = &mut self.slots[slot as usize].eps[dci as usize];
                        ep.out_data.extend_from_slice(&chunk);
                        ep.edtla += len;
                        if ioc {
                            self.transfer_event(bus, slot, dci, deq, 0, CC_SUCCESS, false);
                        }
                        self.advance_deq(bus, slot, dci);
                    }
                }
                TRB_STATUS => {
                    let (setup, done, out_data) = {
                        let ep = &self.slots[slot as usize].eps[dci as usize];
                        (ep.setup, ep.control_done, ep.out_data.clone())
                    };
                    let Some(setup) = setup else {
                        self.transfer_event(bus, slot, dci, deq, 0, CC_TRB_ERROR, false);
                        self.halt_ep(bus, slot, dci);
                        break;
                    };
                    let result = if done {
                        ControlResult::Ok(Vec::new())
                    } else if let Some(dev) = self.device_for_slot(slot, ep_type) {
                        dev.control(setup, &out_data)
                    } else {
                        self.transfer_event(
                            bus,
                            slot,
                            dci,
                            deq,
                            0,
                            CC_USB_TRANSACTION_ERROR,
                            false,
                        );
                        self.halt_ep(bus, slot, dci);
                        break;
                    };
                    {
                        let ep = &mut self.slots[slot as usize].eps[dci as usize];
                        ep.setup = None;
                        ep.in_data = None;
                        ep.out_data.clear();
                        ep.control_done = false;
                    }
                    match result {
                        ControlResult::Ok(_) => {
                            if ioc {
                                self.transfer_event(bus, slot, dci, deq, 0, CC_SUCCESS, false);
                            }
                            self.advance_deq(bus, slot, dci);
                        }
                        ControlResult::Stall => {
                            self.transfer_event(bus, slot, dci, deq, 0, CC_STALL, false);
                            self.halt_ep(bus, slot, dci);
                            break;
                        }
                    }
                }
                TRB_ISOCH if matches!(ep_type, 1 | 5) => {
                    if !self.serve_isoch(bus, slot, dci, t) {
                        break;
                    }
                }
                TRB_NORMAL if self.slots[slot as usize].eps[dci as usize].iso_failed => {
                    let (last, ctl) = self.skip_td(bus, slot, dci, t[3]);
                    self.slots[slot as usize].eps[dci as usize].iso_failed = false;
                    if ctl & TRB_IOC != 0 {
                        self.transfer_event(bus, slot, dci, last, 0, CC_SUCCESS, false);
                    }
                    self.advance_deq(bus, slot, dci);
                }
                TRB_NORMAL | TRB_ISOCH | TRB_DATA => {
                    // Bulk / interrupt.
                    let addr = Self::ep_address(ep_type, dci);
                    let stream = self.slots[slot as usize].eps[dci as usize].stream;
                    let dir_in = ep_type >= 5;
                    let Some(dev) = self.device_for_slot(slot, ep_type) else {
                        self.transfer_event(
                            bus,
                            slot,
                            dci,
                            deq,
                            len,
                            CC_USB_TRANSACTION_ERROR,
                            false,
                        );
                        self.halt_ep(bus, slot, dci);
                        break;
                    };
                    if dir_in {
                        match dev.bulk_in_stream(addr, stream, len as usize) {
                            BulkResult::Ok(data) => {
                                let n = data.len() as u32;
                                if n > 0 {
                                    bus.write(BusAddr(buf), &data);
                                }
                                self.slots[slot as usize].eps[dci as usize].edtla += n;
                                let residual = len - n;
                                // Short means the device sent less than asked; TRB boundaries are
                                // not packet boundaries.
                                let is_short = residual > 0;
                                if is_short && t[3] & TRB_CH != 0 {
                                    // Short packet mid-TD: retire the rest of the TD.
                                    let (last, last_ctl) = self.skip_td(bus, slot, dci, t[3]);
                                    if isp || ioc {
                                        self.transfer_event(
                                            bus,
                                            slot,
                                            dci,
                                            deq,
                                            residual,
                                            CC_SHORT_PACKET,
                                            false,
                                        );
                                    }
                                    let last_is_ed = {
                                        let lt = rd(bus, last);
                                        trb_type(lt[3]) == TRB_EVENT_DATA
                                    };
                                    if last_is_ed {
                                        let lt = rd(bus, last);
                                        let edtla =
                                            self.slots[slot as usize].eps[dci as usize].edtla;
                                        let ed_ptr = u64::from(lt[0]) | (u64::from(lt[1]) << 32);
                                        if lt[3] & TRB_IOC != 0 {
                                            self.transfer_event(
                                                bus,
                                                slot,
                                                dci,
                                                ed_ptr,
                                                edtla,
                                                CC_SHORT_PACKET,
                                                true,
                                            );
                                        }
                                        self.slots[slot as usize].eps[dci as usize].edtla = 0;
                                    } else if last != deq
                                        && last_ctl & TRB_IOC != 0
                                        && self.cfg.spurious_success
                                    {
                                        self.transfer_event(
                                            bus, slot, dci, last, 0, CC_SUCCESS, false,
                                        );
                                    }
                                    self.advance_deq(bus, slot, dci);
                                } else {
                                    let code = if residual > 0 {
                                        CC_SHORT_PACKET
                                    } else {
                                        CC_SUCCESS
                                    };
                                    if ioc || (isp && residual > 0) {
                                        self.transfer_event(
                                            bus, slot, dci, deq, residual, code, false,
                                        );
                                    }
                                    if t[3] & TRB_CH == 0 {
                                        self.slots[slot as usize].eps[dci as usize].edtla = 0;
                                    }
                                    self.advance_deq(bus, slot, dci);
                                }
                            }
                            BulkResult::Nak => {
                                // Leave the TRB pending; revisit when data arrives.
                                break;
                            }
                            BulkResult::Stall => {
                                self.transfer_event(bus, slot, dci, deq, len, CC_STALL, false);
                                self.halt_ep(bus, slot, dci);
                                break;
                            }
                            BulkResult::Babble => {
                                self.transfer_event(bus, slot, dci, deq, len, CC_BABBLE, false);
                                self.halt_ep(bus, slot, dci);
                                break;
                            }
                            BulkResult::TransactionError => {
                                self.transfer_event(
                                    bus,
                                    slot,
                                    dci,
                                    deq,
                                    len,
                                    CC_USB_TRANSACTION_ERROR,
                                    false,
                                );
                                self.halt_ep(bus, slot, dci);
                                break;
                            }
                        }
                    } else {
                        let mut chunk = vec![0u8; len as usize];
                        if len > 0 {
                            bus.read(BusAddr(buf), &mut chunk);
                        }
                        match dev.bulk_out_stream(addr, stream, &chunk) {
                            BulkResult::Ok(_) => {
                                let ep = &mut self.slots[slot as usize].eps[dci as usize];
                                ep.edtla += len;
                                if t[3] & TRB_CH == 0 {
                                    ep.edtla = 0;
                                }
                                if ioc {
                                    self.transfer_event(bus, slot, dci, deq, 0, CC_SUCCESS, false);
                                }
                                self.advance_deq(bus, slot, dci);
                                // Data for the loopback IN endpoint may now be available.
                                let in_dci = (dci | 1) as usize;
                                if in_dci < 32 {
                                    let in_ep = &mut self.slots[slot as usize].eps[in_dci];
                                    if in_ep.state == EP_RUNNING {
                                        in_ep.pending = true;
                                    }
                                }
                            }
                            BulkResult::Nak => break,
                            BulkResult::Stall => {
                                self.transfer_event(bus, slot, dci, deq, len, CC_STALL, false);
                                self.halt_ep(bus, slot, dci);
                                break;
                            }
                            BulkResult::Babble => {
                                self.transfer_event(bus, slot, dci, deq, len, CC_BABBLE, false);
                                self.halt_ep(bus, slot, dci);
                                break;
                            }
                            BulkResult::TransactionError => {
                                self.transfer_event(
                                    bus,
                                    slot,
                                    dci,
                                    deq,
                                    len,
                                    CC_USB_TRANSACTION_ERROR,
                                    false,
                                );
                                self.halt_ep(bus, slot, dci);
                                break;
                            }
                        }
                    }
                }
                _ => {
                    self.transfer_event(bus, slot, dci, deq, len, CC_TRB_ERROR, false);
                    let ep = &mut self.slots[slot as usize].eps[dci as usize];
                    ep.state = 4; // Error
                    ep.pending = false;
                    self.write_ep_ctx(bus, slot, dci);
                    break;
                }
            }
        }
        if self.slots[slot as usize].enabled {
            self.write_ep_ctx(bus, slot, dci);
        }
    }
}
