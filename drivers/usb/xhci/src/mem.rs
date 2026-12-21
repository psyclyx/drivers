//! Typed views over the caller-owned memory the controller reads: the
//! Device Context Base Address Array, the scratchpad pointer array and the
//! per-slot Device (output) and Input contexts (spec 6.1, 6.2, 4.20; Linux
//! `xhci_mem_init`, `scratchpad_alloc`, `xhci_alloc_container_ctx`).
//!
//! Each wrapper checks alignment and size once at construction and then
//! offers field-level accessors; the driver never holds a slice into any
//! of this memory.

use hw::dma::{BusAddr, DmaBuffer};

use crate::error::{Invalid, Result};
use crate::wire::{
    ContextSize, EndpointContext, InputControlContext, SlotContext, device_context_len,
    device_context_offset, input_context_len, input_context_offset,
};

/// Every structure here is 64-byte aligned (spec 6.1, 6.2, 4.20).
const ALIGN: u64 = 64;

/// `buf` holds `need` bytes at a 64-byte aligned bus address.
pub(crate) fn check_buffer<D: DmaBuffer>(buf: &D, need: usize) -> Result<()> {
    if buf.len() < need {
        return Err(Invalid::BufferTooSmall {
            need,
            have: buf.len(),
        }
        .into());
    }
    if !buf.bus_addr().is_aligned(ALIGN) {
        return Err(Invalid::BufferMisaligned { align: ALIGN }.into());
    }
    Ok(())
}

/// Device Context Base Address Array (6.1): entry 0 is the scratchpad
/// array, entries 1..=MaxSlots the device contexts. 64-byte aligned,
/// `8 * (MaxSlots + 1)` bytes, must not cross a page boundary (the caller's
/// allocator's job; one page-aligned page always works).
#[derive(Debug)]
pub struct Dcbaa<D> {
    buf: D,
    max_slots: u8,
}

impl<D: DmaBuffer> Dcbaa<D> {
    /// Give the memory back (after the controller stopped using it).
    #[must_use]
    pub fn into_buffer(self) -> D {
        self.buf
    }
    /// Wrap `buf` for `max_slots` slots (`Capabilities::max_slots`). Zeroed.
    pub fn new(mut buf: D, max_slots: u8) -> Result<Self> {
        check_buffer(&buf, 8 * (max_slots as usize + 1))?;
        buf.zero(0, 8 * (max_slots as usize + 1));
        buf.sync_for_device(0, 8 * (max_slots as usize + 1));
        Ok(Self { buf, max_slots })
    }
    /// Bus address, for DCBAAP.
    #[inline]
    #[must_use]
    pub fn bus_addr(&self) -> BusAddr {
        self.buf.bus_addr()
    }
    /// Slots this array covers.
    #[inline]
    #[must_use]
    pub const fn max_slots(&self) -> u8 {
        self.max_slots
    }
    /// Point entry 0 at the scratchpad buffer array (0 if the controller
    /// needs no scratchpad; Linux only sets it when `num_sp != 0`).
    #[inline]
    pub fn set_scratchpad(&mut self, array: BusAddr) {
        self.buf.write_u64_le(0, array.0);
        self.buf.sync_for_device(0, 8);
    }
    /// Point slot `slot_id` (1..=MaxSlots) at its Device Context (Linux
    /// `xhci_alloc_virt_device`: `dcbaa->dev_context_ptrs[slot_id]`).
    #[inline]
    pub fn set(&mut self, slot_id: u8, device_context: BusAddr) -> Result<()> {
        if slot_id == 0 || slot_id > self.max_slots {
            return Err(Invalid::SlotId(slot_id).into());
        }
        self.buf
            .write_u64_le(8 * slot_id as usize, device_context.0 & !0x3f);
        self.buf.sync_for_device(8 * slot_id as usize, 8);
        Ok(())
    }
    /// Clear slot `slot_id`'s entry after Disable Slot (Linux
    /// `xhci_free_virt_device`).
    #[inline]
    pub fn clear(&mut self, slot_id: u8) -> Result<()> {
        if slot_id == 0 || slot_id > self.max_slots {
            return Err(Invalid::SlotId(slot_id).into());
        }
        self.buf.write_u64_le(8 * slot_id as usize, 0);
        self.buf.sync_for_device(8 * slot_id as usize, 8);
        Ok(())
    }
    /// Read entry `slot_id` back.
    #[inline]
    #[must_use]
    pub fn get(&self, slot_id: u8) -> BusAddr {
        self.buf.sync_for_cpu(8 * slot_id as usize, 8);
        BusAddr(self.buf.read_u64_le(8 * slot_id as usize))
    }
}

/// Scratchpad Buffer Array (4.20): `count` pointers to page-sized buffers
/// the controller uses as private memory. 64-byte aligned.
#[derive(Debug)]
pub struct Scratchpad<D> {
    buf: D,
    count: u32,
}

impl<D: DmaBuffer> Scratchpad<D> {
    /// Give the memory back (after the controller stopped using it).
    #[must_use]
    pub fn into_buffer(self) -> D {
        self.buf
    }
    /// Wrap `buf` for `count` entries (`Capabilities::max_scratchpad_buffers`).
    pub fn new(mut buf: D, count: u32) -> Result<Self> {
        check_buffer(&buf, 8 * count as usize)?;
        buf.zero(0, 8 * count as usize);
        buf.sync_for_device(0, 8 * count as usize);
        Ok(Self { buf, count })
    }
    /// Bus address, for DCBAA entry 0.
    #[inline]
    #[must_use]
    pub fn bus_addr(&self) -> BusAddr {
        self.buf.bus_addr()
    }
    /// Entries.
    #[inline]
    #[must_use]
    pub const fn count(&self) -> u32 {
        self.count
    }
    /// Set entry `i` to a page-aligned, page-sized, zeroed buffer (page size
    /// from `Controller::page_size`; spec 4.20 requires the buffers be
    /// cleared before they are handed to the controller).
    #[inline]
    pub fn set(&mut self, i: u32, page: BusAddr) -> Result<()> {
        if i >= self.count {
            return Err(Invalid::ScratchpadIndex(i).into());
        }
        self.buf.write_u64_le(8 * i as usize, page.0);
        self.buf.sync_for_device(8 * i as usize, 8);
        Ok(())
    }
}

/// A Device Context (6.2.1): the controller's output for one slot. The
/// driver only reads it. 64-byte aligned, `32 * context size` bytes.
#[derive(Debug)]
pub struct DeviceContext<D> {
    buf: D,
    csz: ContextSize,
}

impl<D: DmaBuffer> DeviceContext<D> {
    /// Give the memory back (once the slot is disabled).
    #[must_use]
    pub fn into_buffer(self) -> D {
        self.buf
    }
    /// Wrap and zero `buf`.
    pub fn new(mut buf: D, csz: ContextSize) -> Result<Self> {
        check_buffer(&buf, device_context_len(csz))?;
        buf.zero(0, device_context_len(csz));
        // Cleaned to memory, so no dirty line can later be written back
        // over what the controller writes.
        buf.sync_for_device(0, device_context_len(csz));
        Ok(Self { buf, csz })
    }
    /// Bus address, for the DCBAA entry.
    #[inline]
    #[must_use]
    pub fn bus_addr(&self) -> BusAddr {
        self.buf.bus_addr()
    }
    /// Context element size.
    #[inline]
    #[must_use]
    pub const fn context_size(&self) -> ContextSize {
        self.csz
    }
    /// The slot context as the controller last wrote it.
    #[inline]
    #[must_use]
    pub fn slot(&self) -> SlotContext {
        let off = device_context_offset(self.csz, 0);
        self.buf.sync_for_cpu(off, 32);
        let mut b = [0u8; 32];
        self.buf.read_bytes(off, &mut b);
        SlotContext::from_bytes(&b)
    }
    /// Endpoint context `dci` (1..=31) as the controller last wrote it.
    #[inline]
    #[must_use]
    pub fn endpoint(&self, dci: u8) -> EndpointContext {
        let off = device_context_offset(self.csz, dci.clamp(1, 31));
        self.buf.sync_for_cpu(off, 32);
        let mut b = [0u8; 32];
        self.buf.read_bytes(off, &mut b);
        EndpointContext::from_bytes(&b)
    }
    /// Zero the whole context (after Disable Slot, before reuse).
    pub fn clear(&mut self) {
        self.buf.zero(0, device_context_len(self.csz));
        self.buf.sync_for_device(0, device_context_len(self.csz));
    }
}

/// An Input Context (6.2.5): what the driver hands to Address Device,
/// Configure Endpoint and Evaluate Context. 64-byte aligned,
/// `33 * context size` bytes.
#[derive(Debug)]
pub struct InputContext<D> {
    buf: D,
    csz: ContextSize,
}

impl<D: DmaBuffer> InputContext<D> {
    /// Give the memory back (once no command refers to it).
    #[must_use]
    pub fn into_buffer(self) -> D {
        self.buf
    }
    /// Wrap and zero `buf`.
    pub fn new(mut buf: D, csz: ContextSize) -> Result<Self> {
        check_buffer(&buf, input_context_len(csz))?;
        buf.zero(0, input_context_len(csz));
        buf.sync_for_device(0, input_context_len(csz));
        Ok(Self { buf, csz })
    }
    /// Bus address, for the command TRB's Input Context Pointer.
    #[inline]
    #[must_use]
    pub fn bus_addr(&self) -> BusAddr {
        self.buf.bus_addr()
    }
    /// Context element size.
    #[inline]
    #[must_use]
    pub const fn context_size(&self) -> ContextSize {
        self.csz
    }

    #[inline]
    fn write_element(&mut self, off: usize, bytes: &[u8; 32]) {
        self.buf.write_bytes(off, bytes);
        if self.csz == ContextSize::Bytes64 {
            self.buf.zero(off + 32, 32);
        }
        self.buf.sync_for_device(off, self.csz.bytes());
    }

    /// Read an element back. The context is the controller's while a
    /// command may read it, so the read is bracketed by `sync_for_cpu`.
    #[inline]
    fn read_element(&self, off: usize) -> [u8; 32] {
        let mut b = [0u8; 32];
        self.buf.sync_for_cpu(off, 32);
        self.buf.read_bytes(off, &mut b);
        b
    }

    /// Write the Input Control Context.
    #[inline]
    pub fn set_control(&mut self, icc: &InputControlContext) {
        self.write_element(0, &icc.to_bytes());
    }
    /// Read the Input Control Context back.
    #[inline]
    #[must_use]
    pub fn control(&self) -> InputControlContext {
        InputControlContext::from_bytes(&self.read_element(0))
    }
    /// Write the slot context.
    #[inline]
    pub fn set_slot(&mut self, slot: &SlotContext) {
        self.write_element(input_context_offset(self.csz, 0), &slot.to_bytes());
    }
    /// Read the slot context back.
    #[inline]
    #[must_use]
    pub fn slot(&self) -> SlotContext {
        SlotContext::from_bytes(&self.read_element(input_context_offset(self.csz, 0)))
    }
    /// Write endpoint context `dci` (1..=31).
    #[inline]
    pub fn set_endpoint(&mut self, dci: u8, ep: &EndpointContext) {
        let off = input_context_offset(self.csz, dci.clamp(1, 31));
        self.write_element(off, &ep.to_bytes());
    }
    /// Read endpoint context `dci` back.
    #[inline]
    #[must_use]
    pub fn endpoint(&self, dci: u8) -> EndpointContext {
        EndpointContext::from_bytes(
            &self.read_element(input_context_offset(self.csz, dci.clamp(1, 31))),
        )
    }
    /// Zero every endpoint context and the control context's flags, leaving
    /// the slot context (Linux `xhci_zero_in_ctx`): a Configure Endpoint
    /// with zero add/drop flags leaves endpoints untouched, so stale input
    /// must not linger.
    pub fn clear_endpoints(&mut self) {
        let start = input_context_offset(self.csz, 1);
        self.buf.zero(start, 31 * self.csz.bytes());
        self.buf.sync_for_device(start, 31 * self.csz.bytes());
        let icc = InputControlContext {
            drop_flags: 0,
            add_flags: 0,
            ..self.control()
        };
        self.set_control(&icc);
    }

    /// Fill the context for an Address Device command (Linux
    /// `xhci_setup_addressable_virt_dev`): add flags = slot + EP0, slot
    /// context with Context Entries = 1, and EP0's context.
    pub fn prepare_address(&mut self, slot: &SlotContext, ep0: &EndpointContext) {
        self.set_control(&InputControlContext {
            drop_flags: 0,
            add_flags: InputControlContext::SLOT_FLAG | InputControlContext::EP0_FLAG,
            ..InputControlContext::default()
        });
        let slot = SlotContext {
            context_entries: 1,
            ..slot.for_input()
        };
        self.set_slot(&slot);
        self.set_endpoint(1, ep0);
    }

    /// Refresh an input context for a second Address Device on the same slot
    /// (BSR = 0 after a BSR = 1 setup, or after a device reset): EP0's TR
    /// Dequeue Pointer must be the ring's *current* enqueue position, not
    /// where the ring started, because transfers on the default address have
    /// moved it (Linux `xhci_copy_ep0_dequeue_into_input_ctx`). Everything
    /// else in the slot and EP0 contexts is kept; add flags = slot + EP0.
    pub fn prepare_address_update(&mut self, ep0_dequeue: (BusAddr, bool)) {
        let ep0 = EndpointContext {
            dequeue_pointer: ep0_dequeue.0.0,
            dcs: ep0_dequeue.1,
            ep_state: crate::wire::EpState::Disabled,
            ..self.endpoint(1)
        };
        self.set_endpoint(1, &ep0);
        self.set_control(&InputControlContext {
            drop_flags: 0,
            add_flags: InputControlContext::SLOT_FLAG | InputControlContext::EP0_FLAG,
            ..InputControlContext::default()
        });
    }

    /// Fill the context for an Evaluate Context that changes EP0's max
    /// packet size (Linux `xhci_check_ep0_maxpacket`): copy the controller's
    /// EP0 context, clear its state, set the new size, add flag = EP0 only.
    pub fn prepare_ep0_max_packet(&mut self, current_ep0: &EndpointContext, max_packet: u16) {
        let ep0 = EndpointContext {
            ep_state: crate::wire::EpState::Disabled,
            max_packet_size: max_packet,
            ..*current_ep0
        };
        self.set_control(&InputControlContext {
            drop_flags: 0,
            add_flags: InputControlContext::EP0_FLAG,
            ..InputControlContext::default()
        });
        self.set_endpoint(1, &ep0);
    }

    /// Fill the context for a Configure Endpoint command (Linux
    /// `xhci_check_bandwidth` + `xhci_setup_input_ctx_for_config_ep`):
    /// `slot` is the controller's current slot context (its Context Entries
    /// is recomputed from the flags), `add` the endpoints to add with their
    /// contexts, `drop_flags` the DCIs to drop. The slot flag is always
    /// added; EP0 cannot be dropped (bits 0 and 1 of `drop_flags` are
    /// ignored).
    pub fn prepare_configure(
        &mut self,
        slot: &SlotContext,
        add: &[(u8, EndpointContext)],
        drop_flags: u32,
    ) {
        let mut add_flags = InputControlContext::SLOT_FLAG;
        for (dci, ep) in add {
            add_flags |= InputControlContext::ep_flag(*dci);
            self.set_endpoint(
                *dci,
                &EndpointContext {
                    ep_state: crate::wire::EpState::Disabled,
                    ..*ep
                },
            );
        }
        let last = InputControlContext::entries_after(slot.context_entries, add_flags, drop_flags);
        self.set_control(&InputControlContext {
            drop_flags: drop_flags & !0x3,
            add_flags,
            ..InputControlContext::default()
        });
        self.set_slot(&SlotContext {
            context_entries: last,
            ..slot.for_input()
        });
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::wire::EpType;
    use hw::dma::HostDma;
    use std::vec;

    #[test]
    fn dcbaa_entries() {
        let mut d = Dcbaa::new(HostDma::new(vec![0u8; 256], BusAddr(0x1000)), 8).unwrap();
        d.set_scratchpad(BusAddr(0x5000));
        d.set(3, BusAddr(0x7000)).unwrap();
        assert_eq!(d.get(0), BusAddr(0x5000));
        assert_eq!(d.get(3), BusAddr(0x7000));
        assert!(d.set(0, BusAddr(0)).is_err());
        assert!(d.set(9, BusAddr(0)).is_err());
        d.clear(3).unwrap();
        assert_eq!(d.get(3), BusAddr(0));
        assert!(Dcbaa::new(HostDma::new(vec![0u8; 16], BusAddr(0x1000)), 8).is_err());
        assert!(Dcbaa::new(HostDma::new(vec![0u8; 256], BusAddr(0x1010)), 8).is_err());
    }

    #[test]
    fn contexts_at_both_sizes() {
        for csz in [ContextSize::Bytes32, ContextSize::Bytes64] {
            let mut input =
                InputContext::new(HostDma::new(vec![0u8; 33 * 64], BusAddr(0x2000)), csz).unwrap();
            let slot = SlotContext::for_new_device(0x123, crate::regs::Speed::Super, 3, None);
            let ep0 = EndpointContext::for_ep0(512, 0x9000, true);
            input.prepare_address(&slot, &ep0);
            assert_eq!(input.control().add_flags, 0b11);
            assert_eq!(input.slot().root_hub_port, 3);
            assert_eq!(input.slot().context_entries, 1);
            assert_eq!(input.endpoint(1), ep0);
            // Element boundaries follow the context size.
            let bytes = input.buf.bytes();
            let off = input_context_offset(csz, 1);
            assert_eq!(&bytes[off..off + 32], &ep0.to_bytes());
            assert!(bytes[off + 32..off + csz.bytes()].iter().all(|&b| b == 0));

            // Configure: add DCI 2 and 3 while EP0 stays.
            let bulk = EndpointContext {
                ep_type: EpType::BulkOut,
                max_packet_size: 512,
                cerr: 3,
                dequeue_pointer: 0xa000,
                dcs: true,
                ..Default::default()
            };
            let slot_out = SlotContext {
                context_entries: 1,
                ..slot
            };
            input.prepare_configure(&slot_out, &[(2, bulk), (3, bulk)], 0);
            let icc = input.control();
            assert_eq!(icc.add_flags, 0b1101);
            assert_eq!(icc.drop_flags, 0);
            assert_eq!(input.slot().context_entries, 3);
            assert_eq!(input.endpoint(3).ep_type, EpType::BulkOut);
            // Drop DCI 3 from a configured slot: entries fall back to 2.
            let slot_cfg = SlotContext {
                context_entries: 3,
                ..slot
            };
            // Hub-only updates retain the interrupt endpoint. Output
            // state and the USB address are reserved on input.
            let hub = SlotContext {
                hub: true,
                num_ports: 4,
                usb_device_address: 1,
                slot_state: crate::wire::SlotState::Configured,
                ..slot_cfg
            };
            input.prepare_configure(&hub, &[], 0);
            assert_eq!(input.slot(), hub.for_input());
            assert_eq!(input.slot().context_entries, 3);
            assert_eq!(input.slot().usb_device_address, 0);
            assert_eq!(
                input.slot().slot_state,
                crate::wire::SlotState::DisabledEnabled
            );
            input.prepare_configure(&slot_cfg, &[], InputControlContext::ep_flag(3));
            assert_eq!(input.control().drop_flags, 1 << 3);
            assert_eq!(input.slot().context_entries, 2);
            input.clear_endpoints();
            assert_eq!(input.control().add_flags, 0);
            assert_eq!(input.endpoint(2), EndpointContext::default());

            let out =
                DeviceContext::new(HostDma::new(vec![0u8; 32 * 64], BusAddr(0x3000)), csz).unwrap();
            assert_eq!(out.slot(), SlotContext::default());
            assert_eq!(out.endpoint(1), EndpointContext::default());
        }
    }
}
