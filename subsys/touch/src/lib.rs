//! Slot frames for ten-object touchscreens.
//!
//! ## Layers
//!
//! Drivers decode one complete report into a fresh [`Frame`]. A kernel
//! keeps a [`Tracker`] per display and feeds it only verified frames.
//!
//! The optional [`power`] worker orders GPIO, supply and IRQ operations
//! around a panel implementation. It borrows the bus and allocates no
//! storage for reports.
//!
//! ## Wiring it into a kernel
//!
//! The callback corresponds to ABS_MT_SLOT followed by ABS_MT_TRACKING_ID
//! and the contact axes. Send a single SYN_REPORT after [`Tracker::apply`].
//! Apply an empty frame on suspend or loss of the device to release all
//! contacts. No global state or clock is required.
#![no_std]
#![forbid(unsafe_code)]

pub mod control;
pub mod gesture;
pub mod power;

/// Diagnostic name.
pub const DEVICE: &str = "touch";

/// Maximum simultaneous objects. Slot numbers are zero based.
pub const SLOTS: usize = 10;

/// Contact classification.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Tool {
    /// Normal contact.
    #[default]
    Finger,
    /// Gloved contact.
    Glove,
    /// Large object or explicit palm detection.
    Palm,
    /// Stylus.
    Pen,
    /// Contact approaching the surface.
    Hover,
    /// Firmware-specific classification.
    Other(u8),
}

/// One active absolute position in the touchscreen's native axes.
/// Unavailable optional axes are zero.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Contact {
    /// Object type.
    pub tool: Tool,
    /// Horizontal coordinate.
    pub x: u16,
    /// Vertical coordinate.
    pub y: u16,
    /// Normal force in device units.
    pub pressure: u16,
    /// Larger diameter.
    pub major: u16,
    /// Smaller diameter.
    pub minor: u16,
    /// Signed orientation in device units.
    pub orientation: i16,
}

/// A report is a snapshot. Absent slots are released.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Frame {
    bits: u16,
    slots: [Contact; SLOTS],
}

impl Frame {
    /// Insert exactly once. No modification on duplicate or bad index.
    #[inline]
    pub fn insert(&mut self, slot: u8, contact: Contact) -> bool {
        let Some(dst) = self.slots.get_mut(usize::from(slot)) else {
            return false;
        };
        let bit = 1 << slot;
        if self.bits & bit != 0 {
            return false;
        }
        *dst = contact;
        self.bits |= bit;
        true
    }

    /// Contact occupying this slot.
    #[inline]
    pub fn get(&self, slot: u8) -> Option<&Contact> {
        let contact = self.slots.get(usize::from(slot))?;
        (self.bits & (1 << slot) != 0).then_some(contact)
    }

    /// Remove a contact from a verified report before committing it.
    /// Suppressed slots behave as releases for the tracker.
    #[inline]
    pub fn remove(&mut self, slot: u8) -> Option<Contact> {
        let old = *self.get(slot)?;
        self.bits &= !(1 << slot);
        self.slots[usize::from(slot)] = Contact::default();
        Some(old)
    }

    /// Bitmap of active slots.
    pub const fn active(&self) -> u16 {
        self.bits
    }

    /// Count the contacts, including palms and hovering objects.
    pub const fn count(&self) -> u32 {
        self.bits.count_ones()
    }
}

/// One type B slot update. `None` means tracking ID -1 (release).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Active {
    /// Stable until lift or a change of tool on that slot.
    pub tracking_id: u16,
    /// Current axes.
    pub contact: Contact,
}

/// Assign tracking IDs and report only changed slots, in index order.
#[derive(Default)]
pub struct Tracker {
    frame: Frame,
    ids: [u16; SLOTS],
    next: u16,
}

impl Tracker {
    /// Last committed frame.
    pub const fn frame(&self) -> &Frame {
        &self.frame
    }

    fn allocate(&mut self, busy: u16) -> u16 {
        // At most SLOTS occupied IDs. Skip any still active at wrap.
        for _ in 0..=SLOTS {
            let candidate = self.next;
            self.next = self.next.wrapping_add(1);
            if !self
                .ids
                .iter()
                .enumerate()
                .any(|(i, id)| busy & (1 << i) != 0 && *id == candidate)
            {
                return candidate;
            }
        }
        unreachable!("more distinct contacts than slots")
    }

    /// Commit a complete report. Never feed a partial or corrupt packet.
    pub fn apply(&mut self, next: &Frame, mut emit: impl FnMut(u8, Option<Active>)) {
        let mut busy = self.frame.active();
        for slot in 0..SLOTS as u8 {
            let old = self.frame.get(slot);
            let new = next.get(slot);
            if old == new {
                continue;
            }
            let changed_tool = old.map(|c| c.tool) != new.map(|c| c.tool);
            if old.is_some() && changed_tool {
                emit(slot, None);
                busy &= !(1 << slot);
            }
            if let Some(&contact) = new {
                let i = usize::from(slot);
                if changed_tool {
                    self.ids[i] = self.allocate(busy);
                    busy |= 1 << slot;
                }
                emit(
                    slot,
                    Some(Active {
                        tracking_id: self.ids[i],
                        contact,
                    }),
                );
            }
        }
        self.frame = *next;
    }
}

#[cfg(kani)]
mod proofs;
