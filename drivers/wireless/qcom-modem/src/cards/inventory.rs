//! Card and slot metadata. Subscriber identifiers and application IDs
//! stay in the borrowed response or notification.
use super::Cards;
use qmi::{
    ServiceError, ServiceResult,
    uim::{self, card},
};
/// Number of explicit slot selectors in the UIM session type encoding.
pub const SLOTS: usize = 5;
/// Last card observation for a logical slot.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Logical {
    /// Card state.
    pub state: u8,
    /// Interface error code when present.
    pub error: u8,
    /// Number of applications.
    pub applications: u8,
    /// Universal PIN state.
    pub universal: card::Pin,
}
/// A provisioning selection without its application identifier.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Selected {
    /// One-based logical slot.
    pub slot: u8,
    /// Zero-based application index within the card.
    pub index: u8,
    /// Application type.
    pub kind: u8,
    /// Provisioning state.
    pub state: u8,
    /// PIN1 or universal PIN when selected.
    pub pin1: card::Pin,
    /// PIN2.
    pub pin2: card::Pin,
}
impl Selected {
    /// The selected application reached UIM ready state.
    pub const fn ready(self) -> bool {
        self.state == 7
    }
}
/// One-based to zero-based slot number. Unknown or zero selects no entry.
pub(crate) fn index(slot: u8) -> Option<usize> {
    let i = usize::from(slot.checked_sub(1)?);
    (i < SLOTS).then_some(i)
}
fn application(v: card::Inventory<'_>, key: u16) -> Option<Selected> {
    let [slot, index] = key.to_be_bytes();
    let logical = v.cards.iter().nth(usize::from(slot))?;
    if logical.state != card::PRESENT {
        return None;
    }
    let app = logical.apps.iter().nth(usize::from(index))?;
    Some(Selected {
        slot: slot + 1,
        index,
        kind: app.kind,
        state: app.state,
        pin1: if app.universal { logical.pin } else { app.pin1 },
        pin2: app.pin2,
    })
}
impl Cards<'_> {
    /// Physical slot linked to a logical endpoint. Both are one-based.
    pub fn physical(&self, logical: u8) -> Option<u8> {
        self.physical[index(logical)?]
    }
    /// Most recent card metadata.
    pub fn card(&self, logical: u8) -> Option<Logical> {
        self.logical[index(logical)?]
    }
    /// Primary and secondary 3GPP and 1x applications, indexed by
    /// provisioning session number zero through three.
    pub fn selected(&self, kind: u8) -> Option<Selected> {
        self.selected.get(usize::from(kind)).copied().flatten()
    }
    /// Resolve a session to the current logical slot when possible.
    /// Provisioning sessions beyond the secondary pair need an extended
    /// inventory from the embedding.
    pub fn slot(&self, session: uim::Session<'_>) -> Option<u8> {
        match session.kind {
            0..=3 => self.selected(session.kind).map(|s| s.slot),
            4..=9 => Some(1 + (session.kind - 4) % 2),
            16..=24 => Some(3 + (session.kind - 16) % 3),
            _ => None,
        }
    }
    /// A nonzero logical channel opened by this client.
    pub fn opened(&self, slot: u8, channel: u8) -> bool {
        index(slot).is_some_and(|i| self.channels[i].contains(channel))
    }
    pub(super) fn destroy(&mut self, i: usize) {
        let slot = (i + 1) as u8;
        self.logical[i] = None;
        self.channels[i] = crate::bits::Bits::default();
        for entry in &mut self.selected {
            if entry.is_some_and(|v| v.slot == slot) {
                *entry = None;
            }
        }
        self.invalidate(Some(slot));
    }
    pub(super) fn inventory(&mut self, v: card::Status<'_>) -> ServiceResult<()> {
        let Some(list) = v.inventory else {
            return Ok(());
        };
        if list.cards.len() > SLOTS {
            return Err(ServiceError::Value(16));
        }
        let mut slots = [None; SLOTS];
        for (dst, c) in slots.iter_mut().zip(list.cards.iter()) {
            *dst = Some(Logical {
                state: c.state,
                error: c.error,
                applications: c.apps.len() as u8,
                universal: c.pin,
            });
        }
        for (i, card) in slots.iter().enumerate() {
            if card.is_none_or(|c| c.state != card::PRESENT)
                && (self.logical[i].is_some() || self.channels[i].any() || i < list.cards.len())
            {
                self.destroy(i);
            }
        }
        self.logical = slots;
        self.selected = [
            list.primary,
            list.primary_1x,
            list.secondary,
            list.secondary_1x,
        ]
        .map(|key| application(list, key));
        Ok(())
    }
    pub(super) fn mapping(&mut self, v: card::Slots<'_>) -> ServiceResult<()> {
        let Some(list) = v.slots else {
            return Ok(());
        };
        if list.len() > SLOTS {
            return Err(ServiceError::Value(16));
        }
        let mut physical = [None; SLOTS];
        let mut removed = [false; SLOTS];
        for (i, slot) in list.iter().enumerate() {
            if slot.state == 1 {
                let logical = index(slot.logical).ok_or(ServiceError::Value(16))?;
                if physical[logical].replace((i + 1) as u8).is_some() {
                    return Err(ServiceError::Value(16));
                }
                removed[logical] = slot.card == 1;
            }
        }
        for i in 0..SLOTS {
            if removed[i] || (self.physical[i].is_some() && physical[i] != self.physical[i]) {
                self.destroy(i);
            }
        }
        self.physical = physical;
        Ok(())
    }
}
