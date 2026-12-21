//! Validate one UIM operation before publication and update the card
//! inventory only after a correlated response.
use super::{Cards, index};
use crate::{
    Key, Result,
    controller::private::{Operation, Service, simple},
    error::{CHANGED, CONFIG, CONFLICT, MISMATCH, STATE, frame},
};
use qmi::{
    radio::{Empty, Method},
    uim::{self, Session, Status, card, channel, extended as ext, file, pin},
};

impl Cards<'_> {
    fn session(&mut self, id: u16, s: Session<'_>, token: Option<u32>) -> Result<()> {
        if s.kind > 24 {
            return Err(CONFIG);
        }
        self.stage(id, self.slot(s), None, token)
    }
    fn file(
        &mut self,
        id: u16,
        s: Session<'_>,
        file: file::File<'_>,
        token: Option<u32>,
    ) -> Result<()> {
        if file.directories().is_none() {
            return Err(CONFIG);
        }
        self.session(id, s, token)
    }
    fn result(
        &mut self,
        token: Option<u32>,
        status: Option<Status>,
        remaining: Option<pin::Remaining>,
    ) -> Result<()> {
        let t = self.current()?;
        if token.is_some() {
            return self.tracker.checked(Key::new(t.key.id, token));
        }
        if self.tracker.outcome.is_some() {
            if status.is_some() || remaining.is_some() {
                return Err(CONFLICT);
            }
            return Ok(());
        }
        self.tracker.pending = None;
        self.status = status;
        self.remaining = remaining;
        Ok(())
    }
    fn channel(&mut self, r: &channel::Opened<'_>) -> Result<()> {
        let t = self.current()?;
        let i = t.slot.and_then(index).ok_or(STATE)?;
        self.status = r.status;
        if let Some(c) = t.channel {
            if r.channel.is_some_and(|id| id != c) {
                return Err(MISMATCH);
            }
            self.channels[i].remove(c);
        } else {
            let c = r.channel.filter(|id| *id != 0).ok_or(MISMATCH)?;
            if self.closed.contains(c) {
                return Err(CHANGED);
            }
            if !self.channels[i].insert(c) {
                return Err(CONFLICT);
            }
        }
        Ok(())
    }
    fn power(&mut self) {
        if let Some(i) = self.target.and_then(|t| t.slot).and_then(index)
            && !self.inventory_changed
        {
            self.destroy(i);
        }
    }
}

impl Operation<Cards<'_>> for uim::Reset {
    fn prepare(d: &mut Cards<'_>, _: Empty) -> Result<()> {
        if d.active() {
            return Err(STATE);
        }
        Ok(())
    }
    fn commit(d: &mut Cards<'_>, _: &Empty) -> Result<()> {
        d.reset();
        Ok(())
    }
}
impl Operation<Cards<'_>> for uim::Register {
    fn prepare(d: &mut Cards<'_>, v: uim::Registration) -> Result<()> {
        d.next_mask = v.mask;
        Ok(())
    }
    fn commit(d: &mut Cards<'_>, v: &uim::Registered) -> Result<()> {
        d.mask = Some(v.mask.unwrap_or(d.next_mask));
        Ok(())
    }
}
impl Operation<Cards<'_>> for uim::GetCards {
    fn commit(d: &mut Cards<'_>, v: &card::Status<'_>) -> Result<()> {
        if !d.inventory_changed {
            d.inventory(*v).map_err(frame)?;
        }
        Ok(())
    }
}
impl Operation<Cards<'_>> for uim::GetSlots {
    fn commit(d: &mut Cards<'_>, v: &card::Slots<'_>) -> Result<()> {
        if !d.new_slots {
            d.mapping(*v).map_err(frame)?;
        }
        Ok(())
    }
}
macro_rules! power {
    ($m:ty) => {
        impl Operation<Cards<'_>> for $m {
            fn prepare(d: &mut Cards<'_>, v: uim::Slot) -> Result<()> {
                d.stage(Self::ID, Some(v.slot), None, None)
            }
            fn commit(d: &mut Cards<'_>, _: &Empty) -> Result<()> {
                d.power();
                Ok(())
            }
        }
    };
}
power!(uim::PowerOff);
power!(uim::PowerOn);
impl Operation<Cards<'_>> for uim::SwitchSlot {
    fn prepare(d: &mut Cards<'_>, v: uim::Switch) -> Result<()> {
        if u8::try_from(v.physical).ok().and_then(index).is_none() {
            return Err(CONFIG);
        }
        d.stage(Self::ID, Some(v.logical), None, None)
    }
    fn commit(d: &mut Cards<'_>, _: &Empty) -> Result<()> {
        if !d.new_slots {
            for i in 0..super::SLOTS {
                d.destroy(i);
            }
            d.physical.fill(None);
        }
        Ok(())
    }
}
impl Operation<Cards<'_>> for uim::ProvisionSession {
    fn prepare(d: &mut Cards<'_>, v: uim::Provisioning<'_>) -> Result<()> {
        if v.choice.active && v.app.is_none() {
            return Err(CONFIG);
        }
        d.stage(Self::ID, v.app.map(|a| a.slot), None, None)
    }
    fn commit(d: &mut Cards<'_>, _: &Empty) -> Result<()> {
        if !d.inventory_changed {
            d.selected.fill(None);
        }
        Ok(())
    }
}
impl Operation<Cards<'_>> for uim::OpenChannel {
    fn prepare(d: &mut Cards<'_>, v: channel::Open<'_>) -> Result<()> {
        d.stage(Self::ID, Some(v.slot), None, None)
    }
    fn commit(d: &mut Cards<'_>, v: &channel::Opened<'_>) -> Result<()> {
        d.channel(v)
    }
}
impl Operation<Cards<'_>> for uim::LogicalChannel {
    fn prepare(d: &mut Cards<'_>, v: channel::Change<'_>) -> Result<()> {
        if let Some(c) = v.channel {
            if v.aid.is_some() || v.fci.is_some() {
                return Err(CONFIG);
            }
            if !d.opened(v.slot, c) {
                return Err(STATE);
            }
        }
        d.stage(Self::ID, Some(v.slot), v.channel, None)
    }
    fn commit(d: &mut Cards<'_>, v: &channel::Opened<'_>) -> Result<()> {
        d.channel(v)
    }
}
impl Operation<Cards<'_>> for uim::SendApdu {
    fn prepare(d: &mut Cards<'_>, v: channel::Transfer<'_>) -> Result<()> {
        if v.command.0.len() < 4 || v.procedure.is_some_and(|p| p > 1) {
            return Err(CONFIG);
        }
        if let Some(c) = v.channel
            && c != 0
            && !d.opened(v.slot, c)
        {
            return Err(STATE);
        }
        d.stage(Self::ID, Some(v.slot), v.channel, None)
    }
    fn commit(d: &mut Cards<'_>, r: &channel::Response<'_>) -> Result<()> {
        if r.data.is_none() && r.long.is_none() {
            return Err(MISMATCH);
        }
        d.response_apdu(*r)
    }
}
macro_rules! file {
    ($($m:ty),+ $(,)?) => {
        $(impl Operation<Cards<'_>> for $m {
            fn prepare(d: &mut Cards<'_>, v: Self::Input<'_>) -> Result<()> {
                d.file(Self::ID, v.session, v.file, v.token)
            }
            fn commit(d: &mut Cards<'_>, v: &Self::Output<'_>) -> Result<()> {
                d.result(v.token, v.status, None)
            }
        })+
    }
}
file!(
    uim::ReadFile,
    uim::ReadRecord,
    uim::WriteFile,
    uim::WriteRecord,
    uim::GetAttributes
);
macro_rules! pin {
    ($m:ty, $field:ident, $value:ident $(, $next:ident)?) => {
        impl Operation<Cards<'_>> for $m {
            fn prepare(d: &mut Cards<'_>, v: Self::Input<'_>) -> Result<()> {
                if !(1..=4).contains(&v.$field.id)
                    || v.$field.$value.0.is_empty()
                    $(|| v.$field.$next.0.is_empty())?
                {
                    return Err(CONFIG);
                }
                d.session(Self::ID, v.session, v.token)
            }
            fn commit(d: &mut Cards<'_>, v: &pin::Result) -> Result<()> {
                d.result(v.token, v.status, v.remaining)
            }
        }
    }
}
pin!(uim::SetProtection, setting, value);
pin!(uim::VerifyPin, code, value);
pin!(uim::UnblockPin, codes, current, replacement);
pin!(uim::ChangePin, codes, current, replacement);
impl Operation<Cards<'_>> for ext::Authenticate {
    fn prepare(d: &mut Cards<'_>, v: ext::Authentication<'_>) -> Result<()> {
        d.session(Self::ID, v.session, v.token)
    }
    fn commit(d: &mut Cards<'_>, v: &ext::Authenticated<'_>) -> Result<()> {
        d.result(v.token, v.status, None)
    }
}
impl Operation<Cards<'_>> for uim::WatchRefresh {
    fn prepare(_: &mut Cards<'_>, v: file::Watch<'_>) -> Result<()> {
        if v.selection
            .files
            .0
            .iter()
            .any(|f| f.directories().is_none())
        {
            return Err(CONFIG);
        }
        Ok(())
    }
}
impl Operation<Cards<'_>> for ext::GetAtr {
    fn prepare(d: &mut Cards<'_>, v: uim::Slot) -> Result<()> {
        d.stage(Self::ID, Some(v.slot), None, None)
    }
    fn commit(d: &mut Cards<'_>, _: &ext::Atr<'_>) -> Result<()> {
        d.current()?;
        Ok(())
    }
}
simple!(Cards<'_>:
    uim::GetSupported,
    uim::GetConfig,
    uim::CompleteRefresh,
    uim::GetLabel,
    uim::Confirm,
    uim::WatchAll,
    ext::RefreshOk,
    ext::GetLastRefresh,
    ext::CloseSession,
    ext::GetServiceStatus
);
