//! Call control validation and acknowledgement handling.
use super::{Calls, Ussd};
use crate::{
    Result,
    controller::private::{Operation, Service, simple},
    error::{CONFIG, MISMATCH, STATE, frame},
};
use qmi::{
    radio::{Empty, Method},
    voice::{self, extended as ip, state},
};

fn media(audio: Option<u64>, video: Option<u64>) -> Result<()> {
    if audio.unwrap_or(0) & !(ip::TX | ip::RX) != 0 || video.unwrap_or(0) & !(ip::TX | ip::RX) != 0
    {
        return Err(CONFIG);
    }
    Ok(())
}
fn digit(value: u8) -> bool {
    matches!(value,b'0'..=b'9'|b'A'..=b'D'|b'*'|b'#')
}
impl Calls {
    fn confirm(&self, v: voice::Selected) -> Result<super::Target> {
        let target = self.target.ok_or(STATE)?;
        if v.id.is_some_and(|id| id != target.id) {
            return Err(MISMATCH);
        }
        Ok(target)
    }
}
impl Operation<Calls> for voice::Register {
    fn prepare(d: &mut Calls, v: voice::Indications) -> Result<()> {
        d.next = v;
        Ok(())
    }
    fn commit(d: &mut Calls, _: &Empty) -> Result<()> {
        merge!(d.selected, d.next; dtmf, privacy, supplementary, calls, handover, codec, ussd,
            modification, uus, charge, conference, burst, missed);
        Ok(())
    }
}
impl Operation<Calls> for ip::Bind {
    fn prepare(d: &mut Calls, v: ip::Subscription) -> Result<()> {
        if v.subscription > 2 {
            return Err(CONFIG);
        }
        d.next_subscription = v.subscription;
        Ok(())
    }
    fn commit(d: &mut Calls, _: &Empty) -> Result<()> {
        let subscription = d.next_subscription;
        d.reset();
        d.subscription = Some(subscription);
        Ok(())
    }
}
impl Operation<Calls> for voice::Dial {
    fn prepare(d: &mut Calls, v: voice::Number<'_>) -> Result<()> {
        if d.dial.is_some() {
            return Err(STATE);
        }
        if v.digits.is_empty() && v.participants.is_none_or(<[u8]>::is_empty) {
            return Err(CONFIG);
        }
        media(v.audio, v.video)
    }
    fn commit(d: &mut Calls, v: &voice::Selected) -> Result<()> {
        if !d.inventory_changed {
            d.dial = v.id;
        }
        Ok(())
    }
}
impl Operation<Calls> for voice::GetCalls {
    fn commit(d: &mut Calls, v: &voice::Calls<'_>) -> Result<()> {
        if !d.inventory_changed {
            d.inventory(
                v.calls.unwrap_or(qmi::packed::Sequence::new(&[])),
                v.reasons,
            )
            .map_err(frame)?;
        }
        Ok(())
    }
}
impl Operation<Calls> for ip::GetCall {
    fn prepare(d: &mut Calls, v: voice::Id) -> Result<()> {
        d.target = Some(super::Target {
            command: Self::ID,
            id: v.id,
            stale: false,
        });
        Ok(())
    }
    fn commit(d: &mut Calls, v: &ip::Info<'_>) -> Result<()> {
        if let Some(state) = v.call {
            if d.target.is_none_or(|t| t.id != state.id) {
                return Err(MISMATCH);
            }
            if !d.inventory_changed {
                let slot = &mut d.table[usize::from(state.id)];
                if state.state == state::ENDED {
                    *slot = None;
                    d.end = Some(super::Ended {
                        id: state.id,
                        reason: None,
                    });
                    if d.tone == Some(state.id) {
                        d.tone = None;
                    }
                    if d.proposal.is_some_and(|p| p.id == state.id) {
                        d.proposal = None;
                    }
                    if d.codec.is_some_and(|p| p.id == Some(state.id)) {
                        d.codec = None;
                    }
                    if d.dial == Some(state.id) {
                        d.dial = None;
                    }
                } else if let Some(call) = slot {
                    call.kind = state.kind;
                    call.state = state.state;
                    call.direction = state.direction;
                    call.mode = state.mode;
                }
            }
        }
        Ok(())
    }
}
impl Operation<Calls> for voice::End {
    fn prepare(d: &mut Calls, v: voice::Id) -> Result<()> {
        d.stage(v.id, Self::ID)
    }
    fn commit(d: &mut Calls, v: &voice::Selected) -> Result<()> {
        let t = d.confirm(*v)?;
        if d.dial == Some(t.id) {
            d.dial = None;
        }
        if d.tone == Some(t.id) {
            d.tone = None;
        }
        Ok(())
    }
}
impl Operation<Calls> for voice::Answer {
    fn prepare(d: &mut Calls, v: voice::Id) -> Result<()> {
        d.stage(v.id, Self::ID)
    }
    fn commit(d: &mut Calls, v: &voice::Selected) -> Result<()> {
        d.confirm(*v)?;
        Ok(())
    }
}
impl Operation<Calls> for ip::Accept {
    fn prepare(d: &mut Calls, v: ip::Answer<'_>) -> Result<()> {
        media(v.audio, v.video)?;
        d.stage(v.id, Self::ID)
    }
    fn commit(d: &mut Calls, v: &voice::Selected) -> Result<()> {
        d.confirm(*v)?;
        Ok(())
    }
}
impl Operation<Calls> for voice::SendBurst {
    fn prepare(d: &mut Calls, v: voice::Burst<'_>) -> Result<()> {
        if v.sequence.digits.0.is_empty() || !v.sequence.digits.0.iter().copied().all(digit) {
            return Err(CONFIG);
        }
        d.stage(v.sequence.id, Self::ID)
    }
    fn commit(d: &mut Calls, v: &voice::Selected) -> Result<()> {
        d.confirm(*v)?;
        Ok(())
    }
}
impl Operation<Calls> for voice::StartTone {
    fn prepare(d: &mut Calls, v: voice::Tone) -> Result<()> {
        if !digit(v.tone.digit) {
            return Err(CONFIG);
        }
        d.stage(v.tone.id, Self::ID)
    }
    fn commit(d: &mut Calls, v: &voice::Selected) -> Result<()> {
        let t = d.confirm(*v)?;
        if !t.stale && d.accepts(t.id, Self::ID) {
            d.tone = Some(t.id);
        }
        Ok(())
    }
}
impl Operation<Calls> for voice::StopTone {
    fn prepare(d: &mut Calls, v: voice::Id) -> Result<()> {
        if d.tone != Some(v.id) {
            return Err(STATE);
        }
        d.stage(v.id, Self::ID)
    }
    fn commit(d: &mut Calls, v: &voice::Selected) -> Result<()> {
        d.confirm(*v)?;
        d.tone = None;
        Ok(())
    }
}
impl Operation<Calls> for voice::Manage {
    fn prepare(d: &mut Calls, v: voice::Management) -> Result<()> {
        if matches!(v.action, 4 | 9) && v.id.is_none() {
            return Err(CONFIG);
        }
        if let Some(id) = v.id {
            d.stage(id, Self::ID)?;
        } else {
            d.target = None;
        }
        Ok(())
    }
}
impl Operation<Calls> for ip::ManageIp {
    fn prepare(d: &mut Calls, v: ip::Management<'_>) -> Result<()> {
        media(v.audio, v.video)?;
        if let Some(id) = v.id {
            d.stage(id, Self::ID)?;
        } else {
            d.target = None;
        }
        Ok(())
    }
}
fn ussd(v: voice::Ussd<'_>) -> Result<()> {
    let p = v.payload;
    if p.data.0.is_empty()
        || !(1..=3).contains(&p.encoding)
        || p.encoding == 3 && !p.data.0.len().is_multiple_of(2)
    {
        return Err(CONFIG);
    }
    Ok(())
}
impl Operation<Calls> for voice::Originate {
    fn prepare(_: &mut Calls, v: voice::Ussd<'_>) -> Result<()> {
        ussd(v)
    }
    fn commit(d: &mut Calls, _: &voice::UssdReply<'_>) -> Result<()> {
        if !d.ussd_changed {
            d.ussd = Ussd::Idle;
        }
        Ok(())
    }
}
impl Operation<Calls> for voice::Respond {
    fn prepare(_: &mut Calls, v: voice::Ussd<'_>) -> Result<()> {
        ussd(v)
    }
}
impl Operation<Calls> for voice::Submit {
    fn prepare(_: &mut Calls, v: voice::Ussd<'_>) -> Result<()> {
        ussd(v)
    }
}
impl Operation<Calls> for voice::Cancel {
    fn commit(d: &mut Calls, _: &Empty) -> Result<()> {
        d.release();
        Ok(())
    }
}
simple!(Calls:
    voice::GetSupported,
    voice::SetService,
    voice::GetWaiting,
    voice::GetConfig,
    ip::GetClip,
    ip::GetClir,
    ip::GetForwarding,
    ip::SetConfig,
    ip::GetColp,
    ip::GetColr,
    ip::GetCnap
);
