//! AFE display indices, S/PDIF channel status and module events.
use super::{
    Answer, BUSY, Direction, Header, INVALID, Message, Model, NOT_READY, Response, UNSUPPORTED,
    afe, encode, half, service, word, words,
};
use q6::{
    Parameter,
    afe::{EventKind, spdif},
};

fn spdif_config(port: u16, data: &[u8]) -> Response<()> {
    if !(0x5000..=0x5003).contains(&port)
        || !matches!(data.len(), 20 | 76)
        || word(data, 0)? != 2
        || !matches!(
            word(data, 4)?,
            22_050 | 32_000 | 44_100 | 48_000 | 88_200 | 96_000 | 176_400 | 192_000
        )
        || !matches!((half(data, 8)?, half(data, 10)?), (0, 1 | 2) | (1, 2))
        || !matches!(word(data, 12)?, 16 | 24)
        || word(data, 16)? > if port & 1 == 0 { 0 } else { 3 }
    {
        return Err(INVALID);
    }
    if data.len() == 76 {
        if port & 1 == 0 {
            status(&data[20..])?;
        } else if data[20..].iter().any(|b| *b != 0) {
            return Err(INVALID);
        }
    }
    Ok(())
}

fn status(b: &[u8]) -> Response<()> {
    if b.len() != 56 || word(b, 0)? > 1 || !matches!(word(b, 4)?, 1 | 2) {
        return Err(INVALID);
    }
    Ok(())
}
impl Model {
    pub(super) fn digital(&mut self, port: u16, p: Parameter<'_>) -> Response<()> {
        let id = p.id;
        let b = p.data;
        if id == afe::CLOCK_ADJUST {
            let fw = self.firmware();
            if !afe::Adjust::supported(fw.build, fw.afe) {
                return Err(UNSUPPORTED);
            }
            if port != 0 || b.len() != 40 || word(b, 4)? > 1 || b[8] == 0 || b[39] != 0 {
                return Err(INVALID);
            }
            let n = b[8..].iter().position(|x| *x == 0).ok_or(INVALID)? + 8;
            if !b[8..n].iter().all(u8::is_ascii_graphic) || b[n..].iter().any(|v| *v != 0) {
                return Err(INVALID);
            }
            return Ok(());
        }
        if id.module != afe::AFE_MODULE_AUDIO_DEV_INTERFACE {
            return Ok(());
        }
        match id.parameter {
            spdif::CONFIG => {
                spdif_config(port, b)?;
                if self.running.contains(&port) {
                    return Err(BUSY);
                }
                self.statuses.remove(&port);
            }
            spdif::CLOCK if b.len() == 12 => {
                if !(0x5000..=0x5003).contains(&port)
                    || word(b, 0)? != 1
                    || !word(b, 4)?.is_multiple_of(128)
                    || !matches!(word(b, 8)?, 3 | 4)
                {
                    return Err(INVALID);
                }
            }
            spdif::CHANNEL_STATUS | spdif::CLOCK => {
                status(b)?;
                if !matches!(port, 0x5000 | 0x5002)
                    || word(b, 0)? != u32::from(id.parameter == spdif::CHANNEL_STATUS)
                {
                    return Err(INVALID);
                }
                let saved = self.statuses.entry(port).or_default();
                let bits = &mut saved[(word(b, 4)? - 1) as usize];
                for ((value, &set), &mask) in bits.iter_mut().zip(&b[8..32]).zip(&b[32..]) {
                    *value = (*value & !mask) | (set & mask);
                }
            }
            0x0001_02b5 | 0x0001_02b6 => {
                let max = if id.parameter == 0x0001_02b5 { 1 } else { 2 };
                if !matches!(port, 0x100e | 0x6002 | 0x6020)
                    || b.len() != 8
                    || word(b, 0)? != 1
                    || word(b, 4)? > max
                {
                    return Err(INVALID);
                }
            }
            0x0001_0210
                if !matches!(port, 0x100e | 0x6002 | 0x6020)
                    || b.len() < 16
                    || word(b, 0)? != 1
                    || word(b, 8)? == 0
                    || half(b, 6)? > 255
                    || !matches!(word(b, 12)?, 16 | 24 | 32) =>
            {
                return Err(INVALID);
            }
            _ => (),
        }
        Ok(())
    }

    pub(super) fn digital_ready(&self, port: u16) -> bool {
        if !(0x5000..=0x5003).contains(&port)
            || self.configured.get(&port).is_none_or(|b| b.len() != 76)
        {
            return true;
        }
        if port & 1 == 0 {
            self.statuses.contains_key(&port)
        } else {
            self.subscribed(port, EventKind::Spdif)
        }
    }

    pub(super) fn register_event(&mut self, h: Header, b: &[u8]) -> Response<Answer> {
        if b.len() != 28
            || word(b, 0)? != 1
            || word(b, 8)? != 1
            || word(b, 16)? != 0
            || word(b, 24)? > 1
        {
            return Err(INVALID);
        }
        let port = u16::try_from(word(b, 4)?).map_err(|_| INVALID)?;
        let p = afe::Port::new(port).map_err(|_| INVALID)?;
        let (event, route) = match (word(b, 12)?, word(b, 20)?) {
            (0x0001_0251, 0x0001_010e) => (EventKind::Spdif, 1),
            (0x0001_026f, 0x0001_010d) => (EventKind::SpeakerV2, 0),
            (0x0001_02d3, 0x0001_010d) => (EventKind::SpeakerV4, 0),
            _ => return Err(UNSUPPORTED),
        };
        if h.source.port != route || h.destination.port != route || event.check(p).is_err() {
            return Err(INVALID);
        }
        let key = (port, word(b, 12)?);
        if word(b, 24)? == 0 {
            self.events.remove(&key).ok_or(NOT_READY)?;
        } else {
            if self.events.contains_key(&key) {
                return Err(BUSY);
            }
            self.events.insert(key, h);
        }
        Ok(Answer::Basic)
    }
    /// Whether this port has an active registration for the given event.
    pub fn subscribed(&self, port: u16, kind: EventKind) -> bool {
        self.events.contains_key(&(port, kind.id().module))
    }
    fn module_event(&mut self, port: u16, kind: EventKind, data: &[u8]) -> bool {
        let id = kind.id();
        let Some(&reg) = self.events.get(&(port, id.module)) else {
            return false;
        };
        let header = Header {
            kind: Message::Event,
            ..reg.response(afe::AFE_PORT_MOD_EVENT)
        };
        let mut b = words(&[
            1,
            u32::from(port),
            id.module,
            0,
            id.parameter,
            data.len() as u32,
        ]);
        b.extend(data);
        self.replies.push_back(encode(header, &b));
        true
    }
    /// Deliver a format change to a registered receiver.
    pub fn signal(&mut self, port: u16, signal: spdif::Signal) -> bool {
        let mut b = words(&[1, signal.state as u32, signal.rate]);
        b.extend((signal.data as u16).to_le_bytes());
        b.extend(signal.status);
        self.module_event(port, EventKind::Spdif, &b)
    }
    /// Deliver DC presence flags to registered protection firmware.
    pub fn dc(&mut self, port: u16, channels: u8, mask: u8) -> bool {
        let kind = EventKind::speaker(self.config.afe_api);
        if !(1..=4).contains(&channels)
            || mask >> channels != 0
            || kind == EventKind::SpeakerV2 && channels != 2
        {
            return false;
        }
        let mut b = Vec::new();
        if kind == EventKind::SpeakerV4 {
            b.extend(u32::from(channels).to_le_bytes());
        }
        for i in 0..channels {
            b.extend(u32::from((mask >> i) & 1).to_le_bytes());
        }
        self.module_event(port, kind, &b)
    }

    pub(super) fn sample(&mut self, port: u16, now: hw::Instant) -> Response<()> {
        if !self.running.contains(&port) {
            return Err(NOT_READY);
        }
        let dir = afe::Port::new(port).map_err(|_| INVALID)?.direction();
        let us = (now.as_nanos() / 100_000_000) * 100_000;
        let id = afe::DEVICE_TIMING;
        let mut b = words(&[
            1,
            u32::from(dir == Direction::Capture),
            u32::from(self.sampled.insert(port)),
            self.drift.get(&port).copied().unwrap_or(0).cast_unsigned(),
        ]);
        b.extend(us.to_le_bytes());
        self.parameters.insert(
            (service::AFE, port, id.module, id.instance, id.parameter),
            b,
        );
        Ok(())
    }
}
