//! Host messages and the replies to them.
use crate::{Check, HISTORY, Model, Seen, r, stream::Stream};
use sim::Ctx;
use vidc_hfi::gen2::id::{command, mode, property as p, session_error};

const SUCCESS: u32 = 1;
const SESSION_ERROR: u32 = 4;
const WANTED: u32 = 3;

/// A packet for the host.
pub(crate) fn packet(
    code: u32,
    flags: u32,
    tag: u32,
    port: u32,
    id: u32,
    data: &[u32],
) -> Vec<u32> {
    let mut words = vec![32 + 4 * data.len() as u32, code, flags, tag, port, id, 0, 0];
    words.extend_from_slice(data);
    words
}
impl Model {
    /// A message made of packets.
    pub(crate) fn message(&mut self, session: u32, packets: &[Vec<u32>]) -> Vec<u32> {
        self.message = self.message.wrapping_add(1);
        let mut words = vec![0, session, self.message, 0, 0, 0, 0, packets.len() as u32];
        for packet in packets {
            words.extend_from_slice(packet);
        }
        words[0] = words.len() as u32 * 4;
        words
    }
    /// Queue a message made of `(code, flags, type, port, payload)` packets,
    /// well-formed or not.
    pub fn send(&mut self, cx: &mut Ctx, session: u32, packets: &[(u32, u32, u32, u32, &[u32])]) {
        let packets: Vec<_> = packets
            .iter()
            .map(|(code, flags, tag, port, data)| packet(*code, *flags, *tag, *port, 0, data))
            .collect();
        let message = self.message(session, &packets);
        self.messages.push_back(message);
        self.publish(cx);
    }
    pub(crate) fn reply(&mut self, session: u32, packets: &[Vec<u32>]) {
        let message = self.message(session, packets);
        self.messages.push_back(message);
    }
    /// Take one host message apart without the parser of the driver.
    pub(crate) fn execute(&mut self, cx: &mut Ctx, words: &[u32]) -> Check<()> {
        let session = words[1];
        let mut rest = &words[8..];
        for _ in 0..words[7] {
            let len = rest.first().ok_or("packet count")? / 4;
            if len < 8 || len as usize > rest.len() {
                return Err("packet size");
            }
            let (packet, next) = rest.split_at(len as usize);
            rest = next;
            let seen = Seen {
                session,
                code: packet[1],
                flags: packet[2],
                tag: packet[3],
                port: packet[4],
                words: packet[8..].to_vec(),
            };
            let result = if session == 0 {
                self.core(&seen, packet[5])
            } else {
                self.session(cx, &seen, packet[5])
            };
            if self.seen.len() == HISTORY {
                self.seen.pop_front();
            }
            self.seen.push_back(seen);
            result?;
        }
        if rest.is_empty() {
            Ok(())
        } else {
            Err("trailing words")
        }
    }
    fn dropped(&mut self, code: u32) -> bool {
        let hit = self.faults.drop == Some(code);
        if hit {
            self.faults.drop = None;
        }
        hit
    }
    fn core(&mut self, s: &Seen, id: u32) -> Check<()> {
        if !self.initialized && s.code != command::INIT {
            return Err("command before the initialization");
        }
        match s.code {
            command::INIT => {
                if s.flags & WANTED != WANTED || s.words != [1] {
                    return Err("initialization packet");
                }
                self.initialized = true;
                if !self.dropped(command::INIT) {
                    self.reply(0, &[packet(s.code, SUCCESS, 0, 0, id, &[])]);
                }
            }
            command::POWER_COLLAPSE => {
                if !self.faults.collapse {
                    self.set(r::CTRL_STATUS, self.reg(r::CTRL_STATUS) | r::PC_READY);
                }
            }
            command::OPEN => {
                let [session] = s.words[..] else {
                    return Err("open packet");
                };
                if session == 0 || self.sessions.contains_key(&session) {
                    return Err("session opened twice");
                }
                if self.refused(session, s, id) || self.dropped(s.code) {
                    return Ok(());
                }
                self.sessions.insert(session, Stream::default());
                self.reply(session, &[packet(s.code, SUCCESS, 0, 0, id, &[])]);
            }
            command::BUFFER => {
                if s.words.len() != 16 || s.words[0] != 4 || s.words[5] == 0 {
                    return Err("cache slice");
                }
            }
            p::IMAGE_VERSION => {
                let mut text = [0u8; 128];
                text[..16].copy_from_slice(b"video-firmware-4");
                let words: Vec<_> = text
                    .as_chunks::<4>()
                    .0
                    .iter()
                    .map(|c| u32::from_le_bytes(*c))
                    .collect();
                self.reply(0, &[packet(s.code, SUCCESS, 7, 0, id, &words)]);
            }
            p::UBWC_MAX_CHANNELS
            | p::UBWC_MAL_LENGTH
            | p::UBWC_HBB
            | p::UBWC_BANK_SWZL_LEVEL1
            | p::UBWC_BANK_SWZL_LEVEL2
            | p::UBWC_BANK_SWZL_LEVEL3
            | p::UBWC_BANK_SPREADING
            | p::DEBUG_LOG_LEVEL
            | p::INTRA_FRAME_POWER_COLLAPSE => {
                if s.tag != 1 || s.words.len() != 1 {
                    return Err("system property");
                }
            }
            _ => return Err("unknown system packet"),
        }
        Ok(())
    }
    fn refused(&mut self, session: u32, s: &Seen, id: u32) -> bool {
        if self.faults.reject != Some(s.code) {
            return false;
        }
        self.faults.reject = None;
        self.reply(
            session,
            &[packet(
                session_error::INVALID_STATE,
                SESSION_ERROR,
                0,
                s.port,
                id,
                &[],
            )],
        );
        true
    }
    fn session(&mut self, cx: &mut Ctx, s: &Seen, id: u32) -> Check<()> {
        // A session that was refused stays silent.
        if !self.sessions.contains_key(&s.session) {
            return Ok(());
        }
        if s.code >> 24 == 3 {
            let scalar = matches!(s.tag, 1 | 2 | 8 | 9 | 10) && s.words.len() == 1;
            let pair = matches!(s.tag, 3 | 13) && s.words.len() == 2;
            let array = s.tag == 11 && !s.words.is_empty();
            if !(scalar || pair || array) {
                return Err("property payload");
            }
            let stream = self.sessions.get_mut(&s.session).ok_or("session")?;
            stream.properties.insert((s.port, s.code), s.words.clone());
            return Ok(());
        }
        if self.refused(s.session, s, id) {
            return Ok(());
        }
        let silent = s.code != command::BUFFER && self.dropped(s.code);
        let count = self.messages.len();
        match s.code {
            command::BUFFER => self.buffer(s, id)?,
            command::SUBSCRIBE_MODE | command::DELIVERY_MODE => {
                let stream = self.sessions.get_mut(&s.session).ok_or("session")?;
                match s.words.split_first() {
                    Some((&mode::SETTINGS_CHANGE, codes)) if s.code == command::SUBSCRIBE_MODE => {
                        stream.watched = codes.to_vec();
                    }
                    Some((&(mode::PROPERTY | mode::METADATA | mode::DYNAMIC_METADATA), _)) => {}
                    _ => return Err("subscription"),
                }
            }
            command::START
            | command::STOP
            | command::PAUSE
            | command::RESUME
            | command::DRAIN
            | command::CLOSE => {
                if s.flags & WANTED != WANTED {
                    return Err("command without reply");
                }
                self.control(cx, s)?;
                self.reply(s.session, &[packet(s.code, SUCCESS, 0, s.port, id, &[])]);
                if s.code == command::DRAIN {
                    self.sessions.get_mut(&s.session).ok_or("session")?.ending = true;
                }
            }
            _ => return Err("unknown session command"),
        }
        if silent {
            self.messages.truncate(count);
        }
        Ok(())
    }
}
