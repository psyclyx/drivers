//! Host packets and the replies to them, read without the driver's code.
use crate::{Check, HISTORY, Model, r};
use hw::Instant;
use sim::Ctx;

const PERSIST_CMD: u32 = 0x0120_1002;
const NOT_RELEASED: u32 = 0x101a;
const FLUSHED: u32 = 0x101b;

/// What the firmware knows about one session.
#[derive(Default)]
pub(crate) struct Session {
    scratch: Option<(u32, u32)>,
    persist: Vec<(u32, u32)>,
    started: bool,
}
/// Frame on its way through the engine.
pub(crate) struct Frame {
    pub(crate) due: Instant,
    packet: Vec<u32>,
    input: Option<(u32, u32)>,
    outputs: Vec<(u32, u32)>,
}
fn buffer(d: &[u32]) -> Option<(u32, u32)> {
    (d[1] != 0).then_some((d[0], d[1]))
}

impl Model {
    fn dropped(&mut self, code: u32) -> bool {
        let hit = self.faults.drop == Some(code);
        if hit {
            self.faults.drop = None;
        }
        hit
    }
    fn refused(&mut self, code: u32) -> u32 {
        match self.faults.reject {
            Some((c, error)) if c == code => {
                self.faults.reject = None;
                error
            }
            _ => 0,
        }
    }
    /// Publish any message, well-formed or not. The first word is replaced
    /// by the length.
    pub fn send(&mut self, cx: &mut Ctx, words: &[u32]) {
        self.queue(words.to_vec());
        self.publish(cx);
    }
    fn queue(&mut self, mut words: Vec<u32>) {
        words[0] = 4 * words.len() as u32;
        self.messages.push_back(words);
    }
    // Reply with the error in word three.
    fn acknowledge(&mut self, message: u32, session: u32, error: u32, len: usize) {
        let mut words = vec![0, message, session, error];
        words.resize(len, 0);
        self.queue(words);
    }
    // Reply to a client packet, which returns its header.
    fn answer(&mut self, packet: &[u32], message: u32, error: u32) {
        let mut words = packet[..16].to_vec();
        words[1] = message;
        words.push(error);
        // Cycle counters of the extended header.
        words.extend([7; 3]);
        self.queue(words);
    }
    /// Finish a frame: move its bytes and answer.
    pub(crate) fn finish(&mut self, cx: &mut Ctx, frame: &Frame, error: u32) {
        let code = frame.packet[1];
        let error = if error == 0 {
            self.refused(code)
        } else {
            error
        };
        if error == 0
            && let Some((from, len)) = frame.input
        {
            let mut data = vec![0; len as usize];
            cx.read(hw::BusAddr(from.into()), &mut data);
            for byte in &mut data {
                *byte = byte.wrapping_add(1);
            }
            for (to, room) in &frame.outputs {
                let n = data.len().min(*room as usize);
                cx.write(hw::BusAddr(u64::from(*to)), &data[..n]);
            }
        }
        if !self.dropped(code) {
            self.answer(&frame.packet, 0x0220_3000 | code & 0xfff, error);
        }
    }
    pub(crate) fn execute(&mut self, cx: &mut Ctx, words: &[u32]) -> Check<()> {
        if self.seen.len() == HISTORY {
            self.seen.pop_front();
        }
        self.seen.push_back(words.to_vec());
        if !self.initialized && words[1] != 0x0110_1001 {
            return Err("command before the initialization");
        }
        match words[1] >> 20 {
            0x011 => self.system(words),
            0x012 => self.session(cx, words),
            _ => Err("unknown command range"),
        }
    }
    fn system(&mut self, w: &[u32]) -> Check<()> {
        match (w[1] & 0xfff, &w[2..]) {
            (1, [0]) => {
                self.initialized = true;
                let error = self.refused(w[1]);
                if !self.dropped(w[1]) {
                    self.queue(vec![0, 0x0210_1001, error, 0]);
                }
            }
            (2, []) => {
                if !self.faults.collapse && self.frames.is_empty() {
                    self.set(r::CTRL_STATUS, self.reg(r::CTRL_STATUS) | r::PC_READY);
                }
            }
            (3, [_, 2, count, entries @ ..]) => {
                if entries.len() != 2 * *count as usize
                    || entries.chunks(2).any(|e| e[0] > 2 || e[1] == 0)
                {
                    return Err("cache slices");
                }
            }
            (6, [1, 1, _, 1] | [1, 4 | 5, 0 | 1]) => {}
            (6, [1, 7, 40, 0, bits, _, _, _, _, _, 0, 0]) if *bits < 32 => {}
            (7, [1, 0xb]) => {
                let mut text = [0u8; 128];
                text[..15].copy_from_slice(b"cvp-firmware-85");
                let text = text.as_chunks::<4>().0;
                let mut words = vec![0, 0x0210_100d, 1, 0xb];
                words.extend(text.iter().map(|c| u32::from_le_bytes(*c)));
                self.queue(words);
            }
            (8, [session, 1, _, _, 0, 0]) => {
                if *session == 0 || self.sessions.contains_key(session) {
                    return Err("session opened twice");
                }
                let error = self.refused(w[1]);
                if error == 0 {
                    self.sessions.insert(*session, Session::default());
                }
                if !self.dropped(w[1]) {
                    self.acknowledge(0x0210_1006, *session, error, 5);
                }
            }
            (0xa, [session]) => {
                let known = self.sessions.get(session).ok_or("end of no session")?;
                let error = match known.scratch {
                    Some(_) => NOT_RELEASED,
                    None => self.refused(w[1]),
                };
                if error == 0 {
                    self.forget(*session);
                }
                if !self.dropped(w[1]) {
                    self.acknowledge(0x0210_100a, *session, error, 4);
                }
            }
            (0xf, [session]) => {
                if !self.sessions.contains_key(session) {
                    return Err("abort of no session");
                }
                let error = self.refused(w[1]);
                if error == 0 {
                    self.forget(*session);
                }
                if !self.dropped(w[1]) {
                    self.acknowledge(0x0210_100f, *session, error, 4);
                }
            }
            _ => return Err("unknown system packet"),
        }
        Ok(())
    }
    fn forget(&mut self, session: u32) {
        self.sessions.remove(&session);
        self.frames.retain(|f| f.packet[2] != session);
    }
    fn session(&mut self, cx: &mut Ctx, w: &[u32]) -> Check<()> {
        let id = w[2];
        if !self.sessions.contains_key(&id) {
            return Err("command for no session");
        }
        let code = w[1];
        if code & 0xf000 != 0x1000 || code == PERSIST_CMD {
            return self.client(cx, w);
        }
        let ends = matches!(code & 0xfff, 6 | 7);
        // A stop finishes the frames, a flush cancels them.
        while ends && let Some(at) = self.frames.iter().position(|f| f.packet[2] == id) {
            let frame = self.frames.remove(at).ok_or("frame")?;
            self.finish(cx, &frame, if code & 0xfff == 7 { FLUSHED } else { 0 });
        }
        let error = self.refused(code);
        let reach = (w.len() == 24).then(|| self.dma(w[13].into(), w[14]).is_ok());
        let s = self.sessions.get_mut(&id).ok_or("session")?;
        let len = match code & 0xfff {
            1 => {
                if w.len() != 24
                    || s.scratch.is_some()
                    || !w[14].is_multiple_of(204_800)
                    || !w[13].is_multiple_of(4096)
                {
                    return Err("scratch memory");
                }
                if reach != Some(true) {
                    return Err("scratch memory outside every mapping");
                }
                s.scratch = Some((w[13], w[14]));
                15
            }
            4 => {
                if w.len() != 17 || w[13..] != [0, 0, 1, 0] || s.scratch.is_none() {
                    return Err("scratch memory release");
                }
                s.scratch = None;
                15
            }
            5..=7 => {
                if w.len() != 16 || w[9] == 0 && w[8] < 0x200 {
                    return Err("session control packet");
                }
                if error == 0 && code & 0xfff != 7 {
                    let start = code & 0xfff == 5;
                    if s.started == start || s.scratch.is_none() {
                        return Err("session control order");
                    }
                    s.started = start;
                }
                14
            }
            _ => return Err("unknown session control"),
        };
        if !self.dropped(code) {
            self.acknowledge(code + 0x0100_0000, id, error, len);
        }
        Ok(())
    }
    // Configuration, persistent memory and frames share one form.
    fn client(&mut self, cx: &Ctx, w: &[u32]) -> Check<()> {
        if w.len() < 20 || w.len() > 600 || w[3] != 0 || w[12] != 0 || w[13] != 0 || w[15] != 0 {
            return Err("client header");
        }
        if w[9] == 0 && w[8] < 0x200 {
            return Err("transaction number");
        }
        let (at, count) = (16 + w[16] as usize, w[17] as usize);
        let area = w.get(at..at + 12 * count).ok_or("descriptions")?;
        let (mut input, mut outputs) = (None, Vec::new());
        let mut all = Vec::new();
        for (i, d) in area.chunks(12).enumerate() {
            if d[2..].iter().any(|v| *v != 0) {
                return Err("description fields");
            }
            let Some(b) = buffer(d) else {
                continue;
            };
            self.dma(b.0.into(), b.1)?;
            all.push(b);
            if w[18] & 1 << (i % 32) != 0 {
                outputs.push(b);
            } else {
                input = input.or(Some(b));
            }
        }
        let code = w[1];
        let frame = code & 0xf000 == 0x3000;
        let s = self.sessions.get_mut(&w[2]).ok_or("session")?;
        if s.scratch.is_none() || (frame && !s.started) {
            return Err("client packet before its session is ready");
        }
        if frame {
            let last = self.frames.back().map_or(cx.now(), |f| f.due);
            self.frames.push_back(Frame {
                due: last.saturating_add(self.cfg.frame),
                packet: w.to_vec(),
                input,
                outputs,
            });
            return Ok(());
        }
        if code == PERSIST_CMD {
            s.persist.extend(all);
        }
        let error = self.refused(code);
        if !self.dropped(code) {
            // The number of a configuration reply is an assumption. The
            // driver accepts any session message.
            let message = match code {
                PERSIST_CMD => 0x0220_1002,
                _ => 0x0220_3000 | code & 0xfff,
            };
            self.answer(w, message, error);
        }
        Ok(())
    }
}
