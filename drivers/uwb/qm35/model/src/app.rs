//! Simulated command interpreter. No host transaction state is shared.
use crate::ModelConfig;
use std::collections::{BTreeMap, VecDeque};
type Output = VecDeque<(u8, Vec<u8>)>;

#[derive(Default)]
struct Session {
    id: u32,
    state: u8,
    grant: bool,
    app: BTreeMap<u8, Vec<u8>>,
}
#[derive(Default)]
pub(crate) struct Application {
    devices: BTreeMap<u8, Vec<u8>>,
    sessions: BTreeMap<u32, Session>,
    next: u32,
    partial: Option<(u8, u8, Vec<u8>)>,
    levels: [u8; 2],
    pub(crate) retry: Option<bool>,
}
fn packet(flags: u8, op: u8, payload: &[u8]) -> Vec<u8> {
    let mut frame = vec![flags, op, 0, payload.len() as u8];
    frame.extend_from_slice(payload);
    frame
}
fn token(payload: &[u8]) -> Option<u32> {
    Some(u32::from_le_bytes(*payload.first_chunk()?))
}
fn set(params: &mut BTreeMap<u8, Vec<u8>>, payload: &[u8]) -> Vec<u8> {
    let Ok(list) = uci::response::Tlvs::parse(payload) else {
        return vec![3];
    };
    for v in list {
        params.insert(v.id, v.value.to_vec());
    }
    vec![0, 0]
}
fn get(params: &BTreeMap<u8, Vec<u8>>, payload: &[u8]) -> Vec<u8> {
    let Some((&n, ids)) = payload.split_first() else {
        return vec![3];
    };
    if ids.len() != usize::from(n) {
        return vec![3];
    }
    let mut reply = vec![0, n];
    for id in ids {
        let Some(value) = params.get(id) else {
            return vec![4];
        };
        reply.extend([*id, value.len() as u8]);
        reply.extend(value);
    }
    reply
}
fn session(out: &mut Output, token: u32, state: u8) {
    let mut notice = token.to_le_bytes().to_vec();
    notice.extend([state, 0]);
    out.push_back((2, packet(0x61, 2, &notice)));
}
fn credit(out: &mut Output, key: u32) {
    let mut bytes = key.to_le_bytes().to_vec();
    bytes.push(1);
    out.push_back((2, packet(0x62, 4, &bytes)));
}

fn multicast(handles: bool, key: u32, body: &[u8], out: &mut Output) -> Vec<u8> {
    let Some((&[action, count], peers)) = body.split_first_chunk() else {
        return vec![3];
    };
    let width = match action {
        0 | 1 => 6,
        2 if handles => 22,
        3 if handles => 38,
        _ => return vec![4],
    };
    if peers.len() != usize::from(count) * width {
        return vec![3];
    }
    let mut reply = vec![0];
    let mut notice = key.to_le_bytes().to_vec();
    if handles {
        reply.push(count);
    } else {
        notice.push(255 - count);
    }
    notice.push(count);
    for peer in peers.chunks_exact(width) {
        if handles {
            reply.extend([peer[0], peer[1], 0]);
        }
        notice.extend_from_slice(&peer[..if handles { 2 } else { 6 }]);
        notice.push(0);
    }
    let mut chunks = notice.chunks(255).peekable();
    while let Some(part) = chunks.next() {
        out.push_back((
            2,
            packet(if chunks.peek().is_some() { 0x71 } else { 0x61 }, 7, part),
        ));
    }
    reply
}
fn schedule(op: u8, key: u32, payload: &[u8], out: &mut Output) -> Vec<u8> {
    match (op, payload) {
        (9, [n, rounds @ ..]) if usize::from(*n) == rounds.len() => {
            let mut r = vec![0];
            r.extend_from_slice(payload);
            r
        }
        (12, [n, rest @ ..])
            if rest.len() >= usize::from(*n) * 11 && rest.len() <= usize::from(*n) * 17 =>
        {
            vec![0]
        }
        (13, [n, rest @ ..]) if rest.len() == usize::from(*n) * 4 => vec![0],
        (14, [_, control, n, rest @ ..]) => {
            let width = if control & 1 == 0 { 2 } else { 8 };
            let size = width + (1 << ((control >> 1) & 7)) + 1;
            if rest.len() != usize::from(*n) * size {
                return vec![3];
            }
            let mut a = key.to_le_bytes().to_vec();
            a.push(0);
            out.push_back((2, packet(0x61, 14, &a)));
            vec![0]
        }
        _ => vec![3],
    }
}
impl Application {
    // The peer makes a grant available after its notification has
    // actually crossed the wire. This catches unpaced continuations.
    pub(crate) fn delivered(&mut self, bytes: &[u8]) {
        let (raw, granted) = match bytes {
            [0x61, 2, 0, 6, k @ .., state, _] => (k, *state == 2),
            [0x62, 4, 0, 5, k @ .., value] => (k, *value == 1),
            _ => return,
        };
        if let Some(k) = token(raw)
            && let Some(s) = self.sessions.get_mut(&k)
        {
            s.grant = granted && s.state == 2;
        }
    }
    pub(crate) fn state(&self, token: u32) -> Option<u8> {
        self.sessions.get(&token).map(|s| s.state)
    }
    pub(crate) fn request(
        &mut self,
        cfg: ModelConfig,
        layer: u8,
        data: &[u8],
        out: &mut Output,
    ) -> bool {
        match layer {
            2 => self.uci(cfg, data, out),
            4 => {
                let level = match data {
                    [3, 0, 0, 0] => vec![
                        3,
                        0,
                        13,
                        0,
                        2,
                        0,
                        self.levels[0],
                        b'a',
                        b'p',
                        b'p',
                        0,
                        1,
                        self.levels[1],
                        b'p',
                        b'h',
                        b'y',
                        0,
                    ],
                    &[1, 0, 2, 0, id, value] if id < 2 => {
                        self.levels[id as usize] = value;
                        vec![1, 0, 0, 0]
                    }
                    &[2, 0, 1, 0, id] if id < 2 => vec![2, 0, 2, 0, id, self.levels[id as usize]],
                    _ => return false,
                };
                out.push_back((4, level));
                true
            }
            _ => true,
        }
    }
    fn uci(&mut self, cfg: ModelConfig, data: &[u8], out: &mut Output) -> bool {
        let Some((&[flags, op, b2, b3], payload)) = data.split_first_chunk() else {
            return false;
        };
        let ty = flags >> 5;
        let n = if ty == 0 {
            u16::from_le_bytes([b2, b3])
        } else {
            u16::from(b3)
        };
        if !matches!(ty, 0 | 1) || usize::from(n) != payload.len() {
            return false;
        }
        let tag = flags & !16;
        let entry = self.partial.get_or_insert((tag, op, Vec::new()));
        if entry.0 != tag || entry.1 != op {
            return false;
        }
        entry.2.extend_from_slice(payload);
        if ty == 0 {
            let Some(key) = token(&entry.2) else {
                return false;
            };
            let Some(s) = self.sessions.get_mut(&key) else {
                return false;
            };
            if tag != 1
                || op != 0
                || n > cfg.packet
                || s.state != 2
                || !core::mem::take(&mut s.grant)
            {
                return false;
            }
            if flags & 16 != 0 {
                credit(out, key);
            }
        }
        if flags & 16 != 0 {
            return true;
        }
        let (_, _, body) = self.partial.take().unwrap();
        if ty == 0 {
            if body.len() < 16
                || usize::from(u16::from_le_bytes([body[14], body[15]])) != body.len() - 16
            {
                return false;
            }
            let mut sent = body[..4].to_vec();
            sent.extend(&body[12..14]);
            sent.extend([0, 1]);
            out.push_back((2, packet(0x62, 5, &sent)));
            credit(out, token(&body).unwrap());
            return true;
        }
        if let Some(generic) = self.retry.take() {
            let reply = if generic {
                packet(0x60, 7, &[10])
            } else {
                let mut payload = Vec::new();
                if tag == 0x21 && op == 11 && body.len() >= 4 {
                    payload.extend_from_slice(&body[..4]);
                }
                payload.push(10);
                packet(0x40 | (tag & 15), op, &payload)
            };
            out.push_back((2, reply));
            return true;
        }
        let mut notices = VecDeque::new();
        let reply = self.command(cfg, tag & 15, op, &body, &mut notices);
        let mut fragments = reply.chunks(usize::from(cfg.fragment.max(1))).peekable();
        while let Some(part) = fragments.next() {
            let more = if fragments.peek().is_some() { 16 } else { 0 };
            out.push_back((2, packet(0x40 | more | (tag & 15), op, part)));
        }
        out.append(&mut notices);
        true
    }
    fn command(
        &mut self,
        cfg: ModelConfig,
        g: u8,
        op: u8,
        body: &[u8],
        out: &mut Output,
    ) -> Vec<u8> {
        match (g, op) {
            (0, 0) => {
                self.sessions.clear();
                self.devices.clear();
                out.push_back((2, packet(0x60, 1, &[1])));
                vec![0]
            }
            (0, 2) => vec![
                0,
                if cfg.handles { 2 } else { 1 },
                0,
                0,
                1,
                1,
                1,
                0,
                1,
                4,
                b'Q',
                b'M',
                b'3',
                b'5',
            ],
            (0, 3) => {
                let [lo, hi] = cfg.packet.to_le_bytes();
                vec![
                    0,
                    2,
                    if cfg.handles { 1 } else { 0x13 },
                    2,
                    lo,
                    hi,
                    4,
                    2,
                    8,
                    9,
                ]
            }
            (0, 4) => set(&mut self.devices, body),
            (0, 5) => get(&self.devices, body),
            (0, 8) => vec![0, 3, 0, 0, 0, 2, 0, 0, 0],
            (1, 5) => vec![0, self.sessions.len() as u8],
            (12, 0) => vec![0, 1, 0, 0, 0, 2, 0, 0, 0, 3, 0, 0, 0, 4, 0, 0, 0],
            (12, 1) if body.len() == 2 => vec![0],
            (1, 0) if body.len() == 5 => {
                let id = token(body).unwrap();
                if self.sessions.values().any(|s| s.id == id) {
                    return vec![0x12];
                }
                if self.sessions.len() >= 8 {
                    return vec![0x14];
                }
                let mut response = vec![0];
                let key = if cfg.handles {
                    self.next = self.next.wrapping_add(1);
                    let handle = 0x1000_0000 | self.next;
                    response.extend(handle.to_le_bytes());
                    handle
                } else {
                    id
                };
                self.sessions.insert(
                    key,
                    Session {
                        id,
                        ..Session::default()
                    },
                );
                session(out, key, 0);
                response
            }
            (1 | 2, _) => {
                let Some(key) = token(body) else {
                    return vec![3];
                };
                let Some(s) = self.sessions.get_mut(&key) else {
                    return vec![0x11];
                };
                match (g, op) {
                    (1, 1) => {
                        self.sessions.remove(&key);
                        session(out, key, 1);
                        vec![0]
                    }
                    (1, 3) => {
                        let response = set(&mut s.app, &body[4..]);
                        if response[0] == 0 {
                            s.state = 3;
                            session(out, key, 3);
                        }
                        response
                    }
                    (1, 4) => get(&s.app, &body[4..]),
                    (1, 6) => vec![0, s.state],
                    (1, 7) => multicast(cfg.handles, key, &body[4..], out),
                    (1, 9 | 12..=14) => schedule(op, key, &body[4..], out),
                    (1, 11) => {
                        let mut r = key.to_le_bytes().to_vec();
                        r.extend([0, 0, 2]);
                        r
                    }
                    (2, 0 | 1) => {
                        s.state = if op == 0 { 2 } else { 3 };
                        session(out, key, s.state);
                        vec![0]
                    }
                    (2, 3) => vec![0, 1, 0, 0, 0],
                    _ => vec![8],
                }
            }
            _ => vec![7],
        }
    }
}
