//! Dynamic module acknowledgements and packed SlimBus codec controls.
use super::{Answer, BUSY, INVALID, Model, NOT_READY, Response, addr, half, service, word};
use q6::{
    Id, Parameter,
    afe::offload::{self, DECODER, ENCODER},
    avcs::modules,
};
impl Model {
    /// Outstanding AVCS module references by firmware handle.
    pub fn modules(&self) -> usize {
        self.modules.len()
    }
    pub(super) fn dynamic(&mut self, opcode: u32, b: &[u8]) -> Response<Answer> {
        let load = opcode == modules::LOAD;
        if self.config.core_api < modules::API || (load && self.config.state != modules::READY) {
            return Err(NOT_READY);
        }
        let count = word(b, 16)? as usize;
        if !(1..=2).contains(&count)
            || b.len() != 20 + count * 20
            || b[..12] != [0; 12]
            || word(b, 12)? as usize != b.len() - 16
        {
            return Err(INVALID);
        }
        let mut list = Vec::new();
        for entry in b[20..].as_chunks::<20>().0 {
            let kind = word(entry, 0)?;
            let id = word(entry, 4)?;
            let handle = addr(entry, 12)?;
            let key = (kind, id);
            if !matches!(kind, 1 | 2 | 4 | 5)
                || id == 0
                || word(entry, 8)? != 0
                || list.iter().any(|&(k, _)| k == key)
            {
                return Err(INVALID);
            }
            if load && handle != 0 || !load && self.modules.get(&handle) != Some(&key) {
                return Err(INVALID);
            }
            list.push((key, handle));
        }
        if load {
            let mut body = b[16..].to_vec();
            for (i, (key, _)) in list.into_iter().enumerate() {
                let value = u64::from(self.handle()) | (1 << 32);
                body[16 + i * 20..24 + i * 20].copy_from_slice(&value.to_le_bytes());
                self.modules.insert(value, key);
            }
            Ok(Answer::Reply(modules::LOADED, body))
        } else {
            for (_, h) in list {
                self.modules.remove(&h);
            }
            Ok(Answer::Basic)
        }
    }
    fn loaded(&self, kind: u32, format: u32) -> Response<usize> {
        if self.config.core_api >= modules::API
            && !self.modules.values().any(|&key| key == (kind, format))
        {
            return Err(NOT_READY);
        }
        Ok(4)
    }
    pub(super) fn bluetooth(&self, port: u16, p: Parameter<'_>) -> Response<()> {
        let Id {
            module,
            parameter: id,
            ..
        } = p.id;
        let data = p.data;
        if !matches!(module, ENCODER | DECODER) && !matches!(p.id, offload::MEDIA | offload::MATCH)
        {
            return Ok(());
        }
        if !matches!(port, 0x4000..=0x4013)
            || half(self.configured.get(&port).ok_or(NOT_READY)?, 8)? != 3
        {
            return Err(NOT_READY);
        }
        if self.running.contains(&port)
            && !matches!((module, id), (ENCODER, 0x1332a | 0x13354 | 0x13384))
        {
            return Err(BUSY);
        }
        if module == ENCODER && port & 1 != 0 || module == DECODER && port & 1 == 0 {
            return Err(INVALID);
        }
        let len = match (module, id) {
            _ if p.id == offload::ENCODE => self.loaded(2, word(data, 0)?)?,
            _ if p.id == offload::DECODE => match word(data, 0)? {
                offload::LC3 | offload::ADAPTIVE => 4,
                fmt => self.loaded(1, fmt)?,
            },
            (ENCODER, 0x1322e) => self.loaded(4, word(data, 0)?)?,
            (DECODER, 0x13235) => self.loaded(5, word(data, 0)?)?,
            _ if p.id == offload::BLOCK => {
                let kind = word(
                    self.parameter(service::AFE, port, offload::ENCODE)
                        .ok_or(NOT_READY)?,
                    0,
                )?;
                let size = match kind {
                    offload::LDAC => 139,
                    q6::asm::codec::AAC => 192,
                    offload::SPEECH => 20,
                    _ => 200,
                };
                if word(data, 0)? != size {
                    return Err(INVALID);
                }
                size as usize + 4
            }
            _ if p.id == offload::MEDIA => {
                if word(data, 0)? != 1 || word(data, 4)? == 0 || word(data, 12)? != 0 {
                    return Err(INVALID);
                }
                16
            }
            _ if p.id == offload::MATCH => 8,
            (ENCODER | DECODER, offload::COMMUNICATION) => {
                if word(data, 0)? != u32::from(module == ENCODER)
                    || word(data, 4)? > 1
                    || word(data, 8)? != 0x132e2
                {
                    return Err(INVALID);
                }
                16
            }
            (ENCODER | DECODER, offload::STREAM_INFO) if word(data, 0)? <= 2 => 36,
            (ENCODER, 0x132e1) if word(data, 0)? <= 5 => 44,
            (ENCODER, 0x13324) => 59,
            (ENCODER, 0x13381) if (1..=16).contains(&word(data, 45)?) => 145,
            (ENCODER, 0x13205 | 0x1332a | 0x1323c | 0x13354 | 0x13384) | (DECODER, 0x132ef) => 4,
            (ENCODER, 0x132ea | 0x1332b) | (DECODER, 0x132ec | 0x1334d) => 8,
            (DECODER, 0x13232) => 137,
            (DECODER, 0x13391) if (1..=2).contains(&word(data, 49)?) => 65,
            (DECODER, 0x132f0) if half(data, 10)? <= 4 => 44,
            _ => return Err(INVALID),
        };
        if data.len() != len {
            return Err(INVALID);
        }
        Ok(())
    }
}
