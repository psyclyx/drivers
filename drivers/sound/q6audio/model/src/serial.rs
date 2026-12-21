//! LPASS clock votes, legacy bit clock parameters and auxiliary PCM.
use super::{BUSY, INVALID, Model, NOT_READY, Response, afe, half, word};
use q6::Parameter;

impl Model {
    /// Number of outstanding users of a service clock.
    pub fn clock_votes(&self, id: u32) -> u32 {
        self.clock_users.get(&id).copied().unwrap_or(0)
    }
    pub(super) fn clock(&mut self, p: Parameter<'_>) -> Response<()> {
        let b = p.data;
        let len = if p.id.parameter == afe::AFE_PARAM_ID_CLOCK_SET_V2 {
            36
        } else {
            20
        };
        if b.len() != len || word(b, 0)? != 1 || !(1..=4).contains(&half(b, 12)?) {
            return Err(INVALID);
        }
        let id = word(b, 4)?;
        let hz = word(b, 8)?;
        let count = self.clock_votes(id);
        if id == 0 {
            return Err(INVALID);
        }
        match word(b, 16)? {
            1 => {
                if self.clocks.get(&id).is_some_and(|prior| *prior != hz) {
                    return Err(BUSY);
                }
                self.clock_users
                    .insert(id, count.checked_add(1).ok_or(BUSY)?);
                self.clocks.insert(id, hz);
            }
            0 => {
                if count == 0 {
                    return Err(NOT_READY);
                }
                if count == 1 {
                    self.clock_users.remove(&id);
                    self.clocks.remove(&id);
                } else {
                    self.clock_users.insert(id, count - 1);
                }
            }
            _ => return Err(INVALID),
        }
        Ok(())
    }
    pub(super) fn lpaif(&mut self, port: u16, b: &[u8]) -> Response<()> {
        if b.len() != 20
            || word(b, 0)? != 1
            || half(b, 12)? > 1
            || !matches!(half(b, 16)?, 1..=3)
            || half(b, 18)? != 0
        {
            return Err(INVALID);
        }
        let hz = word(b, 4)?;
        if hz == 0 {
            self.legacy_clocks.remove(&port);
        } else {
            self.legacy_clocks.insert(port, hz);
        }
        Ok(())
    }
    pub(super) fn pcm_ready(&self, port: u16) -> Response<()> {
        let Some(pair) = afe::Port::new(port).ok().and_then(afe::Port::aux) else {
            return Ok(());
        };
        let b = self.configured.get(&port).ok_or(NOT_READY)?;
        if b.len() < 32
            || word(b, 0)? != 1
            || half(b, 4)? > 1
            || half(b, 6)? > 1
            || half(b, 8)? > 5
            || half(b, 10)? > 5
            || half(b, 12)? > 1
            || half(b, 14)? != 0
            || !matches!(word(b, 16)?, 8_000 | 16_000)
            || half(b, 20)? != 16
            || !matches!(half(b, 22)?, 1..=4)
            || b[32..].iter().any(|v| *v != 0)
        {
            return Err(INVALID);
        }
        let frame = 8 << half(b, 8)?;
        let mut seen = 0u32;
        for i in 0..4 {
            let slot = half(b, 24 + i * 2)?;
            if i < usize::from(half(b, 22)?) {
                if slot == 0 || slot > frame / 8 || seen & (1 << (slot - 1)) != 0 {
                    return Err(INVALID);
                }
                seen |= 1 << (slot - 1);
            } else if slot != 0 {
                return Err(INVALID);
            }
        }
        let rate = word(b, 16)? * u32::from(frame);
        if self.legacy_clocks.get(&port) != Some(&rate)
            && self.clocks.get(&pair.clock_id(false)) != Some(&rate)
            && self.clocks.get(&pair.clock_id(true)) != Some(&0)
        {
            return Err(NOT_READY);
        }
        let other = port ^ 1;
        if self.running.contains(&other) && self.configured.get(&other) != Some(b) {
            return Err(BUSY);
        }
        Ok(())
    }
}
