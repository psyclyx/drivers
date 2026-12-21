//! The simulated scheduler holds UCI replies until the direct table
//! dependencies become ready. Reusable model fences advance one step.
use crate::Model;
use gcip::extra::View;
use gcip_mailbox_model::Faults;
use hw::{BusAddr, Segment};
use sim::Ctx;

/// Direct fence mappings shared with the simulated scheduler.
pub struct Tables {
    wait: Segment,
    signal: Segment,
    pub(crate) delayed: Vec<u16>,
}
impl Tables {
    /// Provide wait and signal tables as granted by the simulation.
    pub fn new([wait, signal]: [Segment; 2]) -> Self {
        Self {
            wait,
            signal,
            delayed: Vec::new(),
        }
    }
    fn entries(&self, id: u16) -> Result<(BusAddr, BusAddr), &'static str> {
        let pos = u32::from(id) * 8;
        if self.wait.len < pos + 8 || self.signal.len < pos + 8 {
            return Err("inter-IP ID outside grant");
        }
        Ok((
            self.wait.addr.offset(u64::from(pos)),
            self.signal.addr.offset(u64::from(pos)),
        ))
    }
    fn signal(&self, cx: &mut Ctx, id: u16) -> Result<(), &'static str> {
        if id >= 1024 {
            return Err("non-DSP output");
        }
        let (wait, signal) = self.entries(id)?;
        let count = cx.read_u32_le(signal) as u16;
        if cx.read_u32_le(wait) & 256 != 0 {
            cx.write(
                signal,
                &[(count as u8).checked_add(1).ok_or("timeline overflow")?],
            );
        } else {
            cx.write(
                signal,
                &count
                    .checked_sub(1)
                    .ok_or("signal underflow")?
                    .to_le_bytes(),
            );
        }
        Ok(())
    }
    pub(crate) fn ready(
        &mut self,
        cx: &mut Ctx,
        data: &[u8],
        late: bool,
    ) -> Result<bool, &'static str> {
        if data.is_empty() {
            return Ok(true);
        }
        let extra = View::parse(data).map_err(|_| "invalid dependencies")?;
        for id in extra.inputs().chain(extra.mid_inputs().map(|m| m.id)) {
            let (wait, signal) = self.entries(id)?;
            let descriptor = cx.read_u32_le(wait);
            if descriptor & 1 == 0 {
                return Err("missing DSP waiter");
            }
            let value = cx.read_u32_le(signal);
            if descriptor & 256 == 0 && value & 65535 != 0
                || descriptor & 256 != 0 && value.trailing_zeros() >= 8
            {
                return Ok(false);
            }
        }
        for id in extra.outputs().chain(extra.mid_outputs().map(|m| m.id)) {
            if late {
                self.delayed.push(id);
            } else {
                self.signal(cx, id)?;
            }
        }
        Ok(true)
    }
}
impl Model {
    /// Register the coherent table pair before submitting any jobs.
    pub fn tables(&mut self, tables: Tables) {
        self.tables = Some(tables);
        self.user.inject(Faults {
            hold: true,
            ..Faults::default()
        });
    }
    /// Release device writes delayed by the late-publication fault.
    pub fn publish(&mut self, cx: &mut Ctx) {
        if let Some(t) = &mut self.tables {
            for id in core::mem::take(&mut t.delayed) {
                if let Err(e) = t.signal(cx, id) {
                    self.fault = Some(e);
                }
            }
        }
    }
}
