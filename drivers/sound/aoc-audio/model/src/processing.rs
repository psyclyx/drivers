//! DSP parameter stores backed by the simulated remote DMA view.
use super::{Command, Model, i, o};
use hw::BusAddr;
use sim::Bus;

fn long(body: &[u8], at: usize) -> u32 {
    u32::from_le_bytes([body[at], body[at + 1], body[at + 2], body[at + 3]])
}
fn short(body: &[u8], at: usize) -> u32 {
    u32::from(u16::from_le_bytes([body[at], body[at + 1]]))
}
impl Model {
    fn transfer(&mut self, bus: &mut Bus, id: [u8; 2], set: bool, span: [u32; 3]) -> bool {
        let [offset, address, n] = span;
        if n == 0 || address.checked_add(n - 1).is_none() || offset.checked_add(n - 1).is_none() {
            return false;
        }
        let mut data = [0; 128];
        let mut pos = 0;
        while pos < n {
            let count = (n - pos).min(data.len() as u32);
            let part = &mut data[..count as usize];
            let addr = BusAddr(u64::from(address + pos));
            if set {
                bus.read(addr, part);
            }
            for (i, b) in part.iter_mut().enumerate() {
                let key = (id[0], id[1], offset + pos + i as u32);
                if set {
                    self.parameters.insert(key, *b);
                } else {
                    *b = self.parameters.get(&key).copied().unwrap_or_default();
                }
            }
            if !set {
                bus.write(addr, part);
            }
            pos += count;
        }
        true
    }
    pub(super) fn processing(
        &mut self,
        cmd: Command,
        b: &mut [u8],
        bus: Option<&mut Bus>,
    ) -> Option<bool> {
        match cmd {
            i::GET_BLOCKS | o::GET_BLOCKS => {
                let key = (cmd.id, b[0]);
                match b[2] {
                    1 => b[3..].copy_from_slice(&0x1100_u32.to_le_bytes()),
                    2 => {
                        if let Some(data) = self.values.get(&key) {
                            b[3..].copy_from_slice(data);
                        }
                    }
                    3 => {
                        self.values.insert(key, b[3..].to_vec());
                    }
                    _ => return Some(false),
                }
            }
            i::GET_MODULES | o::GET_MODULES => b[4..].copy_from_slice(&0x3300_u32.to_le_bytes()),
            i::SET_PARAMETER_BULK
            | o::SET_PARAMETER_BULK
            | i::GET_PARAMETER_BULK
            | o::GET_PARAMETER_BULK => {
                let set = matches!(cmd, i::SET_PARAMETER_BULK | o::SET_PARAMETER_BULK);
                return Some(bus.is_some_and(|dma| {
                    self.transfer(
                        dma,
                        [b[0], b[1]],
                        set,
                        [long(b, 2), long(b, 6), long(b, 10)],
                    )
                }));
            }
            i::SET_GET_PARAM_BULK | o::SET_GET_PARAM_BULK => {
                let id = [b[0], b[1]];
                return Some(bus.is_some_and(|dma| {
                    self.transfer(dma, id, true, [short(b, 2), long(b, 6), short(b, 14)])
                        && self.transfer(dma, id, false, [short(b, 4), long(b, 10), short(b, 16)])
                }));
            }
            _ => return None,
        }
        Some(true)
    }
}
