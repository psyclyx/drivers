//! Firmware-side beacon and threshold state per station interface.
use super::{Reply, Station};
use hw::ByteSource;

/// Current settings observed on the command ring.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct Signal {
    /// Number of DTIMs between wakeups or zero for no override.
    pub dtims: u32,
    /// Optional low-power scan extension.
    pub lpas: bool,
    /// Defer timeouts during a roam.
    pub delay: bool,
    /// Wake on every beacon.
    pub every: bool,
    /// Active low and high RSSI thresholds.
    pub window: Option<[i8; 2]>,
}

impl Station {
    /// Snapshot one interface's beacon and threshold settings.
    pub fn signal(&self, interface: u8) -> Option<Signal> {
        self.signals.get(&interface).copied()
    }

    /// Update the associated peer's RSSI. The model queues one threshold
    /// notification on crossing out of the watched interval. Return true
    /// when an event was queued. Run the device to transfer it to DMA.
    pub fn sample_rssi(&mut self, interface: u8, dbm: i8) -> bool {
        let signal = self.signal(interface);
        let Some(ap) = self.association(interface).as_mut() else {
            return false;
        };
        let peer = ap.peer;
        let prior = std::mem::replace(&mut ap.rssi, i16::from(dbm));
        let Some([low, high]) = signal.and_then(|s| s.window) else {
            return false;
        };
        if (dbm < low && prior >= i16::from(low)) || (dbm > high && prior <= i16::from(high)) {
            let n = self.pending.len();
            self.emit(interface, 133, 0, 0, peer, &[1, dbm.cast_unsigned(), 0, 0]);
            return self.pending.len() != n;
        }
        false
    }

    pub(super) fn configure_signal(&mut self, id: u8, name: &str, bytes: &[u8]) -> Reply {
        if bytes.len() != 4 || (id != 0 && !self.interfaces.contains_key(&id)) {
            return Err(-2);
        }
        if name == "rssi_monitor" {
            let window = match bytes {
                [1, 1, 0, 0] => None,
                [1, 0, high, low] if low.cast_signed() < high.cast_signed() => {
                    self.association(id).as_ref().ok_or(-17i16)?;
                    Some([low.cast_signed(), high.cast_signed()])
                }
                _ => return Err(-2),
            };
            self.signals.entry(id).or_default().window = window;
        } else {
            let val = bytes.u32_at(0);
            if name != "bcn_li_dtim" && val > 1 {
                return Err(-2);
            }
            let signal = self.signals.entry(id).or_default();
            match name {
                "bcn_li_dtim" => signal.dtims = val,
                "lpas" => signal.lpas = val != 0,
                "bcn_to_dly" => signal.delay = val != 0,
                "bcn_li_bcn" => signal.every = val != 0,
                _ => return Err(-23),
            }
        }
        Ok(vec![])
    }
}
