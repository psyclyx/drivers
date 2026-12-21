//! Optional volatile RMI F35 front end for the legacy I²C panel.
use crate::legacy::I2cPanel;
use i2c_model::Target;

/// Synthetic RMI tables and TouchComm properties.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ModelConfig {
    /// Application identity.
    pub panel: crate::ModelConfig,
    /// Configuration protocol revision.
    pub revision: u8,
    /// Also request in-cell display parameters.
    pub display: bool,
}
/// Loader or configuration failure.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Fault {
    /// Refuse host download in the capability page.
    Unsupported,
    /// Controller is already programmed.
    NoRequest,
    /// The initial status report is missing.
    NoStatus,
    /// Re-request application configuration until the host gives up.
    Retry,
    /// Disconnect the I²C target.
    Gone,
}
/// Host-download state including the data accepted by the device.
pub struct Download {
    /// Application configuration, including padding.
    pub app: Vec<u8>,
    /// Display configuration.
    pub display: Vec<u8>,
    /// Firmware revision and requested areas.
    pub status: u16,
    retry: bool,
}
impl Download {
    pub(crate) fn request(&mut self, data: &[u8]) -> bool {
        let Some((&[version, area], body)) = data.split_first_chunk::<2>() else {
            return false;
        };
        if version != (((self.status >> 3) & 15) + 1) as u8 || self.retry {
            return false;
        }
        match area {
            1 if self.status & 4 != 0 && body.len() >= 34 && body.len().is_multiple_of(8) => {
                self.app = body.to_vec();
                self.status &= !4;
            }
            2 if self.status & 6 == 2 && !body.is_empty() => {
                self.display = body.to_vec();
                self.status &= !2;
            }
            _ => return false,
        }
        true
    }
    pub(crate) fn identify(&self, data: &mut [u8]) {
        if self.status & 6 != 0 {
            data[1] = 2;
        }
        if let Some(build) = self.app.get(14..18) {
            data[18..22].copy_from_slice(build);
        }
    }
}
/// The same I²C address changes from RMI to TouchComm on PMEM download.
pub struct Rmi {
    cfg: ModelConfig,
    fault: Option<Fault>,
    reading: bool,
    input: Vec<u8>,
    pos: usize,
    armed: bool,
    /// Captured application bytes.
    pub program: Vec<u8>,
    /// TouchComm side, active once program memory has been loaded.
    pub device: I2cPanel,
}
impl Rmi {
    /// Start at the RMI page description table.
    pub fn new(cfg: ModelConfig) -> Self {
        Self {
            cfg,
            fault: None,
            reading: false,
            input: vec![],
            pos: 0,
            armed: false,
            program: vec![],
            device: I2cPanel::new(cfg.panel),
        }
    }
    /// Original properties.
    pub const fn config(&self) -> ModelConfig {
        self.cfg
    }
    /// Schedule a loader fault.
    pub fn inject(&mut self, fault: Fault) {
        self.fault = Some(fault);
    }
    fn start_app(&mut self) {
        self.program.extend(&self.input[1..]);
        let panel = &mut self.device.panel;
        let status = u16::from(self.cfg.revision) << 3 | 4 | u16::from(self.cfg.display) << 1;
        panel.host = Some(Download {
            app: vec![],
            display: vec![],
            status,
            retry: self.fault == Some(Fault::Retry),
        });
        panel.reset();
        if self.fault != Some(Fault::NoStatus) {
            panel.queue(0x1b, &status.to_le_bytes());
        }
    }
}
impl Target for Rmi {
    fn start(&mut self, read: bool) -> bool {
        if self.fault == Some(Fault::Gone) {
            return false;
        }
        if !self.program.is_empty() {
            return self.device.start(read);
        }
        self.reading = read;
        if !read {
            self.input.clear();
        }
        self.pos = 0;
        true
    }
    fn write(&mut self, v: u8) -> bool {
        if self.program.is_empty() {
            self.input.push(v);
            true
        } else {
            self.device.write(v)
        }
    }
    fn read(&mut self) -> u8 {
        if !self.program.is_empty() {
            return self.device.read();
        }
        let value = match self.input.as_slice() {
            [0xe9] => [0x20, 0x40, 0x60, 0x80, 1, 0x35].get(self.pos).copied(),
            [0x20] => [
                0x81,
                16,
                if self.fault == Some(Fault::Unsupported) {
                    1
                } else {
                    3
                },
            ]
            .get(self.pos)
            .copied(),
            [0x80] => Some(if self.fault == Some(Fault::NoRequest) {
                0
            } else {
                11
            }),
            _ => None,
        };
        self.pos += 1;
        value.unwrap_or(0xff)
    }
    fn stop(&mut self) {
        if !self.program.is_empty() {
            self.device.stop();
            return;
        }
        if !self.reading {
            if self.armed && self.input.len() > 1 && self.input[0] == 0x76 {
                self.start_app();
            }
            self.armed = self.input == [0x72, 4];
        }
    }
    fn irq_asserted(&self) -> bool {
        !self.program.is_empty() && self.device.irq_asserted()
    }
}
