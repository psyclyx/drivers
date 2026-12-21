//! APF download reconstruction and counter-memory fixture. The model
//! checks DHD framing and stores an opaque image without executing it.
use super::Reply;
use hw::ByteSource;

/// State of one synthetic filter slot.
pub struct PacketFilter {
    /// Interface bound to this filter.
    pub interface: u8,
    /// Exposed instruction-set version.
    pub version: u32,
    /// Firmware mode register.
    pub forward: bool,
    /// The slot's enable bit.
    pub enabled: bool,
    /// Timestamp returned by the firmware.
    pub installed: u32,
    memory: Vec<u8>,
    size: usize,
    staging: Vec<u8>,
}
impl PacketFilter {
    /// Advertise a single station filter.
    pub fn new(interface: u8, version: u32, bytes: u16) -> Self {
        Self {
            interface,
            version,
            forward: false,
            enabled: false,
            installed: 0,
            memory: vec![0; usize::from(bytes)],
            size: 0,
            staging: Vec::new(),
        }
    }
    /// Installed bytes.
    pub fn program(&self) -> &[u8] {
        &self.memory[..self.size]
    }
    /// Firmware-private writable tail for testing counter snapshots.
    pub fn data(&mut self) -> &mut [u8] {
        &mut self.memory[self.size..]
    }
    pub(crate) fn reset(&mut self) {
        self.enabled = false;
        self.forward = false;
        self.installed = 0;
        self.memory.fill(0);
        self.size = 0;
        self.staging.clear();
    }
    fn download(&mut self, chunk: &[u8]) -> Reply {
        if self.enabled
            || chunk.len() < 16
            || !chunk.len().is_multiple_of(8)
            || chunk.u16_at(2) != 3
            || chunk.u32_at(8) != 0
        {
            return Err(-2);
        }
        let n = chunk.u32_at(4) as usize;
        if !(1..=1408).contains(&n)
            || (12 + n).next_multiple_of(8) != chunk.len()
            || chunk[12 + n..].iter().any(|x| *x != 0)
        {
            return Err(-2);
        }
        let flags = chunk.u16_at(0);
        if flags & !6 != 0x1000 {
            return Err(-2);
        }
        if flags & 2 != 0 {
            self.staging.clear();
        } else if self.staging.is_empty() {
            return Err(-2);
        }
        if self.staging.len() + n > 20 + self.memory.len() {
            return Err(-2);
        }
        self.staging.extend_from_slice(&chunk[12..12 + n]);
        if flags & 4 != 0 {
            let image = core::mem::take(&mut self.staging);
            if image.len() <= 20
                || image.u32_at(0) != 200
                || image.u32_at(4) != 4
                || image.u32_at(8) != 0
                || image.u16_at(12) != 1
                || usize::from(image.u16_at(14)) + 20 != image.len()
                || image.u32_at(16) != 0
            {
                return Err(-2);
            }
            self.memory.fill(0);
            self.size = image.len() - 20;
            self.memory[..self.size].copy_from_slice(&image[20..]);
            self.installed = self.installed.wrapping_add(1);
        } else if n != 1408 {
            return Err(-2);
        }
        Ok(vec![])
    }
    pub(super) fn control(&mut self, interface: u8, set: bool, name: &str, value: &[u8]) -> Reply {
        if self.interface != interface {
            return Err(-23);
        }
        match (set, name) {
            (false, "apf_ver") => return Ok(self.version.to_le_bytes().to_vec()),
            (false, "apf_size_limit") => {
                return Ok((self.memory.len() as u32).to_le_bytes().to_vec());
            }
            (true, "apf_pkt_dload") => return self.download(value),
            (true, "pkt_filter_enable")
                if matches!(value, [200, 0, 0, 0, 0 | 1, 0, 0, 0])
                    && self.size != 0
                    && self.staging.is_empty() =>
            {
                self.enabled = value[4] == 1;
            }
            (true, "pkt_filter_mode") if value == [1, 0, 0, 0] => self.forward = true,
            (true, "pkt_filter_delete") if !self.enabled && value == [200, 0, 0, 0] => {
                self.staging.clear();
                self.size = 0;
                self.memory.fill(0);
            }
            (false, "apf_buf_get")
                if !self.enabled && self.size != 0 && value.starts_with(&[200, 0, 0, 0]) =>
            {
                let mut out = vec![1, 0];
                out.extend_from_slice(&(self.size as u16).to_le_bytes());
                out.extend_from_slice(&self.installed.to_le_bytes());
                out.extend_from_slice(&self.memory);
                return Ok(out);
            }
            _ => return Err(-2),
        }
        Ok(vec![])
    }
}
