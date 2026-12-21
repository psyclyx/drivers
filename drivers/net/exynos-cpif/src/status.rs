//! Shared control messages, status fields and diagnostic windows.
//!
//! linux: modem_ctrl_s5100.c init_control_messages,
//! modem_ctrl.c modem_ctrl_set_kerneltime, modem_ctrl_check_offset_data,
//! link_device.c update_handover_block_info and shmem_ioctl.
use crate::{Controller, Error, Fault, Invalid, Region, Result, State};
use hw::{Barrier, Bits, DmaBuffer, Fence, Field as Bits32};

/// Packed `t_handover_block_info` in modem_prj.h. It is supplied by
/// the integration environment and carried without interpretation.
pub const HANDOVER: usize = 16 * 4 + 2 * 16 + 65;

hw::flags! {
    /// Known part-zero AP capabilities.
    pub struct Capabilities(u32){
        /// Uplink packet processor.
        UPLINK=0,"PKTPROC_UL";
        /// Extended PDP channel range.
        EXTENDED=1,"CH_EXTENSION";
        /// 36-bit packet processor bases.
        ADDRESS36=2,"PKTPROC_36BIT_ADDR";
    }
}

fn distinct(fields: &[Option<Bits32<u32>>]) -> Result<()> {
    let mut used = 0u32;
    for f in fields.iter().flatten() {
        if f.width == 0 || f.width > 32 || f.shift > 32 - f.width || used & f.mask() != 0 {
            return Err(Invalid::Field.into());
        }
        used |= f.mask();
    }
    Ok(())
}

/// CMSG clock format. Offsets are relative to the control table.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TimeWords {
    /// No time update facility.
    None,
    /// DRAM_V1.
    Packed {
        /// Combined time word.
        word: u32,
        /// Seconds within the current hour.
        seconds: Bits32<u32>,
        /// Microseconds within the second.
        micros: Bits32<u32>,
    },
    /// DRAM_V2.
    Split {
        /// Seconds word.
        seconds: u32,
        /// Microseconds word.
        micros: u32,
    },
}
impl TimeWords {
    pub(crate) fn offsets(self) -> Result<[Option<u32>; 2]> {
        Ok(match self {
            Self::None => [None, None],
            Self::Split { seconds, micros } => [Some(seconds), Some(micros)],
            Self::Packed {
                word,
                seconds,
                micros,
            } => {
                distinct(&[Some(seconds), Some(micros)])?;
                if seconds.max() < 3599 || micros.max() < 999_999 {
                    return Err(Invalid::Field.into());
                }
                [Some(word), None]
            }
        })
    }
}

/// Selected AP status field.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Field {
    /// AP state.
    Host,
    /// PDA active state.
    Active,
    /// SIM detect.
    Detect,
    /// UART notification.
    Uart,
    /// Crash reason.
    Crash,
    /// Display state.
    Display,
}
/// AP united status bit layout. Missing fields cannot be updated.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ApFields {
    /// AP state.
    pub host: Option<Bits32<u32>>,
    /// PDA active state.
    pub active: Option<Bits32<u32>>,
    /// SIM detect.
    pub detect: Option<Bits32<u32>>,
    /// UART notification.
    pub uart: Option<Bits32<u32>>,
    /// Crash reason.
    pub crash: Option<Bits32<u32>>,
    /// Display state.
    pub display: Option<Bits32<u32>>,
}
impl ApFields {
    /// No AP status fields.
    pub const NONE: Self = Self {
        host: None,
        active: None,
        detect: None,
        uart: None,
        crash: None,
        display: None,
    };
    pub(crate) fn validate(self) -> Result<()> {
        distinct(&[
            self.host,
            self.active,
            self.detect,
            self.uart,
            self.crash,
            self.display,
        ])
    }
    /// Encode an update while preserving other fields.
    pub fn update(self, word: u32, field: Field, value: u32) -> Result<u32> {
        self.validate()?;
        let f = match field {
            Field::Host => self.host,
            Field::Active => self.active,
            Field::Detect => self.detect,
            Field::Uart => self.uart,
            Field::Crash => self.crash,
            Field::Display => self.display,
        }
        .ok_or(Invalid::Missing)?;
        if value > f.max() {
            return Err(Invalid::Field.into());
        }
        Ok(word.with(f, value))
    }
}

/// CP united status bit layout.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct CpFields {
    /// CP state.
    pub modem: Option<Bits32<u32>>,
    /// LTE active.
    pub active: Option<Bits32<u32>>,
    /// CP requests a wake vote.
    pub wake: Option<Bits32<u32>>,
    /// Radio access technology.
    pub rat: Option<Bits32<u32>>,
}
impl CpFields {
    /// Only the fixed SHM_FLOWCTL_BIT is decoded.
    pub const NONE: Self = Self {
        modem: None,
        active: None,
        wake: None,
        rat: None,
    };
    pub(crate) fn validate(self) -> Result<()> {
        distinct(&[self.modem, self.active, self.wake, self.rat])
    }
    /// Decode one captured status value.
    pub fn decode(self, raw: u32) -> Result<Status> {
        self.validate()?;
        let get = |f| raw.get(f);
        Ok(Status {
            raw,
            modem: self.modem.map(get),
            active: self.active.map(get),
            wake: self.wake.map(get),
            rat: self.rat.map(get),
            paused: raw & (1 << 2) != 0,
        })
    }
}
/// Snapshot including optional fields and TX flow control.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Status {
    /// United status word.
    pub raw: u32,
    /// CP state.
    pub modem: Option<u32>,
    /// LTE active.
    pub active: Option<u32>,
    /// CP wake vote.
    pub wake: Option<u32>,
    /// Radio access technology.
    pub rat: Option<u32>,
    /// CP suspended normal packet traffic.
    pub paused: bool,
}

impl<D: DmaBuffer> Controller<D> {
    pub(crate) fn check_word(&self, off: u32, expected: u32) -> Result<()> {
        let value = self.get(off);
        if value == expected {
            Ok(())
        } else if value == u32::MAX {
            Err(Error::Gone)
        } else {
            Err(Fault::Control(off).into())
        }
    }
    /// Verify the AP's indirect table offsets. The driver always
    /// addresses its validated locations even if a pointer is damaged.
    pub fn check_tables(&self, b: &(impl Barrier + ?Sized)) -> Result<()> {
        for p in self.cfg.map.tables() {
            if let Some(off) = p.word {
                self.check_word(off, p.base)?;
            }
        }
        b.fence(Fence::DmaRead);
        Ok(())
    }
    pub(crate) fn init_controls(&mut self, ap: u32) -> Result<()> {
        let map = self.cfg.map;
        for p in map.tables() {
            if let Some(off) = p.word {
                self.put(off, p.base);
            }
        }
        let w = map.words;
        for off in [w.ap_message, w.cp_message, w.cp_status] {
            self.put(w.resolve(off)?, 0);
        }
        self.put(w.resolve(w.ap_status)?, ap);
        self.host = ap;
        if let Some(caps) = map.capabilities {
            for i in 0..4 {
                self.put(caps.base + 4 * i, 0);
            }
        }
        Ok(())
    }
    pub(crate) fn set_caps(&mut self) {
        if let Some(p) = self.cfg.map.capabilities {
            for (i, v) in self.cfg.caps.into_iter().enumerate() {
                self.put(p.base + (i as u32) * 8, v);
            }
        }
    }
    pub(crate) fn read_caps(&self, b: &(impl Barrier + ?Sized)) -> Result<[u32; 2]> {
        let mut peer = [0; 2];
        if let Some(p) = self.cfg.map.capabilities {
            for (i, v) in self.cfg.caps.into_iter().enumerate() {
                let offset = p.base + (i as u32) * 8;
                self.check_word(offset, v)?;
                let word = self.get(offset + 4);
                if word == u32::MAX {
                    return Err(Error::Gone);
                }
                if v & !word != 0 {
                    return Err(Fault::Capability(i as u8, v & !word).into());
                }
                peer[i] = word;
            }
            b.fence(Fence::DmaRead);
        }
        Ok(peer)
    }
    /// AP status shadow.
    pub const fn host_status(&self) -> u32 {
        self.host
    }
    /// Change one AP status field. Send a separate signal or GPIO
    /// edge if required by the integration.
    pub fn update(&mut self, b: &(impl Barrier + ?Sized), field: Field, value: u32) -> Result<()> {
        self.live()?;
        let word = self.cfg.ap.update(self.host, field, value)?;
        let w = self.cfg.map.words;
        self.put(w.resolve(w.ap_status)?, word);
        self.host = word;
        b.fence(Fence::DmaWrite);
        Ok(())
    }
    /// Read current CP status. Flow control is latched by a status IRQ.
    pub fn status(&self, b: &(impl Barrier + ?Sized)) -> Result<Status> {
        self.live()?;
        let w = self.cfg.map.words;
        let word = self.get(w.resolve(w.cp_status)?);
        b.fence(Fence::DmaRead);
        if word == u32::MAX {
            return Err(Error::Gone);
        }
        self.cfg.cp.decode(word)
    }
    /// Publish wall time. Seconds are reduced to the current hour.
    pub fn set_time(
        &mut self,
        b: &(impl Barrier + ?Sized),
        seconds: u64,
        micros: u32,
    ) -> Result<()> {
        self.live()?;
        if micros >= 1_000_000 {
            return Err(Invalid::Field.into());
        }
        let seconds = (seconds % 3600) as u32;
        let w = self.cfg.map.words;
        match w.time {
            TimeWords::None => return Err(Invalid::Missing.into()),
            TimeWords::Split {
                seconds: s,
                micros: u,
            } => {
                self.put(w.resolve(s)?, seconds);
                self.put(w.resolve(u)?, micros);
            }
            TimeWords::Packed {
                word,
                seconds: s,
                micros: u,
            } => {
                let offset = w.resolve(word)?;
                let value = self.get(offset).with(s, seconds).with(u, micros);
                self.put(offset, value);
            }
        }
        b.fence(Fence::DmaWrite);
        Ok(())
    }
    /// Publish the caller's complete handover block before boot.
    pub fn handover(&mut self, b: &(impl Barrier + ?Sized), bytes: &[u8; HANDOVER]) -> Result<()> {
        if self.state != State::Prepared {
            return Err(Invalid::State.into());
        }
        let w = self.cfg.map.words;
        let offset = w.resolve(w.handover.ok_or(Invalid::Missing)?)? as usize;
        self.mem.ipc.write_bytes(offset, bytes);
        self.mem.ipc.sync_for_device(offset, HANDOVER);
        b.fence(Fence::DmaWrite);
        Ok(())
    }
    /// CP boot indicator, when available.
    pub fn indicator(&self, b: &(impl Barrier + ?Sized)) -> Option<u32> {
        self.cfg.map.indicator.map(|off| {
            let value = self.get(off);
            b.fence(Fence::DmaRead);
            value
        })
    }
    fn srinfo(&self) -> Result<Region> {
        let (p, bytes) = self.cfg.map.srinfo.ok_or(Invalid::Missing)?;
        Ok(Region {
            offset: p.base,
            bytes,
        })
    }
    /// Read part of the reset-information table.
    pub fn read_srinfo(
        &self,
        b: &(impl Barrier + ?Sized),
        offset: u32,
        dst: &mut [u8],
    ) -> Result<()> {
        let off = self.srinfo()?.check(offset, dst.len())?;
        self.read_area(b, off, dst);
        Ok(())
    }
    /// Write a range for which the caller has obtained ownership.
    pub fn write_srinfo(
        &mut self,
        b: &(impl Barrier + ?Sized),
        offset: u32,
        src: &[u8],
    ) -> Result<()> {
        let off = self.srinfo()?.check(offset, src.len())?;
        self.mem.ipc.write_bytes(off, src);
        self.mem.ipc.sync_for_device(off, src.len());
        b.fence(Fence::DmaWrite);
        Ok(())
    }
    fn read_area(&self, b: &(impl Barrier + ?Sized), off: usize, dst: &mut [u8]) {
        self.mem.ipc.sync_for_cpu(off, dst.len());
        b.fence(Fence::DmaRead);
        self.mem.ipc.read_bytes(off, dst);
    }
    /// Copy the published CP boot log. Empty logs return zero.
    pub fn boot_log(&self, b: &(impl Barrier + ?Sized), dst: &mut [u8]) -> Result<usize> {
        let area = self.cfg.map.log.ok_or(Invalid::Missing)?;
        let len = self.get(area.offset);
        if len == 0 {
            return Ok(0);
        }
        if len > area.bytes - 4 {
            return Err(Fault::Log(len).into());
        }
        if dst.len() < len as usize {
            return Err(Invalid::Buffer(len as usize).into());
        }
        self.read_area(b, (area.offset + 4) as usize, &mut dst[..len as usize]);
        Ok(len as usize)
    }
    /// Clear a log while the CP is quiescent.
    pub fn clear_log(&mut self, b: &(impl Barrier + ?Sized)) -> Result<()> {
        if !matches!(self.state, State::New | State::Prepared | State::Stopped) {
            return Err(Invalid::State.into());
        }
        let area = self.cfg.map.log.ok_or(Invalid::Missing)?;
        self.mem.ipc.zero(area.offset as usize, area.bytes as usize);
        self.mem
            .ipc
            .sync_for_device(area.offset as usize, area.bytes as usize);
        b.fence(Fence::DmaWrite);
        Ok(())
    }
}
