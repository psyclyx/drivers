//! Optional MFC-side external video links.
//! Supply matching live display, GDC and transport mux endpoints.
//! mfc_core_hw_reg_api.c and mfc_core_otf.c.

use crate::{Feed, Invalid, Result, regs as r};
use hw::Mmio;
use pablo_votf::{Crop, LineReader, Recovery, regs::Port};

/// MFC-side on-the-fly port. The integration supplies the local
/// fabric address and maps enough channel registers for the endpoint.
pub struct Route<M> {
    regs: M,
    feed: Feed,
    local: u16,
    channels: u8,
}
impl<M: Mmio> Route<M> {
    /// Job index doorbell. Hardware flow control uses no vOTF channels.
    pub const fn hardware(regs: M) -> Self {
        Self {
            regs,
            feed: Feed::Hardware,
            local: 0,
            channels: 0,
        }
    }
    /// Display virtual link with one channel per upstream buffer.
    pub fn display(regs: M, local: u16, channels: u8) -> Result<Self> {
        if channels == 0 {
            return Err(Invalid::Capacity.into());
        }
        Ok(Self {
            regs,
            feed: Feed::Display,
            local,
            channels,
        })
    }
    /// Geometric-distortion-corrector virtual link with two channels.
    pub const fn gdc(regs: M, local: u16) -> Self {
        Self {
            regs,
            feed: Feed::Gdc,
            local,
            channels: 2,
        }
    }
    /// Type of synchronization this mapping implements.
    pub const fn feed(&self) -> Feed {
        self.feed
    }
    /// End offset of the last required 32-bit register.
    pub const fn extent(&self) -> usize {
        if self.channels == 0 {
            4
        } else {
            r::VOTF_CHANNEL_FRAME.offset + 4 + (self.channels as usize - 1) * r::VOTF_STRIDE
        }
    }

    pub(crate) fn program(&self, height: u16) {
        if self.feed == Feed::Hardware {
            return;
        }
        let m = &self.regs;
        m.write(r::VOTF_CLOCK, 1);
        m.write(r::VOTF_RING, 1);
        m.write(r::VOTF_LOCAL, u32::from(self.local));
        m.write(r::VOTF_MODE, 1);
        m.write(r::VOTF_SELECT, 1);
        let display = self.feed == Feed::Display;
        // The two upstream producers count different units. The DPU
        // writes a line count, GDC sends groups of 32 lines.
        let rows = if display { height } else { height.div_ceil(32) };
        let token = if display { 1 } else { 2 };
        let reader = LineReader {
            limit: if display { 255 } else { 1 },
            recovery: Recovery::RECOVER | Recovery::FLUSH,
            crop: if display {
                Crop::Disable
            } else {
                Crop::Preserve
            },
            first: token,
            token,
            height: rows,
        };
        for i in 0..usize::from(self.channels) {
            // Dedicated MFC receivers use consecutive 0x2c-byte records.
            // Linux enables DPU channels first and GDC channels last.
            let port = Port(r::VOTF_CHANNEL_ENABLE.at(i, r::VOTF_STRIDE));
            if display {
                m.write(port.0, 1);
            }
            reader.write(m, port);
            if !display {
                m.write(port.0, 1);
            }
        }
    }
    pub(crate) fn index(&self, m: &M, index: u32) {
        match self.feed {
            Feed::Hardware => self.regs.write(r::HWFC_INDEX, index),
            Feed::Display => m.write(r::E_SOURCE_VOTF_BUF_INDEX, index),
            Feed::Memory | Feed::Gdc => {}
        }
    }
    pub(crate) fn disable(&self) {
        if self.feed != Feed::Hardware {
            // mfc_core_clear_votf deliberately leaves ring enable untouched.
            self.regs.write(r::VOTF_CLOCK, 0);
        }
    }
}
