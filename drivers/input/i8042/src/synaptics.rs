//! Synaptics touchpads as PS/2 sees them (`synaptics.c`): how one is
//! recognised, what it says about itself, and whether it can be reached
//! over an SMBus as well ("InterTouch"), where it says where every finger
//! is. Its own PS/2 mode with absolute positions is not here: a pad that is
//! not reached over the SMBus stays a mouse.
//!
//! The way over to the SMBus (`synaptics_init_smbus`, `psmouse_smbus_init`):
//!
//! 1. [`Mouse::reset`], [`Mouse::synaptics`];
//! 2. if [`Synaptics::intertouch`]: [`Mouse::deactivate`], and from then on
//!    nothing is sent here as long as the SMBus driver has the pad;
//! 3. to have it back as a mouse, or to begin again: [`Mouse::reset`].

use hw::{Diag, Sleep, log};

use crate::ctrl::Config;
use crate::error::{Result, Step, ignore_unless_gone};
use crate::ps2::{self, Ps2Port};
use crate::psmouse::Mouse;
use crate::wire::Cmd;

/// The second byte of what every such pad answers.
const SYNAPTICS: u8 = 0x47;

/// The queries (`SYN_QUE_*`).
pub mod query {
    /// `SYN_QUE_IDENTIFY`.
    pub const IDENTIFY: u8 = 0x00;
    /// `SYN_QUE_MODES`.
    pub const MODES: u8 = 0x01;
    /// `SYN_QUE_CAPABILITIES`.
    pub const CAPABILITIES: u8 = 0x02;
    /// `SYN_QUE_MODEL`.
    pub const MODEL: u8 = 0x03;
    /// `SYN_QUE_EXT_CAPAB`.
    pub const EXT_CAPAB: u8 = 0x09;
    /// `SYN_QUE_FIRMWARE_ID`.
    pub const FIRMWARE_ID: u8 = 0x0a;
    /// `SYN_QUE_EXT_CAPAB_0C`.
    pub const EXT_CAPAB_0C: u8 = 0x0c;
    /// `SYN_QUE_MEXT_CAPAB_10`.
    pub const MEXT_CAPAB_10: u8 = 0x10;
}

/// What a pad says about itself (`struct synaptics_device_info`). Each
/// answer's first byte is the highest.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct Synaptics {
    /// The answer to [`query::IDENTIFY`].
    pub identity: u32,
    /// To [`query::MODEL`].
    pub model: u32,
    /// To [`query::FIRMWARE_ID`].
    pub firmware: u32,
    /// Its board, from [`query::MODES`]; 0 before firmware 7.5.
    pub board: u16,
    /// To [`query::CAPABILITIES`]; 0 unless it has extended ones.
    pub capabilities: u32,
    /// To [`query::EXT_CAPAB`], if it has that.
    pub ext: u32,
    /// To [`query::EXT_CAPAB_0C`], if it has that.
    pub ext_0c: u32,
    /// To [`query::MEXT_CAPAB_10`], if it has that.
    pub ext_10: u32,
}

const fn bit(n: u32, at: u8) -> bool {
    n & (1 << at) != 0
}

impl Synaptics {
    /// The firmware's version: major, minor (`SYN_ID_FULL`).
    #[must_use]
    pub const fn version(&self) -> u16 {
        (self.identity as u16 & 0x0f) << 8 | (self.identity >> 16) as u16 & 0xff
    }
    /// How many extended queries it answers (`SYN_EXT_CAP_REQUESTS`).
    #[must_use]
    const fn requests(&self) -> u32 {
        (self.capabilities >> 20) & 7
    }
    /// The pad itself is the button (`SYN_CAP_CLICKPAD`).
    #[must_use]
    pub const fn clickpad(&self) -> bool {
        bit(self.ext_0c, 20)
    }
    /// A PS/2 device is behind it, usually a pointing stick
    /// (`SYN_CAP_PASS_THROUGH`).
    #[must_use]
    pub const fn pass_through(&self) -> bool {
        bit(self.capabilities, 7)
    }
    /// Its extra buttons belong to the pointing stick
    /// (`SYN_CAP_EXT_BUTTONS_STICK`).
    #[must_use]
    pub const fn stick_buttons(&self) -> bool {
        bit(self.ext_10, 16)
    }
    /// It says that it has an SMBus (`SYN_CAP_INTERTOUCH`), and is not of
    /// the board revision whose SMBus is known not to work.
    ///
    /// Linux goes there by itself only for the ACPI names in its list
    /// (`smbus_pnp_ids`, `topbuttonpad_pnp_ids`) and asks to be told of
    /// others; a caller that does this for every pad needs a way back.
    #[must_use]
    pub const fn intertouch(&self) -> bool {
        // linux: synaptics_setup_intertouch(), T440p
        bit(self.ext_0c, 14) && self.board != 2722
    }
}

impl Mouse {
    /// `synaptics_send_cmd`: three bytes for one query.
    async fn synaptics_query<H: Sleep + Diag, P: Ps2Port<H>>(
        &mut self,
        hal: &H,
        port: &mut P,
        cfg: &Config,
        query: u8,
    ) -> Result<[u8; 3]> {
        let mut b = [0; 3];
        let (ps2, dec) = self.exchange();
        ps2::sliced_command(hal, port, ps2, dec, cfg, query).await?;
        self.command(hal, port, cfg, Cmd::PSMOUSE_GETINFO, &mut b)
            .await?;
        Ok(b)
    }
    /// `synaptics_query_int`.
    async fn synaptics_int<H: Sleep + Diag, P: Ps2Port<H>>(
        &mut self,
        hal: &H,
        port: &mut P,
        cfg: &Config,
        query: u8,
    ) -> Result<u32> {
        let [a, b, c] = self.synaptics_query(hal, port, cfg, query).await?;
        Ok(u32::from_be_bytes([0, a, b, c]))
    }

    /// Is it a Synaptics touchpad, and what does it say? None for any other
    /// mouse. It is reset in between, and afterwards its resolution is not
    /// what it was: [`initialize`](Self::initialize) follows, or
    /// [`deactivate`](Self::deactivate).
    /// (linux: `synaptics_detect`, `synaptics_query_hardware`)
    pub async fn synaptics<H: Sleep + Diag, P: Ps2Port<H>>(
        &mut self,
        hal: &H,
        port: &mut P,
        cfg: &Config,
    ) -> Result<Option<Synaptics>> {
        let detect = Step::MouseDetect;
        for _ in 0..4 {
            let mut least = [0];
            let r = self.command(hal, port, cfg, Cmd::PSMOUSE_SETRES, &mut least);
            ignore_unless_gone(hal, detect, r.await)?;
        }
        let mut b = [0; 3];
        let r = self.command(hal, port, cfg, Cmd::PSMOUSE_GETINFO, &mut b);
        ignore_unless_gone(hal, detect, r.await)?;
        if b[1] != SYNAPTICS {
            return Ok(None);
        }
        let r = self.reset(hal, port, cfg).await;
        ignore_unless_gone(hal, detect, r)?;

        let mut s = Synaptics {
            identity: self.synaptics_int(hal, port, cfg, query::IDENTIFY).await?,
            ..Synaptics::default()
        };
        // linux: synaptics_identify()
        if (s.identity >> 8) as u8 != SYNAPTICS {
            return Ok(None);
        }
        s.model = self.synaptics_int(hal, port, cfg, query::MODEL).await?;
        let firmware = self.synaptics_int(hal, port, cfg, query::FIRMWARE_ID);
        s.firmware = firmware.await?;
        // linux: synaptics_query_modes()
        if s.version() >= 0x705 {
            let b = self.synaptics_query(hal, port, cfg, query::MODES).await?;
            s.board = (u16::from(b[0]) & 0xfc) << 6 | u16::from(b[1]);
            if b[0] & (1 << 1) != 0 {
                let more = self.synaptics_int(hal, port, cfg, query::MEXT_CAPAB_10);
                s.ext_10 = more.await?;
            }
        }
        // linux: synaptics_capability()
        let all = self.synaptics_int(hal, port, cfg, query::CAPABILITIES);
        s.capabilities = all.await?;
        if s.version() < 0x705 && (s.capabilities >> 8) as u8 != SYNAPTICS {
            return Ok(None);
        }
        if !bit(s.capabilities, 23) {
            s.capabilities = 0;
        }
        for (least, query) in [(1, query::EXT_CAPAB), (4, query::EXT_CAPAB_0C)] {
            if s.requests() < least {
                continue;
            }
            let r = self.synaptics_int(hal, port, cfg, query).await;
            let n = *r.as_ref().unwrap_or(&0);
            ignore_unless_gone(hal, detect, r)?;
            if query == query::EXT_CAPAB {
                // More than eight extra buttons are none.
                let many = (n >> 12) & 0xf > 8;
                s.ext = if many { n & !0xf000 } else { n };
            } else {
                s.ext_0c = n;
            }
        }
        log!(
            hal,
            Info,
            "Synaptics touchpad {}.{}, board {}, capabilities {:#08x}/{:#08x}/{:#08x}/{:#08x}",
            s.version() >> 8,
            s.version() & 0xff,
            s.board,
            s.capabilities,
            s.ext,
            s.ext_0c,
            s.ext_10
        );
        Ok(Some(s))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn bits_are_where_linux_has_them() {
        let s = Synaptics {
            identity: 0x01_47_08,
            capabilities: 1 << 23 | 7 << 20 | 1 << 7,
            ext_0c: 1 << 14 | 1 << 20,
            ext_10: 1 << 16,
            ..Synaptics::default()
        };
        assert_eq!((s.version(), s.requests()), (0x801, 7));
        assert!(s.intertouch() && s.clickpad() && s.stick_buttons() && s.pass_through());
        assert!(!Synaptics { board: 2722, ..s }.intertouch());
        assert!(!Synaptics { ext_0c: 0, ..s }.intertouch());
    }
}
