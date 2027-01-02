//! Pointing sticks (`trackpoint.c`): how one is recognised. It is a mouse
//! in every other way. What Linux can set in one (sensitivity, speed, press
//! to select) is not here; it leaves that as the stick has it, unless
//! somebody asks for something else.

use hw::{Diag, Sleep, log};

use crate::ctrl::Config;
use crate::error::{Result, Step, ignore_unless_gone};
use crate::ps2::Ps2Port;
use crate::psmouse::Mouse;
use crate::wire::Cmd;

/// `TP_READ_ID`: two bytes come back.
const READ_ID: Cmd = Cmd(0x02e1);

/// Whose stick it is (`TP_VARIANT_*`), and its firmware.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct TrackPoint {
    /// 1 IBM, 2 ALPS, 3 Elan, 4 NXP, 5 JYT Synaptics, 6 Synaptics, 7 JYT NDT.
    pub variant: u8,
    /// Its version.
    pub firmware: u8,
}

impl Mouse {
    /// Is it a pointing stick? None for any other mouse, which may refuse
    /// to answer. (linux: `trackpoint_start_protocol`)
    pub async fn trackpoint<H: Sleep + Diag, P: Ps2Port<H>>(
        &mut self,
        hal: &H,
        port: &mut P,
        cfg: &Config,
    ) -> Result<Option<TrackPoint>> {
        let mut b = [0; 2];
        let r = self.command(hal, port, cfg, READ_ID, &mut b).await;
        ignore_unless_gone(hal, Step::MouseDetect, r)?;
        let [variant, firmware] = b;
        if !(1..=7).contains(&variant) {
            return Ok(None);
        }
        log!(
            hal,
            Info,
            "pointing stick {variant}, firmware {firmware:#04x}"
        );
        Ok(Some(TrackPoint { variant, firmware }))
    }
}
