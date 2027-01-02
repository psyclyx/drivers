//! The PS/2 mouse: `drivers/input/mouse/psmouse-base.c` for the generic
//! protocols (bare PS/2, IntelliMouse, IntelliMouse Explorer) without the
//! input device, the sysfs knobs, the resync work and the vendor
//! extensions (Synaptics, ALPS, Logitech PS2++ ...).
//!
//! | Here | Linux |
//! |------|-------|
//! | [`Mouse::reset`] | `psmouse_reset` |
//! | [`Mouse::probe`] | `psmouse_probe` |
//! | [`Mouse::intellimouse_detect`], [`im_explorer_detect`](Mouse::im_explorer_detect) | the same names |
//! | [`Mouse::extensions`] | `psmouse_extensions` scoped to the generic protocols |
//! | [`Mouse::set_rate`], [`set_resolution`](Mouse::set_resolution), [`set_scale`](Mouse::set_scale), [`initialize`](Mouse::initialize) | `psmouse_set_rate`, `psmouse_set_resolution`, `psmouse_set_scale`, `psmouse_initialize` |
//! | [`Mouse::activate`], [`deactivate`](Mouse::deactivate) | `psmouse_activate`, `psmouse_deactivate` |
//! | [`Mouse::receive_byte`] | `ps2_interrupt` → `psmouse_receive_byte` → `psmouse_handle_byte` → `psmouse_process_byte` |

use hw::{Diag, Sleep, ignore, lifecycle, log};

use crate::ctrl::Config;
use crate::error::{Fault, Result, Step, ignore_unless_gone};
use crate::ps2::{self, Disposition, Ps2Dev, Ps2Port, Ps2Protocol, RxByte, RxFlags};
use crate::wire::Cmd;
use crate::wire::cmd::ret;
use crate::wire::mouse::{MouseEvent, MouseProtocol, decode_packet};

/// `enum psmouse_state`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Default)]
pub enum MouseState {
    /// Bytes are dropped (after too many sync losses, before reconnect).
    Ignore,
    /// Being probed; bytes are command traffic.
    #[default]
    Initializing,
    /// Resynchronising after a sync loss.
    Resyncing,
    /// Idle in command mode (reporting disabled).
    CmdMode,
    /// Reporting; packets are decoded.
    Activated,
}

hw::staged! {
    MouseState {
        Ignore => Failed,
        Initializing => Reset,
        Resyncing => Failed,
        CmdMode => Stopped,
        Activated => Running,
    }
}

/// `psmouse_resetafter`: out-of-sync packets before the mouse is
/// reconnected (the default of [`MouseDecoder::resetafter`], which the
/// caller may change on its value).
pub const PSMOUSE_RESETAFTER: u8 = 5;

/// What one received byte turned into (`psmouse_handle_byte`'s outcomes).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum MouseRx {
    /// Byte stored; the packet is not complete.
    Pending,
    /// A full packet.
    Packet(MouseEvent),
    /// `PSMOUSE_BAD_DATA`: the byte cannot start a packet; the packet was
    /// discarded. `out_of_sync` counts consecutive losses.
    BadData {
        /// `psmouse->out_of_sync_cnt` after this loss.
        out_of_sync: u8,
    },
    /// `0xaa 0x00`: the mouse announced itself (reset or hot-plug); Linux
    /// drops to `Ignore` and reconnects (re-probes).
    Reconnect,
    /// Dropped: the mouse is in `Ignore` or `Resyncing`, or the controller
    /// flagged the byte (timeout / parity) and the command in progress
    /// was aborted.
    Dropped,
}

/// The receive-side state of a mouse (`struct psmouse`'s packet fields).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct MouseDecoder {
    /// Packet format.
    pub protocol: MouseProtocol,
    /// `psmouse->state`.
    pub state: MouseState,
    packet: [u8; 8],
    pktcnt: u8,
    out_of_sync_cnt: u8,
    /// `psmouse_resetafter`: sync losses before giving up (0 = never).
    pub resetafter: u8,
    /// Ignore parity errors (`protocol->ignore_parity`; false for the generic protocols).
    pub ignore_parity: bool,
}

impl MouseDecoder {
    /// A bare PS/2 decoder in `Initializing`.
    #[must_use]
    pub const fn new() -> Self {
        Self {
            protocol: MouseProtocol::Ps2,
            state: MouseState::Initializing,
            packet: [0; 8],
            pktcnt: 0,
            out_of_sync_cnt: 0,
            resetafter: PSMOUSE_RESETAFTER,
            ignore_parity: false,
        }
    }
    /// `__psmouse_set_state`: new state, counters cleared.
    pub fn set_state(&mut self, state: MouseState) {
        self.state = state;
        self.pktcnt = 0;
        self.out_of_sync_cnt = 0;
    }
    /// Bytes of the packet in progress.
    #[inline(always)]
    #[must_use]
    pub const fn pktcnt(&self) -> u8 {
        self.pktcnt
    }

    /// `psmouse_receive_byte` + `psmouse_handle_byte` + `psmouse_process_byte`
    /// (without the jiffies-based idle resync, which needs a clock).
    #[inline]
    pub fn receive_byte(&mut self, data: u8) -> MouseRx {
        if self.state <= MouseState::Resyncing {
            return MouseRx::Dropped;
        }
        self.packet[usize::from(self.pktcnt)] = data;
        self.pktcnt += 1;

        // A new device announcement (0xaa 0x00)?
        if self.packet[0] == ret::BAT && self.pktcnt <= 2 {
            if self.pktcnt == 1 {
                return MouseRx::Pending;
            }
            if self.packet[1] == ret::ID {
                self.set_state(MouseState::Ignore);
                return MouseRx::Reconnect;
            }
            // Not a new device: process the first byte normally, then this one.
            self.pktcnt = 1;
            if let r @ MouseRx::BadData { .. } = self.handle_byte() {
                return r;
            }
            self.packet[usize::from(self.pktcnt)] = data;
            self.pktcnt += 1;
        }
        self.handle_byte()
    }

    /// `psmouse_handle_byte` with `psmouse_process_byte` as the protocol
    /// handler: the first byte must have bit 3 set (the generic protocol's
    /// sync check in Linux lives in the vendor handlers; the default
    /// `psmouse_process_byte` has none, so a bare PS/2 mouse that loses
    /// sync is only caught by the idle timer. The bit-3 check here is what
    /// every vendor handler and QEMU's packet format agree on).
    fn handle_byte(&mut self) -> MouseRx {
        let size = self.protocol.packet_size() as u8;
        if self.pktcnt == 1 && self.packet[0] & 0x08 == 0 {
            // PSMOUSE_BAD_DATA
            self.pktcnt = 0;
            if self.state == MouseState::Activated {
                self.out_of_sync_cnt += 1;
                if self.resetafter != 0 && self.out_of_sync_cnt == self.resetafter {
                    self.set_state(MouseState::Ignore);
                    return MouseRx::BadData {
                        out_of_sync: self.resetafter,
                    };
                }
            }
            return MouseRx::BadData {
                out_of_sync: self.out_of_sync_cnt,
            };
        }
        if self.pktcnt < size {
            return MouseRx::Pending;
        }
        let ev = decode_packet(self.protocol, &self.packet[..usize::from(size)]);
        self.pktcnt = 0;
        self.out_of_sync_cnt = 0;
        MouseRx::Packet(ev)
    }
}

impl Default for MouseDecoder {
    fn default() -> Self {
        Self::new()
    }
}

impl Ps2Protocol for MouseDecoder {
    /// `psmouse_pre_receive_byte`: ignore everything in `Ignore`; a timeout
    /// or parity error aborts the command in progress.
    fn pre_receive(&self, flags: RxFlags) -> Disposition {
        if self.state == MouseState::Ignore {
            return Disposition::Ignore;
        }
        if flags.timeout || (flags.parity && !self.ignore_parity) {
            return Disposition::Error;
        }
        Disposition::Process
    }
    fn receive(&mut self, data: u8) {
        let _ = self.receive_byte(data);
    }
}

/// `psmouse_set_resolution`'s parameter for a resolution in counts per
/// inch (`{0, 1, 2, 2, 3}[res / 50]`, 200 for 0 or above 200), and the
/// resolution that results (`25 << p`).
#[inline]
#[must_use]
pub const fn resolution_param(resolution: u32) -> (u8, u32) {
    const PARAMS: [u8; 5] = [0, 1, 2, 2, 3];
    let r = if resolution == 0 || resolution > 200 {
        200
    } else {
        resolution
    };
    let p = PARAMS[(r / 50) as usize];
    (p, 25 << p)
}

/// `psmouse_set_rate`: the first standard rate at or below `rate`
/// (`{200, 100, 80, 60, 40, 20, 10, 0}`).
#[inline]
#[must_use]
pub const fn rate_param(rate: u32) -> u8 {
    const RATES: [u8; 8] = [200, 100, 80, 60, 40, 20, 10, 0];
    let mut i = 0;
    while (RATES[i] as u32) > rate {
        i += 1;
    }
    RATES[i]
}

/// One mouse on one port: the PS/2 exchange state, the decoder, and the
/// settings `psmouse_initialize` programs.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Mouse {
    ps2: Ps2Dev,
    /// The receive-side state.
    pub dec: MouseDecoder,
    /// Report rate in Hz (`psmouse->rate`, default `psmouse_rate` = 100).
    pub rate: u32,
    /// Resolution in counts per inch (`psmouse->resolution`, default 200).
    pub resolution: u32,
}

impl Mouse {
    /// A mouse with Linux's default rate and resolution.
    #[must_use]
    pub const fn new() -> Self {
        Self {
            ps2: Ps2Dev::new(),
            dec: MouseDecoder::new(),
            rate: 100,
            resolution: 200,
        }
    }
    /// The protocol found.
    #[inline(always)]
    #[must_use]
    pub const fn protocol(&self) -> MouseProtocol {
        self.dec.protocol
    }
    /// `psmouse->state`.
    #[inline(always)]
    #[must_use]
    pub const fn state(&self) -> MouseState {
        self.dec.state
    }
    /// `psmouse_set_state`: state and exchange flags reset.
    pub fn set_state(&mut self, state: MouseState) {
        self.dec.set_state(state);
        self.ps2.reset();
    }
    /// [`set_state`](Self::set_state) from the control path, reported as
    /// an `Event::Entered` (the data path sets states silently).
    fn enter<H: Diag>(&mut self, hal: &H, state: MouseState) {
        lifecycle::enter(hal, &mut self.dec.state, state);
        self.set_state(state);
    }

    /// The data path: a byte from the controller's AUX port
    /// (`ps2_interrupt`): consumed by a command exchange, or decoded.
    #[inline]
    pub fn receive_byte(&mut self, b: RxByte) -> MouseRx {
        let disp = self.dec.pre_receive(b.flags);
        match self.ps2.receive(b, disp) {
            Some(data) => self.dec.receive_byte(data),
            None => MouseRx::Dropped,
        }
    }

    /// For commands of more than one part: both halves that an exchange
    /// needs.
    pub(crate) fn exchange(&mut self) -> (&mut Ps2Dev, &mut MouseDecoder) {
        (&mut self.ps2, &mut self.dec)
    }

    /// `ps2_command` on this mouse.
    pub async fn command<H: Sleep + Diag, P: Ps2Port<H>>(
        &mut self,
        hal: &H,
        port: &mut P,
        cfg: &Config,
        cmd: Cmd,
        param: &mut [u8],
    ) -> Result<()> {
        ps2::command(hal, port, &mut self.ps2, &mut self.dec, cfg, cmd, param).await
    }

    /// `psmouse_reset`: `RESET_BAT` must answer `0xaa 0x00`.
    pub async fn reset<H: Sleep + Diag, P: Ps2Port<H>>(
        &mut self,
        hal: &H,
        port: &mut P,
        cfg: &Config,
    ) -> Result<()> {
        let mut param = [0u8; 2];
        self.command(hal, port, cfg, Cmd::PSMOUSE_RESET_BAT, &mut param)
            .await?;
        if param[0] != ret::BAT && param[1] != ret::ID {
            return Err(Fault::NoDevice { got: param }.into());
        }
        Ok(())
    }

    /// `psmouse_probe`: GETID must answer a mouse id (`0x00`, `0x03`,
    /// `0x04`, or `0xff` from a buggy Sunrex), then reset and disable so
    /// it generates nothing. Returns the id.
    pub async fn probe<H: Sleep + Diag, P: Ps2Port<H>>(
        &mut self,
        hal: &H,
        port: &mut P,
        cfg: &Config,
    ) -> Result<u8> {
        let mut param = [0xa5u8, 0];
        self.command(hal, port, cfg, Cmd::PSMOUSE_GETID, &mut param)
            .await?;
        if !matches!(param[0], 0x00 | 0x03 | 0x04 | 0xff) {
            return Err(Fault::NoDevice { got: param }.into());
        }
        let id = param[0];
        if let Err(e) = self
            .command(hal, port, cfg, Cmd::PSMOUSE_RESET_DIS, &mut [])
            .await
        {
            log!(hal, Warn, "Failed to reset mouse: {e}");
        }
        Ok(id)
    }

    /// `intellimouse_detect`: the rate sequence 200, 100, 80 then GETID
    /// must answer 3. On success the decoder switches to 4-byte packets.
    pub async fn intellimouse_detect<H: Sleep + Diag, P: Ps2Port<H>>(
        &mut self,
        hal: &H,
        port: &mut P,
        cfg: &Config,
        set_properties: bool,
    ) -> Result<()> {
        // linux: intellimouse_detect() ignores the three SETRATEs' and the
        // GETID's results; only the id decides.
        for rate in [200u8, 100, 80] {
            let r = self
                .command(hal, port, cfg, Cmd::PSMOUSE_SETRATE, &mut [rate])
                .await;
            ignore_unless_gone(hal, Step::MouseDetect, r)?;
        }
        let mut param = [0u8; 2];
        let r = self
            .command(hal, port, cfg, Cmd::PSMOUSE_GETID, &mut param)
            .await;
        ignore_unless_gone(hal, Step::MouseDetect, r)?;
        if param[0] != 3 {
            return Err(Fault::NoDevice { got: param }.into());
        }
        if set_properties {
            self.dec.protocol = MouseProtocol::IntelliMouse;
        }
        Ok(())
    }

    /// `im_explorer_detect`: after the IntelliMouse sequence, 200, 200, 80
    /// then GETID must answer 4; then 200, 80, 40 enables horizontal
    /// scrolling on an IntelliMouse 4.0.
    pub async fn im_explorer_detect<H: Sleep + Diag, P: Ps2Port<H>>(
        &mut self,
        hal: &H,
        port: &mut P,
        cfg: &Config,
        set_properties: bool,
    ) -> Result<()> {
        // linux: im_explorer_detect() ignores intellimouse_detect()'s result,
        // the three SETRATEs' and the GETID's; only the id decides.
        let r = self.intellimouse_detect(hal, port, cfg, false).await;
        ignore_unless_gone(hal, Step::MouseDetect, r)?;
        for rate in [200u8, 200, 80] {
            let r = self
                .command(hal, port, cfg, Cmd::PSMOUSE_SETRATE, &mut [rate])
                .await;
            ignore_unless_gone(hal, Step::MouseDetect, r)?;
        }
        let mut param = [0u8; 2];
        let r = self
            .command(hal, port, cfg, Cmd::PSMOUSE_GETID, &mut param)
            .await;
        ignore_unless_gone(hal, Step::MouseDetect, r)?;
        if param[0] != 4 {
            return Err(Fault::NoDevice { got: param }.into());
        }
        // linux: im_explorer_detect()'s "Magic to enable horizontal
        // scrolling" SETRATEs, results ignored.
        for rate in [200u8, 80, 40] {
            let r = self
                .command(hal, port, cfg, Cmd::PSMOUSE_SETRATE, &mut [rate])
                .await;
            ignore_unless_gone(hal, Step::MouseDetect, r)?;
        }
        if set_properties {
            self.dec.protocol = MouseProtocol::Explorer;
        }
        Ok(())
    }

    /// `psmouse_extensions` for the generic protocols: try the Explorer
    /// (which tries IntelliMouse first) when `max_proto` allows, else
    /// IntelliMouse, else bare PS/2. Records and returns the protocol.
    pub async fn extensions<H: Sleep + Diag, P: Ps2Port<H>>(
        &mut self,
        hal: &H,
        port: &mut P,
        cfg: &Config,
        max_proto: MouseProtocol,
    ) -> MouseProtocol {
        if max_proto == MouseProtocol::Explorer
            && self.im_explorer_detect(hal, port, cfg, true).await.is_ok()
        {
            return MouseProtocol::Explorer;
        }
        if max_proto != MouseProtocol::Ps2
            && self.intellimouse_detect(hal, port, cfg, true).await.is_ok()
        {
            return MouseProtocol::IntelliMouse;
        }
        // ps2bare_detect always succeeds; the IM attempts may have left a
        // 3-byte mouse as it was.
        self.dec.protocol = MouseProtocol::Ps2;
        MouseProtocol::Ps2
    }

    /// `psmouse_set_rate`: the report rate (rounded down to a standard one).
    pub async fn set_rate<H: Sleep + Diag, P: Ps2Port<H>>(
        &mut self,
        hal: &H,
        port: &mut P,
        cfg: &Config,
        rate: u32,
    ) -> Result<()> {
        let r = rate_param(rate);
        self.command(hal, port, cfg, Cmd::PSMOUSE_SETRATE, &mut [r])
            .await?;
        self.rate = u32::from(r);
        Ok(())
    }

    /// `psmouse_set_resolution`: counts per inch (rounded to the table).
    pub async fn set_resolution<H: Sleep + Diag, P: Ps2Port<H>>(
        &mut self,
        hal: &H,
        port: &mut P,
        cfg: &Config,
        resolution: u32,
    ) -> Result<()> {
        let (p, res) = resolution_param(resolution);
        self.command(hal, port, cfg, Cmd::PSMOUSE_SETRES, &mut [p])
            .await?;
        self.resolution = res;
        Ok(())
    }

    /// `psmouse_set_scale`: 1:1 or 2:1.
    pub async fn set_scale<H: Sleep + Diag, P: Ps2Port<H>>(
        &mut self,
        hal: &H,
        port: &mut P,
        cfg: &Config,
        two_to_one: bool,
    ) -> Result<()> {
        let cmd = if two_to_one {
            Cmd::PSMOUSE_SETSCALE21
        } else {
            Cmd::PSMOUSE_SETSCALE11
        };
        self.command(hal, port, cfg, cmd, &mut []).await
    }

    /// `psmouse_initialize`: rate, resolution, 1:1 scaling. Failures are
    /// ignored, as in Linux.
    pub async fn initialize<H: Sleep + Diag, P: Ps2Port<H>>(
        &mut self,
        hal: &H,
        port: &mut P,
        cfg: &Config,
    ) {
        let (rate, res) = (self.rate, self.resolution);
        // linux: psmouse_initialize() returns void; psmouse_set_rate(),
        // psmouse_set_resolution() and psmouse_set_scale() ignore
        // ps2_command()'s result. A vanished controller surfaces at the
        // next checked step (activate).
        let r = self.set_rate(hal, port, cfg, rate).await;
        ignore(hal, Step::MouseInitialize, r);
        let r = self.set_resolution(hal, port, cfg, res).await;
        ignore(hal, Step::MouseInitialize, r);
        let r = self.set_scale(hal, port, cfg, false).await;
        ignore(hal, Step::MouseInitialize, r);
    }

    /// `psmouse_activate`: enable reporting; the decoder goes to `Activated`.
    pub async fn activate<H: Sleep + Diag, P: Ps2Port<H>>(
        &mut self,
        hal: &H,
        port: &mut P,
        cfg: &Config,
    ) -> Result<()> {
        if let Err(e) = self
            .command(hal, port, cfg, Cmd::PSMOUSE_ENABLE, &mut [])
            .await
        {
            log!(hal, Warn, "Failed to enable mouse");
            return Err(e);
        }
        self.enter(hal, MouseState::Activated);
        Ok(())
    }

    /// `psmouse_deactivate`: disable reporting; `CmdMode`.
    pub async fn deactivate<H: Sleep + Diag, P: Ps2Port<H>>(
        &mut self,
        hal: &H,
        port: &mut P,
        cfg: &Config,
    ) -> Result<()> {
        if let Err(e) = self
            .command(hal, port, cfg, Cmd::PSMOUSE_DISABLE, &mut [])
            .await
        {
            log!(hal, Warn, "Failed to deactivate mouse: {e}");
            return Err(e);
        }
        self.enter(hal, MouseState::CmdMode);
        Ok(())
    }

    /// `psmouse_poll`: read one packet in remote mode (`POLL` with the
    /// packet size as result count).
    pub async fn poll_packet<H: Sleep + Diag, P: Ps2Port<H>>(
        &mut self,
        hal: &H,
        port: &mut P,
        cfg: &Config,
    ) -> Result<MouseEvent> {
        let n = self.dec.protocol.packet_size();
        let mut packet = [0u8; 4];
        self.command(
            hal,
            port,
            cfg,
            Cmd::PSMOUSE_POLL.with_results(n as u8),
            &mut packet[..n],
        )
        .await?;
        Ok(decode_packet(self.dec.protocol, &packet[..n]))
    }
}

impl Default for Mouse {
    fn default() -> Self {
        Self::new()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn params_match_linux() {
        assert_eq!(resolution_param(0), (3, 200));
        assert_eq!(resolution_param(100), (2, 100));
        assert_eq!(resolution_param(150), (2, 100));
        assert_eq!(resolution_param(50), (1, 50));
        assert_eq!(resolution_param(49), (0, 25));
        assert_eq!(resolution_param(400), (3, 200));
        assert_eq!(rate_param(100), 100);
        assert_eq!(rate_param(99), 80);
        assert_eq!(rate_param(1000), 200);
        assert_eq!(rate_param(0), 0);
    }

    #[test]
    fn decoder_packets_and_sync() {
        let mut d = MouseDecoder::new();
        assert_eq!(d.receive_byte(0x08), MouseRx::Dropped, "initializing drops");
        d.set_state(MouseState::Activated);
        assert_eq!(d.receive_byte(0x29), MouseRx::Pending, "left, Y negative");
        assert_eq!(d.receive_byte(0x02), MouseRx::Pending);
        let MouseRx::Packet(e) = d.receive_byte(0xfe) else {
            panic!()
        };
        assert_eq!((e.dx, e.dy, e.buttons), (2, 2, 1));
        // Bad first byte: sync loss counted.
        assert_eq!(d.receive_byte(0x02), MouseRx::BadData { out_of_sync: 1 });
        assert_eq!(d.receive_byte(0x02), MouseRx::BadData { out_of_sync: 2 });
        // A good packet resets the count.
        assert_eq!(d.receive_byte(0x08), MouseRx::Pending);
        assert_eq!(d.receive_byte(0x00), MouseRx::Pending);
        assert!(matches!(d.receive_byte(0x00), MouseRx::Packet(_)));
        assert_eq!(d.receive_byte(0x02), MouseRx::BadData { out_of_sync: 1 });
        // 0xaa 0x00 announces a new device.
        assert_eq!(d.receive_byte(0xaa), MouseRx::Pending);
        assert_eq!(d.receive_byte(0x00), MouseRx::Reconnect);
        assert_eq!(d.state, MouseState::Ignore);
        // Five losses in a row give up.
        let mut d = MouseDecoder::new();
        d.set_state(MouseState::Activated);
        for i in 1..5 {
            assert_eq!(d.receive_byte(0x00), MouseRx::BadData { out_of_sync: i });
        }
        assert_eq!(d.receive_byte(0x00), MouseRx::BadData { out_of_sync: 5 });
        assert_eq!(d.state, MouseState::Ignore);
        // 0xaa followed by a non-0x00 byte: 0xaa is then a (bad) first byte.
        let mut d = MouseDecoder::new();
        d.set_state(MouseState::Activated);
        d.protocol = MouseProtocol::IntelliMouse;
        assert_eq!(d.receive_byte(0xaa), MouseRx::Pending);
        assert_eq!(d.receive_byte(0x01), MouseRx::Pending);
        assert_eq!(d.receive_byte(0x02), MouseRx::Pending);
        assert!(matches!(d.receive_byte(0x00), MouseRx::Packet(_)));
    }
}
