//! Device-to-device PCM and transcode paths through the ASM.
//! linux: msm-pcm-loopback-v2.c, msm-transcode-loopback-q6-v2.c,
//! q6asm_open_loopback_v2 and q6asm_open_transcode_loopback.
use crate::{
    Client, Controller, Controls, Processor, Result, Session, StreamState,
    error::{BUSY, ENDPOINT, STATE, request},
};
use hw::{Diag, Sleep};
use ipc::Packet;
use q6::{
    Direction,
    adm::Matrix,
    asm::{
        self, Bridge, Link, Start,
        sync::{Control, Setting},
    },
    pcm,
};

/// Signed limits in microseconds for the difference between the session clock and packet timestamps.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Window {
    /// Hold frames below this threshold.
    pub start: i64,
    /// Drop frames above this threshold.
    pub end: i64,
}

impl Window {
    /// Downstream PCM loopback disables both timestamp gates.
    pub const UNBOUNDED: Self = Self {
        start: i64::MIN,
        end: i64::MAX,
    };
}

struct Route {
    matrix: Matrix,
    active: bool,
}
impl Route {
    fn new(direction: Direction, compressed: bool) -> Self {
        let matrix = match (direction, compressed) {
            (Direction::Playback, false) => Matrix::Rx,
            (Direction::Playback, true) => Matrix::CompressedRx,
            (Direction::Capture, false) => Matrix::Tx,
            (Direction::Capture, true) => Matrix::CompressedTx,
        };
        Self {
            matrix,
            active: false,
        }
    }
}

/// An ASM session and both of its ADM matrix routes. This path
/// exchanges no buffer descriptors with the host. Open live ADM
/// processors separately, then route the source and sink before run.
/// Keep the processors live until the corresponding route is cleared.
#[must_use]
pub struct Loopback {
    session: Session,
    link: Link,
    window: Option<Window>,
    start_applied: bool,
    source: Route,
    sink: Route,
}
impl Loopback {
    /// Select PCM loopback with the downstream unrestricted window.
    pub fn pcm(id: asm::Stream, topology: u32, bits: u16, low_latency: bool) -> Result<Self> {
        Self::new(
            Link {
                stream: id,
                topology,
                bits,
                bridge: Bridge::pcm(low_latency),
            },
            Some(Window::UNBOUNDED),
        )
    }
    /// Attach to a caller-selected ASM session. Pass no window to
    /// retain firmware defaults, as on the transcode device.
    pub fn new(link: Link, window: Option<Window>) -> Result<Self> {
        link.check().map_err(request)?;
        if window.is_some_and(|w| w.start > w.end) {
            return Err(request(q6::Error::Field));
        }
        let (input, output) = match link.bridge {
            Bridge::Loopback => (false, false),
            Bridge::Transcode(i, o, _) => (
                pcm::Version::from_id(i).is_none(),
                pcm::Version::from_id(o).is_none(),
            ),
            Bridge::Memory(..) => return Err(ENDPOINT),
        };
        Ok(Self {
            session: Session::new(link.stream, Direction::Playback),
            link,
            window,
            start_applied: false,
            source: Route::new(Direction::Capture, input),
            sink: Route::new(Direction::Playback, output),
        })
    }
    /// Common controls on the output path, including calibration, gain
    /// and clock configuration.
    pub const fn session(&self) -> &Session {
        &self.session
    }
    /// Return the matrix owning the chosen side and whether this
    /// object installed a nonempty route there.
    pub const fn route_state(&self, direction: Direction) -> (Matrix, bool) {
        let side = match direction {
            Direction::Capture => &self.source,
            Direction::Playback => &self.sink,
        };
        (side.matrix, side.active)
    }
    /// Open the link and apply the window. An explicit rejection retains
    /// earlier acknowledgements. Call again to finish setup or call
    /// [`Self::close`] to release the partially configured session.
    pub async fn open<P: Packet + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        c: &mut Client<'_, '_, P>,
    ) -> Result<()> {
        if self.session.active() {
            self.session.check(c)?;
            if self.session.state() != StreamState::Open {
                return Err(BUSY);
            }
        } else {
            c.available()?;
            if let Some(w) = self.window {
                c.validate(&Control {
                    stream: self.link.stream,
                    setting: Setting::Start(w.start),
                })?;
            }
            c.command(h, &self.link).await?;
            self.start_applied = false;
            self.session.publish(h, c.claim(), self.window.is_none());
        }
        if let Some(w) = self.window {
            if !self.start_applied {
                self.session.sync(h, c, Setting::Start(w.start)).await?;
                self.start_applied = true;
            }
            self.session.sync(h, c, Setting::End(w.end)).await?;
            self.session.prepared(h);
        }
        Ok(())
    }
    /// Connect one side or disconnect it with an empty slice. Capture
    /// selects the source, playback selects the sink. Matrix selection
    /// follows the decoded or compressed format on that side.
    pub async fn route<P: Packet + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        c: &mut Client<'_, '_, P>,
        direction: Direction,
        processors: &[&Processor],
    ) -> Result<()> {
        self.session.check(c)?;
        if self.session.state() == StreamState::Open {
            return Err(STATE);
        }
        let side = match direction {
            Direction::Capture => &mut self.source,
            Direction::Playback => &mut self.sink,
        };
        c.route(
            h,
            side.matrix,
            u16::from(self.session.id().session()),
            processors,
        )
        .await?;
        side.active = !processors.is_empty();
        Ok(())
    }
    /// Start or resume flow after both matrix mappings are acknowledged.
    pub async fn run<P: Packet + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        c: &mut Client<'_, '_, P>,
        start: Start,
    ) -> Result<()> {
        if !self.source.active || !self.sink.active {
            return Err(STATE);
        }
        Controls(&mut self.session).run(h, c, start).await
    }
    /// Pause before switching devices.
    pub async fn pause<P: Packet + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        c: &mut Client<'_, '_, P>,
    ) -> Result<()> {
        Controls(&mut self.session).pause(h, c).await
    }
    /// Suspend a paused loopback while retaining the routes.
    pub async fn suspend<P: Packet + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        c: &mut Client<'_, '_, P>,
    ) -> Result<()> {
        Controls(&mut self.session).suspend(h, c).await
    }
    /// Discard pending samples after pausing. Retains matrix routing.
    pub async fn flush<P: Packet + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        c: &mut Client<'_, '_, P>,
    ) -> Result<()> {
        self.session.flush(h, c).await
    }
    /// Remove both routes, release the ASM session and relinquish the
    /// controller's lease. Rejected teardown steps can be retried.
    pub async fn close<P: Packet + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        c: &mut Client<'_, '_, P>,
    ) -> Result<()> {
        if self.source.active {
            self.route(h, c, Direction::Capture, &[]).await?;
        }
        if self.sink.active {
            self.route(h, c, Direction::Playback, &[]).await?;
        }
        self.session.close(h, c).await?;
        c.release()
    }
    /// Forget all remote handles after a confirmed subsystem reset.
    pub fn recover<H: Diag + ?Sized>(&mut self, h: &H, c: &Controller<'_>) -> Result<()> {
        self.session.recover(h, c)?;
        self.source.active = false;
        self.sink.active = false;
        self.start_applied = false;
        Ok(())
    }
}

#[cfg(kani)]
#[kani::proof]
fn direction_matches_routing() {
    let input: bool = kani::any();
    let compressed: bool = kani::any();
    let route = Route::new(
        if input {
            Direction::Capture
        } else {
            Direction::Playback
        },
        compressed,
    );
    assert_eq!(
        matches!(route.matrix, Matrix::CompressedTx | Matrix::CompressedRx),
        compressed
    );
    assert_eq!(
        matches!(route.matrix, Matrix::CompressedTx | Matrix::Tx),
        input
    );
    assert!(!route.active);
}
