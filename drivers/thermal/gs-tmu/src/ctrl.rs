//! Plugin handoff, zone programming and sampled thermal events.
use crate::{
    Error, Fault, Invalid, Result,
    wire::{Op, Reply, Request},
};
use hw::lifecycle::enter;
use hw::{Diag, Sleep};
use ipc::Rpc;
/// Controller lifecycle.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub enum State {
    /// Not yet contacted firmware.
    Attached,
    /// Negotiating plugin or changing power state.
    Starting,
    /// Available for thermal requests.
    Running,
    /// Application processor suspended.
    Suspended,
    /// Monitoring remains with firmware.
    Stopped,
    /// Restart required.
    Failed,
}
hw::staged! {
    State {
        Attached => Attached,
        Starting => Handoff,
        Running => Running,
        Suspended => Stopped,
        Stopped => Stopped,
        Failed => Failed,
    }
}
/// ACPM feature bits.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Capabilities {
    /// APM interrupt support.
    pub interrupts: bool,
    /// APM divider support.
    pub divider: bool,
}

/// One hardware trip in whole degrees Celsius.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Trip {
    /// Rising edge.
    pub threshold: u8,
    /// Degrees below rising threshold for the falling edge.
    pub hysteresis: u8,
    /// Request an interrupt at this trip.
    pub interrupt: bool,
}

/// Eight trip slots, with disabled slots preserved to avoid reindexing.
pub type Trips = [Option<Trip>; 8];
/// One read of the zone and any firmware-supplied probe temperatures.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Temperature {
    /// Zone temperature in degrees Celsius.
    pub celsius: u8,
    /// Firmware thermal status.
    pub status: u8,
    /// Per-probe data in firmware order.
    pub probes: [u8; 7],
}

impl Temperature {
    /// Thermal subsystem units.
    pub const fn millicelsius(self) -> i32 {
        self.celsius as i32 * 1000
    }
    fn decode(reply: Reply) -> Self {
        let data = reply.data.to_le_bytes();
        Self {
            celsius: reply.temperature,
            status: data[0],
            probes: core::array::from_fn(|i| data[i + 1]),
        }
    }
}
#[derive(Clone, Copy)]
struct Pause {
    zone: u8,
    op: Op,
    confirmed: bool,
}

/// One plugin for the whole thermal device.
pub struct Controller {
    zones: u8,
    state: State,
    pub(crate) frozen: Option<u8>,
    paused: Option<Pause>,
}
impl Controller {
    /// Attach with a contiguous range of firmware zone IDs starting at zero.
    pub const fn new(zones: u8) -> Result<Self> {
        if zones == 0 {
            return Err(Error::Invalid(Invalid::Zone));
        }
        Ok(Self {
            zones,
            state: State::Attached,
            frozen: None,
            paused: None,
        })
    }
    /// Current lifecycle state.
    pub const fn state(&self) -> State {
        self.state
    }
    fn running(&self) -> Result<()> {
        if self.state == State::Running && self.frozen.is_none() && self.paused.is_none() {
            Ok(())
        } else {
            Err(Error::Invalid(Invalid::State))
        }
    }
    fn finish(&mut self, h: &(impl Diag + ?Sized), ok: bool, to: State) {
        enter(h, &mut self.state, if ok { to } else { State::Failed });
    }
    /// Discover firmware support. Repeated starts keep configured zones active.
    pub async fn start<B: Rpc<4> + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<Capabilities> {
        enter(h, &mut self.state, State::Starting);
        let result = async {
            let reply = Request::new(Op::Init, 0).issue(b, h).await?;
            self.thaw(b, h).await?;
            Ok(Capabilities {
                interrupts: reply.status & 1 != 0,
                divider: reply.status & 2 != 0,
            })
        }
        .await;
        self.finish(h, result.is_ok(), State::Running);
        result
    }
    /// Borrow the thermal channel for one zone. The handle cannot
    /// outlive a suspend or handoff.
    pub fn zone<'a, B: Rpc<4> + ?Sized, H: Sleep + Diag + ?Sized>(
        &'a mut self,
        b: &'a mut B,
        h: &'a H,
        id: u8,
    ) -> Result<Zone<'a, B, H>> {
        self.running()?;
        if id >= self.zones {
            return Err(Error::Invalid(Invalid::Zone));
        }
        Ok(Zone {
            owner: self,
            b,
            h,
            id,
        })
    }
    /// Zone that may need its monitoring restored after an interrupted
    /// threshold change. Recover the transport, then call [`Self::thaw`].
    pub const fn paused(&self) -> Option<u8> {
        match self.paused {
            Some(p) => Some(p.zone),
            None => None,
        }
    }
    /// End a statistics snapshot or restore the exact control paused by
    /// [`Zone::retune`]. Safe when idle or after a failed recovery.
    pub async fn thaw<B: Rpc<4> + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        if let Some(zone) = self.frozen {
            Request {
                sub: 4,
                ..Request::new(Op::Stats, zone)
            }
            .issue(b, h)
            .await?;
            self.frozen = None;
        }
        if let Some(p) = self.paused {
            let resume = Request {
                data: 1,
                ..Request::new(p.op, p.zone)
            }
            .issue(b, h)
            .await;
            match resume {
                // A lost reply to the initial probe may hide old firmware.
                // ERR_REQ_TYPE also rules out the corresponding pause.
                Err(Error::Device(Fault::Status(2 | -2))) if p.op == Op::Trip && !p.confirmed => (),
                other => {
                    other?;
                }
            }
            self.paused = None;
        }
        Ok(())
    }
    /// Enter application processor suspend or modem call mode.
    pub async fn suspend<B: Rpc<4> + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        call: bool,
    ) -> Result<()> {
        self.thaw(b, h).await?;
        self.running()?;
        enter(h, &mut self.state, State::Starting);
        let op = if call { Op::Call } else { Op::Suspend };
        let result = Request::new(op, 0).issue(b, h).await.map(|_| ());
        self.finish(h, result.is_ok(), State::Suspended);
        result
    }
    /// Return to application processor control. Return the raw wake report.
    pub async fn resume<B: Rpc<4> + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<u64> {
        if self.state != State::Suspended {
            return Err(Error::Invalid(Invalid::State));
        }
        enter(h, &mut self.state, State::Starting);
        let result = Request::new(Op::Resume, 0)
            .issue(b, h)
            .await
            .map(|r| r.data);
        self.finish(h, result.is_ok(), State::Running);
        result
    }
    /// Release the client while leaving policy and protection with firmware.
    pub async fn stop<B: Rpc<4> + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        self.thaw(b, h).await?;
        enter(h, &mut self.state, State::Stopped);
        Ok(())
    }
    /// Read an aligned TMU register via the firmware register service.
    pub async fn register<B: Rpc<4> + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        unit: u8,
        offset: u16,
    ) -> Result<u32> {
        self.running()?;
        let cmd = register(unit, offset, None)?;
        Ok(cmd.issue(b, h).await?.scalar())
    }
    /// Write a firmware-approved TMU register while holding exclusive
    /// ownership of the hardware configuration.
    pub async fn set_register<B: Rpc<4> + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        unit: u8,
        offset: u16,
        value: u32,
    ) -> Result<()> {
        self.running()?;
        register(unit, offset, Some(value))?
            .issue(b, h)
            .await
            .map(|_| ())
    }
    pub(crate) async fn global<B: Rpc<4> + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        op: Op,
        data: u64,
    ) -> Result<()> {
        self.running()?;
        Request {
            data,
            ..Request::new(op, 0)
        }
        .issue(b, h)
        .await
        .map(|_| ())
    }
}
fn register(unit: u8, offset: u16, value: Option<u32>) -> Result<Request> {
    if unit > 1 || offset >= 0x800 || !offset.is_multiple_of(4) {
        return Err(Error::Invalid(Invalid::Register));
    }
    let op = if value.is_some() {
        Op::RegWrite
    } else {
        Op::RegRead
    };
    let data = u64::from(offset) | (u64::from(value.unwrap_or(0)) << 16);
    Ok(Request {
        index: unit,
        data,
        ..Request::new(op, 0)
    })
}
/// Exclusive zone and transport borrow from [`Controller::zone`].
pub struct Zone<'a, B: ?Sized, H: ?Sized> {
    pub(crate) owner: &'a mut Controller,
    pub(crate) b: &'a mut B,
    pub(crate) h: &'a H,
    pub(crate) id: u8,
}
impl<B: Rpc<4> + ?Sized, H: Sleep + Diag + ?Sized> Zone<'_, B, H> {
    /// Zero-based firmware index.
    pub const fn id(&self) -> u8 {
        self.id
    }
    pub(crate) async fn send(&mut self, op: Op, index: u8, data: u64) -> Result<Reply> {
        self.owner.running()?;
        Request {
            index,
            data,
            ..Request::new(op, self.id)
        }
        .issue(self.b, self.h)
        .await
    }
    pub(crate) async fn set(&mut self, op: Op, data: u64) -> Result<()> {
        self.send(op, 0, data).await.map(|_| ())
    }
    /// Program thresholds, hysteresis and interrupt mask. Validate every
    /// field before the first command. Passive entries retain a threshold.
    pub async fn configure(&mut self, trips: &Trips) -> Result<()> {
        let mut rise = [0; 8];
        let mut hysteresis = [0; 8];
        let mut enable = 0;
        for (i, entry) in trips.iter().enumerate() {
            if let Some(t) = entry {
                if t.hysteresis > t.threshold {
                    return Err(Error::Invalid(Invalid::Trip));
                }
                rise[i] = t.threshold;
                if t.interrupt {
                    hysteresis[i] = t.hysteresis;
                    enable |= 1 << i;
                }
            }
        }
        self.set(Op::Threshold, u64::from_le_bytes(rise)).await?;
        self.set(Op::Hysteresis, u64::from_le_bytes(hysteresis))
            .await?;
        self.set(Op::Interrupt, enable).await
    }
    async fn pause(&mut self, op: Op) -> Result<()> {
        // Save the restart command before the IPC can reach firmware.
        let mut pause = Pause {
            zone: self.id,
            op,
            confirmed: false,
        };
        self.owner.paused = Some(pause);
        let r = Request::new(op, self.id).issue(self.b, self.h).await;
        if r.is_ok() {
            pause.confirmed = true;
            self.owner.paused = Some(pause);
        } else if matches!(r, Err(Error::Device(Fault::Status(_)))) {
            // A rejected operation left the previous control in effect.
            self.owner.paused = None;
        }
        r.map(|_| ())
    }

    /// Replace all eight rising thresholds on a monitored zone with
    /// trip delivery enabled. Preserve hysteresis, masking and counters.
    /// Older firmware rejects TRIP_CONTROL with ERR_REQ_TYPE. Only in
    /// that case pause the whole zone and restore it with TMU_CONTROL.
    ///
    /// Call [`Controller::thaw`] promptly after interruption. The new
    /// table may already have arrived. Retry with the same absolute
    /// thresholds once monitoring is restored.
    /// linux: gs_tmu_set_trip_temp.
    pub async fn retune(&mut self, thresholds: [u8; 8]) -> Result<()> {
        self.owner.running()?;
        match self.pause(Op::Trip).await {
            Err(Error::Device(Fault::Status(2 | -2))) => self.pause(Op::Control).await?,
            other => other?,
        }
        let write = Request {
            data: u64::from_le_bytes(thresholds),
            ..Request::new(Op::Threshold, self.id)
        }
        .issue(self.b, self.h)
        .await;
        if write != Err(Error::Gone) {
            self.owner.thaw(self.b, self.h).await?;
        }
        write.map(|_| ())
    }

    /// Start or stop monitoring this zone.
    pub async fn enable(&mut self, on: bool) -> Result<()> {
        self.set(Op::Control, u64::from(on)).await
    }
    /// Enable or disable trip handling independently of zone monitoring.
    pub async fn trips_enabled(&mut self, on: bool) -> Result<()> {
        self.set(Op::Trip, u64::from(on)).await
    }
    /// Supply an emulated temperature, zero to return to live sampling.
    pub async fn emulate(&mut self, celsius: u8) -> Result<()> {
        self.set(Op::Emulate, u64::from(celsius)).await
    }
    /// Fresh temperature, firmware status and the additional probe bytes.
    pub async fn temperature(&mut self) -> Result<Temperature> {
        Ok(Temperature::decode(self.send(Op::Read, 0, 0).await?))
    }
    /// Clear a pending zone interrupt after gathering all needed samples.
    pub async fn acknowledge(&mut self) -> Result<()> {
        self.set(Op::Clear, 0).await
    }
    /// Sample a pending zone then request interrupt clear. A read failure
    /// leaves the interrupt pending for recovery.
    pub async fn service(&mut self) -> Result<Temperature> {
        let sample = self.temperature().await?;
        self.acknowledge().await?;
        Ok(sample)
    }
    /// Count rising transitions at one of the eight trip slots.
    pub async fn trip_count(&mut self, index: u8) -> Result<u64> {
        if index >= 8 {
            return Err(Error::Invalid(Invalid::Trip));
        }
        Ok(self.send(Op::Counter, 0, u64::from(index)).await?.data)
    }
    /// Clear all trip counts in this zone.
    pub async fn reset_counters(&mut self) -> Result<()> {
        self.set(Op::ResetCounters, 0).await
    }
}
