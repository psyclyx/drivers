//! Optional log ring and scheduler priority services.
//! linux: trusty-log.c, trusty-sched-share.c and their wire headers.
use crate::{Error, Fault, Invalid, Result, Unsupported};
use hw::{Barrier, DmaBuffer, Fence, Hal, lifecycle::enter};
use trusty::{Id, Request, Service, Transfer, Trusty, pages};
const HEADER: usize = 12;
const CPU: usize = 8;
/// Service registered by this allocation.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Role {
    /// Single-producer byte ring, independent consumer positions.
    Log,
    /// Priority table for the supplied number of CPU IDs.
    Scheduler(u32),
}
impl Role {
    fn request(self, api: u32, id: Id, register: bool, size: u32) -> Request {
        let (op, handle) = match self {
            Self::Log => (
                if register {
                    Service::LogAdd
                } else {
                    Service::LogRemove
                },
                id.compat(api),
            ),
            Self::Scheduler(_) => (
                if register {
                    Service::Schedule
                } else {
                    Service::Unschedule
                },
                id,
            ),
        };
        Request::memory(op, handle, if register { size } else { 0 })
    }
}
/// Priority conversion, linux: map_trusty_prio_to_linux_nice.
pub const fn nice(priority: u32) -> i8 {
    match priority {
        1 => 10,
        3 => -20,
        _ => 0,
    }
}
/// Host priority reported to the secure scheduler.
pub const fn priority(nice: i8) -> u32 {
    if nice >= 10 {
        1
    } else if nice <= -20 {
        3
    } else {
        2
    }
}
/// Position for one independent log consumer. `get` wraps at 2^32.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Cursor {
    /// Next byte to read.
    pub get: u32,
}
impl Cursor {
    /// Return the first available byte when the producer overtook the reader.
    #[inline]
    pub const fn overrun(self, alloc: u32, size: u32) -> Option<u32> {
        if alloc.wrapping_sub(self.get) > size {
            Some(alloc.wrapping_sub(size))
        } else {
            None
        }
    }
}
/// Controller lifecycle.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub enum State {
    /// Private pages.
    Attached,
    /// Discovering the log version.
    Negotiating,
    /// Grant established, service start in progress.
    Registering,
    /// Firmware may be accessing the area.
    Running,
    /// Service removal requested.
    Removing,
    /// Service has released the area.
    Reclaim,
    /// Grant released.
    Stopped,
}
hw::staged! {
    State {
        Attached => Attached,
        Negotiating => Handoff,
        Registering => Configured,
        Running => Running,
        Removing => Configured,
        Reclaim => Configured,
        Stopped => Stopped,
    }
}
/// A page-aligned coherent allocation, physically contiguous.
pub struct Shared<D> {
    buf: D,
    role: Role,
    id: Option<Id>,
    state: State,
}
impl<D: DmaBuffer> Shared<D> {
    /// Bind one coherent allocation.
    pub const fn new(buf: D, role: Role) -> Self {
        Self {
            buf,
            role,
            id: None,
            state: State::Attached,
        }
    }
    /// Registration state.
    pub const fn state(&self) -> State {
        self.state
    }
    /// Live grant, including registration and teardown.
    pub const fn id(&self) -> Option<Id> {
        self.id
    }
    /// Recover the allocation after `stop` or external reset.
    pub fn into_buffer(self) -> D {
        self.buf
    }
    fn prepare(&mut self) -> Result<()> {
        let len = self.buf.len();
        self.buf.zero(0, len);
        if let Role::Scheduler(cpus) = self.role {
            if cpus == 0 || (cpus as usize) > (len - HEADER) / CPU {
                return Err(Error::Invalid(Invalid::Cpu));
            }
            self.buf.write_u32_le(0, HEADER as u32);
            self.buf.write_u32_le(4, cpus);
            self.buf.write_u32_le(8, CPU as u32);
            for i in 0..cpus as usize {
                self.buf.write_u32_le(HEADER + i * CPU + 4, priority(0));
            }
        }
        self.buf.sync_for_device(0, len);
        Ok(())
    }
    /// Register or resume registration. A rejected request leaves the
    /// grant in [`State::Reclaim`], where [`Self::stop`] can recover it.
    pub async fn start<H: Hal + ?Sized>(
        &mut self,
        t: &mut impl Trusty<Error = Error>,
        h: &H,
    ) -> Result<()> {
        if !matches!(
            self.state,
            State::Attached | State::Stopped | State::Negotiating | State::Registering
        ) {
            return Err(Error::Invalid(Invalid::State));
        }
        let region = pages(&self.buf).ok_or(Error::Invalid(Invalid::Buffer))?;
        if self.id.is_none() {
            if self.role == Role::Log {
                enter(h, &mut self.state, State::Negotiating);
                let v = t
                    .call(
                        h,
                        Request {
                            service: Service::LogVersion,
                            args: [1, 0, 0],
                        },
                    )
                    .await?;
                if v != 1 {
                    enter(h, &mut self.state, State::Stopped);
                    return Err(Error::Unsupported(Unsupported::Log(v)));
                }
            }
            self.prepare()?;
            self.id = Some(t.share(h, &region, Transfer::SHARED)?);
            enter(h, &mut self.state, State::Registering);
        }
        let id = self.id.ok_or(Error::Invalid(Invalid::Handle))?;
        let r = self.role.request(t.api(), id, true, region[0].len);
        let status = t.call(h, r).await?;
        if status != 0 {
            enter(h, &mut self.state, State::Reclaim);
            return Err(Error::Device(Fault::Service(status)));
        }
        enter(h, &mut self.state, State::Running);
        Ok(())
    }
    /// Unregister before reclaim, retrying only the failed or cancelled step.
    pub async fn stop<H: Hal + ?Sized>(
        &mut self,
        t: &mut impl Trusty<Error = Error>,
        h: &H,
    ) -> Result<()> {
        let id = self.id.ok_or(Error::Invalid(Invalid::State))?;
        if matches!(self.state, State::Running | State::Removing) {
            let r = self.role.request(t.api(), id, false, 0);
            enter(h, &mut self.state, State::Removing);
            let status = t.call(h, r).await?;
            if status != 0 {
                return Err(Error::Device(Fault::Service(status)));
            }
            enter(h, &mut self.state, State::Reclaim);
        }
        if self.state != State::Reclaim {
            return Err(Error::Invalid(Invalid::State));
        }
        t.reclaim(h, id)?;
        self.buf.sync_for_cpu(0, self.buf.len());
        self.id = None;
        enter(h, &mut self.state, State::Stopped);
        Ok(())
    }
    fn cpu(&self, cpu: u32) -> Result<usize> {
        if self.state != State::Running {
            return Err(Error::Invalid(Invalid::State));
        }
        let Role::Scheduler(n) = self.role else {
            return Err(Error::Invalid(Invalid::State));
        };
        if cpu >= n {
            return Err(Error::Invalid(Invalid::Cpu));
        }
        Ok(HEADER + cpu as usize * CPU)
    }
    /// Requested shadow priority for a NOP worker.
    #[inline]
    pub fn requested(&self, h: &(impl Barrier + ?Sized), cpu: u32) -> Result<i8> {
        let off = self.cpu(cpu)? + 4;
        self.buf.sync_for_cpu(off, 4);
        h.fence(Fence::DmaRead);
        Ok(nice(self.buf.read_u32_le(off)))
    }
    /// Publish actual scheduling priority.
    #[inline]
    pub fn report(&mut self, h: &(impl Barrier + ?Sized), cpu: u32, value: i8) -> Result<()> {
        let off = self.cpu(cpu)?;
        self.buf.write_u32_le(off, priority(value));
        self.buf.sync_for_device(off, 4);
        h.fence(Fence::DmaWrite);
        Ok(())
    }
    /// Read one line or the available prefix. On [`Fault::Overrun`] the
    /// cursor seeks to the first surviving byte and the output is discarded.
    /// linux: trusty_log_show samples the reservation cursor after copying.
    #[inline]
    pub fn read_line(
        &self,
        h: &(impl Barrier + ?Sized),
        cursor: &mut Cursor,
        out: &mut [u8],
    ) -> Result<usize> {
        if self.state != State::Running || self.role != Role::Log {
            return Err(Error::Invalid(Invalid::State));
        }
        let d = &self.buf;
        d.sync_for_cpu(4, 8);
        let put = d.read_u32_le(4);
        h.fence(Fence::DmaRead);
        let size = d.read_u32_le(8);
        if !size.is_power_of_two() || size as usize > d.len() - HEADER {
            return Err(Error::Device(Fault::Protocol));
        }
        let max = out
            .len()
            .min(put.wrapping_sub(cursor.get).min(size) as usize);
        let mut count = 0;
        let mut pos = cursor.get;
        while count < max {
            let off = pos & (size - 1);
            let len = (max - count).min((size - off) as usize);
            let dst = &mut out[count..count + len];
            d.sync_for_cpu(HEADER + off as usize, len);
            d.read_bytes(HEADER + off as usize, dst);
            let used = dst.iter().position(|c| *c == b'\n').map_or(len, |i| i + 1);
            pos = pos.wrapping_add(used as u32);
            count += used;
            if dst[used - 1] == b'\n' {
                break;
            }
        }
        h.fence(Fence::DmaRead);
        d.sync_for_cpu(0, 4);
        let alloc = d.read_u32_le(0);
        if let Some(next) = cursor.overrun(alloc, size) {
            cursor.get = next;
            out[..count].fill(0);
            return Err(Error::Device(Fault::Overrun));
        }
        if put.wrapping_sub(cursor.get) > alloc.wrapping_sub(cursor.get) {
            out[..count].fill(0);
            return Err(Error::Device(Fault::Protocol));
        }
        cursor.get = pos;
        Ok(count)
    }
}
