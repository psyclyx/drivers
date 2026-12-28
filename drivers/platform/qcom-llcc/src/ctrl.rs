//! Slice programming and activation.
use crate::{
    Error, Invalid, Result, Unsupported, Wait,
    regs::{self, Status},
    slice::{Flags, Slice, bit, misfit},
};
use hw::{Bound, Diag, Mmio, Reg, Sleep, lifecycle::enter, time::us, wait};

/// Waits. linux: llcc_update_act_ctrl().
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Timeouts {
    /// Each of the two looks at a slice command.
    pub command: Bound,
}
impl Timeouts {
    /// `LLCC_STATUS_READ_DELAY`. Linux reads without a pause. Here 1 us
    /// passes between reads: a zero pause gives an executor nothing to wait
    /// for, and where only sleeps move the clock it never ends.
    pub const LINUX: Self = Self {
        command: Bound::new(us(100), us(1)),
    };
}
/// What the controller programs.
#[derive(Clone, Copy, Debug)]
pub struct Config<'a> {
    /// The chip's slices, see [`crate::table::canoe`].
    pub slices: &'a [Slice],
    /// Waits.
    pub timeouts: Timeouts,
}
/// Register windows of the controller.
#[derive(Clone, Copy, Debug)]
pub struct Windows<M> {
    /// `llcc0_base`: the bank count is only right here.
    pub bank0: M,
    /// `llcc_broadcast_or_base`: writes go to all banks.
    pub any: M,
    /// `llcc_broadcast_and_base`: a bit reads one if all banks have it.
    pub all: M,
}
/// What the hardware says about itself.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Detected {
    /// Major, minor, branch and echo, one byte each.
    pub version: u32,
    /// Banks, one per memory channel group.
    pub banks: u8,
}
/// Lifecycle.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum State {
    /// Nothing written.
    Attached,
    /// Writing the table.
    Programming,
    /// Slices can be switched.
    Running,
    /// `start` again.
    Failed,
}
hw::staged! {
    State {
        Attached => Attached,
        Programming => Configured,
        Running => Running,
        Failed => Failed,
    }
}

#[inline]
fn read(m: &impl Mmio, r: Reg<u32>) -> Result<u32> {
    match m.read(r) {
        u32::MAX => Err(Error::Gone),
        v => Ok(v),
    }
}

/// The owner of the slice table.
pub struct Controller<'a, M> {
    w: Windows<M>,
    cfg: Config<'a>,
    state: State,
    found: Option<Detected>,
    holders: [u8; 64],
}
impl<'a, M: Mmio> Controller<'a, M> {
    /// Attach. Nothing is read or written.
    pub const fn new(w: Windows<M>, cfg: Config<'a>) -> Self {
        Self {
            w,
            cfg,
            state: State::Attached,
            found: None,
            holders: [0; 64],
        }
    }
    /// Lifecycle state.
    pub const fn state(&self) -> State {
        self.state
    }
    /// Version and banks, after `start`.
    pub const fn detected(&self) -> Option<Detected> {
        self.found
    }
    /// The slice of a use. Its id goes into the client's transactions.
    /// linux: llcc_slice_getd.
    pub fn slice(&self, usecase: u16) -> Option<&'a Slice> {
        self.cfg.slices.iter().find(|s| s.usecase == usecase)
    }
    /// Holders of a slice.
    pub fn holders(&self, id: u8) -> u8 {
        self.holders.get(usize::from(id)).copied().unwrap_or(0)
    }

    /// Program the table and switch on what the chip wants on at start.
    /// Slices that clients hold come back on, so it also recovers from a
    /// failed command or a power loss.
    // linux: qcom_llcc_probe, qcom_llcc_cfg_program.
    pub async fn start<H: Sleep + Diag>(&mut self, hal: &H) -> Result<Detected> {
        if let Some(id) = misfit(self.cfg.slices) {
            return Err(Invalid::Group(id).into());
        }
        if !self.cfg.timeouts.command.is_paced() {
            return Err(Invalid::Timing.into());
        }
        enter(hal, &mut self.state, State::Programming);
        let r = self.program(hal).await;
        let next = if r.is_ok() {
            State::Running
        } else {
            State::Failed
        };
        enter(hal, &mut self.state, next);
        r
    }
    async fn program<H: Sleep + Diag>(&mut self, hal: &H) -> Result<Detected> {
        let banks = (read(&self.w.bank0, regs::COMMON_STATUS0)? >> 28) as u8;
        let version = read(&self.w.any, regs::COMMON_HW_INFO)?;
        if version >> 24 != 6 || banks == 0 {
            return Err(Unsupported::Version(version).into());
        }
        let found = Detected { version, banks };
        self.found = Some(found);
        for s in self.cfg.slices {
            self.write_slice(s, banks)?;
            if s.flags.contains(Flags::AT_START) || self.holders(s.id) != 0 {
                self.command(hal, s.id, true).await?;
            }
        }
        Ok(found)
    }
    // linux: _qcom_llcc_cfg_program_v6. The vendor driver writes the whole
    // word of TRP_SID_DIS_CAP_ALLOC and so drops the bits of other slices.
    // Here each slice changes its own bit.
    fn write_slice(&self, s: &Slice, banks: u8) -> Result<()> {
        let at = |r: Reg<u32>| r.at(usize::from(s.id), 0x40);
        let m = &self.w.any;
        m.write(at(regs::TRP_ATTR0), s.reserved_ways);
        m.write(at(regs::TRP_ATTR1), s.bonus_ways);
        m.write(at(regs::TRP_ATTR2), s.attr2());
        m.write(at(regs::TRP_ATTR3), s.lines(banks));
        let (word, mask) = s.bit();
        for (reg, flag) in [
            (regs::TRP_SID_DIS_CAP_ALLOC, Flags::NO_CAP_ALLOC),
            (regs::TRP_WRS_EN, Flags::WRITE),
            (regs::TRP_WRS_CACHEABLE_EN, Flags::WRITE_CACHEABLE),
            (regs::TRP_ALGO_STALE_EN, Flags::STALE),
            (regs::TRP_ALGO_STALE_CAP_EN, Flags::STALE_CAP),
            (regs::TRP_ALGO_MRU0, Flags::MRU_UNCAP),
            (regs::TRP_ALGO_MRU1, Flags::MRU_ROLLOVER),
            (regs::TRP_ALGO_ALLOC0, Flags::ONE_WAY),
            (regs::TRP_ALGO_ALLOC1, Flags::OVERCAP),
            (regs::TRP_ALGO_ALLOC2, Flags::OVERCAP_PRIO),
            (regs::TRP_ALGO_ALLOC3, Flags::VICTIM_PRIO),
        ] {
            let on = s.flags.contains(flag);
            m.modify(reg.at(word, 4), |v| if on { v | mask } else { v & !mask });
        }
        // All 32 bits of those words may be set, so they cannot tell a
        // missing device. The version can.
        read(m, regs::COMMON_HW_INFO).map(drop)
    }
    // linux: llcc_update_act_ctrl.
    async fn command<H: Sleep + Diag>(&self, hal: &H, id: u8, on: bool) -> Result<()> {
        let n = usize::from(id);
        let ctrl = regs::TRP_ACT_CTRL.at(n, 0x1000);
        let status = regs::TRP_STATUS.at(n, 0x1000);
        let (opcode, old) = if on {
            (regs::ACT_CTRL_OPCODE_ACTIVATE, Status::INACTIVE)
        } else {
            (regs::ACT_CTRL_OPCODE_DEACTIVATE, Status::ACTIVE)
        };
        let any = &self.w.any;
        any.write(ctrl, opcode | regs::ACT_CTRL_ACT_TRIG);
        any.write(ctrl, opcode);
        let bound = self.cfg.timeouts.command;
        let done = Status::COMPLETE;
        wait::bit(hal, Wait::Complete, &self.w.all, status, done, true, bound).await?;
        wait::bit(hal, Wait::Settled, any, status, old, false, bound).await?;
        any.write(regs::TRP_ACT_CLEAR.at(n, 0x1000), 1);
        Ok(())
    }
    fn known(&self, id: u8) -> Result<&'a Slice> {
        if self.state != State::Running {
            return Err(Invalid::State.into());
        }
        self.cfg
            .slices
            .iter()
            .find(|s| s.id == id)
            .ok_or(Invalid::Slice(id).into())
    }
    /// Add a holder. The first one switches the slice on. After an error,
    /// or if the future is dropped, the caller holds nothing and can retry.
    pub async fn activate<H: Sleep + Diag>(&mut self, hal: &H, id: u8) -> Result<()> {
        let s = self.known(id)?;
        let held = self.holders(id);
        if held == u8::MAX {
            return Err(Invalid::Holders(id).into());
        }
        if held == 0 && !s.flags.contains(Flags::AT_START) {
            self.command(hal, id, true).await?;
        }
        self.holders[usize::from(id)] = held + 1;
        Ok(())
    }
    /// Remove a holder. The last one switches the slice off, except if the
    /// chip has it on from the start. After an error the caller still
    /// holds it.
    pub async fn deactivate<H: Sleep + Diag>(&mut self, hal: &H, id: u8) -> Result<()> {
        let s = self.known(id)?;
        let held = self.holders(id);
        if held == 0 {
            return Err(Invalid::Inactive(id).into());
        }
        if held == 1 && !s.flags.contains(Flags::AT_START) {
            self.command(hal, id, false).await?;
        }
        self.holders[usize::from(id)] = held - 1;
        Ok(())
    }
    fn staling(&self, id: u8, mask: u32, value: u32) -> Result<()> {
        self.known(id)?;
        let r = regs::TRP_STAL_ATTR1.at(usize::from(id), 0x1000);
        let old = read(&self.w.any, r)?;
        self.w.any.write(r, (old & !mask) | value);
        Ok(())
    }
    /// Lines get stale by capacity, as after reset.
    /// linux: llcc_staling_conf_capacity.
    pub fn stale_by_capacity(&mut self, id: u8) -> Result<()> {
        self.staling(id, regs::STALING_ENABLE_MASK, 0)
    }
    /// Lines get stale `distance` frames after their own, up to 7. With
    /// `discard` they are dropped and not written back, which is only right
    /// for data that nobody reads again. linux: llcc_staling_conf_notify.
    pub fn stale_by_frames(&mut self, id: u8, distance: u8, discard: bool) -> Result<()> {
        if distance > 7 {
            return Err(Invalid::Distance(distance).into());
        }
        self.staling(
            id,
            regs::STALING_ENABLE_MASK | (7 << regs::FRAME_DISTANCE_SHIFT),
            1 | u32::from(discard) << 12 | u32::from(distance) << regs::FRAME_DISTANCE_SHIFT,
        )
    }
    /// One frame of this slice is over.
    /// linux: llcc_notif_staling_inc_counter.
    pub fn frame_done(&mut self, id: u8) -> Result<()> {
        self.known(id)?;
        let r = regs::TRP_STAL_ATTR0.at(usize::from(id), 0x1000);
        let old = read(&self.w.any, r)?;
        self.w.any.write(r, old | 1);
        // The bit clears itself. The read makes the write arrive.
        read(&self.w.any, r).map(drop)
    }
    /// If the write cache of a slice is on, in all banks.
    pub fn writes_back(&self, id: u8) -> Result<bool> {
        self.known(id)?;
        let (word, mask) = bit(id);
        Ok(self.w.all.read(regs::TRP_WRS_EN.at(word, 4)) & mask != 0)
    }
}
