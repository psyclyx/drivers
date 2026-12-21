//! linux: cam_cci_data_queue, MSM_CCI_I2C_WRITE_SYNC_BLOCK.
//! Compile every message before arming the hardware sequencer.

use crate::{Command, Controller, Frame, Invalid, Result, State, Unsupported, Width, Write, error};
use hw::{Diag, Sleep, lifecycle::enter};
use i2c::{
    Addr,
    batch::{Sequencer, Write as Message},
};

#[derive(Clone, Copy)]
struct Record {
    data: [u8; 8],
    len: u8,
    delay_us: u32,
}
impl Record {
    const EMPTY: Self = Self {
        data: [0; 8],
        len: 0,
        delay_us: 0,
    };
    fn encode(&mut self, offset: Width, op: Write) -> Result<()> {
        self.delay_us =
            u32::try_from(op.delay.as_nanos().div_ceil(1000)).map_err(|_| Invalid::Interval)?;
        self.len = op.encode(offset, false, &mut self.data)? as u8;
        Ok(())
    }
}

/// Scratch bytes for [`Controller::apply_batch`]. Allow one slot per
/// write and two additional slots when group hold is requested. The
/// adapter checks its separate command queue limit.
pub struct Storage<const N: usize> {
    slots: [Record; N],
}
impl<const N: usize> Storage<N> {
    /// Allocate no resources. Contents need no reset between submissions.
    pub const fn new() -> Self {
        Self {
            slots: [Record::EMPTY; N],
        }
    }

    fn pack(&mut self, offset: Width, frame: Frame<'_>) -> Result<usize> {
        let header = usize::from(frame.hold.is_some());
        if frame.commands.is_empty() {
            return Err(Invalid::Length(0).into());
        }
        let count = frame.commands.len() + 2 * header;
        if count > N {
            return Err(Invalid::Length(count).into());
        }
        if let Some(g) = frame.hold {
            self.slots[0].encode(offset, g.enable)?;
            self.slots[count - 1].encode(offset, g.release)?;
        }
        for (i, cmd) in frame.commands.iter().enumerate() {
            let Command::Write(write) = *cmd else {
                return Err(Unsupported::Sequence(i).into());
            };
            self.slots[i + header].encode(offset, write)?;
        }
        Ok(count)
    }
}
impl<const N: usize> Default for Storage<N> {
    fn default() -> Self {
        Self::new()
    }
}

impl Controller<Addr> {
    /// Apply one write-only frame as a single I²C sequencer submission.
    /// The optional adapter event starts the first write. Every scalar
    /// has its own STOP. Pauses round up to whole microseconds.
    ///
    /// Unsupported operations, stale IDs and queue limits are rejected
    /// before a hold opens. An interrupted submission may have written a
    /// prefix. Recover the adapter, then call [`Self::stop`] to clear any
    /// hold and stop the stream. No whole command is credited without
    /// the sequencer's completion.
    pub async fn apply_batch<B: Sequencer + ?Sized, H: Sleep + Diag + ?Sized, const N: usize>(
        &mut self,
        b: &mut B,
        h: &H,
        frame: Frame<'_>,
        trigger: Option<B::Trigger>,
        storage: &mut Storage<N>,
    ) -> Result<()> {
        self.preflight_frame(frame)?;
        let count = storage.pack(self.cfg.offset, frame)?;
        let mut list = [Message {
            data: &[],
            delay_us: 0,
        }; N];
        for (slot, msg) in storage.slots[..count].iter().zip(&mut list) {
            *msg = Message {
                data: &slot.data[..usize::from(slot.len)],
                delay_us: slot.delay_us,
            };
        }
        let target = self.cfg.target;
        let writes = &list[..count];
        b.check_batch(target, writes, trigger).map_err(error::i2c)?;
        self.applying(h);
        self.hold = frame.hold.map(|gate| (target, gate.release));
        b.batch(h, target, writes, trigger)
            .await
            .map_err(|err| self.fail(h, error::i2c(err)))?;
        self.hold = None;
        self.progress.completed = frame.commands.len();
        self.last_frame = Some(frame.id);
        enter(h, &mut self.state, State::Streaming);
        Ok(())
    }
}
