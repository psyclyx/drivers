//! linux: process_kernel_obj, process_mem_obj, process_tzcb_req,
//! qcomtee_primordial_obj_dispatch and qcomtee_cb_object_invoke.
use crate::{
    Controller, Event, Handle, Result, State,
    error::{STATE, input, message},
    wire::Tx,
};
use hw::{Diag, DmaBuffer, Hal, lifecycle::enter, time::ms};
use qtee::{Class, Counts, Mapping, Object, Operation, Status};
use scm::Scm;

impl<D: DmaBuffer> Controller<'_, D> {
    fn queue(&mut self, h: &(impl Diag + ?Sized)) {
        self.tx = Tx::Callback;
        self.event = None;
        enter(h, &mut self.state, State::Prepared);
    }
    fn status(&mut self, h: &(impl Diag + ?Sized), code: Status) -> Result<()> {
        self.data.answer(code, &[], &[])?;
        self.queue(h);
        Ok(())
    }
    fn map(&mut self, h: &(impl Diag + ?Sized)) -> Result<()> {
        let cb = self.data.callback()?;
        if cb.header().counts != Counts::packed(0x1110) {
            return self.status(h, Status::INVALID);
        }
        if (cb.buffer(Class::Output, 0).map_err(message)?.size as usize) < Mapping::BYTES {
            return self.status(h, Status::SIZE_OUT);
        }
        let id = cb.object(Class::Object, 0).map_err(message)?;
        let Ok((mapped, region)) = self.table.map(id) else {
            return self.status(h, Status::BAD_OBJECT);
        };
        self.data
            .answer(Status::OK, &[&region.encode().map_err(message)?], &[mapped])?;
        self.queue(h);
        Ok(())
    }
    fn sleep(&mut self, h: &(impl Hal + ?Sized)) -> Result<()> {
        let cb = self.data.callback()?;
        if self.cfg.timeouts.sleep.is_zero()
            || cb.header().counts != Counts::packed(1)
            || cb.buffer(Class::Input, 0).map_err(message)?.size != 4
        {
            return self.status(h, Status::INVALID);
        }
        let mut bytes = [0; 4];
        self.data.read(Class::Input, 0, &mut bytes)?;
        let duration = ms(u64::from(u32::from_le_bytes(bytes)));
        if duration > self.cfg.timeouts.sleep {
            return self.status(h, Status::TIMEOUT);
        }
        self.wake = Some(h.now().saturating_add(duration));
        self.status(h, Status::OK)
    }
    pub(super) fn dispatch(&mut self, h: &(impl Hal + ?Sized)) -> Result<()> {
        let cb = self.data.callback()?;
        let header = cb.header();
        let id = header.object;
        if id == Object::KERNEL {
            return match header.operation {
                Operation::MAP_REGION => self.map(h),
                Operation::SLEEP => self.sleep(h),
                Operation::YIELD if header.counts == Counts::EMPTY => {
                    self.status(h, Status::OK)?;
                    self.event = Some(Event::Yield);
                    Ok(())
                }
                _ => self.status(h, Status::INVALID),
            };
        }
        if header.operation.reference() {
            let update = if header.operation == Operation::RELEASE {
                self.table.release(id)
            } else {
                self.table.retain(id)
            };
            return self.status(
                h,
                if update.is_ok() {
                    Status::OK
                } else {
                    Status::BAD_OBJECT
                },
            );
        }
        let Ok((handle, server)) = self.table.callback(id) else {
            return self.status(h, Status::BAD_OBJECT);
        };
        let Some(method) = self
            .cfg
            .server(server)?
            .methods
            .iter()
            .find(|m| m.operation == header.operation && m.counts == header.counts)
        else {
            return self.status(h, Status::INVALID);
        };
        let extra = method
            .received
            .iter()
            .filter(|x| matches!(x, crate::Received::Remote(_)))
            .count();
        if extra + self.action.ok_or(STATE)?.reserve() > self.table.available() {
            return self.status(h, Status::NO_SLOTS);
        }
        self.objects = self
            .table
            .receive(self.env, cb, Class::Object, method.received)?;
        self.event = Some(Event::Callback {
            handle,
            operation: header.operation,
        });
        enter(h, &mut self.state, State::Callback);
        Ok(())
    }
    fn waiting(&self) -> Result<()> {
        if self.state != State::Callback {
            return Err(STATE);
        }
        Ok(())
    }
    /// Read one input size or requested output capacity of the active callback.
    pub fn callback_size(&self, class: Class, index: usize) -> Result<usize> {
        self.waiting()?;
        Ok(self
            .data
            .callback()?
            .buffer(class, index)
            .map_err(input)?
            .size as usize)
    }
    /// Copy a callback input buffer to trusted private memory.
    pub fn callback_input(&self, index: usize, dst: &mut [u8]) -> Result<usize> {
        self.waiting()?;
        self.data.read(Class::Input, index, dst)
    }
    /// Inspect a reference received by a configured callback method.
    pub fn callback_object(&self, index: usize) -> Result<Option<Handle>> {
        self.waiting()?;
        self.data
            .callback()?
            .header()
            .counts
            .index(Class::Object, index)
            .map_err(input)?;
        Ok(self.objects[index])
    }
    /// Submit a successful response and resume the original invocation.
    /// Invalid counts, sizes or handles leave the callback available.
    pub async fn answer(
        &mut self,
        s: &mut (impl Scm + ?Sized),
        h: &(impl Hal + ?Sized),
        values: &[&[u8]],
        objects: &[Option<Handle>],
    ) -> Result<Event> {
        self.waiting()?;
        let ids = self.table.outgoing(objects)?;
        self.data
            .answer(Status::OK, values, &ids[..objects.len()])?;
        self.table.lend(objects)?;
        self.queue(h);
        self.drive(s, h).await
    }
    /// Return a nonzero callback status and no output values.
    pub async fn reject(
        &mut self,
        s: &mut (impl Scm + ?Sized),
        h: &(impl Hal + ?Sized),
        status: Status,
    ) -> Result<Event> {
        self.waiting()?;
        if status.success() {
            return Err(input(qtee::Error::Result));
        }
        self.status(h, status)?;
        self.drive(s, h).await
    }
}
