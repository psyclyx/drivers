//! QSEOS manager (service 1), listeners (service 2) and application
//! owner calls. linux: qseecom_scm_call and qseecom_scm.h.
use crate::SignedImage;
use hw::BusAddr;
use qtee::app::{Layout, TABLE_BYTES};
use scm::{
    Arg::{ReadWrite, Value},
    Command, Request,
};

const fn os(svc: u8, id: u8) -> Command {
    Command::new(50, svc, id).unwrap()
}
pub(super) const REGISTER_SESSION: Command = os(2, 6);
pub(super) const fn lookup(base: BusAddr, bytes: u32) -> Request {
    Request::new(os(1, 3), [ReadWrite(base), Value(bytes as u64)])
}
pub(super) const fn authenticate(image: SignedImage) -> Request {
    Request::new(
        os(1, 1),
        [
            Value(image.metadata as u64),
            Value(image.region.size),
            Value(image.region.base),
        ],
    )
}
pub(super) const fn shutdown(id: u32) -> Request {
    Request::new(os(1, 2), [Value(id as u64)])
}
pub(super) const fn send(
    id: u32,
    base: BusAddr,
    output: BusAddr,
    layout: Layout,
    table: Option<BusAddr>,
) -> Request {
    let app = Value(id as u64);
    let input = ReadWrite(base);
    let request = Value(layout.request().size as u64);
    let output = ReadWrite(output);
    let response = Value(layout.response().size as u64);
    match table {
        Some(t) => Request::new(
            Command::new(48, 0, 6).unwrap(),
            [
                app,
                input,
                request,
                output,
                response,
                ReadWrite(t),
                Value(TABLE_BYTES as u64),
            ],
        ),
        None => Request::new(
            Command::new(48, 0, 1).unwrap(),
            [app, input, request, output, response],
        ),
    }
}
pub(super) const fn register(session: bool, id: u32, base: BusAddr, len: u32) -> Request {
    Request::new(
        if session { REGISTER_SESSION } else { os(2, 1) },
        [Value(id as u64), ReadWrite(base), Value(len as u64)],
    )
}
pub(super) const fn deregister(id: u32) -> Request {
    Request::new(os(2, 2), [Value(id as u64)])
}
pub(super) const fn answer(id: u32, success: bool, table: Option<BusAddr>) -> Request {
    let listener = Value(id as u64);
    let result = Value(if success { 0 } else { u32::MAX as u64 });
    match table {
        Some(t) => Request::new(
            os(2, 5),
            [listener, result, ReadWrite(t), Value(TABLE_BYTES as u64)],
        ),
        None => Request::new(os(2, 3), [listener, result]),
    }
}
pub(super) const fn resume(session: bool, id: u32) -> Request {
    Request::new(os(2, if session { 7 } else { 4 }), [Value(id as u64)])
}
