//! Controls against the model camera (`uvc_ctrl.c`): the `GET_INFO`
//! round at init, GET_CUR/MIN/MAX/RES/DEF and SET_CUR, range errors
//! reported through `VC_REQUEST_ERROR_CODE_CONTROL`, short replies,
//! extension unit controls (GET_LEN + GET_INFO on first use), and the
//! status endpoint (control change, button).

#![allow(clippy::many_single_char_names)]

mod common;

use common::*;
use usb::host::HostController;
use uvc::wire::request::{Query, RequestError, cap, ct, pu};
use uvc::wire::status::{Attribute, Status};
use uvc::{ControlFlags, ControlValue, Error, Fault, Invalid, StatusPipe};
use uvc_model::{CAMERA_ID, EXTENSION_ID, Fault as CamFault, ModelConfig, PROCESSING_ID};

#[test]
fn get_set_and_range() {
    let mut w = camera_world(ModelConfig::new());
    let (mut cam, _s) = bring_up(&mut w);
    let sim = w.sim.clone();
    // GET_INFO said GET|SET|AUTOUPDATE for exposure.
    let i = cam
        .controls()
        .find(CAMERA_ID, ct::EXPOSURE_TIME_ABSOLUTE)
        .unwrap();
    let f = cam.controls().all()[i].flags;
    assert!(f.contains(ControlFlags::AUTO_UPDATE) && f.contains(ControlFlags::SET_CUR));
    let v = sim
        .run(cam.get(&mut w.bus(), PROCESSING_ID, pu::CONTRAST, Query::GetCur))
        .unwrap();
    assert_eq!(v.as_i32(), 32);
    sim.run(cam.set(
        &mut w.bus(),
        PROCESSING_ID,
        pu::BRIGHTNESS,
        &ControlValue::from_bytes(&(-10i16).to_le_bytes()).unwrap(),
    ))
    .unwrap();
    let v = sim
        .run(cam.get(&mut w.bus(), PROCESSING_ID, pu::BRIGHTNESS, Query::GetCur))
        .unwrap();
    assert_eq!(v.as_i32(), -10);
    let r = sim
        .run(cam.range(&mut w.bus(), PROCESSING_ID, pu::BRIGHTNESS))
        .unwrap();
    assert_eq!(
        (
            r.min.unwrap().as_i32(),
            r.max.unwrap().as_i32(),
            r.res.unwrap().as_i32(),
            r.def.unwrap().as_i32()
        ),
        (-64, 64, 1, 0)
    );
    // Power-line frequency: Linux's table has no GET_MIN/MAX for it.
    let r = sim
        .run(cam.range(&mut w.bus(), PROCESSING_ID, pu::POWER_LINE_FREQUENCY))
        .unwrap();
    assert!(r.min.is_none() && r.def.is_some());
    let e = sim
        .run(cam.get(
            &mut w.bus(),
            PROCESSING_ID,
            pu::POWER_LINE_FREQUENCY,
            Query::GetMax,
        ))
        .unwrap_err();
    assert!(matches!(
        e,
        Error::Invalid(Invalid::Request {
            query: Query::GetMax,
            ..
        })
    ));
}

#[test]
fn errors_short_replies_and_unknown_controls() {
    let mut w = camera_world(ModelConfig::new());
    let (mut cam, _s) = bring_up(&mut w);
    let sim = w.sim.clone();
    // Out of range: the device stalls, the error code says why.
    let e = sim
        .run(cam.set(
            &mut w.bus(),
            CAMERA_ID,
            ct::ZOOM_ABSOLUTE,
            &ControlValue::from_le(9999, 2),
        ))
        .unwrap_err();
    assert!(
        matches!(
            e,
            Error::Device(Fault::Request {
                error: RequestError::OutOfRange,
                ..
            })
        ),
        "{e:?}"
    );
    // Wrong size.
    let e = sim
        .run(cam.set(
            &mut w.bus(),
            CAMERA_ID,
            ct::ZOOM_ABSOLUTE,
            &ControlValue::from_le(200, 4),
        ))
        .unwrap_err();
    assert!(matches!(
        e,
        Error::Invalid(Invalid::ValueSize { need: 2, have: 4 })
    ));
    // A one-byte reply to a two-byte GET_CUR is zero-filled.
    sim.run(cam.set(
        &mut w.bus(),
        CAMERA_ID,
        ct::ZOOM_ABSOLUTE,
        &ControlValue::from_le(0x1f4, 2),
    ))
    .unwrap();
    w.camera(|c| c.inject(CamFault::ShortReply));
    let v = sim
        .run(cam.get(&mut w.bus(), CAMERA_ID, ct::ZOOM_ABSOLUTE, Query::GetCur))
        .unwrap();
    assert_eq!(v.bytes(), [0xf4, 0]);
    assert!(cam.detected().short_control_reply);
    // A control the chain does not have.
    let e = sim
        .run(cam.get(&mut w.bus(), PROCESSING_ID, pu::HUE, Query::GetCur))
        .unwrap_err();
    assert!(matches!(e, Error::Invalid(Invalid::NoControl { .. })));
}

#[test]
fn extension_unit_controls() {
    let mut w = camera_world(ModelConfig::new());
    let (mut cam, _s) = bring_up(&mut w);
    let sim = w.sim.clone();
    let v = sim
        .run(cam.get(&mut w.bus(), EXTENSION_ID, 1, Query::GetCur))
        .unwrap();
    assert_eq!(v.as_u32(), 0x1234);
    let i = cam.controls().find(EXTENSION_ID, 1).unwrap();
    let c = cam.controls().all()[i];
    assert!(c.initialized && c.size == 4);
    assert!(c.flags.contains(ControlFlags::SET_CUR) && c.flags.contains(ControlFlags::GET_RES));
    let lens = w.camera(|c| {
        c.requests
            .iter()
            .filter(|r| r.unit == EXTENSION_ID && r.query == Query::GetLen)
            .count()
    });
    assert_eq!(lens, 1);
    sim.run(cam.set(
        &mut w.bus(),
        EXTENSION_ID,
        1,
        &ControlValue::from_le(0xbeef, 4),
    ))
    .unwrap();
    assert_eq!(
        w.camera(|c| c.control_mut(EXTENSION_ID, 1).unwrap().cur),
        0xbeef
    );
    // Selector 2 is read-only: GET_INFO said GET only.
    let e = sim
        .run(cam.set(&mut w.bus(), EXTENSION_ID, 2, &ControlValue::from_le(1, 2)))
        .unwrap_err();
    assert!(matches!(
        e,
        Error::Invalid(Invalid::Request {
            query: Query::SetCur,
            ..
        })
    ));
    let r = sim.run(cam.range(&mut w.bus(), EXTENSION_ID, 2)).unwrap();
    assert_eq!(r.max.unwrap().as_u32(), 1000);
    let _ = cap::GET;
}

#[test]
fn status_endpoint_events() {
    let mut w = camera_world(ModelConfig::new());
    let (cam, _s) = bring_up(&mut w);
    let sim = w.sim.clone();
    let ep = cam.function().status.unwrap();
    let mut pipe = StatusPipe::new(&ep, w.dev().handle, w.alloc(16)).unwrap();
    pipe.submit(&mut w.host, &sim).unwrap();
    w.camera(|c| {
        c.push_control_status(PROCESSING_ID, pu::BRIGHTNESS, 0, &5u16.to_le_bytes());
        c.push_button(true);
    });
    let mut got = Vec::new();
    for _ in 0..40 {
        w.advance(UFRAME * 8);
        w.host.poll(&sim);
        while let Some(c) = w.host.take_completion(w.dev().handle, pipe.endpoint()) {
            let o = pipe.complete(&mut w.host, &sim, &c).unwrap();
            assert_eq!(o.stopped, None);
            got.extend(o.status);
        }
    }
    assert_eq!(got.len(), 2);
    let ev = cam.control_event(&got[0]).unwrap();
    let c = cam.controls().all()[ev.control];
    assert_eq!(
        (c.entity, c.selector, ev.attribute, ev.value.as_u32()),
        (PROCESSING_ID, pu::BRIGHTNESS, Attribute::Value, 5)
    );
    assert_eq!(
        got[1],
        Status::Button {
            interface: 1,
            pressed: true
        }
    );
    assert!(cam.control_event(&got[1]).is_none());
    assert!(pipe.in_flight());
    sim.run(pipe.stop(&mut w.host, &sim, fast().cancel))
        .unwrap();
    assert!(!pipe.in_flight());
}
