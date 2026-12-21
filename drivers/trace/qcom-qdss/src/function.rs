//! USB interface descriptors for software QDSS delivery.
//!
//! linux: f_qdss.c, qdss_bind. The software channel (qdss_mdm) has
//! no SuperSpeed bursts. The composite gadget owns enumeration and
//! provides the interface, string and endpoint numbers. Optional
//! control transfers are handled separately from trace data.
use crate::{Invalid, Result, Unsupported};
use usb::{
    Speed,
    wire::ch9::{DIR_IN, EndpointDescriptor, InterfaceDescriptor, SsEndpointCompanion, class},
};

/// Composite function allocation. All endpoint numbers omit direction.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Function {
    /// Data interface number.
    pub interface: u8,
    /// Data interface string index, or zero.
    pub string: u8,
    /// Trace bulk IN number.
    pub endpoint: u8,
    /// Separate bidirectional interface, when configured.
    pub control: Option<Control>,
}

/// Optional control interface.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Control {
    /// Interface number.
    pub interface: u8,
    /// Interface string index, or zero.
    pub string: u8,
    /// Control bulk IN number.
    pub input: u8,
    /// Control bulk OUT number.
    pub output: u8,
}

const INTERFACE: usize = InterfaceDescriptor::SIZE;
const EP: usize = EndpointDescriptor::SIZE;
/// Required space for a SuperSpeed function with both interfaces.
pub const MAX_BYTES: usize = 2 * INTERFACE + 3 * (EP + SsEndpointCompanion::SIZE);

fn interface(number: u8, string: u8, endpoints: u8) -> [u8; INTERFACE] {
    InterfaceDescriptor {
        interface_number: number,
        alternate_setting: 0,
        num_endpoints: endpoints,
        class: class::VENDOR_SPEC,
        sub_class: 0xff,
        protocol: 0x70,
        interface: string,
    }
    .to_bytes()
}

fn endpoint(out: &mut [u8], ep: EndpointDescriptor) {
    out[..EP].copy_from_slice(&ep.to_bytes());
    if out.len() > EP {
        out[EP..].copy_from_slice(&SsEndpointCompanion::default().to_bytes());
    }
}

impl Function {
    /// Validate the assignment and return the data endpoint.
    pub fn data(self, speed: Speed) -> Result<EndpointDescriptor> {
        if !(1..=15).contains(&self.endpoint)
            || self.control.is_some_and(|ctrl| {
                !(1..=15).contains(&ctrl.input)
                    || !(1..=15).contains(&ctrl.output)
                    || ctrl.input == self.endpoint
                    || ctrl.interface == self.interface
            })
        {
            return Err(Invalid::Function.into());
        }
        EndpointDescriptor::bulk(speed, DIR_IN | self.endpoint).ok_or(Unsupported::LowSpeed.into())
    }

    /// Encode the interfaces and endpoints. On failure leave the
    /// destination untouched. Returns the number of bytes written.
    pub fn descriptors(self, speed: Speed, out: &mut [u8]) -> Result<usize> {
        let data = self.data(speed)?;
        let stride = if speed.is_superspeed() {
            EP + SsEndpointCompanion::SIZE
        } else {
            EP
        };
        let first = INTERFACE + stride;
        let size = if self.control.is_some() {
            first + INTERFACE + 2 * stride
        } else {
            first
        };
        let dst = out.get_mut(..size).ok_or(Invalid::Output)?;
        dst[..INTERFACE].copy_from_slice(&interface(self.interface, self.string, 1));
        endpoint(&mut dst[INTERFACE..first], data);
        if let Some(ctrl) = self.control {
            let (head, eps) = dst[first..].split_at_mut(INTERFACE);
            head.copy_from_slice(&interface(ctrl.interface, ctrl.string, 2));
            endpoint(
                &mut eps[..stride],
                EndpointDescriptor {
                    address: DIR_IN | ctrl.input,
                    ..data
                },
            );
            endpoint(
                &mut eps[stride..],
                EndpointDescriptor {
                    address: ctrl.output,
                    ..data
                },
            );
        }
        Ok(size)
    }
}
