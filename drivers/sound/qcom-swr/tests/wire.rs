//! Command fields, clock selection and frame controls.
use proptest::prelude::*;
use qcom_swr::{
    Clock,
    regs::{Command, FrameControl, PortControl},
    wire::{command, next_tag, port_control},
};
use soundwire::{Endpoint, Frame, Port, Timing};
#[test]
fn clock_families() {
    for clk in [Clock::Mhz9p6, Clock::Mhz12p288, Clock::Native] {
        let hz = clk as u32;
        for rate in [0, 1, hz / 16, hz / 16 + 1, hz / 2, hz / 2 + 1, hz] {
            let shape = clk.shape(rate).unwrap();
            let bus = clk.bus_hz(rate).unwrap();
            let reg = clk.control(bus, shape, FrameControl(0)).unwrap();
            assert_eq!(reg.0 as u8, shape.encode());
            let frames = reg.get(FrameControl::SSP_PERIOD) + 1;
            assert_eq!(frames * clk.sync_hz() * u32::from(shape.bits()), 2 * bus);
            assert_eq!(bus << reg.get(FrameControl::CLK_DIV), hz);
        }
        assert!(clk.bus_hz(hz + 1).is_err());
        assert!(
            clk.control(0, Frame::new(64, 2).unwrap(), FrameControl(0))
                .is_err()
        );
    }
    assert!(
        Clock::Native
            .control(9_600_000, Frame::new(64, 2).unwrap(), FrameControl(0))
            .is_err()
    );
}
#[test]
fn invalid_commands() {
    for dev in [0, 12, 13, 14, 16, u8::MAX] {
        assert!(command(dev, 0, 1, Some(7)).is_err());
    }
    assert!(command(15, 1, 15, None).is_err());
    assert!(command(1, 0, 15, Some(7)).is_err());
    assert_eq!(command(15, 0x70, 15, Some(15)), Ok(Command(0x0fff_0070)));
}
proptest! {
 #[test]
 fn command_fields(dev in 1u8..12,tag in 0u8..15,reg in any::<u16>(),value in prop::option::of(any::<u8>())){
 let c=command(dev,reg,tag,value).unwrap();
 prop_assert_eq!(c.0.to_le_bytes(),[reg as u8,(reg>>8)as u8,dev<<4|tag,value.unwrap_or(1)]);
 prop_assert_eq!(next_tag(tag),(tag+1)%15);
 }
 #[test]
 fn packed_ports(interval in 1u32..=65536,off1 in any::<u8>(),off2 in any::<u8>(),channels in any::<u8>()){
 let t=Timing{full:true,offset2:Some(off2),..Timing::new(interval,off1)};
 let endpoint=Endpoint{port:Port::new(1).unwrap(),channels,timing:t};
 let control=port_control(endpoint).unwrap();
 prop_assert_eq!(control.0.to_le_bytes(),[(interval-1)as u8,off1,off2,channels]);
 prop_assert_eq!(control.get(PortControl::EN_CHAN),u32::from(channels));
 }
 #[test]
 fn arbitrary_frame_clock(hz in any::<u32>(),shape in any::<u8>(),old in any::<u32>()){
 if let Some(frame)=Frame::decode(shape)&&let Ok(ctl)=Clock::Mhz12p288.control(hz,frame,FrameControl(old)){
 prop_assert_eq!(ctl.0&0xff00_f800,old&0xff00_f800);
 prop_assert_eq!(hz<<ctl.get(FrameControl::CLK_DIV),12_288_000);
 }
 }
}
