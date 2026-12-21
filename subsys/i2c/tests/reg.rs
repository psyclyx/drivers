//! Raw indexed transfers through an I²C adapter.
use hw::{NopHal, hal::block_on};
use i2c::{Addr, BusError, Client, ErrorKind, I2c};
use i2c_model::{Eeprom, SimI2c, TargetBus};
use proptest::prelude::*;

proptest! {
    #[test]
    fn registers(reg in 0..=254u8,word in any::<u16>(),mask in any::<u16>(),val in any::<u16>()){
        let h=NopHal::new();
        let a=Addr::new(0x21);
        let c=Client::new(a);
        let mut b=SimI2c::new(TargetBus::new().with(a,Eeprom::from_fn(|i|i)));
        block_on(async {
            c.write_reg16_le(&mut b,&h,reg,word).await.unwrap();
            let [lo,hi]=word.to_le_bytes();
            assert_eq!(c.read_reg8(&mut b,&h,reg).await.unwrap(),lo);
            assert_eq!(c.read_reg8(&mut b,&h,reg+1).await.unwrap(),hi);
            let x=(word & !mask)|(val&mask);
            assert_eq!(c.update_reg16_le(&mut b,&h,reg,mask,val).await.unwrap(),x);
            assert_eq!(c.read_reg16_le(&mut b,&h,reg).await.unwrap(),x);
            c.write_reg8(&mut b,&h,reg,lo).await.unwrap();
            let y=c.update_reg8(&mut b,&h,reg,mask as u8,val as u8).await.unwrap();
            assert_eq!(y,x as u8);
            assert_eq!(c.read_reg16_le(&mut b,&h,reg).await.unwrap(),x);
            b.write_masked8(&h,a,reg,mask as u8,!(val as u8)).await.unwrap();
            assert_eq!(c.read_reg8(&mut b,&h,reg).await.unwrap(), y ^ mask as u8);
            b.vanish();
            assert_eq!(c.update_reg8(&mut b,&h,reg,0xff,0).await.unwrap_err().bus_kind(),ErrorKind::Gone);
        },||panic!("unexpected pending"));
    }
}
