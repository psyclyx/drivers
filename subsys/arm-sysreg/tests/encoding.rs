//! Bit packing, aliases and full-width payloads.
use arm_sysreg::Register;
use arm_sysreg_model::{DATA_HI, DATA_LO, EXECUTE, Exchange, STATUS, WRITE};
use proptest::prelude::*;
proptest! {
    #[test]
    fn encoding(op1 in 0..12u16,n in 0..23u16,m in 0..23u16,op2 in 0..12u16){
        let reg=Register::s3(op1,n,m,op2);
        let expected=(op1<8&&n<16&&m<16&&op2<8).then(||0xc000+op1*2048+n*128+m*8+op2);
        prop_assert_eq!(reg.map(Register::encoding),expected);
        prop_assert_eq!(Register::s2(op1,n,m,op2).map(Register::encoding),expected.map(|v|v-0x4000));
    }
    #[test]
    fn transfer(data in any::<u64>()){
        let mut e=Exchange::default();
        let cmd=WRITE|0xc000;
        prop_assert_eq!(e.write(DATA_LO.offset,data as u32),None);
        prop_assert_eq!(e.write(DATA_HI.offset,(data>>32) as u32),None);
        prop_assert_eq!(e.write(EXECUTE.offset,cmd),Some(cmd));
        prop_assert_eq!(e.data,data);
        prop_assert_eq!(e.read(DATA_HI.offset),(data>>32) as u32);
        prop_assert_eq!(e.read(DATA_LO.offset),data as u32);
        prop_assert_eq!(e.read(STATUS.offset),0);
    }
}

#[test]
fn trace_barrier() {
    use arm_sysreg::{TraceSync, trace};
    use arm_sysreg_model::{Port, TSB};
    let p = Port(hw::testing::ZeroMmio);
    assert_eq!(p.tsb_csync(), Ok(()));
    assert_eq!(trace::write(&p, trace::paused(u64::MAX)), Ok(()));
    assert_eq!(trace::TRFCR_EL1.encoding(), 0xc091);
    assert_eq!(
        TSB & (WRITE | arm_sysreg_model::ESB | arm_sysreg_model::ISB | 0xffff),
        0
    );
}
