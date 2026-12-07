use quat_automotive::can::CanFrame;
use quat_automotive::can::CanId;
use quat_automotive::can_fd::CanFdFrame;
use quat_automotive::hal_driver::CanHalDevice;
use quat_automotive::hal_driver::LoopbackCanHal;
use quat_automotive::quad::Quad;
use quat_automotive::quad::QuadArray;

fn main() {
    println!("=== Example 3: CAN-FD Quaternary Packing & Windows Loopback HAL ===");

    let mut quads = QuadArray::<16>::new(Quad::Q01);
    quads.set(0, Quad::Q00).expect("set quad 0");
    quads.set(1, Quad::Q11).expect("set quad 1");
    quads.set(12, Quad::Q10).expect("set quad 12");

    let mut fd_frame = CanFdFrame::new(CanId::extended(0x18FEF100).expect("valid ext ID"), &[], true)
        .expect("create CAN-FD frame");
    fd_frame.pack_quads(&quads).expect("pack quads into CAN-FD frame");

    println!("CAN-FD frame -> ID=0x{:08X}, DLC={}, active_bytes={}, BRS={}",
        fd_frame.id.raw(),
        fd_frame.dlc,
        fd_frame.payload_len().expect("payload length"),
        fd_frame.flags.bit_rate_switch);
    println!("CAN-FD quads -> q[0]={:?}, q[1]={:?}, q[12]={:?}",
        fd_frame.get_quad_at(0).expect("q0"),
        fd_frame.get_quad_at(1).expect("q1"),
        fd_frame.get_quad_at(12).expect("q12"));

    let mut hal = LoopbackCanHal::<8>::new(true);
    let tx_frame = CanFrame::new(CanId::standard(0x123).expect("valid ID"), &[0x01, 0x02, 0x03])
        .expect("build CAN frame");

    hal.transmit_frame(&tx_frame).expect("transmit frame on loopback HAL");
    println!("Loopback HAL ready={}, queued_frames={}", hal.is_bus_ready(), hal.len());

    let rx_frame = hal.receive_frame().expect("receive frame from loopback HAL");
    println!("Loopback HAL received -> ID=0x{:X}, DLC={}, payload={:02X?}",
        rx_frame.id.raw(), rx_frame.dlc, rx_frame.payload());
}