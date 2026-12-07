use quat_automotive::ecu::EcuState;
use quat_automotive::quad::Quad;
use quat_automotive::quad::QuadArray;
use quat_automotive::safety_fsm::SafeEcuFsm;
use quat_automotive::safety_fsm::SafetyConfig;

fn main() {
    println!("=== Example 4: Safety FSM, Watchdog & Documented Unsafe Fast Path ===");

    let config = SafetyConfig {
        max_missed_ticks: 3,
        enter_fault_on_q11: true,
    };
    let mut fsm = SafeEcuFsm::new(config);

    println!("Initial state: {:?}", fsm.state);
    fsm.transition(EcuState::Standby).expect("Off -> Standby");
    fsm.transition(EcuState::Active).expect("Standby -> Active");
    println!("Active state: {:?}", fsm.state);

    let invalid = fsm.transition(EcuState::Off);
    println!("Invalid transition Active -> Off result: {:?}", invalid);

    for tick in 1..=3 {
        let state_after_tick = fsm.watchdog_tick(false).expect("watchdog tick without heartbeat");
        println!("Missed heartbeat #{tick} -> state={state_after_tick:?}, missed_ticks={}", fsm.missed_ticks);
    }

    fsm.transition(EcuState::Standby).expect("Fault -> Standby recovery");
    fsm.watchdog_tick(true).expect("heartbeat restored");
    println!("Recovered state: {:?}, missed_ticks={}", fsm.state, fsm.missed_ticks);

    let fast_ptr = (&mut fsm.slot_telemetry as *mut QuadArray<4>).cast::<u8>();
    // SAFETY:
    // 1. `fsm.slot_telemetry` is a `QuadArray<4>` containing a valid 1-byte `[u8; 1]` buffer,
    //    so `fast_ptr` points to valid, properly aligned memory for the lifetime of `fsm`.
    // 2. Exclusive mutable access to `fsm` is held here with no overlapping references or
    //    concurrent reads/writes during the raw pointer write and read.
    // 3. Writing `0b11_10_01_00` (`0xE4`) fits within `u8` and stores four valid 2-bit
    //    quaternary symbols (`Q00`, `Q01`, `Q10`, `Q11`) in a single byte.
    unsafe {
        core::ptr::write(fast_ptr, 0b11_10_01_00);
        let value = core::ptr::read(fast_ptr);
        println!("Unsafe fast-path telemetry byte: 0x{value:02X} ({value:08b})");
    }
}