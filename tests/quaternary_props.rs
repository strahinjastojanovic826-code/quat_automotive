#[cfg(test)]
mod proptests {
    use proptest::prelude::*;
use quat_automotive::can::{CanFrame, CanId};
use quat_automotive::can_fd::CanFdFrame;
use quat_automotive::ecu::EcuState;
use quat_automotive::hal_driver::{CanHalDevice, LoopbackCanHal};
use quat_automotive::quad::{get_quad, set_quad, Quad, QuadArray};
use quat_automotive::safety_fsm::{SafeEcuFsm, SafetyConfig};
use quat_automotive::signal_map::QuadSignalSpec;
use quat_automotive::std_protocols::{
    build_isotp_first_frame, encode_uds_quad_request, DbcQuadSignal, UdsQuadSid,
};
use quat_automotive::transport_diag::{
    decode_diag_request, encode_diag_request, DiagService, QuadTransportTx,
};

    fn arb_quad() -> impl Strategy<Value = Quad> {
        (0u8..=3u8).prop_map(Quad::from_bits)
    }

    proptest! {
        #[test]
        fn prop_quad_bool_and_buffer_roundtrip(
            q0 in arb_quad(),
            q1 in arb_quad(),
            q2 in arb_quad(),
            q3 in arb_quad(),
        ) {
            for q in [q0, q1, q2, q3] {
                let (hi, lo) = q.to_bool_pair();
                let rebuilt = Quad::from_bool_pair(hi, lo);
                prop_assert_eq!(rebuilt, q);
            }

            let mut buf = [0u8; 1];
            let vals = [q0, q1, q2, q3];
            for (idx, &q) in vals.iter().enumerate() {
                set_quad(&mut buf, idx, q).unwrap();
            }
            for (idx, &expected) in vals.iter().enumerate() {
                prop_assert_eq!(get_quad(&buf, idx).unwrap(), expected);
            }
        }

        #[test]
        fn prop_signal_map_and_dbc_roundtrip(
            q0 in arb_quad(),
            q1 in arb_quad(),
            q2 in arb_quad(),
            q3 in arb_quad(),
        ) {
            let id = CanId::standard(0x250).unwrap();
            let spec = QuadSignalSpec::new(0, 4, 25.0, 0.0, 0.0, 75.0).unwrap();
            let dbc = DbcQuadSignal::new(0x250, 4, 2, 10.0, 0.0).unwrap();

            let input = [q0, q1, q2, q3];
            let mut frame = CanFrame::empty(id);
            spec.encode_quads(&mut frame, &input).unwrap();
            dbc.encode_value(&mut frame, 0, q2).unwrap();

            let mut output = [Quad::Q00; 4];
            spec.decode_quads(&frame, &mut output).unwrap();
            prop_assert_eq!(output, input);

            let phys = spec.quad_to_physical(q2).unwrap();
            prop_assert_eq!(spec.physical_to_quad(phys).unwrap(), q2);
            prop_assert_eq!(dbc.decode_value(&frame, 0).unwrap(), (q2.as_bits() as f32) * 10.0);
        }

        #[test]
        fn prop_transport_diag_can_fd_and_hal(
            q_a in arb_quad(),
            q_b in arb_quad(),
            q_c in arb_quad(),
            q_d in arb_quad(),
        ) {
            let tx_id = CanId::standard(0x410).unwrap();
            let diag_id = CanId::standard(0x7E0).unwrap();

            let mut arr = QuadArray::<4>::new(Quad::Q00);
            arr.set(0, q_a).unwrap();
            arr.set(1, q_b).unwrap();
            arr.set(2, q_c).unwrap();
            arr.set(3, q_d).unwrap();

            let mut tx = QuadTransportTx::new(tx_id);
            let f0 = tx.build_frame(&arr, 0, 4).unwrap();
            prop_assert_eq!(f0.payload()[0] & 0b11, 0b00);

            let req = encode_diag_request(diag_id, DiagService::ReadQuadStatus, q_d).unwrap();
            let (svc, slot_q) = decode_diag_request(&req).unwrap();
            prop_assert_eq!(svc, DiagService::ReadQuadStatus);
            prop_assert_eq!(slot_q, q_d);

            let ff = build_isotp_first_frame(tx_id, &arr).unwrap();
            prop_assert!(ff.dlc >= 2);

            let uds = encode_uds_quad_request(
                diag_id,
                UdsQuadSid::DiagnosticSessionControl,
                0x01,
                0x03,
                q_c,
            )
            .unwrap();
            prop_assert_eq!(uds.payload()[3], q_c.as_bits());

            let mut fd = CanFdFrame::new(tx_id, &[], true).unwrap();
            fd.pack_quads(&arr).unwrap();
            prop_assert_eq!(fd.get_quad_at(0).unwrap(), q_a);
            prop_assert_eq!(fd.get_quad_at(3).unwrap(), q_d);

            let mut hal = LoopbackCanHal::<4>::new(true);
            hal.transmit_frame(&req).unwrap();
            prop_assert_eq!(hal.receive_frame().unwrap(), req);
        }

        #[test]
        fn prop_safety_fsm_and_documented_unsafe_write(
            missed in 0u32..=6u32,
            q_val in arb_quad(),
        ) {
            let mut fsm = SafeEcuFsm::new(SafetyConfig {
                max_missed_ticks: 3,
                enter_fault_on_q11: true,
            });
            fsm.transition(EcuState::Standby).unwrap();
            fsm.transition(EcuState::Active).unwrap();

            for _ in 0..missed {
                let _ = fsm.watchdog_tick(false).unwrap();
            }
            if missed >= 3 {
                prop_assert_eq!(fsm.state, EcuState::Fault);
            }

            let ptr = (&mut fsm.slot_telemetry as *mut QuadArray<4>).cast::<u8>();
            // SAFETY:
            // 1. `fsm.slot_telemetry` is a `QuadArray<4>` with a valid 1-byte `[u8; 1]` backing
            //    buffer, so `ptr` points to valid, properly aligned memory for the lifetime of `fsm`.
            // 2. Exclusive mutable access to `fsm` is held here with no overlapping references or
            //    concurrent reads/writes during the raw pointer write and read.
            // 3. `q_val.as_bits()` is in `0..=3` (fits in 2 bits), producing a valid `u8` value.
            unsafe {
                core::ptr::write(ptr, q_val.as_bits());
                let read_back = core::ptr::read(ptr) & 0b11;
                prop_assert_eq!(read_back, q_val.as_bits());
            }
        }
    }
}