use crate::ecu::EcuState;
use crate::error::AutomotiveError;
use crate::quad::{Quad, QuadArray};

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct SafetyConfig {
    pub max_missed_ticks: u32,
    pub enter_fault_on_q11: bool,
}

impl Default for SafetyConfig {
    fn default() -> Self {
        Self {
            max_missed_ticks: 5,
            enter_fault_on_q11: true,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct SafeEcuFsm {
    pub state: EcuState,
    pub missed_ticks: u32,
    pub config: SafetyConfig,
    pub slot_telemetry: QuadArray<4>,
}

impl SafeEcuFsm {
    pub const fn new(config: SafetyConfig) -> Self {
        Self {
            state: EcuState::Off,
            missed_ticks: 0,
            config,
            slot_telemetry: QuadArray::new(Quad::Q00),
        }
    }

    pub fn transition(&mut self, next: EcuState) -> Result<EcuState, AutomotiveError> {
        let allowed = match (self.state, next) {
            (EcuState::Off, EcuState::Standby) => true,
            (EcuState::Standby, EcuState::Active) | (EcuState::Standby, EcuState::Off) => true,
            (EcuState::Active, EcuState::Standby) => true,
            // Any state can transition into Fault for safety containment.
            (_, EcuState::Fault) => true,
            // Recovery from Fault requires going through Standby first.
            (EcuState::Fault, EcuState::Standby) => true,
            (a, b) if a == b => true,
            _ => false,
        };

        if !allowed {
            return Err(AutomotiveError::SequenceMismatch);
        }

        self.state = next;
        Ok(self.state)
    }

    /// Called periodically by scheduler; triggers fail-safe Fault state if heartbeat is lost.
    pub fn watchdog_tick(&mut self, heartbeat_seen: bool) -> Result<EcuState, AutomotiveError> {
        if heartbeat_seen {
            self.missed_ticks = 0;
            return Ok(self.state);
        }

        self.missed_ticks = self.missed_ticks.saturating_add(1);
        if self.missed_ticks >= self.config.max_missed_ticks {
            self.state = EcuState::Fault;
        }
        Ok(self.state)
    }

    /// Records a 2-bit `Quad` telemetry symbol into `slot` (0..4) using a raw pointer fast path.
    pub fn record_slot_fast(&mut self, slot: usize, val: Quad) -> Result<(), AutomotiveError> {
        if slot >= 4 {
            return Err(AutomotiveError::SlotOutOfBounds);
        }
        if self.config.enter_fault_on_q11 && val == Quad::Q11 {
            self.state = EcuState::Fault;
        }

        let byte_idx = slot / 4;
        let shift = (slot % 4) * 2;
        let mask = !(0b11u8 << shift);
        let bits = val.as_bits() << shift;

        let bytes_mut = (&mut self.slot_telemetry as *mut QuadArray<4>).cast::<u8>();
        // SAFETY:
        // 1. `self.slot_telemetry` is a `QuadArray<4>` containing a valid 1-byte `[u8; 1]`
        //    representation, so `bytes_mut` points to valid allocated memory for the duration of this call.
        // 2. `&mut self` grants exclusive mutable access to `self.slot_telemetry` with no overlapping
        //    references or concurrent reads/writes during the raw pointer access.
         // 3. `slot < 4` is checked above, so `byte_idx` is `0` and `shift` is in `{0, 2, 4, 6}`,
         //    keeping all shifts and bitwise operations within valid `u8` bounds.
        unsafe {
        let ptr = bytes_mut.add(byte_idx);
        let current = core::ptr::read(ptr);
         core::ptr::write(ptr, (current & mask) | bits);
}

        Ok(())
    }
}