use crate::can::{CanFrame, CanId};
use crate::error::AutomotiveError;
use crate::quad::Quad;

/// Hardware abstraction trait decoupled from OS or physical transceiver specifics.
pub trait CanHalDevice {
    fn transmit_frame(&mut self, frame: &CanFrame) -> Result<(), AutomotiveError>;
    fn receive_frame(&mut self) -> Result<CanFrame, AutomotiveError>;
    fn is_bus_ready(&self) -> bool;
}

/// Cross-platform in-memory loopback/queue HAL useful on Windows without Linux or hardware.
#[derive(Debug, Clone)]
pub struct LoopbackCanHal<const CAP: usize = 32> {
    queue: [Option<CanFrame>; CAP],
    head: usize,
    tail: usize,
    count: usize,
    ready: bool,
}

impl<const CAP: usize> LoopbackCanHal<CAP> {
    pub const fn new(ready: bool) -> Self {
        Self {
            queue: [None; CAP],
            head: 0,
            tail: 0,
            count: 0,
            ready,
        }
    }

    pub const fn len(&self) -> usize {
        self.count
    }

    pub const fn is_empty(&self) -> bool {
        self.count == 0
    }

    /// Writes a frame directly into the ring buffer using raw pointer arithmetic.
    pub fn push_raw_unchecked(&mut self, frame: CanFrame) -> Result<(), AutomotiveError> {
        if self.count >= CAP {
            return Err(AutomotiveError::BufferTooSmall);
        }

        let slot_idx = self.tail;
        let base_ptr = self.queue.as_mut_ptr();

        // SAFETY:
        // 1. `CAP` is a compile-time constant array length, and `self.count < CAP` guarantees
        //    `slot_idx` (`self.tail % CAP`) is strictly within `[0, CAP)`.
        // 2. `base_ptr` comes from `&mut self.queue`, giving exclusive mutable access for the
        //    duration of this method.
        // 3. `core::ptr::write` properly initializes/overwrites the `Option<CanFrame>` slot
        //    without reading uninitialized memory.
        unsafe {
            let target = base_ptr.add(slot_idx);
            core::ptr::write(target, Some(frame));
        }

        self.tail = (self.tail + 1) % CAP;
        self.count += 1;
        Ok(())
    }
}

impl<const CAP: usize> CanHalDevice for LoopbackCanHal<CAP> {
    fn transmit_frame(&mut self, frame: &CanFrame) -> Result<(), AutomotiveError> {
        if !self.ready {
            return Err(AutomotiveError::BusNotReady);
        }
        self.push_raw_unchecked(*frame)
    }

    fn receive_frame(&mut self) -> Result<CanFrame, AutomotiveError> {
        if !self.ready {
            return Err(AutomotiveError::BusNotReady);
        }
        if self.count == 0 {
            return Err(AutomotiveError::BusReceiveEmpty);
        }
        let item = self.queue[self.head].take().ok_or(AutomotiveError::BusReceiveEmpty)?;
        self.head = (self.head + 1) % CAP;
        self.count -= 1;
        Ok(item)
    }

    fn is_bus_ready(&self) -> bool {
        self.ready
    }
}

/// Portable Linux SocketCAN placeholder that compiles on Windows without requiring Linux/WSL.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct LinuxSocketCanConfig {
    pub ifindex: i32,
    pub fd_enabled: bool,
    pub default_tx_id: CanId,
    pub default_quad: Quad,
}

#[cfg(all(target_os = "linux", feature = "linux-socketcan"))]
pub mod linux_impl {
    use super::*;

    pub struct LinuxSocketCanHal {
        pub config: LinuxSocketCanConfig,
    }

    impl LinuxSocketCanHal {
        pub const fn new(config: LinuxSocketCanConfig) -> Self {
            Self { config }
        }
    }

    impl CanHalDevice for LinuxSocketCanHal {
        fn transmit_frame(&mut self, _frame: &CanFrame) -> Result<(), AutomotiveError> {
            // Hook for Linux `socket(PF_CAN, SOCK_RAW, CAN_RAW)` + `write(...)`.
            Err(AutomotiveError::BusTransmitFailed)
        }

        fn receive_frame(&mut self) -> Result<CanFrame, AutomotiveError> {
            // Hook for Linux `read(...)` on CAN socket fd.
            Err(AutomotiveError::BusReceiveEmpty)
        }

        fn is_bus_ready(&self) -> bool {
            self.config.ifindex > 0
        }
    }
}