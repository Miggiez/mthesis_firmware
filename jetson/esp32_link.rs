// ============================================================================
//  esp32_link.rs - Jetson Orin Nano Super <-> ESP32 Transducer Controller
// ----------------------------------------------------------------------------
//  Drop-in module for the RPP bridge. Replaces the ad-hoc `send_spi_message`
//  with a typed, frame-accurate implementation of the ESP32's wire protocol.
//
//  Add to Cargo.toml:
//      spidev = "0.6"
//
//  Usage:
//      let mut link = Esp32Link::open("/dev/spidev0.0")?;
//      link.strike()?;                          // fire solenoid + arm capture
//      let samples = link.read_vibration()?;    // 1024 u16 values
//
//  BUS SELECTION: the ESP32 is on /dev/spidev0.0 (CS0, 40-pin header pin 24).
//  /dev/spidev0.1 is CS1 (pin 26) and is used by other peripherals.
//
//  WIRE PROTOCOL (mirrors firmware/src/main.cpp - keep both in sync!)
// ----------------------------------------------------------------------------
//    Frame is FIXED 32 bytes, full duplex, MSB first.
//
//    MOSI (Jetson -> ESP32):
//      [0] CMD   [1] ARG   [2..31] reserved (0x00)
//
//    MISO (ESP32 -> Jetson):
//      [0]    STATUS  bitfield
//      [1]    TAG     echoes CMD
//      [2..3] LEN     u16 LE - bytes remaining in the open read window
//      [4..31] DATA   28 payload bytes (CMD_READ_DATA only)
// ============================================================================

use std::io;
use std::thread;
use std::time::{Duration, Instant};

use spidev::{SpiModeFlags, Spidev, SpidevOptions, SpidevTransfer};

// --- Frame geometry (must match firmware) ---
pub const FRAME_SIZE: usize = 32;
pub const DATA_IN_FRAME: usize = 28;

// --- Commands ---
pub const CMD_NOP: u8 = 0x00;
pub const CMD_STRIKE: u8 = 0x01;
pub const CMD_STOP: u8 = 0x02;
pub const CMD_ARM: u8 = 0x05;
pub const CMD_READ_DATA: u8 = 0x06;
pub const CMD_CLEAR: u8 = 0x08;
pub const CMD_CONV_STOP: u8 = 0x09;
pub const CMD_CONV_SLOW: u8 = 0x0A;
pub const CMD_CONV_MED: u8 = 0x0B;
pub const CMD_CONV_HIGH: u8 = 0x0C;

// --- Status bits ---
pub const ST_ARMED: u8 = 0x01;
pub const ST_TRIGGERED: u8 = 0x02;
pub const ST_DATA_READY: u8 = 0x04;
pub const ST_SOLENOID: u8 = 0x08;
pub const ST_CONV_MOTOR: u8 = 0x10;
pub const ST_BUSY: u8 = 0x20;
pub const ST_LINK_OK: u8 = 0x40;

/// Total capture size, mirroring VIBRATION_SAMPLES * sizeof(u16) in firmware.
pub const VIBRATION_SAMPLES: usize = 1024;
pub const VIBRATION_BYTES: usize = VIBRATION_SAMPLES * 2; // 2048

/// How long to wait for DATA_READY after a strike before giving up.
const CAPTURE_TIMEOUT: Duration = Duration::from_secs(3);

#[derive(Debug, Clone, Copy)]
pub struct Status(pub u8);

impl Status {
    pub fn armed(&self) -> bool {
        self.0 & ST_ARMED != 0
    }
    pub fn triggered(&self) -> bool {
        self.0 & ST_TRIGGERED != 0
    }
    pub fn data_ready(&self) -> bool {
        self.0 & ST_DATA_READY != 0
    }
    pub fn solenoid(&self) -> bool {
        self.0 & ST_SOLENOID != 0
    }
    pub fn conv_motor(&self) -> bool {
        self.0 & ST_CONV_MOTOR != 0
    }
    pub fn busy(&self) -> bool {
        self.0 & ST_BUSY != 0
    }
    pub fn link_ok(&self) -> bool {
        self.0 & ST_LINK_OK != 0
    }
}

#[derive(Debug, Clone, Copy)]
pub struct Frame {
    pub status: Status,
    pub tag: u8,
    pub remaining: u16,
    pub data: [u8; DATA_IN_FRAME],
}

pub struct Esp32Link {
    spi: Spidev,
    tx: [u8; FRAME_SIZE],
    rx: [u8; FRAME_SIZE],
}

impl Esp32Link {
    /// Open and configure the SPI bus to match the ESP32 slave.
    ///
    /// NOTE ON SPI MODE: both sides use SPI_MODE0 (CPOL=0, CPHA=0). This must
    /// match the firmware's SPI_BUS_MODE constant. A CPOL/CPHA mismatch shifts
    /// every byte by one bit and yields plausible-looking garbage rather than
    /// an obvious error, so if you see nonsense data, check this first.
    pub fn open(path: &str) -> io::Result<Self> {
        let mut spi = Spidev::open(path)?;

        let options = SpidevOptions::new()
            .bits_per_word(8)
            .max_speed_hz(1_000_000) // 1 MHz; raise once verified
            .mode(SpiModeFlags::SPI_MODE_0)
            .build();
        spi.configure(&options)?;

        Ok(Self {
            spi,
            tx: [0u8; FRAME_SIZE],
            rx: [0u8; FRAME_SIZE],
        })
    }

    /// Perform one full-duplex 32-byte transfer. This is the ONLY place that
    /// touches the bus.
    fn transfer(&mut self) -> io::Result<Frame> {
        // Clear rx so a short/failed transfer cannot leave stale bytes behind.
        self.rx = [0u8; FRAME_SIZE];

        let mut t = SpidevTransfer::read_write(&self.tx, &mut self.rx);
        self.spi.transfer(&mut t)?;

        let mut data = [0u8; DATA_IN_FRAME];
        data.copy_from_slice(&self.rx[4..FRAME_SIZE]);

        Ok(Frame {
            status: Status(self.rx[0]),
            tag: self.rx[1],
            remaining: u16::from_le_bytes([self.rx[2], self.rx[3]]),
            data,
        })
    }

    /// Send a command and return the reply. Resets the tx buffer each call so
    /// a previous command's bytes can never leak into the next frame.
    pub fn command(&mut self, cmd: u8, arg: u8) -> io::Result<Frame> {
        self.tx = [0u8; FRAME_SIZE];
        self.tx[0] = cmd;
        self.tx[1] = arg;
        self.transfer()
    }

    /// Read STATUS without side effects (CMD_NOP).
    pub fn poll(&mut self) -> io::Result<Frame> {
        self.command(CMD_NOP, 0)
    }

    // ---------------------------------------------------------------- actions

    /// Fire the solenoid and arm the capture engine in one command.
    pub fn strike(&mut self) -> io::Result<Frame> {
        self.command(CMD_STRIKE, 0)
    }

    /// Disarm capture and drop the solenoid.
    pub fn stop(&mut self) -> io::Result<Frame> {
        self.command(CMD_STOP, 0)
    }

    /// Arm the capture engine WITHOUT striking - listen for a manual impact.
    pub fn arm(&mut self) -> io::Result<Frame> {
        self.command(CMD_ARM, 0)
    }

    pub fn conv_stop(&mut self) -> io::Result<Frame> {
        self.command(CMD_CONV_STOP, 0)
    }

    pub fn conv_slow(&mut self) -> io::Result<Frame> {
        self.command(CMD_CONV_SLOW, 0)
    }

    pub fn conv_med(&mut self) -> io::Result<Frame> {
        self.command(CMD_CONV_MED, 0)
    }

    pub fn conv_high(&mut self) -> io::Result<Frame> {
        self.command(CMD_CONV_HIGH, 0)
    }

    /// Discard a captured buffer without transferring it.
    pub fn clear(&mut self) -> io::Result<Frame> {
        self.command(CMD_CLEAR, 0)
    }

    // ------------------------------------------------------------------ reads

    /// Block until STATUS.DATA_READY is set, then stream the whole buffer.
    ///
    /// Returns 1024 little-endian u16 samples (the raw 12-bit ADC values).
    pub fn read_vibration(&mut self) -> io::Result<Vec<u16>> {
        let deadline = Instant::now() + CAPTURE_TIMEOUT;

        // --- 1. Wait for a completed capture. ---
        loop {
            let f = self.poll()?;
            if f.status.data_ready() {
                break;
            }
            if Instant::now() >= deadline {
                return Err(io::Error::new(
                    io::ErrorKind::TimedOut,
                    "DATA_READY never asserted (no impact detected, or capture not armed)",
                ));
            }
            thread::sleep(Duration::from_millis(2));
        }

        // --- 2. Stream the buffer, DATA_IN_FRAME bytes per frame. ---
        // ARG=0 on the first read opens the window; ARG=0 afterwards continues
        // it, because the ESP32 only restarts when ARG != 0.
        let mut raw: Vec<u8> = Vec::with_capacity(VIBRATION_BYTES);
        let guard = Instant::now() + CAPTURE_TIMEOUT;

        loop {
            let f = self.command(CMD_READ_DATA, 0)?;

            if f.tag != CMD_READ_DATA {
                // A reply that does not echo our command means the link lost
                // sync (mode/frame mismatch or a missed frame).
                return Err(io::Error::new(
                    io::ErrorKind::InvalidData,
                    format!("frame desync: expected TAG 0x06, got 0x{:02X}", f.tag),
                ));
            }
            if !f.status.link_ok() {
                return Err(io::Error::new(
                    io::ErrorKind::BrokenPipe,
                    "ESP32 reports LINK_OK clear - watchdog may have forced outputs off",
                ));
            }

            let want = f.remaining as usize;
            let got = want.min(DATA_IN_FRAME);
            raw.extend_from_slice(&f.data[..got]);

            if want == 0 {
                break;
            }
            if Instant::now() >= guard {
                return Err(io::Error::new(
                    io::ErrorKind::TimedOut,
                    format!("read stalled at {} of {} bytes", raw.len(), VIBRATION_BYTES),
                ));
            }
        }

        if raw.len() != VIBRATION_BYTES {
            return Err(io::Error::new(
                io::ErrorKind::InvalidData,
                format!("short capture: got {} bytes, expected {}", raw.len(), VIBRATION_BYTES),
            ));
        }

        Ok(raw
            .chunks_exact(2)
            .map(|c| u16::from_le_bytes([c[0], c[1]]))
            .collect())
    }
}
