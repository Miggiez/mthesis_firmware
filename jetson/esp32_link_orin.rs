use std::io;
use std::thread;
use std::time::{Duration, Instant};

use gpiod::{Active, Chip, Lines, Options, Output};
use spidev::{SpiModeFlags, Spidev, SpidevOptions, SpidevTransfer};

pub const FRAME_SIZE: usize = 32;
pub const DATA_IN_FRAME: usize = 28;
pub const VIBRATION_SAMPLES: usize = 1024;
pub const TOTAL_PAYLOAD_BYTES: usize = VIBRATION_SAMPLES * 2; // 2048 bytes

// Commands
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

// Status bit masks
pub const ST_ARMED: u8 = 0x01;
pub const ST_TRIGGERED: u8 = 0x02;
pub const ST_DATA_READY: u8 = 0x04;
pub const ST_SOLENOID: u8 = 0x08;
pub const ST_CONV_MOTOR: u8 = 0x10;
pub const ST_BUSY: u8 = 0x20;
pub const ST_LINK_OK: u8 = 0x40;

pub struct Esp32Link {
    spi: Spidev,
    cs_line: Lines<Output>,
    tx: [u8; FRAME_SIZE],
    rx: [u8; FRAME_SIZE],
}

impl Esp32Link {
    pub fn open(path: &str, gpio_chip_path: &str, cs_offset: u32) -> io::Result<Self> {
        let chip = Chip::new(gpio_chip_path)?;
        let out_opts = Options::output([cs_offset]).active(Active::High);
        let cs_line = chip.request_lines(out_opts)?;
        cs_line.set_values([true])?;

        let mut spi = Spidev::open(path)?;
        let options = SpidevOptions::new()
            .bits_per_word(8)
            .max_speed_hz(500_000)
            .mode(SpiModeFlags::SPI_MODE_0)
            .build();
        spi.configure(&options)?;

        Ok(Self {
            spi,
            cs_line,
            tx: [0u8; FRAME_SIZE],
            rx: [0u8; FRAME_SIZE],
        })
    }

    /// Single 32-byte SPI transaction.
    ///
    /// NOTE: there is deliberately NO inter-frame delay here. The previous
    /// implementation slept 6 ms after every transfer, which throttled the bus
    /// to ~160 frames/sec and made the 10 Hz heartbeat hold the link 6 ms at a
    /// time. The ESP32 firmware re-arms its response buffer in microseconds,
    /// so a client-side sleep is not needed.
    pub fn transfer(&mut self, cmd: u8, arg: u8) -> io::Result<[u8; FRAME_SIZE]> {
        self.tx.fill(0);
        self.tx[0] = cmd;
        self.tx[1] = arg;
        self.rx.fill(0);

        self.cs_line.set_values([false])?;
        thread::sleep(Duration::from_micros(50));

        {
            let mut transfer = SpidevTransfer::read_write(&self.tx, &mut self.rx);
            self.spi.transfer(&mut transfer)?;
        }

        thread::sleep(Duration::from_micros(50));
        self.cs_line.set_values([true])?;

        Ok(self.rx)
    }

    /// Query the status bitfield using CMD_NOP.
    pub fn poll_status(&mut self) -> io::Result<u8> {
        let rx = self.transfer(CMD_NOP, 0)?;
        Ok(rx[0])
    }

    /// Strike solenoid and arm capture.
    pub fn strike(&mut self) -> io::Result<()> {
        self.transfer(CMD_STRIKE, 0)?;
        Ok(())
    }

    /// Set conveyor speed.
    pub fn set_conveyor(&mut self, cmd: u8) -> io::Result<()> {
        self.transfer(cmd, 0)?;
        Ok(())
    }

    /// Wait for DATA_READY, then stream the whole buffer.
    ///
    /// Bounded by `timeout`. Callers must not hold the link lock across an
    /// unbounded wait.
    ///
    /// The ESP32 serves CMD_READ_DATA from a cursor: the first read opens the
    /// window and returns the first chunk; subsequent reads auto-advance. So we
    /// read first and then check `remaining`, which avoids the
    /// off-by-one-chunk the previous "prime then loop" version could produce.
    pub fn read_vibration(&mut self, timeout: Duration) -> io::Result<Vec<u16>> {
        let deadline = Instant::now() + timeout;

        // Step 1: wait for a completed capture.
        loop {
            let status = self.poll_status()?;
            if status & ST_DATA_READY != 0 {
                break;
            }
            if Instant::now() >= deadline {
                return Err(io::Error::new(
                    io::ErrorKind::TimedOut,
                    format!(
                        "timeout waiting for DATA_READY (last STATUS=0b{:08b}, link_ok={})",
                        status,
                        status & ST_LINK_OK != 0
                    ),
                ));
            }
            thread::sleep(Duration::from_millis(2));
        }

        // Step 2: stream the buffer.
        //
        // ACCOUNTING FOR THE ONE-FRAME LAG: an SPI slave must pre-load its
        // reply before the master clocks, so the ESP32 answers each frame with
        // the response to the command it received on the PREVIOUS frame. The
        // first CMD_READ_DATA here therefore carries the reply to the last
        // CMD_NOP from the polling loop (TAG=0x00), and only the second and
        // later frames carry TAG=0x06. We send one priming frame and discard
        // it, then treat TAG as authoritative from then on.
        let mut raw_bytes = Vec::with_capacity(TOTAL_PAYLOAD_BYTES);
        let mut primed = false;

        loop {
            let rx = self.transfer(CMD_READ_DATA, 0)?;

            if !primed {
                // Discard the lagging reply; the real data starts next frame.
                primed = true;
                continue;
            }

            // Verify framing: the ESP32 echoes the command byte as TAG.
            if rx[1] != CMD_READ_DATA {
                return Err(io::Error::new(
                    io::ErrorKind::InvalidData,
                    format!(
                        "frame desync: TAG=0x{:02X}, expected 0x{:02X} (check SPI mode)",
                        rx[1], CMD_READ_DATA
                    ),
                ));
            }
            if rx[0] & ST_LINK_OK == 0 {
                return Err(io::Error::new(
                    io::ErrorKind::BrokenPipe,
                    "ESP32 reports LINK_OK clear - link watchdog may have tripped",
                ));
            }

            let remaining = (rx[2] as u16) | ((rx[3] as u16) << 8);
            let want = remaining as usize;
            let take = want
                .min(DATA_IN_FRAME)
                .min(TOTAL_PAYLOAD_BYTES - raw_bytes.len());
            raw_bytes.extend_from_slice(&rx[4..4 + take]);

            if want == 0 || raw_bytes.len() >= TOTAL_PAYLOAD_BYTES {
                break;
            }
            if Instant::now() >= deadline {
                return Err(io::Error::new(
                    io::ErrorKind::TimedOut,
                    format!(
                        "read stalled at {} of {} bytes",
                        raw_bytes.len(),
                        TOTAL_PAYLOAD_BYTES
                    ),
                ));
            }
        }

        if raw_bytes.len() != TOTAL_PAYLOAD_BYTES {
            return Err(io::Error::new(
                io::ErrorKind::InvalidData,
                format!(
                    "short capture: {} bytes, expected {}",
                    raw_bytes.len(),
                    TOTAL_PAYLOAD_BYTES
                ),
            ));
        }

        Ok(raw_bytes
            .chunks_exact(2)
            .map(|c| (c[0] as u16) | ((c[1] as u16) << 8))
            .collect())
    }
}
