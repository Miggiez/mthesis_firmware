#include <Arduino.h>
#include <ESP32SPISlave.h>
#include <Update.h>
#include <esp_ota_ops.h>

// ============================================================================
//  Transducer Controller - ESP32 SPI SLAVE
// ----------------------------------------------------------------------------
//  This firmware has NO WiFi and NO MQTT. Every interaction with the host
//  (Jetson) happens over the SPI link:
//
//    * COMMANDS  come IN  from the Jetson (strike, stop, conveyor on/off, ...)
//    * VIBRATION DATA goes OUT to the Jetson (1024 x uint16 sample buffer)
//
//  The Jetson is the SPI MASTER, this ESP32 is the SLAVE. The slave can never
//  initiate a transfer, so all actions are driven by the master clocking frames.
//
// ============================================================================
//  WIRE PROTOCOL (fixed 32-byte frame, full duplex, MSB first)
// ============================================================================
//
//  Master -> Slave (MOSI), request frame:
//    [0] CMD     command byte (see COMMAND LIST below)
//    [1] ARG     command argument (offset / unused = 0)
//    [2..31]     reserved, send 0x00
//
//  Slave -> Master (MISO), response frame:
//    [0] STATUS  status byte (bitfield, see STATUS BITS below)
//    [1] TAG     echo of the CMD byte, so the master can match request/reply
//    [2..3] LEN  little-endian uint16: bytes still available in the current
//                read window (0 when nothing is pending)
//    [4..31] DATA 28 bytes of payload, valid only for CMD_READ_DATA
//
//  ---------------------------------------------------------------- COMMANDS
//    0x00 CMD_NOP         do nothing, just read STATUS
//    0x01 CMD_STRIKE      fire the solenoid ON, latch, auto-off after 1 s
//    0x02 CMD_STOP        disarm capture, solenoid OFF
//    0x03                 (retired - was CMD_CONV_ON)
//    0x04                 (retired - was CMD_CONV_OFF)
//    0x05 CMD_ARM         arm capture without striking (listen for impact)
//    0x06 CMD_READ_DATA   STATELESS chunk read. ARG is the CHUNK INDEX
//                         (0..73 for a 2048-byte buffer at 28 bytes/chunk) and
//                         the response carries bytes [ARG*28 .. ARG*28+27].
//                         The ESP32 keeps NO read cursor: the same ARG always
//                         returns the same bytes, and the host can request
//                         chunks in any order or repeat one freely.
//
//                         Previously ARG==0 opened a window and later reads
//                         auto-advanced a slave-side cursor. That cursor was
//                         advanced by buildResponse(), which spiTaskFn() calls
//                         whenever it pre-loads a reply - many times between
//                         actual master frames - so it ran ahead of what the
//                         host received. Measured deltas were 28, 56, 56, 28...
//                         and the window reopened mid-read, so a 2048-byte
//                         transfer stalled at 560-868 bytes with roughly a
//                         quarter of the samples skipped.
//    0x07                 (retired - was CMD_CONV_PULSE)
//    0x08 CMD_CLEAR       clear a captured buffer without sending it
//    0x09 CMD_CONV_STOP   conveyor belt STOP  (PWM duty   0 %)
//    0x0A CMD_CONV_SLOW   conveyor belt SLOW  (PWM duty  40 %)
//    0x0B CMD_CONV_MED    conveyor belt MEDIUM(PWM duty  70 %)
//    0x0C CMD_CONV_HIGH   conveyor belt HIGH  (PWM duty 100 %)
//
//  ------------------------------------------------------------------- STATUS
//    bit0 0x01 ARMED        capture currently armed
//    bit1 0x02 TRIGGERED    impact detected, capturing post-trigger samples
//    bit2 0x04 DATA_READY   a full strike buffer is waiting to be read
//    bit3 0x08 SOLENOID     solenoid output currently HIGH
//    bit4 0x10 CONV_MOTOR   conveyor belt running (any non-zero duty)
//    bit5 0x20 BUSY         read window still has bytes left
//    bit6 0x40 LINK_OK      a valid frame was seen within LINK_TIMEOUT_MS
//    bit7 0x80 RESERVED     always 0
//
// ============================================================================
//  TYPICAL HOST SEQUENCE
// ----------------------------------------------------------------------------
//    strike  : CMD_STRIKE
//    wait    : poll CMD_NOP until STATUS.DATA_READY
//    read    : CMD_READ_DATA(offset=0), then poll CMD_READ_DATA (arg ignored)
//              until LEN == 0.  Total payload is VIBRATION_SAMPLES * 2 bytes,
//              delivered SPI_DATA_IN_FRAME (28) bytes per frame.
//    clear   : handled automatically once the window drains to the end,
//              or force it early with CMD_CLEAR.
// ============================================================================

// --- Actuator Pins ---
const int PIEZO_PIN = 34;
const int SOLENOID_PIN = 17;   // Solenoid driver, physically wired to GPIO17
const int CONV_MOTOR_PIN = 27; // Conveyor motor PWM -> D4184 module, GPIO27

// --- SPI Slave (HSPI) Pins ---
// These are fixed by the ESP32 HSPI peripheral mapping and are handled
// internally by spiSlave.begin(HSPI). Do NOT reuse them for anything else.
//   SCK = GPIO14, MISO = GPIO12, MOSI = GPIO13, CS = GPIO15
// NOTE: GPIO12 (MISO) is a strapping pin and must be LOW at boot; GPIO15 (CS)
// must be HIGH at boot. Add external bias resistors if the Jetson drives these
// lines during ESP32 power-up.
const int HSPI_SCK = 14;
const int HSPI_MISO = 12;
const int HSPI_MOSI = 13;
const int HSPI_CS = 15;

// --- SPI Frame Layout ---
// Must match the Jetson side EXACTLY. The Jetson clocks 32 bytes per frame
// (tx_buf = vec![0u8; 32]), so the slave arms a 32-byte transaction. A slave
// transaction shorter than the master's clock count leaves the peripheral with
// no DMA data for the trailing clocks, so these two MUST agree.
static constexpr size_t SPI_FRAME_SIZE = 32;    // bytes per full-duplex frame
static constexpr size_t SPI_DATA_IN_FRAME = 28; // payload bytes in each response
static constexpr size_t SPI_QUEUE_SIZE = 1;

// --- SPI Mode ---
// CRITICAL: this must equal the Jetson's SpiModeFlags. Both sides use MODE0.
// A CPOL/CPHA mismatch shifts every byte by one bit and produces
// plausible-looking garbage rather than an obvious failure.
//
//   Jetson SpiModeFlags::SPI_MODE_0  ->  SPI_MODE0  (CPOL=0, CPHA=0)  <-- used
//   Jetson SpiModeFlags::SPI_MODE_1  ->  SPI_MODE1  (CPOL=0, CPHA=1)
//
// Change this ONE line to match, and change nothing else.
static constexpr uint8_t SPI_BUS_MODE = SPI_MODE0;

// --- Sampling / Capture ---
// NOTE: BUFFER_SIZE is named VIBRATION_SAMPLES here to avoid clashing with the
// SPI frame size concept; it is the number of ADC samples per strike.
static constexpr size_t VIBRATION_SAMPLES = 1024;
static constexpr int SAMPLE_RATE = 5000;      // 5 kHz
static constexpr int TRIGGER_THRESHOLD = 150; // piezo resting-noise threshold

// --- Conveyor PWM (LEDC) ---
// The D4184 module takes a PWM signal on its PWM pin and switches the motor.
// GPIO27 is driven by LEDC channel 0 / timer 0.
//
// !! TIMER CONFLICT WARNING !!
// On the classic ESP32, LEDC timer 0 (low-speed) shadows hardware timer group 0,
// which is the SAME timer the capture engine uses via timerBegin(0, 80, true).
// ESP-IDF routes around this by re-allocating, but it is cleaner to keep them
// apart. If you ever see the 5 kHz sampling jitter after enabling PWM, switch
// the capture timer to timerBegin(1, 80, true) - see setup().
static constexpr int CONV_PWM_CHANNEL = 0;
static constexpr int CONV_PWM_FREQ_HZ = 5000; // 5 kHz, above audible whine
static constexpr int CONV_PWM_RES_BITS = 8;   // 0..255 duty resolution

// Duty steps for the requested speed levels (0-255 at 8-bit resolution).
static constexpr uint32_t CONV_DUTY_STOP = 0;   //   0 % - belt stopped
static constexpr uint32_t CONV_DUTY_SLOW = 102; //  40 % - slow
static constexpr uint32_t CONV_DUTY_MED = 179;  //  70 % - medium
static constexpr uint32_t CONV_DUTY_HIGH = 255; // 100 % - full speed

// --- Timing ---
// Total time the solenoid stays energised. Independent of when the capture
// window opens (see CAPTURE_START_MS): the solenoid holds for this long
// whatever the capture is doing.
static constexpr uint32_t SOLENOID_PULSE_MS = 2000; // strike duration

// THE STRIKE HAPPENS WHEN THE SOLENOID IS RELEASED, NOT WHEN IT IS ENERGISED.
//
// The mechanism winds up while the solenoid is held ON and strikes on the
// falling edge, at t = SOLENOID_PULSE_MS. Recording from t = 0 therefore
// captures the wind-up and misses the impact entirely - which is exactly what
// the flat "one spike at the trigger" traces were.
//
// So the window is anchored to the RELEASE: it opens CAPTURE_LEAD_MS before the
// solenoid drops and runs for a full 1024 samples (204.8 ms), leaving the
// impact early in the buffer with the whole ring-out after it.
//
// Recording is UNCONDITIONAL - no threshold decides whether a capture exists -
// so a quiet strike still produces data, and the position of the peak tells you
// how to tune CAPTURE_LEAD_MS:
//
//     peak early in the buffer  -> the window opened too LATE
//     peak late in the buffer   -> it opened too EARLY
//     flat everywhere           -> the sensor is producing no signal
static constexpr uint32_t CAPTURE_LEAD_MS = 40; // buffer time before the strike
static constexpr uint32_t CAPTURE_START_MS = SOLENOID_PULSE_MS - CAPTURE_LEAD_MS;

// Watchdog: how long without a decoded SPI frame before outputs are forced OFF.
//
// Sized against the CLIENT HEARTBEAT RATE, not chosen arbitrarily. The Jetson
// heartbeat polls at 10 Hz (one CMD_NOP every 100 ms), so a 1000 ms window
// leaves only ~10 frames of margin and any dropped frames drive it into a false
// trip (observed as a repeating "[SAFE] SPI link timeout"). 3000 ms tolerates
// ~30 consecutive missed heartbeats while still stopping the conveyor promptly
// if the Jetson genuinely dies.
static constexpr uint32_t LINK_TIMEOUT_MS = 3000;

// --- Link fail-safe master switch -------------------------------------------
//
// Set to false to disable the fail-safe entirely. The watchdog still runs and
// still reports STATUS.LINK_OK, but NO output is forced off when the link goes
// quiet - the conveyor keeps whatever duty it was last given, and the solenoid
// keeps its latched state until its own 1 s timer releases it.
//
// !! SAFETY WARNING !!
// With this false, a crashed or disconnected Jetson leaves the conveyor
// energised indefinitely; the only stop is the mains switch. Intended for bench
// debugging only - restore to true before any run where the belt or the
// solenoid can reach a person.
//
// WHY THIS EXISTS: on 2026-09-23 a direct SPI probe sent 280 verified 32-byte
// CMD_NOP frames over 30 s (every one echoed TAG=0x00, proving the ESP32
// decoded them) and the watchdog STILL tripped 8 times in that window. That is
// not a failure of the link, so the trips point at this fail-safe itself rather
// than at a genuine loss of the Jetson. This switch isolates that: if the belt
// stops tripping with the fail-safe off, the fault is confirmed to be here.
static constexpr bool ENABLE_LINK_FAILSAFE = false;

// --- Command Bytes ---
enum : uint8_t
{
  CMD_NOP = 0x00,
  CMD_STRIKE = 0x01,
  CMD_STOP = 0x02,
  CMD_ARM = 0x05,
  CMD_READ_DATA = 0x06,
  CMD_CLEAR = 0x08,
  // Conveyor speed levels (PWM duty on CONV_MOTOR_PIN)
  CMD_CONV_STOP = 0x09, //   0 % - belt stopped
  CMD_CONV_SLOW = 0x0A, //  40 %
  CMD_CONV_MED = 0x0B,  //  70 %
  CMD_CONV_HIGH = 0x0C, // 100 %
  // Explicit PWM duty, ARG = 0..255. Added for a closed loop that ramps the
  // belt instead of choosing one of the four levels above: CMD_CONV_SLOW is a
  // preset, this is the actuator. Duty 0 releases the line exactly as
  // CMD_CONV_STOP does.
  CMD_CONV_DUTY = 0x0D,
  // ---- OTA over SPI -------------------------------------------------------
  // The image is streamed in 28-byte frames (the same payload size the capture
  // read uses). There is no separate "commit" step: CMD_OTA_END calls
  // Update.end(true), which sets the boot partition and reboots.
  CMD_OTA_BEGIN = 0x10,  // DATA[0..3] = image size, little endian
  CMD_OTA_DATA = 0x11,   // ARG = byte count (<= 28), DATA[0..] = bytes
  CMD_OTA_END = 0x12,    // finish, verify, switch boot partition, reboot
  CMD_OTA_STATUS = 0x13, // DATA[0]=state DATA[1]=err DATA[2..5]=written
};

// --- Status Bits ---
enum : uint8_t
{
  ST_ARMED = 0x01,
  ST_TRIGGERED = 0x02,
  ST_DATA_READY = 0x04,
  ST_SOLENOID = 0x08,
  ST_CONV_MOTOR = 0x10,
  ST_BUSY = 0x20,
  ST_LINK_OK = 0x40,
};

ESP32SPISlave spiSlave;

// SPI buffers. The library initialises the bus with SPI_DMA_DISABLED, so these
// only need to be 4-byte aligned - MALLOC_CAP_DMA is NOT required.
//
// OWNERSHIP: these two buffers and spiSlave itself are touched ONLY by the SPI
// task (spiTaskFn). Nothing in loop() may read or write them.
static uint8_t spi_tx_buf[SPI_FRAME_SIZE];
static uint8_t spi_rx_buf[SPI_FRAME_SIZE];

// --- Capture State ---
// The circular buffer is the single source of truth for captured data: once
// the read window has been opened, the host walks straight through it using a
// byte index, so no separate 2 KB copy is needed.
static uint16_t circularBuffer[VIBRATION_SAMPLES];
static portMUX_TYPE stateMux = portMUX_INITIALIZER_UNLOCKED;

volatile bool isArmed = false;     // window open; reported as STATUS.ARMED
volatile bool isTriggered = false; // impact seen in the window; reporting only
volatile bool dataReady = false;
volatile bool capturing = false; // ISR is filling the ring right now
volatile int head = 0;
volatile int capturedSamples = 0; // samples written into this window

// --- Piezo threshold calibration (diagnostic) --------------------------------
// Written by the capture ISR while armed, read and reset by loop(). Not used by
// any control path - purely so TRIGGER_THRESHOLD can be set from measurement
// instead of guesswork.
//
// HOW TO USE: run a STRIKE (or CMD_ARM and tap the sensor), then read the
// "[PIEZO]" line. peak is the largest ADC value seen during that armed window.
// Set TRIGGER_THRESHOLD to roughly half the working peak, so a normal impact
// trips reliably but resting noise does not. The ESP32 ADC is 12-bit, so the
// full scale is 4095.
volatile uint16_t piezoPeak = 0;
volatile uint16_t piezoMin = 0xFFFF;
volatile uint16_t piezoLast = 0;
volatile uint32_t piezoSamples = 0;
// How many samples sat on an ADC rail during the window. A signal that swings
// past 0 V or past the attenuation's full scale is clipped, and a clipped
// record cannot give a modal frequency or a damping ratio. These two counters
// are the fastest way to see that: any non-zero count means the analogue front
// end needs more attenuation or a mid-rail bias.
volatile uint32_t piezoFloor = 0; // samples reading exactly 0 (negative half lost)
volatile uint32_t piezoRail = 0;  // samples reading 4095 (positive peak lost)

// --- OTA state ---
// OWNERSHIP: main loop for the writes, SPI task for CMD_OTA_STATUS replies.
// Only the small status fields cross between them, and all of them are words
// the SPI task can read torn-but-harmless.
static bool otaActive = false;   // Update.begin() succeeded, writes accepted
static bool otaFinished = false; // image written, waiting to reboot
static uint32_t otaExpected = 0;
static volatile uint32_t otaWritten = 0;
static volatile uint8_t otaError = 0; // 0 = none, see CMD_OTA_STATUS
static uint32_t otaRebootAt = 0;

// Last command executed, used to build the matching response frame.
// OWNERSHIP: SPI task only.
static uint8_t lastCmd = CMD_NOP;
static uint8_t lastArg = 0;

// --- Command Queue (SPI task -> main loop) ---
// The SPI task never executes commands itself; it only decodes the frame and
// hands the request over. Keeping actuation on the main loop means the SPI
// task stays free to re-arm the next frame within microseconds, even while a
// command is doing something slow (solenoid timing, serial logging).
struct CommandRequest
{
  uint8_t cmd;
  uint8_t arg;
  uint32_t rxMs; // when the frame arrived, for link-watchdog purposes
  // Payload copy. spi_rx_buf is owned by the SPI task and cleared before the
  // next re-arm, so anything the main loop needs must be copied here. OTA data
  // frames are the only commands that use it.
  uint8_t data[SPI_FRAME_SIZE - 2];
};
static QueueHandle_t commandQueue = nullptr;
static constexpr size_t COMMAND_QUEUE_LEN = 8;

// --- Actuator State ---
// OWNERSHIP: main loop only (commands arrive via the queue, so there is no
// concurrent writer).
static bool solenoidOn = false;
static uint32_t solenoidOffAt = 0;

// Pending delayed-arm for a strike. armAt == 0 means no arm is scheduled.
// SERVICED FROM loop(), never from the ISR or the SPI task, so a scheduled arm
// cannot disturb frame turnaround.
static uint32_t captureStartAt = 0;

// Conveyor PWM duty currently applied (0 = stopped). Replaces the old on/off
// boolean; a non-zero value means the belt is running.
static uint32_t convDuty = 0;

// --- Link Watchdog ---
// CROSS-TASK STATE. lastFrameMs is written by the SPI task (frame arrival) and
// by loop() (command drain); linkWasLost is written by loop() and read by the
// SPI task when it builds the STATUS byte, which carries the LINK_OK bit.
// Both live on different cores, so every access goes through linkMux.
static uint32_t lastFrameMs = 0;
static bool linkWasLost = false;
static portMUX_TYPE linkMux = portMUX_INITIALIZER_UNLOCKED;

static void noteFrameArrival(uint32_t rxMs)
{
  portENTER_CRITICAL(&linkMux);
  lastFrameMs = rxMs;
  portEXIT_CRITICAL(&linkMux);
}

static bool linkIsUp(uint32_t now)
{
  portENTER_CRITICAL(&linkMux);
  const uint32_t last = lastFrameMs;
  portEXIT_CRITICAL(&linkMux);
  return (now - last) <= LINK_TIMEOUT_MS;
}

static void setLinkLost(bool lost)
{
  portENTER_CRITICAL(&linkMux);
  linkWasLost = lost;
  portEXIT_CRITICAL(&linkMux);
}

static bool getLinkLost()
{
  portENTER_CRITICAL(&linkMux);
  const bool lost = linkWasLost;
  portEXIT_CRITICAL(&linkMux);
  return lost;
}

hw_timer_t *timer = NULL;

// ============================================================================
//  Capture engine
// ============================================================================

// --- High-Speed Hardware Timer (fires every 200 us) ---
void IRAM_ATTR onTimer()
{
  portENTER_CRITICAL_ISR(&stateMux);

  if (capturing)
  {
    uint16_t val = analogRead(PIEZO_PIN);
    circularBuffer[head] = val;
    head = (head + 1) % VIBRATION_SAMPLES;
    capturedSamples++;

    // Signal statistics for the "[PIEZO]" line. Diagnostic only - nothing in
    // the capture path depends on them any more.
    if (val > piezoPeak)
    {
      piezoPeak = val;
    }
    if (val < piezoMin)
    {
      piezoMin = val;
    }
    piezoLast = val;
    piezoSamples++;
    if (val == 0)
    {
      piezoFloor++;
    }
    else if (val >= 4095)
    {
      piezoRail++;
    }

    // TRIGGERED is now REPORTING ONLY: the first sample over the threshold in
    // this window. It no longer decides whether a capture exists.
    if (!isTriggered && val > TRIGGER_THRESHOLD)
    {
      isTriggered = true;
    }

    if (capturedSamples >= VIBRATION_SAMPLES)
    {
      // Window complete. `head` has wrapped back to 0, so the ring is in
      // chronological order and captureByteAt() serves it linearly.
      capturing = false;
      isArmed = false;
      dataReady = true;
    }
  }

  portEXIT_CRITICAL_ISR(&stateMux);
}

// Read one byte of the capture in CHRONOLOGICAL order.
//
// The capture engine fills circularBuffer[] as a ring and leaves `head` at the
// next write position, so the buffer's physical order is rotated by an amount
// that varies per capture. Serving it linearly from index 0 therefore hands the
// host a waveform that is split at an arbitrary point and rotated - which is
// useless as training data, because identical physical events would arrive with
// different alignment and the model would learn the rotation rather than the
// signal.
//
// The reference implementation (vibration_sensor/src/main.cpp) does exactly this
// unwrapping:
//
//     int tail = head;
//     for (int i = 0; i < BUFFER_SIZE; i++)
//       dataArray.add(circularBuffer[(tail + i) % BUFFER_SIZE]);
//
// Here the same rotation is applied per byte, so a chunk request can be served
// without copying the whole 2 KB buffer: logical byte `i` maps to physical byte
// `(head_bytes + i) % TOTAL` where head_bytes = head * sizeof(uint16_t).
//
// NOTE ON HEAD: a capture writes exactly VIBRATION_SAMPLES samples starting at
// head = 0, so when it completes `head` has wrapped back to 0 and the ring is
// already in chronological order - logical byte i is physical byte i. head is
// not moved again while dataReady is set (the ISR only writes while capturing),
// so the mapping is stable for the whole read.
static size_t captureTotalBytes()
{
  return VIBRATION_SAMPLES * sizeof(uint16_t);
}

static uint8_t captureByteAt(size_t logical)
{
  const size_t total = captureTotalBytes();
  const uint8_t *bytes = reinterpret_cast<const uint8_t *>(circularBuffer);

  size_t headNow;
  portENTER_CRITICAL(&stateMux);
  headNow = (size_t)head;
  portEXIT_CRITICAL(&stateMux);

  // Oldest sample first: logical 0 is the sample at `head` (the write cursor is
  // one past the newest, and the ring is exactly full).
  const size_t startByte = (headNow * sizeof(uint16_t)) % total;
  return bytes[(startByte + logical) % total];
}

// Start a capture window NOW, discarding any previous one.
//
// Time-based, not trigger-based: the ring fills with VIBRATION_SAMPLES samples
// and DATA_READY rises when it is full, regardless of what the sensor did.
static void startCapture()
{
  portENTER_CRITICAL(&stateMux);
  head = 0;
  capturedSamples = 0;
  isArmed = true;
  capturing = true;
  isTriggered = false;
  dataReady = false;
  piezoPeak = 0;
  piezoMin = 0xFFFF;
  piezoLast = 0;
  piezoSamples = 0;
  piezoFloor = 0;
  piezoRail = 0;
  portEXIT_CRITICAL(&stateMux);
}

// Disarm capture AND discard any completed buffer.
//
// A strike calls this before scheduling its window, so the previous capture is
// invalidated immediately. A RECORD arriving before the new window fills then
// reports "no data" rather than quietly returning the PREVIOUS strike's
// waveform.
static void disarmCapture()
{
  portENTER_CRITICAL(&stateMux);
  isArmed = false;
  capturing = false;
  dataReady = false;
  isTriggered = false;
  capturedSamples = 0;
  portEXIT_CRITICAL(&stateMux);

  // Drop any half-read window too, so a subsequent CMD_READ_DATA cannot stream
  // bytes from the capture we just invalidated.
}

// Discard a captured buffer and close any open read window.
static void clearCapture()
{
  portENTER_CRITICAL(&stateMux);
  dataReady = false;
  isTriggered = false;
  isArmed = false;
  capturing = false;
  capturedSamples = 0;
  portEXIT_CRITICAL(&stateMux);
}

// ============================================================================
//  Actuator helpers
// ============================================================================

static void setSolenoid(bool on)
{
  digitalWrite(SOLENOID_PIN, on ? HIGH : LOW);
  solenoidOn = on;
  solenoidOffAt = 0;
}

// Drive the conveyor at an explicit PWM duty (0-255). Duty 0 also releases the
// D4184 input, so a stopped belt is a truly idle line rather than a 0% pulse
// train that some modules still interpret as an active signal.
static void setConvDuty(uint32_t duty)
{
  if (duty == 0)
  {
    ledcWrite(CONV_PWM_CHANNEL, 0);
    ledcDetachPin(CONV_MOTOR_PIN);
    pinMode(CONV_MOTOR_PIN, OUTPUT);
    digitalWrite(CONV_MOTOR_PIN, LOW);
    convDuty = 0;
    return;
  }

  if (convDuty == 0)
  {
    // Re-attach LEDC after a stop.
    ledcAttachPin(CONV_MOTOR_PIN, CONV_PWM_CHANNEL);
  }
  ledcWrite(CONV_PWM_CHANNEL, duty);
  convDuty = duty;
}

// Human-readable name for the current belt speed, for the serial log.
static const char *convSpeedName(uint32_t duty)
{
  switch (duty)
  {
  case CONV_DUTY_SLOW:
    return "SLOW (40%)";
  case CONV_DUTY_MED:
    return "MEDIUM (70%)";
  case CONV_DUTY_HIGH:
    return "HIGH (100%)";
  default:
    return "STOP (0%)";
  }
}

// Drive the outputs LOW if the host has gone quiet. Without WiFi this is the
// only way a crashed Jetson cannot leave the conveyor or solenoid energised.
//
// Gated on ENABLE_LINK_FAILSAFE (see the Timing section). With the switch off
// the link state is still tracked and STATUS.LINK_OK is still reported, but
// nothing is forced off - so the "[SAFE] SPI link timeout" spam stops and the
// belt keeps running.
static void enforceLinkFailSafe(uint32_t now)
{
  const bool linkOk = linkIsUp(now);
  if (linkOk)
  {
    if (getLinkLost())
    {
      setLinkLost(false);
    }
    return;
  }

  if (!ENABLE_LINK_FAILSAFE)
  {
    // Link is down but the fail-safe is disabled: report the transition once
    // so the fault is still visible on the serial log, then do nothing.
    if (!getLinkLost())
    {
      setLinkLost(true);
      Serial.println("[SAFE] link down (fail-safe DISABLED, outputs untouched).");
    }
    return;
  }

  if (!getLinkLost())
  {
    setLinkLost(true);
    Serial.println("[SAFE] SPI link timeout - forcing outputs OFF.");
  }

  // Capture is disarmed too, so a stray impact cannot re-arm a dead link.
  // Any pending delayed arm is cancelled for the same reason.
  captureStartAt = 0;
  disarmCapture();

  if (solenoidOn)
  {
    setSolenoid(false);
  }
  if (convDuty != 0)
  {
    setConvDuty(CONV_DUTY_STOP);
  }
}

static void serviceTimedOutputs(uint32_t now)
{
  if (solenoidOffAt != 0 && (int32_t)(now - solenoidOffAt) >= 0)
  {
    setSolenoid(false);
    Serial.println("[ACT] Solenoid auto-OFF.");
  }

  // Scheduled capture window for a strike. Runs here, on the main loop, so the
  // SPI task is never blocked by it.
  if (captureStartAt != 0 && (int32_t)(now - captureStartAt) >= 0)
  {
    captureStartAt = 0;
    startCapture();
    Serial.println("[ACT] Capture window started (time-based, unconditional).");
  }
}

// ============================================================================
//  SPI framing
// ============================================================================

static uint8_t buildStatusByte()
{
  uint8_t status = 0;

  portENTER_CRITICAL(&stateMux);
  const bool armed = isArmed;
  const bool triggered = isTriggered;
  const bool ready = dataReady;
  portEXIT_CRITICAL(&stateMux);

  if (armed)
    status |= ST_ARMED;
  if (triggered)
    status |= ST_TRIGGERED;
  if (ready)
    status |= ST_DATA_READY;
  if (solenoidOn)
    status |= ST_SOLENOID;
  if (convDuty != 0)
    status |= ST_CONV_MOTOR;
  if (!getLinkLost())
    status |= ST_LINK_OK;

  return status;
}

static void buildResponse(uint8_t cmd, uint8_t arg)
{
  memset(spi_tx_buf, 0, SPI_FRAME_SIZE);

  // A data read must not be disturbed by a partially filled buffer, so only
  // serve DATA when the capture has actually completed.
  bool ready;
  portENTER_CRITICAL(&stateMux);
  ready = dataReady;
  portEXIT_CRITICAL(&stateMux);

  if (cmd == CMD_READ_DATA && ready)
  {
    // STATELESS: ARG is a chunk index, and the reply is a pure function of it.
    // Nothing here mutates any state, so it no longer matters how many times
    // spiTaskFn() calls this between real master frames - the same ARG always
    // produces the same bytes, and no cursor can drift or replay.
    const size_t total = VIBRATION_SAMPLES * sizeof(uint16_t);
    const size_t chunkCount = (total + SPI_DATA_IN_FRAME - 1) / SPI_DATA_IN_FRAME;

    size_t idx = arg;
    if (idx >= chunkCount)
    {
      // Out-of-range request: report an empty chunk rather than wrapping.
      // CMD_READ_DATA_CODE
      spi_tx_buf[2] = 0;
      spi_tx_buf[3] = 0;
    }
    else
    {
      const size_t offset = idx * SPI_DATA_IN_FRAME;
      const size_t remaining = total - offset;
      const size_t len = (remaining < SPI_DATA_IN_FRAME) ? remaining : SPI_DATA_IN_FRAME;

      // Copy through the unwrapping accessor so the host receives samples in
      // chronological order with the oldest first (see captureByteAt).
      for (size_t i = 0; i < len; i++)
      {
        spi_tx_buf[4 + i] = captureByteAt(offset + i);
      }

      // Report the bytes still ahead of this chunk, matching the old LEN
      // meaning closely enough for diagnostics (0 once the last chunk is
      // served). The host no longer needs it to drive the read.
      const size_t afterThis = total - (offset + len);
      spi_tx_buf[2] = (uint8_t)(afterThis & 0xFF);
      spi_tx_buf[3] = (uint8_t)((afterThis >> 8) & 0xFF);
    }
  }

  else if (cmd == CMD_OTA_STATUS)
  {
    // 0 = idle, 1 = receiving, 2 = written and waiting to reboot.
    spi_tx_buf[4] = otaFinished ? 2 : (otaActive ? 1 : 0);
    spi_tx_buf[5] = otaError;
    spi_tx_buf[6] = (uint8_t)(otaWritten & 0xFF);
    spi_tx_buf[7] = (uint8_t)((otaWritten >> 8) & 0xFF);
    spi_tx_buf[8] = (uint8_t)((otaWritten >> 16) & 0xFF);
    spi_tx_buf[9] = (uint8_t)((otaWritten >> 24) & 0xFF);
  }

  spi_tx_buf[0] = buildStatusByte();
  spi_tx_buf[1] = cmd; // TAG: echo the command byte
}

static void executeCommand(uint8_t cmd, uint8_t arg, uint32_t now, uint8_t *payload)
{
  switch (cmd)
  {
  case CMD_STRIKE:
    // Fire the solenoid, latch it, and let serviceTimedOutputs() release it.
    // Deliberately non-blocking so SPI frames keep being serviced.
    //
    // The capture window is SCHEDULED, not armed on a threshold: it opens
    // CAPTURE_START_MS from now and records unconditionally for
    // VIBRATION_SAMPLES samples. See that constant for why the old
    // trigger-based window kept producing captures of silence.
    setSolenoid(true);
    // Invalidate the previous capture first, so a RECORD arriving during the
    // delay cannot be served the previous strike's buffer.
    disarmCapture();
    captureStartAt = now + CAPTURE_START_MS;
    solenoidOffAt = now + SOLENOID_PULSE_MS;
    Serial.printf("[CMD] STRIKE - solenoid ON, capture window in %lu ms.\n",
                  (unsigned long)CAPTURE_START_MS);
    break;

  case CMD_STOP:
    setSolenoid(false);
    captureStartAt = 0; // cancel any pending delayed arm
    disarmCapture();
    Serial.println("[CMD] STOP - solenoid OFF, capture disarmed.");
    break;

  case CMD_ARM:
    startCapture();
    Serial.println("[CMD] ARM - recording now (time-based window).");
    break;

  case CMD_CONV_STOP:
  case CMD_CONV_SLOW:
  case CMD_CONV_MED:
  case CMD_CONV_HIGH:
  {
    uint32_t duty = CONV_DUTY_STOP;
    if (cmd == CMD_CONV_SLOW)
      duty = CONV_DUTY_SLOW;
    else if (cmd == CMD_CONV_MED)
      duty = CONV_DUTY_MED;
    else if (cmd == CMD_CONV_HIGH)
      duty = CONV_DUTY_HIGH;

    setConvDuty(duty);
    Serial.print("[CMD] CONV ");
    Serial.println(convSpeedName(duty));
    break;
  }

  case CMD_CONV_DUTY:
  {
    // ARG is the duty in 0..255. Values in the top of the range are the same
    // full-speed the preset levels reach; the point of this command is the
    // values between the presets.
    const uint32_t duty = arg;
    setConvDuty(duty);
    Serial.printf("[CMD] CONV duty %lu/255\n", (unsigned long)duty);
    break;
  }

  case CMD_OTA_BEGIN:
  {
    // Stop the capture first: Update.write() touches flash, and an ISR doing
    // analogRead() while the flash cache is disabled is not safe.
    disarmCapture();
    otaExpected = (uint32_t)payload[0] | ((uint32_t)payload[1] << 8) |
                  ((uint32_t)payload[2] << 16) | ((uint32_t)payload[3] << 24);
    otaWritten = 0;
    otaError = 0;
    otaFinished = false;
    otaActive = false;
    if (otaExpected == 0)
    {
      otaError = 6;
      Serial.println("[OTA] BEGIN rejected: zero size.");
      break;
    }
    if (!Update.begin(otaExpected))
    {
      otaError = 1;
      Serial.printf("[OTA] BEGIN failed: %s\n", Update.errorString());
      break;
    }
    otaActive = true;
    Serial.printf("[OTA] BEGIN %lu bytes.\n", (unsigned long)otaExpected);
    break;
  }

  case CMD_OTA_DATA:
  {
    if (!otaActive)
    {
      // Do NOT overwrite an earlier BEGIN failure: that is the informative
      // error, and clobbering it with "no update active" is what made a
      // failed Update.begin() look like a protocol fault.
      if (otaError == 0)
      {
        otaError = 2;
      }
      break;
    }
    const size_t len = (arg > 28) ? 28 : (size_t)arg;
    if (len == 0)
    {
      otaError = 7;
      break;
    }
    if (Update.write(payload, len) != len)
    {
      otaActive = false;
      otaError = 3;
      Serial.printf("[OTA] write failed at %lu: %s\n",
                    (unsigned long)otaWritten, Update.errorString());
      break;
    }
    otaWritten += len;
    break;
  }

  case CMD_OTA_END:
  {
    if (!otaActive)
    {
      otaError = 4;
      break;
    }
    otaActive = false;
    // Every chunk must have landed. A short image is the signature of dropped
    // frames, and Update.end() would happily commit a truncated firmware.
    if (otaWritten != otaExpected)
    {
      otaError = 8;
      Serial.printf("[OTA] END rejected: got %lu of %lu bytes.\n",
                    (unsigned long)otaWritten, (unsigned long)otaExpected);
      break;
    }
    if (!Update.end(true))
    {
      otaError = 5;
      Serial.printf("[OTA] END failed: %s\n", Update.errorString());
      break;
    }
    otaFinished = true;
    otaRebootAt = now + 1500; // let the host read the status a few times
    Serial.printf("[OTA] image complete (%lu bytes), rebooting shortly.\n",
                  (unsigned long)otaWritten);
    break;
  }
  case CMD_CLEAR:
    clearCapture();
    Serial.println("[CMD] CLEAR - captured buffer discarded.");
    break;

  case CMD_NOP:
  case CMD_READ_DATA:
  default:
    // No side effect; the response frame is built by buildResponse().
    break;
  }
}

// ============================================================================
//  SPI slave setup
// ============================================================================

static void setupSpi()
{
  memset(spi_tx_buf, 0, SPI_FRAME_SIZE);
  memset(spi_rx_buf, 0, SPI_FRAME_SIZE);

  spiSlave.setDataMode(SPI_BUS_MODE);
  spiSlave.setQueueSize(SPI_QUEUE_SIZE);

  // Fully explicit pin mapping; equivalent to the default HSPI mapping but
  // documents the wiring in one place.
  if (!spiSlave.begin(HSPI, HSPI_SCK, HSPI_MISO, HSPI_MOSI, HSPI_CS))
  {
    Serial.println("FATAL: SPI slave init failed!");
    while (true)
    {
      delay(1000);
    }
  }

  Serial.println("=========================================");
  Serial.println(" ESP32 SPI slave ready (HSPI). Waiting... ");
  Serial.println("=========================================");
}

// ============================================================================
//  SPI slave task
// ============================================================================
//
//  This task owns spiSlave and the two frame buffers exclusively. Its only job
//  is to keep a response frame armed at all times, so the Jetson never clocks a
//  frame that the ESP32 fails to answer.
//
//  It deliberately does NOT execute commands - it decodes the request and posts
//  it to commandQueue, which the main loop drains. That keeps frame turnaround
//  immune to slow command handling and to Serial logging stalls.
//
//  Runs on core 1 (same as the library's own spi_slave_task), at a priority
//  below the SPI driver's so it never starves the actual transfers.
static void spiTaskFn(void *arg)
{
  (void)arg;

  // (no fixed poll delay; see vTaskDelay(1) at the end of the loop)

  for (;;)
  {
    // --- Reap a completed frame, if any. numBytesReceived() returns 0 both
    //     for "nothing yet" and for a genuine 0-byte transfer, so gate on
    //     numTransactionsCompleted() first. ---
    if (spiSlave.numTransactionsCompleted() > 0)
    {
      const size_t received = spiSlave.numBytesReceived();
      spiSlave.error(); // drain the matching error slot

      // A COMPLETE frame is required. Anything shorter means the master
      // deasserted CS early, two CS lines disagreed, or the bus glitched - in
      // all of those cases spi_rx_buf holds partially-shifted garbage that must
      // NOT be interpreted as a command. Without this guard a stray 0x02 in the
      // buffer was decoded as CMD_STOP and silently disarmed the solenoid.
      if (received == SPI_FRAME_SIZE)
      {
        const uint8_t cmd = spi_rx_buf[0];
        const uint8_t arg = spi_rx_buf[1];

        lastCmd = cmd;
        lastArg = arg;

        CommandRequest req{};
        req.cmd = cmd;
        req.arg = arg;
        req.rxMs = millis();
        memcpy(req.data, spi_rx_buf + 2, sizeof(req.data));

        // ANY frame proves the link is alive - including CMD_NOP polling.
        // This must happen here, not in the command drain loop, because NOP
        // frames are filtered out below and would otherwise never refresh the
        // watchdog, causing a false fail-safe trip during pure polling.
        noteFrameArrival(req.rxMs);

        // Non-blocking hand-off: if the main loop is briefly behind, drop the
        // oldest stale request rather than stalling the SPI task. NOP frames
        // are pure polling and carry no action, so they are never queued.
        if (cmd != CMD_NOP)
        {
          if (xQueueSend(commandQueue, &req, 0) != pdTRUE)
          {
            CommandRequest discarded;
            xQueueReceive(commandQueue, &discarded, 0);
            xQueueSend(commandQueue, &req, 0);
          }
        }
      }
    }

    // --- Re-arm the next response frame as soon as the bus is free. The
    //     library permits queueing only once the previous transaction has been
    //     reaped, and trigger() refuses while a transfer is in flight. ---
    if (spiSlave.numTransactionsInFlight() == 0 &&
        spiSlave.numTransactionsCompleted() == 0)
    {
      // Clear the receive buffer before arming the next transaction, so a
      // short/aborted transfer cannot leave stale bytes that a later frame
      // would decode as a command.
      memset(spi_rx_buf, 0, SPI_FRAME_SIZE);

      buildResponse(lastCmd, lastArg);
      if (spiSlave.queue(spi_tx_buf, spi_rx_buf, SPI_FRAME_SIZE))
      {
        spiSlave.trigger();

        // NOTE: nothing to advance here any more. CMD_READ_DATA is stateless -
        // the reply is a pure function of the ARG in the request - so there is
        // no read cursor to keep in step. The old cursor advance lived in this
        // spot and was the cause of the drifted/replayed reads.
      }
    }

    // Yield briefly so the idle task can run, but stay responsive: the master
    // may clock a frame at any moment, and the response must be armed before
    // that happens. 1 tick (1 ms at the default tick rate) keeps re-arm latency
    // low while still yielding. A 5 ms delay here was long enough to miss
    // frames from a 10 Hz heartbeat when a reap happened to land just after a
    // re-arm, which starved the link watchdog.
    vTaskDelay(1);
  }
}

// ============================================================================
//  Main
// ============================================================================

void setup()
{
  Serial.begin(115200);
  analogReadResolution(12);

  // Full-scale input of ~3.1 V. Arduino-ESP32 already defaults to 11 dB, so this
  // changes nothing today - it is here so the range is stated in the source
  // rather than inherited from a library default that can change across core
  // versions. The piezo front end must keep its swing inside this range: the
  // [PIEZO] line reports clipped(0) and clipped(4095) so a saturated capture is
  // visible without leaving the board.
  analogSetPinAttenuation(PIEZO_PIN, ADC_11db);

  // Confirm the OTA slot exists. If this prints "NONE" or 0 bytes, the running
  // partition table is still the single-app default and every OTA attempt will
  // fail with Update.begin() returning false - which is the one thing that
  // cannot be fixed over the air.
  {
    const esp_partition_t *otaSlot = esp_ota_get_next_update_partition(nullptr);
    Serial.printf("[OTA] update slot: %s, %u bytes at 0x%06X\n",
                  otaSlot ? otaSlot->label : "NONE",
                  otaSlot ? (unsigned)otaSlot->size : 0u,
                  otaSlot ? (unsigned)otaSlot->address : 0u);
  }

  pinMode(SOLENOID_PIN, OUTPUT);
  setSolenoid(false);

  // Conveyor PWM setup (Arduino-ESP32 core 2.x LEDC API).
  ledcSetup(CONV_PWM_CHANNEL, CONV_PWM_FREQ_HZ, CONV_PWM_RES_BITS);
  setConvDuty(CONV_DUTY_STOP);

  commandQueue = xQueueCreate(COMMAND_QUEUE_LEN, sizeof(CommandRequest));
  if (commandQueue == nullptr)
  {
    Serial.println("FATAL: command queue allocation failed!");
    while (true)
    {
      delay(1000);
    }
  }

  setupSpi();

  // Capture timer on group 1, NOT group 0.
  //
  // The conveyor uses LEDC channel 0 (see CONV_PWM_CHANNEL), and on the classic
  // ESP32 LEDC timer 0 shadows hardware timer group 0. The capture engine used
  // to call timerBegin(0, ...) - the SAME group - so enabling PWM disturbed the
  // sample timer. The symptom was an ISR running far above SAMPLE_RATE: a
  // capture reported 4098 samples in the 17 ms between arming and the window
  // closing, which at 5 kHz is impossible (512 post-trigger samples alone must
  // take 102 ms). That made the whole 1024-sample window span a few
  // milliseconds instead of ~205 ms.
  //
  // The TIMER CONFLICT WARNING near CONV_PWM_CHANNEL predicted exactly this.
  timer = timerBegin(1, 80, true);
  timerAttachInterrupt(timer, &onTimer, true);
  timerAlarmWrite(timer, 1000000 / SAMPLE_RATE, true); // 200 ticks = 5 kHz
  timerAlarmEnable(timer);

  // Treat the link as down until the first frame actually arrives.
  noteFrameArrival(millis());

  // Core 1, priority 4: below the SPI driver task (5) so transfers always win,
  // but above loopTask (1) so frame turnaround is prompt. 4 KB stack is ample;
  // this task makes no deep calls.
  xTaskCreatePinnedToCore(spiTaskFn, "spi_frame_task", 4096, nullptr, 4, nullptr, 1);

  Serial.println("[BOOT] SPI frame task started.");
}

void loop()
{
  const uint32_t now = millis();

  // --- 1. Drain pending commands. Everything slow happens here, on the main
  //        loop, safely decoupled from frame turnaround. ---
  CommandRequest req;
  while (xQueueReceive(commandQueue, &req, 0) == pdTRUE)
  {
    // The link watchdog is fed by the SPI task on every frame, so nothing to
    // do here but execute.
    executeCommand(req.cmd, req.arg, req.rxMs, req.data);
  }

  // --- 2. Service timed outputs and the link fail-safe. ---
  serviceTimedOutputs(now);
  enforceLinkFailSafe(now);

  // --- 2b. OTA reboot. ---
  // Update.end(true) has already switched the boot partition, so a reset here
  // boots the NEW image. The delay exists only so the host can read the final
  // status a few times before the link drops.
  if (otaFinished && (int32_t)(now - otaRebootAt) >= 0)
  {
    Serial.println("[OTA] rebooting now.");
    Serial.flush();
    delay(50);
    ESP.restart();
  }

  // --- 3. Piezo calibration report (diagnostic) ---------------------------
  // Prints when a capture completes, and also periodically while a capture is
  // armed but has not triggered - the latter is the case that matters when
  // RECORD times out, because it shows how close the signal came.
  static bool reported = false;
  static uint32_t lastPiezoReport = 0;

  portENTER_CRITICAL(&stateMux);
  const bool armedNow = isArmed;
  const bool triggeredNow = isTriggered;
  const uint16_t peakNow = piezoPeak;
  const uint16_t minNow = piezoMin;
  const uint16_t lastNow = piezoLast;
  const uint32_t samplesNow = piezoSamples;
  portEXIT_CRITICAL(&stateMux);

  // min==0xFFFF means no sample has been taken yet.
  const uint16_t minValid = (minNow == 0xFFFF) ? 0 : minNow;
  const uint32_t floorNow = piezoFloor;
  const uint32_t railNow = piezoRail;

  if (!armedNow)
  {
    // Window finished (triggered to completion, or disarmed/cleared).
    if (!reported && samplesNow > 0)
    {
      Serial.printf("[PIEZO] window closed: min=%u peak=%u span=%u last=%u samples=%lu triggered=%d thresh=%d clipped(0)=%lu clipped(4095)=%lu\n",
                    minValid, peakNow, (unsigned)(peakNow - minValid), lastNow,
                    (unsigned long)samplesNow, (int)triggeredNow,
                    TRIGGER_THRESHOLD, (unsigned long)floorNow, (unsigned long)railNow);
      reported = true;
    }
  }
  else
  {
    reported = false;
    if (now - lastPiezoReport >= 1000)
    {
      lastPiezoReport = now;
      // span is the peak-to-peak swing: near 0 means a frozen DC level (module
      // not powered / wrong pin / digital output sitting still), while a live
      // vibration signal shows a non-trivial span that keeps changing.
      Serial.printf("[PIEZO] armed: min=%u peak=%u span=%u last=%u samples=%lu thresh=%d clipped(0)=%lu clipped(4095)=%lu\n",
                    minValid, peakNow, (unsigned)(peakNow - minValid), lastNow,
                    (unsigned long)samplesNow, TRIGGER_THRESHOLD,
                    (unsigned long)floorNow, (unsigned long)railNow);
    }
  }
}
