#include "imu_capture.h"

// Arduino.h stays in the implementation: the header is pure C++ so the
// host tests in firmware/host-tests/ can include it (same convention as
// sample_sanitizer.h).
#include <Arduino.h>
#include <Wire.h>

// pinDefinitions.h (USE_ARDUINO_PINOUT): full PinDescription so the
// round-12 PROBE i2cmap can print the VARIANT's authoritative PinName
// for the Wire1 pins (g_APinDescription[PIN_WIRE_SDA1/SCL1].name) —
// measured evidence, not a hardcoded assertion.
#include "pinDefinitions.h"

#include <Arduino_BMI270_BMM150.h>
#include <math.h>

// mbed HAL GPIO — level read of the BMI270 INT1 (watermark) pin.
#include "hal/gpio_api.h"

namespace {

// Unit conversions (library reports g and deg/s; protocol requires SI).
constexpr float kGToMps2 = 9.80665f;
constexpr float kDpsToRad = 0.017453292519943295f;  // pi / 180
// Saturation thresholds (SI): flag when |value| is within ~2.5% of the
// configured range limits (+/-16 g = 156.9064 m/s^2, +/-2000 dps).
constexpr float kAccelSatMps2 = 38.245935f;  // 3.9 g
constexpr float kGyroSatRadS = 33.161356f;   // 1900 dps

// Limits enforced by sanitizeSample before any sample reaches the ring.
const capture::SanitizeLimits kSanitizeLimits;

// FIFO read size for one drain batch: a MULTIPLE OF 12 (one accel+gyro
// tick) so successive reads stay tick-aligned — reading any other size
// would start the next read mid-tick and corrupt every following batch.
constexpr uint16_t kFifoReadBytes =
    uint16_t(ImuCapture::kDrainBatchPairs) * 12u;

// Per-transaction load timing (round 7). bmi2_read_fifo_data() is a
// black box — FIFO_DATA read + APS delay + FIFO_CONFIG read — so round
// 6 could only time it as one block and left ~4-5 ms of the 10.3 ms
// load unattributed. These wrappers replace dev->read/dev->delay_us
// (installed once in ImuCapture::begin, chained to the library's
// originals) and stamp every transaction inside the driver;
// loadWatermarkBatch() snapshots them per load. Cost: four micros()
// calls per transaction (µs-scale) against ms-scale reads.
bmi2_read_fptr_t gBmi2Read = nullptr;
bmi2_delay_fptr_t gBmi2Delay = nullptr;
uint32_t gTxnFifoDataUs = 0;  // BMI2_FIFO_DATA_ADDR read (192 B batch)
uint32_t gTxnCfgReadUs = 0;   // other register reads (FIFO_CONFIG 2 B)
uint32_t gTxnDelayUs = 0;     // driver delay inside the load (APS wait)

// ---------------------------------------------------------------------------
// Rounds 9-12: TWIM EasyDMA burst read — the tdata fix.
//
// ROUND 12 — INSTANCE IDENTIFICATION (the whole saga's root cause):
// the round-11 money line read `pscl=FFFFFFFF psda=FFFFFFFF` on the
// block this code drove — PSEL reset/Disconnected (bit31=1 per
// nrf52840_bitfields.h: CONNECT_Disconnected=1) = the pins were NEVER
// configured there, while stock I2C works. Evidence that the wire lives
// on TWI0 (0x40003000), not TWI1 (0x40004000):
//   (1) TWI1.PSEL.SCL/SDA = 0xFFFFFFFF (never touched) — mbed's nrfx_twi
//       writes PSEL at init, so mbed's Wire1 is NOT bound to TWI1;
//   (2) TWI0.FREQUENCY (0x40003524) reads K400 and the only code that
//       can write K400 there is the Wire1.setClock path (our direct
//       write always targeted 0x40004524 = TWI1) — round-6's reading of
//       i2c_frequency as "cache-only" was wrong; the bus timing (192 B
//       in 5083 µs, far too fast for 100 kHz) independently proves the
//       wire is NOT at the nrfx init default;
//   (3) the variant binds Wire1 to P0.14/P0.15 (pins_arduino.h
//       PIN_WIRE_SDA1=30/SCL1=31 -> g_APinDescription[30]=P0_14
//       "SDA2", [31]=P0_15 "SCL2"; PinNames.h: I2C_SDA1 = p14) — the
//       instance assignment is mbed's runtime pinmap (pin_instance_i2c),
//       and rounds 9-11 proved by PSEL which instance it picked.
// So rounds 9-11 configured/transferred on a PINLESS, UNUSED block:
// that is why id=0, evA=4/toA=1/tamt=0 (TXSTARTED fires in the
// peripheral's state machine, nothing drives SCL/SDA, LASTTX never
// comes, no NACK because there is no bus) — all of it. The round-10
// shape-B board-kill correlation (builds 2/4 dead vs 3/5 alive) ran on
// that same pinless block, so its exact mechanism remains unproven from
// source (every op was base-relative and IRQ4 is unused by the stock
// path); shape B stays compile-time removed and this retarget removes
// the wrong-block class of risk entirely.
//
// kTwiBase is the SINGLE named instance constant — derived from the
// evidence above, not one of two hardcoded candidates. All TWIM-mode
// work (twimBurstRead, the ENABLE switch, applyTwiClock's direct
// FREQUENCY write, teardown) and the NVIC line follow it; the probe's
// PROBE i2cmap dump prints raw PSEL/ENABLE/FREQUENCY from BOTH bases
// every boot so the identification is hardware-confirmed each session.
//
// Round-12 hardening for operating on the ACTIVE block: on a failed
// transfer, TASKS_STOP + a bounded wait now runs BEFORE teardown —
// round-10 had it (as shape B's first step) and round-11 dropped it
// with shape B; without it the ENABLE=5 mode switch could land
// mid-transfer on the live bus.
//
// Register-map note (parsed from nrf52840.h, both struct views): ENABLE
// (0x500), PSEL.SCL/SDA (0x508/0x50C), FREQUENCY (0x524), ADDRESS
// (0x588), SHORTS (0x200) and the task/STOPPED/ERROR offsets are
// IDENTICAL between NRF_TWI_Type and NRF_TWIM_Type — TWI and TWIM are
// two modes of one block selected by ENABLE (5=TWI, 6=TWIM), which is
// exactly what this code switches. Only RXD/TXD differ (byte regs vs
// EasyDMA PTR/MAXCNT/AMOUNT/LIST), which is why TXD/RXD are re-armed
// per phase.
//
// Safety gate (fault-before-heartbeat rule): only called from the probe's
// chip-id validation and — after that passes — from timedBmi2Read for
// payloads >= kTwimMinBytes; both run strictly after heartbeat #1,
// begin()'s clock line is behavior-identical (it writes the same K400
// setClock already put there), every wait is bounded (timeout → STOP →
// teardown → stock fallback), the extended window is validation-only and
// bounded (100 ms), and NVIC IRQ3 is restored on every path.
constexpr uint32_t kTwiBase = 0x40003000UL;  // TWI0/TWIM0 — the Wire1-bound
                                              // instance (evidence above)
static_assert(kTwiBase == NRF_TWIM0_BASE, "kTwiBase must be the MDK TWIM0");
constexpr uint32_t kTwimMinBytes = 64;
constexpr uint32_t kTwimTimeoutSlackUs = 10000;
constexpr uint32_t kTwimExtWaitUs = 100000;  // diagnostic-only (validation)
// ROUND 11: shape B is proven toxic on this board (bisection in round-11
// docs). Compile-time off: unreachable in every flashed build; kept for
// review.
constexpr bool kTwimAllowShapeB = false;
bool gTwimOk = false;          // chip-id validated by the probe
uint8_t gTwimShape = 0;        // validated shape: 1=repeated start (2 unreachable)
uint32_t gTwimFallbacks = 0;   // burst attempts that fell back to stock

// Event-mask bits shared by TwimDiag prints:
//   1=STOPPED 2=ERROR 4=TXSTARTED 8=RXSTARTED 16=LASTRX 32=LASTTX
// A missing bit names the broken link, e.g. evA=04 (only TXSTARTED) =>
// the sequence started but LASTTX never fired; evA2 identical after the
// extended window => truly stuck (not merely slow).
struct TwimDiag {
  uint8_t en;       // ENABLE readback after the mode config (expect 6)
  uint8_t ev0;      // event mask at entry, BEFORE any clear (leftover evidence)
  uint8_t evsw;     // event mask right after ENABLE=6, before the clear
  uint32_t pscl;    // PSEL.SCL readback after the switch (pins survived?)
  uint32_t psda;    // PSEL.SDA readback after the switch
  uint32_t addr;    // ADDRESS readback after the switch (expect 0x68)
  uint8_t rmax;     // RXD.MAXCNT right after the switch, BEFORE re-arm
                    // (0 => the mode switch wiped the RX channel)
  uint32_t shts;    // SHORTS readback (expect LASTTX_STARTRX|LASTRX_STOP)
  uint8_t evA;      // event mask after shape A's primary wait
  uint16_t amtA;    // RXD.AMOUNT after the primary wait
  uint8_t toA;      // primary wait timed out
  uint16_t tamt;    // TXD.AMOUNT after the primary wait (0 = byte never done)
  uint32_t errsrc;  // ERRORSRC readback (ANACK=1 DNACK=2 OVERRUN=4)
  uint8_t evA2;     // event mask after the diagnostic extended window
  uint16_t tamt2;   // TXD.AMOUNT after the extended window
  uint8_t slow;     // 1 = completed only inside the extended window
  uint8_t evB;      // shape B (flag off in all flashed builds => stays 0)
  uint16_t amtB;
  uint8_t toB;
  uint8_t mode;     // 0 = shape A did not validate, 1 = shape A ok
};

uint8_t twimEventFlags(NRF_TWIM_Type* t) {
  return uint8_t((t->EVENTS_STOPPED ? 1u : 0u) | (t->EVENTS_ERROR ? 2u : 0u) |
                 (t->EVENTS_TXSTARTED ? 4u : 0u) |
                 (t->EVENTS_RXSTARTED ? 8u : 0u) |
                 (t->EVENTS_LASTRX ? 16u : 0u) |
                 (t->EVENTS_LASTTX ? 32u : 0u));
}

void twimClearEvents(NRF_TWIM_Type* t) {
  t->EVENTS_STOPPED = 0;
  t->EVENTS_ERROR = 0;
  t->EVENTS_SUSPENDED = 0;
  t->EVENTS_RXSTARTED = 0;
  t->EVENTS_TXSTARTED = 0;
  t->EVENTS_LASTRX = 0;
  t->EVENTS_LASTTX = 0;
}

// Bounded wait for EVENTS_STOPPED (ERROR or timeout also exit). Fills the
// flag mask, RXD.AMOUNT and the timeout byte; returns stopped && !error.
bool twimWaitStopped(NRF_TWIM_Type* t, uint32_t timeoutUs, uint8_t* flags,
                     uint16_t* amt, uint8_t* timedOut) {
  const uint32_t t0 = micros();
  for (;;) {
    if (t->EVENTS_STOPPED) break;
    if (t->EVENTS_ERROR) break;
    if (uint32_t(micros() - t0) > timeoutUs) {
      *timedOut = 1;
      break;
    }
  }
  *flags = twimEventFlags(t);
  *amt = uint16_t(t->RXD.AMOUNT);
  return t->EVENTS_STOPPED && !t->EVENTS_ERROR;
}

// shapePref: 0 = shape A + diagnostics (validation), 1 = A only.
// diag may be nullptr (FIFO-path calls) — the extended diagnostic window
// runs ONLY when the caller passes a diag (i.e. the probe validation).
bool twimBurstRead(uint8_t reg, uint8_t* buf, uint32_t len,
                   TwimDiag* diag, uint8_t shapePref) {
  TwimDiag local;
  if (diag == nullptr) diag = &local;
  *diag = TwimDiag{};
  diag->en = 0xFF;
  if (buf == nullptr || len == 0 || len > 255) return false;

  NRF_TWIM_Type* twim = reinterpret_cast<NRF_TWIM_Type*>(kTwiBase);
  // Word-aligned DMA source for the register address (round 11): the
  // little-endian first byte is `reg`, and aligned pointers remove the
  // EasyDMA-alignment question from the stall list.
  uint32_t regAddrWord = reg;
  // IRQ line of the ACTIVE instance (round 12): TWI0/TWIM0 share IRQ3
  // (SPIM0_SPIS0_TWIM0_TWIS0_SPI0_TWI0) — rounds 9-11 masked IRQ4,
  // which belongs to the pinless TWI1 and never touched the stock path.
  NVIC_DisableIRQ(SPIM0_SPIS0_TWIM0_TWIS0_SPI0_TWI0_IRQn);
  diag->ev0 = twimEventFlags(twim);          // leftovers from TWI-mode history
  const uint32_t pscl0 = twim->PSEL.SCL;     // mbed's working pin config
  const uint32_t psda0 = twim->PSEL.SDA;

  // Configure while DISABLED, switch, then READ EVERYTHING BACK — the
  // readbacks (pscl/psda/addr/rmax) directly answer "did the mode switch
  // wipe config?" for the bench.
  twim->ENABLE = 0;
  twim->PSEL.SCL = pscl0;                    // restore (no-op if intact)
  twim->PSEL.SDA = psda0;
  twim->ADDRESS = BMI2_I2C_PRIM_ADDR;        // 7-bit (0x68), shared offset
  twim->TXD.PTR = (uint32_t)&regAddrWord;
  twim->TXD.MAXCNT = 1;
  twim->TXD.LIST = 0;
  twim->RXD.PTR = (uint32_t)buf;
  twim->RXD.MAXCNT = len;
  twim->RXD.LIST = 0;
  twim->ENABLE = 6;                          // TWIM (EasyDMA) — same block
  diag->en = uint8_t(twim->ENABLE & 0x0Fu);
  diag->evsw = twimEventFlags(twim);         // did the switch raise events?
  diag->pscl = twim->PSEL.SCL;
  diag->psda = twim->PSEL.SDA;
  diag->addr = twim->ADDRESS;
  diag->rmax = uint8_t(twim->RXD.MAXCNT & 0xFFu);  // BEFORE any re-arm
  twimClearEvents(twim);                     // after the switch (round 10 fix)

  const uint32_t timeout = len * 60u + kTwimTimeoutSlackUs;
  bool ok = false;

  // Shape A: repeated start (register write, Sr, read).
  if (shapePref == 0 || shapePref == 1) {
    twim->SHORTS =
        TWIM_SHORTS_LASTTX_STARTRX_Msk | TWIM_SHORTS_LASTRX_STOP_Msk;
    diag->shts = twim->SHORTS;               // verify the write landed
    // Re-arm BOTH channels AFTER the switch, immediately before STARTTX
    // (round 11, hypothesis ii): covers "write-when-disabled ignored" and
    // "switch-resets-channel" alike.
    twim->TXD.PTR = (uint32_t)&regAddrWord;
    twim->TXD.MAXCNT = 1;
    twim->RXD.PTR = (uint32_t)buf;
    twim->RXD.MAXCNT = len;
    twim->TASKS_STARTTX = 1;
    uint8_t to = 0;
    ok = twimWaitStopped(twim, timeout, &diag->evA, &diag->amtA, &to);
    diag->toA = to;
    ok = ok && diag->amtA == len;
    // Post-mortem evidence (register reads are harmless on a live or
    // stuck TWIM).
    diag->tamt = twim->TXD.AMOUNT;
    diag->errsrc = twim->ERRORSRC;
    if (ok) {
      diag->mode = 1;
    } else if (diag != &local) {
      // Diagnostic extended window — VALIDATION ONLY (FIFO-path calls
      // pass diag=nullptr and stay single-timeout bounded): does the
      // transfer EVER complete after the primary timeout? Observational
      // only — never upgrades `ok`.
      uint8_t to2 = 0;
      uint16_t amt2 = 0;
      uint8_t ev2 = 0;
      const bool done2 =
          twimWaitStopped(twim, kTwimExtWaitUs, &ev2, &amt2, &to2);
      diag->evA2 = ev2;
      diag->tamt2 = twim->TXD.AMOUNT;
      diag->slow = (done2 && amt2 == len) ? 1 : 0;
    }
  }

  // Shape B — PROVEN TOXIC ON THIS BOARD (round-11 bisection: builds 2/4
  // dead, 3/5 alive). Kept only behind this compile-time flag for
  // review; unreachable in flashed builds. If a stop-between shape is
  // ever needed, the evidence-backed design is TWO separate transfers
  // with a FULL teardown between phases (never touching an active state
  // machine).
  if (kTwimAllowShapeB && !ok && (shapePref == 0 || shapePref == 2)) {
    twim->TASKS_STOP = 1;
    uint8_t f = 0;
    uint16_t a = 0;
    uint8_t to = 0;
    twimWaitStopped(twim, 2000, &f, &a, &to);
    twimClearEvents(twim);
    twim->SHORTS = TWIM_SHORTS_LASTTX_STOP_Msk;
    twim->TXD.PTR = (uint32_t)&regAddrWord;
    twim->TXD.MAXCNT = 1;
    twim->TASKS_STARTTX = 1;
    bool b1 = twimWaitStopped(twim, timeout, &diag->evB, &diag->amtB,
                              &diag->toB);
    if (b1) {
      twimClearEvents(twim);
      twim->SHORTS = TWIM_SHORTS_LASTRX_STOP_Msk;
      twim->RXD.PTR = (uint32_t)buf;
      twim->RXD.MAXCNT = len;
      twim->TASKS_STARTRX = 1;
      b1 = twimWaitStopped(twim, timeout, &diag->evB, &diag->amtB,
                           &diag->toB);
      if (b1 && diag->amtB == len) {
        ok = true;
        diag->mode = 2;
      }
    }
  }

  // Round 12: release a bus left mid-transfer BEFORE the mode switch —
  // on the ACTIVE instance an ENABLE=5 switch mid-transfer could hold
  // SCL/SDA. Bounded (2 ms): if the STOP never completes we switch
  // anyway (the readbacks/teardown still restore a defined state).
  if (!ok) {
    twim->TASKS_STOP = 1;
    uint8_t f = 0;
    uint16_t a = 0;
    uint8_t to = 0;
    twimWaitStopped(twim, 2000, &f, &a, &to);
  }

  // Teardown on EVERY path. HONESTY NOTE (round 12): rounds 9-11's
  // build-5 "proof" that stock survives this sequence was really proof
  // that we NEVER TOUCHED the live block (everything ran on the pinless
  // TWI1) — on the ACTIVE instance this sequence is unproven, which is
  // why the STOP-before-teardown above, the bounded waits, the PSEL
  // read-then-rewrite (no-op), the ERRORSRC clear and the chip-id gate
  // before any FIFO use all matter here.
  twim->SHORTS = 0;
  twim->ENABLE = 5;  // TWI — the mode mbed's driver runs in
  twimClearEvents(twim);
  twim->ERRORSRC = twim->ERRORSRC;  // write-1-to-clear: a stale ANACK from
                                    // my phase must not poison the next
                                    // stock transfer's error check
  NVIC_EnableIRQ(SPIM0_SPIS0_TWIM0_TWIS0_SPI0_TWI0_IRQn);
  return ok;
}

int8_t timedBmi2Read(uint8_t reg, uint8_t* data, uint32_t len,
                     void* intf) {
  // Belt (round 8): never call through a null chain — an uncaptured
  // original degrades to a COM error (loads fail → proven fallback
  // path → degraded fields) instead of a HardFault.
  if (gBmi2Read == nullptr) return BMI2_E_COM_FAIL;
  // Round 9: large FIFO payloads take the validated TWIM EasyDMA path
  // (the shape that passed chip-id validation — never the failing one,
  // so a bad shape costs one bounded timeout, not two); any failure
  // falls back to the stock read below (counted, visible as pfall= in
  // SELF_CHECK). Small reads always stay stock.
  if (gTwimOk && len >= kTwimMinBytes) {
    if (twimBurstRead(reg, data, len, nullptr, gTwimShape)) return 0;
    gTwimFallbacks++;
  }
  uint32_t t0 = micros();
  int8_t rslt = gBmi2Read(reg, data, len, intf);
  uint32_t dt = micros() - t0;
  if (reg == BMI2_FIFO_DATA_ADDR) {
    gTxnFifoDataUs = dt;
  } else {
    gTxnCfgReadUs += dt;
  }
  return rslt;
}

void timedBmi2Delay(uint32_t period, void* intf) {
  // Belt (round 8): skip the wait rather than fault — a missing delay
  // costs timing accuracy, never the board.
  if (gBmi2Delay == nullptr) return;
  uint32_t t0 = micros();
  gBmi2Delay(period, intf);
  gTxnDelayUs += micros() - t0;
}

// Installs the timing wrappers on a bmi2_dev; returns true when they
// are active. Defensive capture (round 8, after the round-7 crash):
//   - only STOCK pointers are captured — chaining to our own wrapper
//     would recurse until the stack dies — so a half-installed state is
//     never "repaired" by capturing ourselves;
//   - if any chain pointer cannot be captured, the install is SKIPPED
//     entirely and the stock pointers stay in place (timing fields read
//     0, firmware keeps running);
//   - idempotent: a re-install of an already-wrapped dev just reports
//     the existing chain state.
// Failure here is a degraded field, never death.
bool installTransactionTimers(struct bmi2_dev* dev) {
  if (dev == nullptr || dev->read == nullptr || dev->delay_us == nullptr) {
    return false;
  }
  if (dev->read == timedBmi2Read && dev->delay_us == timedBmi2Delay) {
    return gBmi2Read != nullptr && gBmi2Delay != nullptr;
  }
  if (dev->read == timedBmi2Read || dev->delay_us == timedBmi2Delay) {
    return false;  // half-installed state we don't understand: touch nothing
  }
  if (gBmi2Read == nullptr) gBmi2Read = dev->read;
  if (gBmi2Delay == nullptr) gBmi2Delay = dev->delay_us;
  if (gBmi2Read == nullptr || gBmi2Delay == nullptr) return false;
  dev->read = timedBmi2Read;
  dev->delay_us = timedBmi2Delay;
  return true;
}

// ---------------------------------------------------------------------------
// Round 9: raw PWR_CONF read — the ONLY surviving aps path.
//
// Root-cause audit (see README round 9): bmi2_set_adv_power_save /
// bmi2_get_adv_power_save touch nothing structurally unsafe (null_ptr_check
// on read/write/delay_us — all set by the library; integer-only BMI2_*
// macros; get_regs/set_regs shapes proven working elsewhere in this very
// probe; dev->aps_status is a valid zero-init global member; dummy_byte=0),
// yet rounds 7 and 8 died with both calls present while build C (calls
// neutered, everything else identical) booted. Their unique operation is a
// PWR_CONF (0x7C) read-modify-WRITE that no other code ever performs on
// this board (grep of every register written at runtime: FIFO_WTM=0x46,
// FIFO_CONFIG=0x48, INT1_IO_CTRL=0x53, INT_MAP_DATA=0x58, CMD=0x7E — none
// is 0x7C), so it has never once succeeded here and its failure mode is not
// statically resolvable. Resolution per plan: BOTH functions are out of the
// runtime path entirely; aps= comes from this raw 1-BYTE READ — the one I2C
// op proven everywhere — so the SELF_CHECK value is TRUE by construction.
// NO PWR_CONF write this round (if bit0 reads 1, APS is documented-as-
// accepted; a disable attempt needs its own evidence-based round).
// Returns the raw PWR_CONF byte, or 0xFF when the read fails.
uint8_t readApsHardware(struct bmi2_dev* dev) {
  if (dev == nullptr || dev->read == nullptr) return 0xFF;
  uint8_t v = 0xFF;
  if (dev->read(BMI2_PWR_CONF_ADDR, &v, 1, dev->intf_ptr) != 0) return 0xFF;
  // Mirror the driver's post-read APS delay (get_regs does this) so the
  // following transaction stays legal whatever the field/hardware state.
  if (dev->delay_us != nullptr) {
    dev->delay_us(dev->aps_status == BMI2_ENABLE ? 450 : 2, dev->intf_ptr);
  }
  return v;
}

// The library's stock configure_sensor() runs at 100 Hz; this subclass
// reuses its pin/config setup with the 1600 Hz paired ODR required by
// OpenSpec task 2.1 (bore-frame capture at 1.6 kHz).
//
// It also owns the drain fast path: a saved bmi2_dev* for direct FIFO
// reads, and a GPIO level read of INT1 (the non-latched FWM output).
// With ONLY FWM mapped to INT1 (the stock DRDY mapping is dropped —
// FIFO capture never uses data-ready interrupts), INT1 is high exactly
// while the FIFO holds >= kDrainBatchPairs pairs, which is the free
// data-ready gate for a single-read batch load.
class TrackerImu : public BoschSensorClass {
 public:
  TrackerImu() : BoschSensorClass(Wire1) {}

  struct bmi2_dev* dev() const { return dev_; }

  // True while the FIFO holds at least one drain batch (INT1/FWM level).
  bool watermarkLevel() {
    if (BMI270_INT1 == NC) return false;
    if (!int1GpioReady_) {
      // Input mode only; the sensor drives INT1 push-pull (see
      // int_pin_cfg above), so no pull is required. GPIOTE (the
      // library's InterruptIn) is configured separately and untouched.
      gpio_init_in(&int1Gpio_, BMI270_INT1);
      int1GpioReady_ = true;
    }
    return gpio_read(&int1Gpio_) != 0;
  }

  // Loads one drain batch with a SINGLE FIFO register read (2 I2C
  // transactions: register address + kFifoReadBytes data bytes).
  // Caller must have verified watermarkLevel() — the non-latched INT1
  // level guarantees a full batch is present, so no fifo-length read is
  // needed. Returns the pair count (>0); on failure returns 0 and
  // lastLoadWhy_ says which step failed (1 = no bmi2_dev, 2 = FIFO read
  // failed, 3 = extractor found no frames).
  int loadWatermarkBatch() {
    fastFrame_.data = fastData_;
    // Phase 1 — the I2C read. The read size is fixed BEFORE the read
    // (bmi2_read_fifo_data reads exactly fastFrame_.length bytes).
    // Phase timing (round 6): everything between the two timestamps is
    // bus/driver cost — there is no arrival wait in this function
    // (poll() checks the INT1 GPIO level before calling it), so a
    // read≈total heartbeat localizes any overrun to the transport.
    fastFrame_.length = kFifoReadBytes;
    if (dev_ == nullptr) {
      loadWhy_ = 1;
      lastBatchReadUs_ = 0;
      lastBatchExtractUs_ = 0;
      txnFifoDataUs_ = 0;
      txnCfgReadUs_ = 0;
      txnDelayUs_ = 0;
      return 0;
    }
    // Reset the per-transaction stamps so the members below describe
    // THIS load only (round 7: tdata + tdelay + tcfg ≈ read=).
    gTxnFifoDataUs = 0;
    gTxnCfgReadUs = 0;
    gTxnDelayUs = 0;
    uint32_t tRead = micros();
    int8_t readRslt = bmi2_read_fifo_data(&fastFrame_, dev_);
    lastBatchReadUs_ = micros() - tRead;
    txnFifoDataUs_ = gTxnFifoDataUs;
    txnCfgReadUs_ = gTxnCfgReadUs;
    txnDelayUs_ = gTxnDelayUs;
    if (readRslt != BMI2_OK) {
      loadWhy_ = 2;
      lastBatchExtractUs_ = 0;
      return 0;
    }
    // Phase 2 — extract. THE ROUND-4 ROOT-CAUSE FIX:
    // bmi2_extract_accel ends with BMI2_W_FIFO_EMPTY (=1, a benign
    // WARNING, not an error) on every normal read — the driver's
    // headerless boundary "(last_idx + 6) < fifo->length" rejects a
    // frame that ends exactly at the declared length, which happens for
    // EVERY 192-byte read. The library ignores extract status; our old
    // "!= BMI2_OK" check rejected the warning, so every fast load
    // failed and the boot gate reported pin=fail (fast path dead,
    // round-4 bench: drain=0/928/0).
    // Declaring one frame-tail MORE than was read lets the final pair
    // through: those extra bytes are never fetched from the FIFO (the
    // read above stays kFifoReadBytes, keeping tick alignment) and the
    // extractor never unpacks past the requested pair count. The tail
    // bytes are inside fastData_ (+6), so the extractor's boundary
    // reads can never go out of bounds.
    fastFrame_.length = kFifoReadBytes + 6;
    uint32_t tExtract = micros();
    uint16_t n = ImuCapture::kDrainBatchPairs;
    bmi2_extract_accel(fastAccel_, &n, &fastFrame_, dev_);
    uint16_t ng = n;
    bmi2_extract_gyro(fastGyro_, &ng, &fastFrame_, dev_);
    // Pair accel/gyro by index exactly like the library does; a rare
    // headerless dummy-frame skew (the two counts differing) must not
    // reject the batch — take the common count instead (the old
    // "ng != n" check rejected it).
    if (ng < n) n = ng;
    // Hard clamp: whatever the extractor reports, the batch can never
    // exceed the buffers popFastPair() serves from (bounds insurance —
    // the source-level audit proves ≤ kDrainBatchPairs, the clamp makes
    // it true by construction).
    if (n > uint16_t(ImuCapture::kDrainBatchPairs)) {
      n = uint16_t(ImuCapture::kDrainBatchPairs);
    }
    if (n == 0) {
      lastBatchExtractUs_ = micros() - tExtract;
      loadWhy_ = 3;
      return 0;
    }
    lastBatchExtractUs_ = micros() - tExtract;
    loadWhy_ = 0;
    fastRemaining_ = n;
    return int(n);
  }

  // Failure step of the last loadWatermarkBatch() (0 = success).
  int lastLoadWhy() const { return loadWhy_; }
  // Phase split of the last loadWatermarkBatch() (see loadWatermarkBatch).
  uint32_t lastBatchReadUs() const { return lastBatchReadUs_; }
  uint32_t lastBatchExtractUs() const { return lastBatchExtractUs_; }
  // Per-transaction split of the last load's read phase (round 7):
  // txnFifoDataUs = the 192 B FIFO_DATA I2C transaction, txnCfgReadUs =
  // the 2 B FIFO_CONFIG read, txnDelayUs = the driver's APS delay —
  // the three sum to lastBatchReadUs (plus µs-scale call overhead).
  uint32_t txnFifoDataUs() const { return txnFifoDataUs_; }
  uint32_t txnCfgReadUs() const { return txnCfgReadUs_; }
  uint32_t txnDelayUs() const { return txnDelayUs_; }

  // Probe-only timing discriminator (round 6): one stock-shaped 96-byte
  // FIFO read — same transport as loadWatermarkBatch, half the bytes,
  // +6 frame tail kept — timed and extracted into the fast buffers.
  // Returns the pair count (>0 on success, delivered by the caller via
  // popFastPair exactly like a normal batch; probe data is never lost)
  // and writes the read-phase time to *readUs. us96 ≈ half of the
  // 192-byte batchUs ⇒ per-byte transport cost; us96 ≈ batchUs ⇒ a
  // fixed per-read stall.
  int loadHalfBatch(uint32_t* readUs) {
    *readUs = 0;
    if (dev_ == nullptr) return 0;
    fastFrame_.data = fastData_;
    fastFrame_.length = kFifoReadBytes / 2;  // 96 B = 8 pairs, tick-aligned
    uint32_t t0 = micros();
    int8_t rslt = bmi2_read_fifo_data(&fastFrame_, dev_);
    *readUs = micros() - t0;
    if (rslt != BMI2_OK) return 0;
    fastFrame_.length = kFifoReadBytes / 2 + 6;  // +6 frame tail
    uint16_t n = 8;
    bmi2_extract_accel(fastAccel_, &n, &fastFrame_, dev_);
    uint16_t ng = n;
    bmi2_extract_gyro(fastGyro_, &ng, &fastFrame_, dev_);
    if (ng < n) n = ng;
    if (n > 8) n = 8;
    if (n == 0) return 0;
    fastRemaining_ = n;
    return int(n);
  }

  bool hasFastBatch() const { return fastRemaining_ != 0; }

  // Serves the next pair of the fast batch in the exact order the
  // library path uses (extracted arrays from the END backwards —
  // BoschSensorClass serves accel_data[samples_count-1-available]), so
  // push()'s drain-time stamp spacing sees an identical sequence.
  // Board-frame mapping and scale factors mirror
  // BoschSensorClass::readAcceleration/readGyroscope for
  // TARGET_ARDUINO_NANO33BLE (x=-y, y=-x, z=z; g and dps divisors).
  bool popFastPair(float accelG[3], float gyroDps[3]) {
    if (fastRemaining_ == 0) return false;
    uint16_t idx = uint16_t(fastRemaining_ - 1);
    const bmi2_sens_axes_data& a = fastAccel_[idx];
    const bmi2_sens_axes_data& g = fastGyro_[idx];
    accelG[0] = -float(a.y) / 2048.0f;
    accelG[1] = -float(a.x) / 2048.0f;
    accelG[2] = float(a.z) / 2048.0f;
    gyroDps[0] = -float(g.y) / 16.384f;
    gyroDps[1] = -float(g.x) / 16.384f;
    gyroDps[2] = float(g.z) / 16.384f;
    fastRemaining_--;
    return true;
  }

 protected:
  int8_t configure_sensor(struct bmi2_dev* dev) override {
    dev_ = dev;
    int8_t rslt;
    uint8_t sens_list[2] = {BMI2_ACCEL, BMI2_GYRO};

    struct bmi2_int_pin_config int_pin_cfg{};  // zero-init: only pin_cfg[0]
    // (INT1) is configured; pin_cfg[1] (INT2) must not carry stack
    // garbage into the sensor's INT2_CTRL write.
    int_pin_cfg.pin_type = BMI2_INT1;
    int_pin_cfg.int_latch = BMI2_INT_NON_LATCH;
    int_pin_cfg.pin_cfg[0].lvl = BMI2_INT_ACTIVE_HIGH;
    int_pin_cfg.pin_cfg[0].od = BMI2_INT_PUSH_PULL;
    int_pin_cfg.pin_cfg[0].output_en = BMI2_INT_OUTPUT_ENABLE;
    int_pin_cfg.pin_cfg[0].input_en = BMI2_INT_INPUT_DISABLE;

    struct bmi2_sens_config sens_cfg[2];
    sens_cfg[0].type = BMI2_ACCEL;
    sens_cfg[0].cfg.acc.bwp = BMI2_ACC_OSR2_AVG2;
    sens_cfg[0].cfg.acc.odr = BMI2_ACC_ODR_1600HZ;
    sens_cfg[0].cfg.acc.filter_perf = BMI2_PERF_OPT_MODE;
    sens_cfg[0].cfg.acc.range = BMI2_ACC_RANGE_16G;
    sens_cfg[1].type = BMI2_GYRO;
    sens_cfg[1].cfg.gyr.filter_perf = BMI2_PERF_OPT_MODE;
    sens_cfg[1].cfg.gyr.bwp = BMI2_GYR_OSR2_MODE;
    sens_cfg[1].cfg.gyr.odr = BMI2_GYR_ODR_1600HZ;
    sens_cfg[1].cfg.gyr.range = BMI2_GYR_RANGE_2000;
    sens_cfg[1].cfg.gyr.ois_range = BMI2_GYR_OIS_2000;

    rslt = bmi2_set_int_pin_config(&int_pin_cfg, dev);
    if (rslt != BMI2_OK) return rslt;
    // NOTE: no BMI2_DRDY_INT -> INT1 mapping (the stock driver maps it).
    // FIFO capture never uses data-ready interrupts, and leaving DRDY off
    // INT1 keeps the pin a PURE watermark level — that level is the fast
    // path's free data-ready gate (ContinuousMode.begin() maps FWM).
    rslt = bmi2_map_data_int(BMI2_FWM_INT, BMI2_INT1, dev);
    if (rslt != BMI2_OK) return rslt;
    rslt = bmi2_set_sensor_config(sens_cfg, 2, dev);
    if (rslt != BMI2_OK) return rslt;
    rslt = bmi2_sensor_enable(sens_list, 2, dev);
    return rslt;
  }

 private:
  struct bmi2_dev* dev_ = nullptr;  // set during configure_sensor
  gpio_t int1Gpio_{};
  bool int1GpioReady_ = false;
  // Fast-batch buffers (single capture instance, loop context only).
  // fastData_ holds one FIFO read plus a 6-byte tail for the extractor
  // boundary (see loadWatermarkBatch phase 2). alignas(4) (round 11):
  // this is also the TWIM EasyDMA RXD destination once the burst path
  // validates — an aligned buffer removes the DMA-alignment question
  // from the LASTTX-stall list.
  bmi2_fifo_frame fastFrame_{};
  alignas(4) uint8_t fastData_[kFifoReadBytes + 6]{};
  bmi2_sens_axes_data fastAccel_[ImuCapture::kDrainBatchPairs];
  bmi2_sens_axes_data fastGyro_[ImuCapture::kDrainBatchPairs];
  uint16_t fastRemaining_ = 0;
  uint8_t loadWhy_ = 0;  // last loadWatermarkBatch failure step
  uint32_t lastBatchReadUs_ = 0;     // phase 1 (I2C read) of the last load
  uint32_t lastBatchExtractUs_ = 0;  // phase 2 (extract) of the last load
  uint32_t txnFifoDataUs_ = 0;  // FIFO_DATA transaction of the last load
  uint32_t txnCfgReadUs_ = 0;   // FIFO_CONFIG read of the last load
  uint32_t txnDelayUs_ = 0;     // driver APS delay of the last load
};

TrackerImu imu;

// Watermark interrupt callback: runs on the library's event thread and only
// flips this flag; FIFO draining and ring pushes stay in loop() context.
// watermarkIrqs counts ASSERTIONS since boot — heartbeat proof that the
// FWM mapping + INT1 pin + GPIOTE are all live on hardware.
volatile bool watermarkFired = false;
volatile uint32_t watermarkIrqs = 0;

void onWatermarkInterrupt() {
  watermarkFired = true;
  watermarkIrqs++;
}

// A loss event = at least this many samples produced but never delivered
// (125 ms at 1600 Hz). Larger than any recoverable FIFO backlog
// (BMI270 holds ~170 sample pairs / ~106 ms), so drain jitter and queued
// backlog never count — only samples overwritten before delivery do.
constexpr uint32_t kLossEventSamples = 200;

// I2C clock for the FIFO drain. The library never raises it, and its
// begin() (re)creates the mbed I2C object at the 100 kHz default, so the
// clock is set explicitly AFTER imu.begin(). At 100 kHz one batch load
// (int-status + fifo-length + FIFO read) blocks ~10 ms for 5 ms of sensor
// data — a hard ~800 samples/s ceiling against the 1600 Hz paired ODR.
// The BMI270 is specified up to 400 kHz, where the same load takes ~2.5 ms
// of wire time (the boot self-check prints the measured load time).
constexpr uint32_t kI2CClockHz = 400000;
static_assert(kI2CClockHz == 400000, "applyTwiClock encodes K400");

// Applies the drain clock to the ACTIVE TWI instance (kTwiBase = TWI0,
// round-12 evidence). CORRECTED NARRATIVE (round 12): rounds 6-11
// believed mbed's setClock() only cached the rate and wrote the
// register "directly" — but that direct write targeted 0x40004524
// (TWI1) while the wire lives on TWI0, so it was a no-op for the bus.
// Hardware evidence: TWI0.FREQUENCY (0x40003524) reads K400 and the
// only writer that can put K400 there is the Wire1.setClock path
// (round-6's twi=6680000/6680000 showed BOTH bases at K400 — TWI0's
// from setClock, TWI1's from our own write read back by ourselves),
// and the bus timing (192 B in ~5 ms) proves the wire was never at the
// nrfx 100 kHz init default. The direct write below is now redundant
// hardening on the CORRECT base; the probe's twi= readback confirms
// both. K400 = 0x06680000 (nrf52840_bitfields.h).
void applyTwiClock() {
  Wire1.setClock(kI2CClockHz);
  *(volatile uint32_t*)(kTwiBase + 0x524UL) = 0x06680000UL;
}

// Keep-up verdict threshold (round 7): one drain batch arrives every
// 16 * 625 = 10000 us at 1600 Hz paired, and the load must beat that
// arrival period with headroom for loop overhead (pops, BLE) before the
// drain can sustain 1600 pairs/s. The SELF_CHECK keepup= field compares
// the best measured load against this 10% margin — it is ADVISORY
// only: the gate verdict (SELF_CHECK_OK/FAIL, pin=) never depends on
// speed, because the fast path still beats the fallback (~742/s) by
// ~2x even when the load is over budget.
constexpr uint32_t kBatchKeepUpUs = 9000;
// Successful loads the boot probe collects for its verdict (the fastest
// sample is authoritative — contention only ever inflates a sample, so
// min = cleanest transport cost).
constexpr int kProbeSamples = 3;
// How long the self-check waits for the first watermark level (the FIFO
// reaches kDrainBatchPairs pairs in 12 ms at 1600 Hz).
constexpr uint32_t kPinWaitTimeoutMs = 250;

}  // namespace

bool ImuCapture::begin(uint32_t sessionStartMs) {
  sessionStartMs_ = sessionStartMs;
  head_ = tail_ = 0;
  dropped_ = saturated_ = 0;
  pendingInBatch_ = poppedInBatch_ = 0;
  watermarkFired = false;
  stampGrid_ = capture::StampGrid{};
  lossDetector_.reset();  // data-loss events are per session (boot = session 0)
  // hwStarted_ is boot-lifetime: never reset here. mbed Thread::start
  // (inside onInterrupt) may only run once, so sensor init and interrupt
  // arming happen on the first begin() only — session restarts must not
  // re-run them.

  if (!hwStarted_) {
    if (!imu.begin()) {
      hardwareOk_ = false;
      return false;
    }
    // Must follow imu.begin(): the library's begin() calls Wire.begin(),
    // which recreates the mbed I2C object and would reset any clock set
    // before it.
    applyTwiClock();
    imu.onInterrupt(onWatermarkInterrupt);
    imu.setContinuousMode();  // FIFO accel+gyro, watermark on INT1
    // Re-assert the clock after the library's last I2C configuration
    // (setContinuousMode writes FIFO/int registers), then raise the
    // watermark to the drain batch: with INT1 (non-latched FWM) as the
    // level gate, pin-high guarantees kDrainBatchPairs pairs are present
    // and one register read loads them all.
    applyTwiClock();
    // ROUND 8 — NO instrumentation hooks in begin()! The round-7 build
    // added bmi2_set_adv_power_save(BMI2_DISABLE) + the transaction-timer
    // install here and crashed the board BEFORE the first serial line
    // and before advertising (this function runs inside startSession(),
    // between the boot prints and bleService.begin()). Both hooks moved
    // into runDrainProbe() — strictly after heartbeat #1 — so setup(),
    // advertising, and heartbeat #1 can never again be held hostage by
    // instrumentation. This block is byte-identical to the round-6 build
    // that ran on hardware (bench on 45e6b8da).
    // NOTE: the watermark is raised to the drain batch (16 pairs / 192 B)
    // by runDrainProbe() — which the sketch runs only AFTER the first
    // heartbeat — so the first heartbeats run on the stock 96-byte
    // watermark with the proven available() fallback: a probe fault must
    // degrade the drain, never the boot.
    hwStarted_ = true;
  }
  hardwareOk_ = true;

  // Boot self-check was moved to runDrainProbe(), which the sketch
  // invokes after the FIRST heartbeat: setup() then always completes
  // (advertising + heartbeat #1 can never be lost to a probe fault) and
  // the probe prints its phase lines with the serial port open.
  return true;
}

void ImuCapture::runDrainProbe() {
  if (!hardwareOk_ || drainChecked_) return;
  drainChecked_ = true;
  // Raise the watermark to the drain batch so INT1's non-latched FWM
  // level marks "a full batch is present" for the fast path.
  if (imu.dev() != nullptr) {
    bmi2_set_fifo_wm(uint16_t(kDrainBatchPairs * (6 + 6)), imu.dev());
  }
  // Phase lines: each prints BEFORE the work that could fault/hang, so
  // the last line seen on the bench identifies the faulting step
  // (hardware bisect without reflashing different builds).
  Serial.println("PROBE start");
  // Rounds 8/9: ALL instrumentation hooks live HERE — strictly AFTER
  // heartbeat #1 (the sketch only calls this function on
  // heartbeatCount==1), so setup(), advertising, and heartbeat #1 can
  // never be held hostage by them. Round 9 narrowed the hooks to two
  // operations with no open questions: the wrapper install (pure stores,
  // exonerated by build C) and a raw 1-byte PWR_CONF READ (reads are the
  // one I2C op proven everywhere — the bmi2_*_adv_power_save calls are
  // OUT of the runtime path entirely, see README round 9). This phase
  // line prints AFTER the hooks, so a fault inside them leaves
  // "PROBE start" as the last line — one-line bisect without reflashing.
  bool tmrInstalled = installTransactionTimers(imu.dev());
  // apsrslt: 0 = raw read ok, 1 = failed. aps: 0/1 = TRUE hardware
  // PWR_CONF bit0, 255 = unreadable — never a guess.
  uint8_t apsRaw = readApsHardware(imu.dev());
  uint8_t aps = (apsRaw == 0xFF) ? 255 : uint8_t(apsRaw & 1u);
  int apsRslt = (apsRaw == 0xFF) ? 1 : 0;
  Serial.print("PROBE hooks tmr=");
  Serial.print(tmrInstalled ? "ok" : "off");
  Serial.print(" apsrslt=");
  Serial.print(apsRslt);
  Serial.print(" aps=");
  Serial.println(aps);
  // Round 12: instance identification — raw registers from BOTH bases,
  // printed BEFORE the transfer attempt (phase-line discipline: the
  // evidence reaches the host even if the attempt never returns).
  // Evidence chain (see the TWIM block header): TWI0 (0x40003000) is the
  // Wire1-bound instance — TWI1.PSEL read 0xFFFFFFFF in round 11 (never
  // configured), TWI0.FREQUENCY = K400 written only by the setClock
  // path, and the variant binds Wire1 (pins 30/31) to P0_14/P0_15
  // (g_APinDescription[30/31], PinNames.h I2C_SDA1 = p14).
  // Expected: t0pscl/t0psda = small pin values, CONNECT (bit31) = 0,
  // low5 bits 15/14 (P0.15 SCL / P0.14 SDA, plus optional pull/drive
  // bits), t0en=5 (mbed legacy TWI mode), t0fr=0x6680000 (setClock);
  // t1pscl/t1psda=0xFFFFFFFF (never configured), t1en=5 (round 9-11
  // teardown residue on the pinless block), t1fr=0x6680000 (our own
  // historical write to 0x40004524, read back by ourselves).
  volatile uint32_t* const t0 =
      reinterpret_cast<volatile uint32_t*>(0x40003000UL);
  volatile uint32_t* const t1 =
      reinterpret_cast<volatile uint32_t*>(0x40004000UL);
  const uint32_t t0pscl = t0[0x508u / 4u];
  const uint32_t t0psda = t0[0x50Cu / 4u];
  const uint32_t t0en = t0[0x500u / 4u] & 0x0Fu;
  const uint32_t t0fr = t0[0x524u / 4u];
  const uint32_t t1pscl = t1[0x508u / 4u];
  const uint32_t t1psda = t1[0x50Cu / 4u];
  const uint32_t t1en = t1[0x500u / 4u] & 0x0Fu;
  const uint32_t t1fr = t1[0x524u / 4u];
  // CONNECT (bit31) = 0 with a non-sentinel value ⇒ real pins present.
  // (A wrong kTwiBase degrades to the proven pinless-block pattern:
  // id=0, the chip-id gate refuses, the stock path stays untouched.)
  auto connected = [](uint32_t v) {
    return v != 0xFFFFFFFFu && v != 0u && ((v >> 31) & 1u) == 0u;
  };
  const bool c0 = connected(t0pscl);
  const bool c1 = connected(t1pscl);
  const char* active =
      (c0 && !c1) ? "0" : (c1 && !c0) ? "1" : (c0 && c1) ? "both" : "none";
  Serial.print("PROBE i2cmap bind=Wire1 sda=");
  Serial.print(PIN_WIRE_SDA1);
  Serial.print(" scl=");
  Serial.print(PIN_WIRE_SCL1);
  Serial.print(" sdn=0x");
  Serial.print(uint32_t(g_APinDescription[PIN_WIRE_SDA1].name), HEX);
  Serial.print(" scln=0x");
  Serial.print(uint32_t(g_APinDescription[PIN_WIRE_SCL1].name), HEX);
  Serial.print(" active=");
  Serial.println(active);
  Serial.print("PROBE i2cmap0 pscl=0x");
  Serial.print(t0pscl, HEX);
  Serial.print(" psda=0x");
  Serial.print(t0psda, HEX);
  Serial.print(" en=");
  Serial.print(t0en);
  Serial.print(" fr=0x");
  Serial.println(t0fr, HEX);
  Serial.print("PROBE i2cmap1 pscl=0x");
  Serial.print(t1pscl, HEX);
  Serial.print(" psda=0x");
  Serial.print(t1psda, HEX);
  Serial.print(" en=");
  Serial.print(t1en);
  Serial.print(" fr=0x");
  Serial.println(t1fr, HEX);
  // Round 9: validate the TWIM EasyDMA burst path on a KNOWN register
  // before it goes near FIFO data — a mismatch or timeout leaves
  // gTwimOk=false and every large read stays on the stock path (pfix=off
  // in SELF_CHECK). delay(50) first: lets the phase lines reach the host
  // before the newest code runs (round-8 lesson: buffered lines die with
  // the board). BMI270 CHIP_ID = 0x24.
  delay(50);
  // Word-aligned DMA target (round 11 — EasyDMA alignment removed from
  // the stall list); low byte holds the chip id.
  uint32_t chipIdWord = 0;
  TwimDiag twimDiag;
  // shapePref=0: shape A (repeated start) + the diagnostic evidence;
  // shape B is compile-time removed (round-11 bisection: it killed the
  // board), so mode can only be 0 (failed) or 1 (A validated).
  gTwimOk = twimBurstRead(BMI2_CHIP_ID_ADDR, (uint8_t*)&chipIdWord, 1,
                          &twimDiag, 0) &&
            (chipIdWord & 0xFFu) == 0x24;
  gTwimShape = gTwimOk ? twimDiag.mode : 0;
  Serial.print("PROBE twim=");
  Serial.print(gTwimOk ? "ok" : "off");
  Serial.print(" id=");
  Serial.println(uint8_t(chipIdWord));
  // Round 10/11: register-level evidence printed AFTER the attempt —
  // the values name the broken link:
  //   en!=6        → the ENABLE 0→6 switch did not take
  //   evsw bit1    → the mode switch itself raised STOPPED
  //   pscl/psda/addr/rmax wrong → the switch wiped that config
  //                   (rmax is read BEFORE the re-arm: 0 = RX channel
  //                   wiped → hypothesis ii confirmed)
  //   evA=04, toA=1, tamt=0 → sequence started but the TX byte never
  //                   completed (address-phase stall / unaligned DMA
  //                   source / missing RXD pre-arm)
  //   evA=04, toA=1, tamt=1 → byte went out but LASTTX event didn't
  //                   fire (event side)
  //   errsrc bit0/1 → ANACK/DNACK (sensor rejected despite no ERROR bit)
  //   evA2 unchanged after the +100 ms window → truly stuck (sensor/
  //                   protocol → next round: two transfers with full
  //                   teardown between phases); slow=1 → it eventually
  //                   completed (merely slow)
  Serial.print("PROBE twimdbg en=");
  Serial.print(twimDiag.en);
  Serial.print(" ev0=");
  Serial.print(twimDiag.ev0, HEX);
  Serial.print(" evsw=");
  Serial.print(twimDiag.evsw, HEX);
  Serial.print(" pscl=");
  Serial.print(twimDiag.pscl, HEX);
  Serial.print(" psda=");
  Serial.print(twimDiag.psda, HEX);
  Serial.print(" addr=");
  Serial.print(twimDiag.addr, HEX);
  Serial.print(" rmax=");
  Serial.print(twimDiag.rmax);
  Serial.print(" shts=");
  Serial.print(twimDiag.shts, HEX);
  Serial.print(" evA=");
  Serial.print(twimDiag.evA, HEX);
  Serial.print(" amtA=");
  Serial.print(twimDiag.amtA);
  Serial.print(" toA=");
  Serial.print(twimDiag.toA);
  Serial.print(" tamt=");
  Serial.print(twimDiag.tamt);
  Serial.print(" errsrc=");
  Serial.print(twimDiag.errsrc, HEX);
  Serial.print(" evA2=");
  Serial.print(twimDiag.evA2, HEX);
  Serial.print(" tamt2=");
  Serial.print(twimDiag.tamt2);
  Serial.print(" slow=");
  Serial.print(twimDiag.slow);
  Serial.print(" evB=");
  Serial.print(twimDiag.evB, HEX);
  Serial.print(" amtB=");
  Serial.print(twimDiag.amtB);
  Serial.print(" toB=");
  Serial.print(twimDiag.toB);
  Serial.print(" mode=");
  Serial.println(twimDiag.mode);
  int tries = 0;          // bus-repair attempts (0..1)
  bool measured = false;  // gate: at least one fast load succeeded
  bool pinSeen = false;   // did INT1 ever read high during the waits?
  int samples = 0;        // successful loads collected
  // Round 7 (c): ONE deterministic verdict. The probe collects up to
  // kProbeSamples successful loads and reports the FASTEST as the
  // authoritative drain-batch-us (contention only inflates a sample, so
  // min = clean transport cost). The gate opens on the FIRST success —
  // a slow load must never keep the fast path off (it still beats the
  // ~742/s fallback by ~2x at 10.3 ms) — and speed is the separate
  // advisory keepup= field against kBatchKeepUpUs. The round-6 flap
  // (SELF_CHECK_FAIL at 10455 while the same run enabled pin=ok) came
  // from folding speed into the verdict.
  uint32_t bestUs = 0;
  uint32_t bestReadUs = 0;
  uint32_t bestExtUs = 0;
  uint32_t bestDataUs = 0;
  uint32_t bestCfgUs = 0;
  uint32_t bestDelayUs = 0;
    // Collect the sample loads and deliver every one of them (probe data
    // is never lost). A bus repair is attempted only while ZERO loads
    // have succeeded (dead bus) — never to chase a slow-but-working one.
    for (;;) {
      uint32_t waitStart = millis();
      while (uint32_t(millis() - waitStart) < kPinWaitTimeoutMs &&
             samples < kProbeSamples) {
        if (imu.watermarkLevel()) {
          pinSeen = true;
          uint32_t t0 = micros();
          int batch = imu.loadWatermarkBatch();
          uint32_t batchUs = micros() - t0;
          if (batch > 0) {
            samples++;
            measured = true;
            fastLoads_++;
            lastBatchUs_ = batchUs;
            if (bestUs == 0 || batchUs < bestUs) {
              bestUs = batchUs;
              bestReadUs = imu.lastBatchReadUs();
              bestExtUs = imu.lastBatchExtractUs();
              bestDataUs = imu.txnFifoDataUs();
              bestCfgUs = imu.txnCfgReadUs();
              bestDelayUs = imu.txnDelayUs();
            }
            // Deliver the measured batch — probe data is never lost.
            pendingInBatch_ = batch;
            poppedInBatch_ = 0;
            batchPairs_ = batch;
            batchDrainMs_ = millis();
            popPendingBatch();
          } else {
            delay(1);  // transient load failure: keep polling
          }
        } else {
          delay(1);
        }
      }
      if (samples > 0) break;  // gate open — the verdict is settled
      if (tries >= 1) break;   // one repair already tried
      tries++;
      // Repair: rebuild the bus object (the library's begin() creates the
      // mbed I2C at its 100 kHz default) and re-apply the clock as the
      // last bus operation before re-measuring.
      Wire1.end();
      Wire1.begin();
      applyTwiClock();
    }
    pinGateOk_ = measured;
    // Phase line: survived the pin wait + load attempts (or timed out).
    Serial.print("PROBE wait pinseen=");
    Serial.print(pinSeen ? 1 : 0);
    Serial.print(" why=");
    Serial.println(measured ? 0 : (pinSeen ? imu.lastLoadWhy() : 1));
    // Register read-backs, taken BEFORE any watermark restore: prove the
    // fast-path configuration actually landed in the sensor instead of
    // guessing (round-4 evidence):
    //   wmreg  = FIFO watermark (BMI2_FIFO_WTM_0_ADDR, LE 16-bit) — must
    //            be the drain batch 192 = 0x00C0
    //   mapreg = INT_MAP_DATA — must have the FWM bit for INT1
    //            (BMI2_FWM_INT = 0x02; the stock DRDY bit 0x01 is
    //            deliberately unmapped so INT1 is a pure watermark level)
    //   ioreg  = INT1_IO_CTRL — LEVEL(bit1)=1 active-high,
    //            OPEN_DRAIN(bit2)=0 push-pull, OUTPUT_EN(bit3)=1,
    //            INPUT_EN(bit4)=0  ->  expected 0x0A
    uint8_t wmBuf[2] = {0, 0};
    uint8_t mapReg = 0;
    uint8_t ioCtrl = 0;
    if (imu.dev() != nullptr) {
      bmi2_get_regs(BMI2_FIFO_WTM_0_ADDR, wmBuf, 2, imu.dev());
      bmi2_get_regs(BMI2_INT_MAP_DATA_ADDR, &mapReg, 1, imu.dev());
      bmi2_get_regs(BMI2_INT1_IO_CTRL_ADDR, &ioCtrl, 1, imu.dev());
    }
    // Phase line: survived the register read-backs (values follow in the
    // SELF_CHECK line below).
    Serial.println("PROBE regs");
    // Timing discriminator (round 6): a 96-byte read of the same shape
    // as the 192-byte drain batch, timed on the same bus right after it.
    // Round 10: THREE samples, keep the fastest — drain-batch-us is
    // min-of-3 while us96 was single-shot, which made 8852 vs 3827
    // (round-9 vs build-C) uncomparable under BLE radio variance. Every
    // sample is delivered below like every other probe batch (never
    // lost).
    uint32_t us96 = 0;
    if (measured) {
      for (int i = 0; i < 3; i++) {
        uint32_t u = 0;
        int half = imu.loadHalfBatch(&u);
        if (half > 0) {
          if (us96 == 0 || u < us96) us96 = u;
          pendingInBatch_ = half;
          poppedInBatch_ = 0;
          batchPairs_ = half;
          batchDrainMs_ = millis();
          popPendingBatch();
        }
      }
    }
    if (!pinGateOk_ && imu.dev() != nullptr) {
      // Pin gate unusable: restore the stock watermark so the library
      // available() fallback keeps its full visibility.
      bmi2_set_fifo_wm(uint16_t(kFifoBatchSize * (6 + 6)), imu.dev());
    }
    // Per-transaction diagnostics (round 7): tint/tlen time the FALLBACK
    // gate's two small reads (int_status / fifo_length) as a fixed-cost
    // baseline for a tiny transaction. (aps= was read back with the
    // hooks above, before the measurement loop — see PROBE hooks.)
    uint32_t tintUs = 0;
    uint32_t tlenUs = 0;
    if (imu.dev() != nullptr) {
      uint16_t intStatus = 0;
      uint32_t t0 = micros();
      bmi2_get_int_status(&intStatus, imu.dev());
      tintUs = micros() - t0;
      uint16_t fifoLen = 0;
      t0 = micros();
      bmi2_get_fifo_length(&fifoLen, imu.dev());
      tlenUs = micros() - t0;
    }
    // ONE gate, ONE verdict (round 7): OK/FAIL tracks exactly what pin=
    // reports — whether a fast load ever succeeded. Speed is the
    // separate advisory keepup= field (best load vs kBatchKeepUpUs, a
    // 10% margin under the 10 ms arrival period), so a working-but-slow
    // run can no longer print FAIL while enabling pin=ok.
    bool ok = measured;
    bool keepUp = measured && bestUs <= kBatchKeepUpUs;
    // Definitive bus-clock evidence: read back both TWI instances'
    // FREQUENCY register (nRF52840: TWI0 @0x40003000, TWI1 @0x40004000,
    // FREQUENCY @+0x524 — nrf52840.h). 0x01980000 = K100 (100 kHz),
    // 0x06680000 = K400 (400 kHz, actual 410.256 — nrf52840_bitfields.h).
    uint32_t twi0Freq = *(const volatile uint32_t*)0x40003524UL;
    uint32_t twi1Freq = *(const volatile uint32_t*)0x40004524UL;
    Serial.print(ok ? "SELF_CHECK_OK drain-batch-us="
                    : "SELF_CHECK_FAIL drain-batch-us=");
    Serial.print(bestUs);
    // Round 7 verdict fields: keepup (advisory speed vs the arrival
    // period), samples (loads behind the min), aps (PWR_CONF
    // read-back), then the transaction breakdown of the BEST load —
    // read = tdata + tdelay + tcfg (the fast path does exactly two I2C
    // transactions plus the driver delay; it has no int_status/fifo_len
    // — tint/tlen below time the FALLBACK gate's small reads as a
    // baseline) — then ext and the 96-byte twin.
    Serial.print(" keepup=");
    Serial.print(keepUp ? "ok" : "slow");
    Serial.print(" tries=");
    Serial.print(tries);
    Serial.print(" samples=");
    Serial.print(samples);
    Serial.print(" aps=");
    Serial.print(aps);
    Serial.print(" read=");
    Serial.print(bestReadUs);
    Serial.print(" ext=");
    Serial.print(bestExtUs);
    Serial.print(" tdata=");
    Serial.print(bestDataUs);
    Serial.print(" tcfg=");
    Serial.print(bestCfgUs);
    Serial.print(" tdelay=");
    Serial.print(bestDelayUs);
    Serial.print(" tint=");
    Serial.print(tintUs);
    Serial.print(" tlen=");
    Serial.print(tlenUs);
    Serial.print(" us96=");
    Serial.print(us96);
    // Round 9: TWIM burst path state — pfix=on means the chip-id
    // validation passed and payloads >= 64 B ride EasyDMA; pfall counts
    // burst attempts that timed out/errored and fell back to stock.
    Serial.print(" pfix=");
    Serial.print(gTwimOk ? "on" : "off");
    Serial.print(" pfall=");
    Serial.print(gTwimFallbacks);
    // pin-seen/pin-level/failure-step: pinseen=1+why=0 = gate proved;
    // pinseen=0 = INT1 never rose (mapping/pin/gpio side); pinseen=1 with
    // why=1..3 = pin rose but the load failed at that step.
    Serial.print(" pinseen=");
    Serial.print(pinSeen ? 1 : 0);
    Serial.print(" pinlvl=");
    Serial.print(imu.watermarkLevel() ? 1 : 0);
    Serial.print(" why=");
    Serial.print(measured ? 0 : (pinSeen ? imu.lastLoadWhy() : 1));
    Serial.print(" wmreg=");
    Serial.print((uint32_t(wmBuf[1]) << 8) | wmBuf[0], HEX);
    Serial.print(" mapreg=");
    Serial.print(mapReg, HEX);
    Serial.print(" ioreg=");
    Serial.print(ioCtrl, HEX);
    Serial.print(" twi=");
    Serial.print(twi0Freq, HEX);
    Serial.print("/");
    Serial.println(twi1Freq, HEX);
}

void ImuCapture::poll() {
  if (!hardwareOk_) return;

  // Gate: the watermark interrupt flag, or a 2 ms fallback tick so a
  // missed interrupt cannot stall capture. Deciding whether to drain is
  // free (INT1 level = GPIO read) — no I2C is spent on the decision.
  uint32_t nowMs = millis();
  if (!watermarkFired && pendingInBatch_ == 0 &&
      uint32_t(nowMs - lastPollMs_) < 2) {
    return;
  }
  watermarkFired = false;
  lastPollMs_ = nowMs;

  // INT1 level-transition counter (heartbeat wmedge), sampled once per
  // poll. 0 transitions = the pin never changed level — a permanent
  // FIFO backlog holds it high across whole passes, which is also why
  // the library's rising-edge IRQ count (wmfire) reads 0 while the
  // drain itself (level-gated) keeps working.
  bool level = imu.watermarkLevel();
  if (levelSeen_ && level != lastLevel_) levelEdges_++;
  lastLevel_ = level;
  levelSeen_ = true;

  // Bulk drain: keep loading and popping drain batches while INT1 is
  // high (data available NOW — poll() never waits for an arrival),
  // bounded by kMaxBatchesPerPass so a pass returns to loop() promptly
  // (BLE/tx/pops run between passes) instead of monopolizing it for
  // hundreds of ms. History: one batch per pass once followed loop-pass
  // latency (~280 samples/s) and the library available() gate cost three
  // register reads (~9.8 ms) per batch — both far over the 10 ms
  // — so batches repeat within a pass while data is available; the
  // library available() stays as the fallback when the pin gate was not
  // verified at boot. The consumer pops the ring right after this loop.
  for (int batches = 0; batches < kMaxBatchesPerPass; batches++) {
    if (pendingInBatch_ == 0) {
      int batch = 0;
      if (pinGateOk_ && imu.watermarkLevel()) {
        // INT1 high => the non-latched FWM level guarantees
        // kDrainBatchPairs pairs are in the FIFO: one register read.
        uint32_t t0 = micros();
        batch = imu.loadWatermarkBatch();
        if (batch > 0) {
          fastLoads_++;
          lastBatchUs_ = micros() - t0;  // successful-load duration only
        } else {
          failLoads_++;
          // Fast read failed (I2C/parse): fall back to the library gate
          // so a pin-high batch can never strand in the FIFO.
          t0 = micros();
          batch = imu.accelerationAvailable();
          if (batch > 0) {
            fbLoads_++;
            lastBatchUs_ = micros() - t0;
          }
        }
        // INT1 low => FIFO below the watermark: nothing to load.
      } else if (!pinGateOk_) {
        uint32_t t0 = micros();
        batch = imu.accelerationAvailable();
        if (batch > 0) {
          fbLoads_++;
          lastBatchUs_ = micros() - t0;
        }
      }
      if (batch <= 0) break;  // FIFO caught up: done for this pass
      pendingInBatch_ = batch;
      poppedInBatch_ = 0;
      batchPairs_ = batch;
      batchDrainMs_ = nowMs;
    }
    popPendingBatch();
    if (pendingInBatch_ > 0) break;  // mid-batch read failure: retry next pass
  }
}

void ImuCapture::popPendingBatch() {
  while (pendingInBatch_ > 0) {
    float accelG[3];
    float gyroDps[3];
    bool ok;
    if (imu.hasFastBatch()) {
      ok = imu.popFastPair(accelG, gyroDps);
    } else {
      ok = imu.readAcceleration(accelG[0], accelG[1], accelG[2]) &&
           imu.readGyroscope(gyroDps[0], gyroDps[1], gyroDps[2]);
    }
    if (!ok) break;
    push(accelG, gyroDps, batchDrainMs_);
    poppedInBatch_++;
    pendingInBatch_--;
  }
}

void ImuCapture::push(const float accelG[3], const float gyroDps[3],
                      uint32_t nowMs) {
  // Timestamps: samples in a FIFO batch arrive at the paired ODR; anchor
  // the newest sample at drain time and space the rest by one sample period
  // (1000/1600 ms = 0.625 ms, expressed as (n*5)/8 ms integer math).
  // batchPairs_ is the ACTUAL batch size (drain batches are
  // kDrainBatchPairs, library fallback batches are <= kFifoBatchSize).
  uint32_t behind = uint32_t(batchPairs_ - 1 - poppedInBatch_);
  uint32_t elapsed = uint32_t(nowMs - sessionStartMs_);
  uint32_t spacing = (behind * 5u) / 8u;
  uint32_t tMs = elapsed > spacing ? elapsed - spacing : 0;

  // Monotonic stamp: never before the previous sample (prevents the
  // unsigned-gap wrap in segmentation).
  tMs = stampGrid_.stamp(tMs);
  // Discrete loss accounting: counts samples the FIFO never delivered
  // (real overrun), independent of sanitize (they were delivered here).
  lossDetector_.observe(tMs, kLossEventSamples);

  // SI conversion, then sanitize BEFORE anything touches the ring:
  // non-finite components reject the whole sample (dropped here; the ring
  // stays clean, the time grid stays monotonic — the hole is sub-ms and
  // real losses still show in fifoOverflows); out-of-range values are
  // clamped to the configured +/-16 g / +/-2000 dps limits and flagged.
  float accel[3];
  float gyro[3];
  for (int i = 0; i < 3; i++) {
    accel[i] = accelG[i] * kGToMps2;
    gyro[i] = gyroDps[i] * kDpsToRad;
  }
  uint8_t sat = 0;
  if (!capture::sanitizeSample(accel, gyro, kSanitizeLimits, &sat)) {
    nonFiniteDropped_++;
    return;
  }
  // Near-limit saturation flags (within ~2.5% of either range limit).
  for (int i = 0; i < 3; i++) {
    if (fabsf(accel[i]) >= kAccelSatMps2) {
      sat |= uint8_t(capture::kSatAccelX << i);
    }
    if (fabsf(gyro[i]) >= kGyroSatRadS) {
      sat |= uint8_t(capture::kSatGyroX << i);
    }
  }

  Sample& slot = ring_[uint32_t(head_) % kRingCapacity];
  for (int i = 0; i < 3; i++) {
    slot.accelMps2[i] = accel[i];
    slot.gyroRadS[i] = gyro[i];
  }
  slot.tMs = tMs;
  slot.satFlags = sat;
  if (sat) saturated_++;

  head_++;
  if (uint32_t(head_ - tail_) > kRingCapacity) {
    tail_++;  // drop oldest on overflow; counted for diagnostics
    dropped_++;
  }
}

bool ImuCapture::pop(Sample& out) {
  if (tail_ == head_) return false;
  out = ring_[uint32_t(tail_) % kRingCapacity];
  tail_++;
  return true;
}

size_t ImuCapture::available() const {
  return size_t(head_ - tail_);
}

uint32_t ImuCapture::watermarkIrqCount() const { return watermarkIrqs; }
uint32_t ImuCapture::lastBatchReadUs() const { return imu.lastBatchReadUs(); }
uint32_t ImuCapture::lastBatchExtractUs() const {
  return imu.lastBatchExtractUs();
}
