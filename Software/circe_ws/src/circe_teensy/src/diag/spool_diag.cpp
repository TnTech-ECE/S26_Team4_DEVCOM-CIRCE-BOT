// Spool wiring diagnostic. Built only by `pio run -e spool_diag` (-D SPOOL_DIAG); the normal
// firmware (env teensy40) compiles this file to nothing. It replaces the normal firmware while
// flashed: no bridge protocol, no BMS/GPS/ultrasonics. Reflash with `pio run -t upload` after.
//
// Watch it: python3 -m serial.tools.miniterm /dev/teensy 115200   (Ctrl-] to quit)
//
// Outputs (Teensy -> 74HCT245 -> TB6600 PUL+/DIR+/ENA+, PUL-/DIR-/ENA- to GND).
// Boot mode ALL_LOW since 2026-11-26 (motor held, nothing moves). Mode SLOW (send 'v', added 2026-11-24): continuous 0.2 rad/s in one direction.
//   ENA LOW (enabled), DIR LOW, PUL a 50% square wave at 25.5 Hz (800 steps/rev at 1/4 step),
//   so a meter reads a steady ~half of the HIGH level (~1.65 V at the Teensy, ~2.5 V at PUL+).
//   The status line adds the commanded drum angle (from pulses) next to the encoder angle.
// Mode ALL_HIGH (send 'h'): PUL, DIR, ENA steady HIGH; 'l' = steady LOW.
// The aux driver pins (PUL 10, DIR 11, ENA 12) mirror the spool pins in every mode.
// Mode RUN (send 'r'): continuous. ENA LOW (= motor enabled; ENA HIGH would release it),
// PUL pulsing 400/s nonstop (~2.5 V average on a meter, square wave on a scope), DIR flips
// every 5 s (RUN_OUT = DIR LOW, RUN_BACK = DIR HIGH).
// Mode CYCLE (send 'c'), 40 s:
//   1 HOLD      all LOW: ~0 V on PUL+/DIR+/ENA+, motor held (drum STIFF by hand)
//   2 PUL_HIGH  PUL+ ~5 V
//   3 DIR_HIGH  DIR+ ~5 V
//   4 ENA_HIGH  ENA+ ~5 V, motor released (drum turns FREELY by hand)
//   5 STEP_OUT  400 steps/s (0.5 rev/s at 1/4 step), DIR LOW, held
//   6 STEP_BACK same, DIR HIGH
// Mode ENDURANCE (added 2026-11-26), typed with Enter (the endurance logger sends lines):
//   e        run at 163 motor rpm: 0.76 m/s on the full 178 mm spool through the 2:1 gear
//   e<rpm>   run at that motor rpm (e.g. e251), or change the rpm while running
//   k        switch the step tick 50 kHz <-> 100 kHz while running (pulse spacing jitter)
//   d        reverse: ramp to 0, flip DIR, ramp back up (DIR LOW = pay out on the rover)
//   s        ramp down and release the motor
// Pulses come from the same DDS as the rover firmware (stepper.cpp: accumulator per tick, PUL
// high for one tick, 4000 steps/s^2 ramp), both drivers mirrored. A CSV-style "END," line every
// second: commanded vs encoder rpm and missed steps (5 encoder counts per step). If the encoder
// stays below 80% of the commanded speed for 2 s at full speed, the motor is released (STALLED).
// Inputs, all the time (encoder -> AM26C32 -> 74LVC245 -> pins 3/4, 22k-ish pull-ups on):
//   A/B levels, edge counts per pin and a quadrature count. Turn the drum by hand: both edge
//   counts should climb (4000 quad counts per rev). Stuck at 1 = nothing driving the pin
//   (pull-up only: 245 OE/DIR, AM26C32 enable, wire); stuck at 0 = shorted or driven low.
#ifdef SPOOL_DIAG

#include <Arduino.h>

extern "C" float tempmonGetTemp(void);  // i.MX RT die temperature, C (Teensy core)

namespace {

constexpr uint8_t PUL = 9, DIR = 6, ENA = 23;         // STEPPER_SPOOL, see stepper.cpp
constexpr uint8_t AUX_PUL = 10, AUX_DIR = 11, AUX_ENA = 12;
constexpr uint8_t ENC_A = 3, ENC_B = 4;
constexpr uint8_t LED = 13;
// 0-5 = CYCLE, 6-7 = RUN, 8 = ALL_HIGH, 9 = ALL_LOW, 10 = SLOW (8-10 hold until another mode
// is sent).
constexpr uint32_t PHASE_MS[] = {8000, 8000, 8000, 8000, 4000, 4000, 5000, 5000, 0, 0, 0, 0};
const char *const PHASE_NAME[] = {"HOLD",     "PUL_HIGH", "DIR_HIGH", "ENA_HIGH",
                                  "STEP_OUT", "STEP_BACK", "RUN_OUT", "RUN_BACK",
                                  "ALL_HIGH", "ALL_LOW",  "SLOW",     "ENDURANCE"};
const char *const PHASE_HINT[] = {
    "all LOW (~0 V at PUL+/DIR+/ENA+); motor HELD: drum should be STIFF",
    "PUL+ should read ~5 V (DIR+, ENA+ ~0 V)",
    "DIR+ should read ~5 V (PUL+, ENA+ ~0 V)",
    "ENA+ should read ~5 V; motor RELEASED: drum turns freely",
    "stepping 0.5 rev/s, DIR LOW: drum should turn, encoder counts should move",
    "stepping 0.5 rev/s, DIR HIGH: drum should turn back",
    "continuous: ENA LOW (enabled), PUL pulsing 400/s, DIR LOW (0 V)",
    "continuous: ENA LOW (enabled), PUL pulsing 400/s, DIR HIGH (~5 V)",
    "steady: PUL, DIR, ENA all HIGH (Teensy pins 3.3 V, 245 outputs / TB6600 + ~5 V); "
    "motor released",
    "steady: PUL, DIR, ENA all LOW (0 V everywhere); motor held",
    "continuous 0.2 rad/s: ENA LOW (enabled), DIR LOW (0 V), PUL 50% square wave 25.5 Hz "
    "(~1.65 V avg at the Teensy pin, ~2.5 V avg at PUL+)",
    "endurance run at a set motor rpm (e / e<rpm>, k = tick, d = reverse, s = stop)"};
constexpr int CYCLE_PHASES = 6;
constexpr int RUN_FIRST = 6;
constexpr int ALL_HIGH = 8, ALL_LOW = 9, SLOW = 10, ENDURANCE = 11;
// 'v' = SLOW (default), 'h' = ALL_HIGH, 'l' = ALL_LOW, 'r' = RUN (continuous stepping),
// 'c' = CYCLE.
char g_mode = 'l';
constexpr uint32_t STEP_TOGGLE_US = 1250;  // toggle every 1.25 ms = 400 pulses/s
constexpr float STEPS_PER_REV = 800.0f;    // 1/4 step, as in spool.cpp
constexpr float ENC_CPR = 4000.0f;         // quad counts per rev, as in spool.cpp
constexpr float SLOW_RAD_S = 0.2f;
constexpr float TWO_PI_F = 6.2831853f;
// Toggle period = half a step period: 1 / (2 * 25.46 steps/s) = 19635 us.
constexpr float SLOW_TOGGLE_US = 1e6f / (2.0f * SLOW_RAD_S / TWO_PI_F * STEPS_PER_REV);
constexpr uint32_t PRINT_MS = 250;

IntervalTimer g_step_timer;
volatile bool g_pul = false;
volatile uint32_t g_pulses = 0;
volatile uint32_t g_edges_a = 0, g_edges_b = 0;
volatile int32_t g_quad = 0;
volatile uint8_t g_ab = 0;

void step_isr() {
  g_pul = !g_pul;
  digitalWriteFast(PUL, g_pul);
  digitalWriteFast(AUX_PUL, g_pul);
  if (g_pul) g_pulses++;
}

// Gray-code transition table: +1 / -1 per valid edge, 0 for none or an invalid jump.
const int8_t QUAD[16] = {0, -1, 1, 0, 1, 0, 0, -1, -1, 0, 0, 1, 0, 1, -1, 0};

void enc_isr() {
  uint8_t ab = (digitalReadFast(ENC_A) << 1) | digitalReadFast(ENC_B);
  g_quad += QUAD[(g_ab << 2) | ab];
  g_ab = ab;
}
void enc_a_isr() { g_edges_a++; enc_isr(); }
void enc_b_isr() { g_edges_b++; enc_isr(); }

int g_phase = -1;
uint32_t g_phase_start = 0;

// ---- ENDURANCE ----
constexpr float END_DEFAULT_RPM = 163.0f;  // 0.76 / (pi * 0.178) * 60 * 2 = 163.1
constexpr float END_MAX_RPM = 400.0f;
constexpr float END_ACCEL = 4000.0f;       // steps/s^2, stepper.cpp ACCEL
constexpr float END_STALL_RATIO = 0.8f;
constexpr int END_STALL_WINDOWS = 2;       // consecutive 1 s windows below the ratio
constexpr uint32_t END_PRINT_MS = 1000;
enum EndState : uint8_t { END_OFF, END_RUN, END_STOPPING, END_STOPPED, END_STALLED };
const char *const END_STATE[] = {"OFF", "RUN", "STOPPING", "STOPPED", "STALLED"};

IntervalTimer g_dds_timer;
volatile uint32_t g_dds_inc = 0;
uint32_t g_dds_acc = 0;     // ISR only
bool g_dds_high = false;    // ISR only
uint32_t g_tick_hz = 50000;
EndState g_end = END_OFF;
bool g_end_dir = false;     // DIR level
bool g_end_flip = false;    // ramping to 0 to reverse
float g_end_target = 0.0f;  // steps/s
float g_end_rate = 0.0f;    // steps/s, ramped
uint32_t g_end_us = 0, g_end_t0 = 0, g_end_last_print = 0;
uint32_t g_end_last_pulses = 0;
int32_t g_end_last_quad = 0;
int g_end_slow_windows = 0;

// Same DDS as stepper.cpp on_tick(): each accumulator wrap is one step, PUL high for one tick.
void dds_isr() {
  if (g_dds_high) {
    digitalWriteFast(PUL, LOW);
    digitalWriteFast(AUX_PUL, LOW);
    g_dds_high = false;
  }
  uint32_t prev = g_dds_acc;
  g_dds_acc += g_dds_inc;
  if (g_dds_acc < prev) {
    digitalWriteFast(PUL, HIGH);
    digitalWriteFast(AUX_PUL, HIGH);
    g_dds_high = true;
    g_pulses++;
  }
}

void end_apply_rate() {
  uint32_t inc = static_cast<uint32_t>(g_end_rate * (4294967296.0f / g_tick_hz));
  noInterrupts();
  g_dds_inc = inc;
  interrupts();
}

void end_start_timer() {
  g_dds_timer.end();
  g_dds_timer.priority(48);  // as stepper.cpp
  g_dds_timer.begin(dds_isr, 1e6f / g_tick_hz);
}

void end_release(EndState why) {
  g_dds_timer.end();
  g_end_rate = g_end_target = 0.0f;
  end_apply_rate();
  digitalWriteFast(PUL, LOW);
  digitalWriteFast(AUX_PUL, LOW);
  digitalWriteFast(ENA, HIGH);  // TB6600 released
  digitalWriteFast(AUX_ENA, HIGH);
  g_end = why;
}

void end_reset_counts() {
  noInterrupts();
  g_pulses = 0;
  g_quad = 0;
  interrupts();
  g_end_last_pulses = 0;
  g_end_last_quad = 0;
}

void end_header() {
  Serial.println("END,t_s,tick_hz,dir,target_rpm,cmd_rpm,enc_rpm,ratio,pulses,enc_counts,"
                 "missed_steps,cpu_c,state");
}

void end_command(float rpm) {
  if (rpm > END_MAX_RPM) rpm = END_MAX_RPM;
  if (rpm < 0.0f) rpm = 0.0f;
  float target = rpm * STEPS_PER_REV / 60.0f;
  if (g_end == END_RUN || g_end == END_STOPPING) {  // change speed on the fly
    g_end_target = target;
    g_end = END_RUN;
    Serial.printf("# ENDURANCE: target %.1f rpm (%.0f steps/s)\n", rpm, target);
    return;
  }
  g_step_timer.end();
  g_phase = ENDURANCE;
  g_phase_start = millis();
  digitalWriteFast(PUL, LOW);
  digitalWriteFast(AUX_PUL, LOW);
  digitalWriteFast(DIR, g_end_dir);
  digitalWriteFast(AUX_DIR, g_end_dir);
  digitalWriteFast(ENA, LOW);  // enabled
  digitalWriteFast(AUX_ENA, LOW);
  delayMicroseconds(50);
  end_reset_counts();
  g_end_rate = 0.0f;
  g_end_target = target;
  g_end_flip = false;
  g_end_slow_windows = 0;
  g_end = END_RUN;
  g_end_us = micros();
  g_end_t0 = g_end_last_print = millis();
  end_apply_rate();
  end_start_timer();
  Serial.printf("\n=== ENDURANCE: %.1f motor rpm = %.0f steps/s, tick %lu Hz, DIR %s\n", rpm, target,
                g_tick_hz, g_end_dir ? "HIGH" : "LOW");
  end_header();
}

void end_update() {
  if (g_end != END_RUN && g_end != END_STOPPING) return;
  uint32_t us = micros();
  float dt = (us - g_end_us) * 1e-6f;
  g_end_us = us;
  if (dt > 0.05f) dt = 0.05f;
  float goal = (g_end == END_STOPPING || g_end_flip) ? 0.0f : g_end_target;
  float dv = END_ACCEL * dt, err = goal - g_end_rate;
  g_end_rate += err > dv ? dv : (err < -dv ? -dv : err);
  end_apply_rate();
  if (g_end_rate == 0.0f && goal == 0.0f) {
    if (g_end == END_STOPPING) {
      end_release(END_STOPPED);
      Serial.println("# ENDURANCE: stopped, motor released");
    } else if (g_end_flip) {
      g_end_flip = false;
      g_end_dir = !g_end_dir;
      digitalWriteFast(DIR, g_end_dir);
      digitalWriteFast(AUX_DIR, g_end_dir);
      end_reset_counts();  // missed steps are counted per direction
      g_end_slow_windows = 0;
      Serial.printf("# ENDURANCE: reversed, DIR %s\n", g_end_dir ? "HIGH" : "LOW");
    }
  }
}

void end_print(uint32_t now) {
  if (now - g_end_last_print < END_PRINT_MS) return;
  float win = (now - g_end_last_print) / 1000.0f;
  g_end_last_print = now;
  noInterrupts();
  uint32_t pulses = g_pulses;
  int32_t quad = g_quad;
  interrupts();
  float cmd_rpm = (pulses - g_end_last_pulses) / STEPS_PER_REV * 60.0f / win;
  float enc_rpm = fabsf(static_cast<float>(quad - g_end_last_quad)) / ENC_CPR * 60.0f / win;
  g_end_last_pulses = pulses;
  g_end_last_quad = quad;
  float ratio = cmd_rpm > 1.0f ? enc_rpm / cmd_rpm : 0.0f;
  int32_t missed = static_cast<int32_t>(pulses) -
                   static_cast<int32_t>(lroundf(fabsf(static_cast<float>(quad)) * STEPS_PER_REV / ENC_CPR));
  float target_rpm = g_end_target / STEPS_PER_REV * 60.0f;
  Serial.printf("END,%.1f,%lu,%s,%.1f,%.1f,%.1f,%.3f,%lu,%ld,%ld,%.1f,%s\n", (now - g_end_t0) / 1000.0f,
                g_tick_hz, g_end_dir ? "HIGH" : "LOW", target_rpm, cmd_rpm, enc_rpm, ratio, pulses, quad,
                missed, tempmonGetTemp(), END_STATE[g_end]);
  // Stall: at full speed for the whole window, yet the encoder is well behind.
  bool at_speed = g_end == END_RUN && !g_end_flip && g_end_target > 0.0f &&
                  g_end_rate == g_end_target && cmd_rpm > 0.9f * target_rpm;
  if (at_speed && ratio < END_STALL_RATIO) {
    if (++g_end_slow_windows >= END_STALL_WINDOWS) {
      end_release(END_STALLED);
      Serial.printf("# ENDURANCE: STALLED - encoder at %.0f%% of commanded for %d s; motor "
                    "released. Send e to run again.\n", ratio * 100.0f, END_STALL_WINDOWS);
    }
  } else {
    g_end_slow_windows = 0;
  }
}

void enter(int phase) {
  g_step_timer.end();
  if (g_end != END_OFF) {
    end_release(END_OFF);
    g_end = END_OFF;
  }
  g_phase = phase;
  g_phase_start = millis();
  bool stepping = (phase >= 4 && phase <= 7) || phase == SLOW;
  bool all_high = phase == ALL_HIGH;
  if (phase == SLOW) {  // count from zero so commanded and encoder angles line up
    noInterrupts();
    g_pulses = 0;
    g_quad = 0;
    interrupts();
  }
  bool pul = phase == 1 || all_high;
  bool dir = phase == 2 || phase == 5 || phase == 7 || all_high;
  bool ena = phase == 3 || all_high;
  // The aux driver (10/11/12) mirrors the spool driver (9/6/23) in every mode, so both
  // TB6600s can be metered with the same keys (2026-11-24).
  digitalWriteFast(PUL, pul);
  digitalWriteFast(DIR, dir);
  digitalWriteFast(ENA, ena);
  digitalWriteFast(AUX_PUL, pul);
  digitalWriteFast(AUX_DIR, dir);
  digitalWriteFast(AUX_ENA, ena);
  g_pul = pul;
  if (stepping) {
    delayMicroseconds(50);  // DIR settles before the first pulse
    g_step_timer.begin(step_isr, phase == SLOW ? SLOW_TOGGLE_US : STEP_TOGGLE_US);
  }
  Serial.printf("\n=== phase %d %s: %s\n", phase + 1, PHASE_NAME[phase], PHASE_HINT[phase]);
}

}  // namespace

void setup() {
  for (uint8_t p : {PUL, DIR, ENA, AUX_PUL, AUX_DIR, AUX_ENA, LED}) pinMode(p, OUTPUT);
  pinMode(ENC_A, INPUT_PULLUP);
  pinMode(ENC_B, INPUT_PULLUP);
  g_ab = (digitalReadFast(ENC_A) << 1) | digitalReadFast(ENC_B);
  attachInterrupt(digitalPinToInterrupt(ENC_A), enc_a_isr, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENC_B), enc_b_isr, CHANGE);
  Serial.begin(115200);
  uint32_t t0 = millis();
  while (!Serial && millis() - t0 < 2000) {
  }
  Serial.println("\nCIRCE SPOOL WIRING DIAGNOSTIC (not the rover firmware). Pins: PUL 9, DIR 6,"
                 " ENA 23, aux (mirrored) PUL 10, DIR 11, ENA 12, encoder A 3, B 4."
                 " Send 'v' = continuous 0.2 rad/s, 'h' = all HIGH, 'l' = all LOW (boot default),"
                 " 'r' = continuous stepping 400/s (both drivers), 'c' = 40 s cycle."
                 " Endurance (with Enter): 'e' = 163 rpm, 'e<rpm>', 'k' = tick 50/100 kHz,"
                 " 'd' = reverse, 's' = stop.");
  enter(ALL_LOW);  // motionless at boot (2026-11-26); was SLOW
}

void loop() {
  static bool num_cmd = false;  // collecting "e<rpm>"
  static int num_digits = 0;
  static float num = 0.0f;
  while (Serial.available()) {
    char c = Serial.read();
    if (num_cmd) {
      if (c >= '0' && c <= '9') {
        num = num * 10.0f + (c - '0');
        num_digits++;
        continue;
      }
      num_cmd = false;
      end_command(num_digits ? num : END_DEFAULT_RPM);
      if (c == '\n' || c == '\r' || c == ' ') continue;
    }
    if (c == 'e') {
      num_cmd = true;
      num_digits = 0;
      num = 0.0f;
    } else if (c == 's' && (g_end == END_RUN || g_end == END_STOPPING)) {
      g_end = END_STOPPING;
      Serial.println("# ENDURANCE: ramping down");
    } else if (c == 'd' && g_end == END_RUN) {
      g_end_flip = true;
    } else if (c == 'k' && g_phase == ENDURANCE) {
      g_tick_hz = g_tick_hz == 50000 ? 100000 : 50000;
      end_apply_rate();
      if (g_end == END_RUN || g_end == END_STOPPING) end_start_timer();
      Serial.printf("# ENDURANCE: tick now %lu Hz (%.0f us)\n", g_tick_hz, 1e6f / g_tick_hz);
    } else if (c == 'v' || c == 'h' || c == 'l' || c == 'r' || c == 'c') {
      g_mode = c;
      enter(c == 'v'   ? SLOW
            : c == 'h' ? ALL_HIGH
            : c == 'l' ? ALL_LOW
            : c == 'r' ? RUN_FIRST
                       : 0);
    }
  }
  uint32_t now = millis();
  if (g_phase == ENDURANCE) {
    end_update();
    end_print(now);
    return;
  }
  if (PHASE_MS[g_phase] && now - g_phase_start >= PHASE_MS[g_phase]) {
    if (g_mode == 'r') enter(g_phase == RUN_FIRST ? RUN_FIRST + 1 : RUN_FIRST);
    else enter((g_phase + 1) % CYCLE_PHASES);
  }

  static uint32_t last_print = 0;
  if (now - last_print >= PRINT_MS) {
    last_print = now;
    digitalWriteFast(LED, !digitalReadFast(LED));
    noInterrupts();
    uint32_t ea = g_edges_a, eb = g_edges_b, pulses = g_pulses;
    int32_t quad = g_quad;
    interrupts();
    Serial.printf("t=%6.1f %-9s | cpu %.1f C | out PUL=%d DIR=%d ENA=%d aux %d/%d/%d pulses=%lu "
                  "| enc A=%d B=%d edgesA=%lu edgesB=%lu quad=%+ld\n",
                  now / 1000.0f, PHASE_NAME[g_phase], tempmonGetTemp(), digitalReadFast(PUL),
                  digitalReadFast(DIR), digitalReadFast(ENA), digitalReadFast(AUX_PUL),
                  digitalReadFast(AUX_DIR), digitalReadFast(AUX_ENA), pulses,
                  digitalReadFast(ENC_A), digitalReadFast(ENC_B), ea, eb, quad);
    if (g_phase == SLOW) {
      Serial.printf("           SLOW | commanded %+8.3f rad (%lu steps) | encoder %+8.3f rad "
                    "(%+ld counts; a working encoder tracks the commanded angle, either sign)\n",
                    pulses / STEPS_PER_REV * TWO_PI_F, pulses, quad / ENC_CPR * TWO_PI_F, quad);
    }
  }
}

#endif  // SPOOL_DIAG
