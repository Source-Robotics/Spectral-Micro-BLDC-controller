/// @file offcheck.cpp
/// @brief The back-EMF check of the electrical offset, see offcheck.h. The same in both firmwares.
#include <Arduino.h>
#include "offcheck.h"
#include "scope.h"
#include "common.h"
#include "constants.h"
#include "motor_control.h"

#define OC_SETTLE_MS 700  // after a change of speed
#define OC_TURNS 2        // motor turns per record
#define OC_VOLTS 2.0f     // the speed is picked for about this much back-EMF
#define OC_SPEED_MIN 12000 // ticks/s
#define OC_SPEED_MAX 60000
#define OC_MIN_MV 300.0f  // less back-EMF than this says nothing about the angle
#define OC_PASSES 4       // measurements at most

volatile int32_t offcheck_found_x10 = 0;
volatile int32_t offcheck_left_x10 = 0;

static uint8_t oc_state = OFFCHECK_IDLE;
static bool oc_correct = false;
static bool oc_recording = false;
static uint8_t oc_step = 0; // the records of one measurement: 0 d and 1 q forward, 2 d and 3 q backward
static uint8_t oc_pass = 0;
static uint32_t oc_t0 = 0;
static int32_t oc_from = 0; // where the record started, ticks
static int32_t oc_speed = 0;
static int32_t oc_cmd = 0;
static float oc_offset_before = 0.0f;
static float oc_u[4]; // the records' means, mV

uint8_t Offcheck_state()
{
  return oc_state;
}

bool Offcheck_running()
{
  return oc_state == OFFCHECK_RUNNING;
}

/// Velocity mode at v ticks/s, as a velocity frame from a host would set it.
static void oc_velocity(int32_t v)
{
  const uint32_t irq = __get_PRIMASK();
  __disable_irq();
  PID.Velocity_setpoint = v;
  PID.Feedforward_current = 0;
  Motion_wake();
  if (controller.Controller_mode != 1 && controller.Controller_mode != 2)
    PID.V_errSum = 0;
  controller.Controller_mode = 2;
  __set_PRIMASK(irq);
  oc_cmd = v;
}

/// Turn at v and wait for the speed to settle; record `step` follows.
static void oc_turn(int32_t v, uint8_t step)
{
  oc_velocity(v);
  oc_step = step;
  oc_recording = false;
  oc_t0 = millis();
}

/// Average the d or q voltage per 1/256 of a motor turn: every angle counts the same, wherever the record stops.
static void oc_record()
{
  oc_recording = true;
  oc_t0 = millis();
  oc_from = controller.Position_Ticks;
  Scope_hist_begin(HIST_X_ENCODER, (oc_step & 1) ? SIGNAL_UQ_APPLIED : SIGNAL_UD);
}

/// The record's mean over the whole motor turn, mV; false if part of the turn is missing.
static bool oc_mean(float *mean)
{
  int32_t sum = 0;
  for (int k = 0; k < SCOPE_HIST_BINS; k++)
  {
    int32_t v;
    if (!Scope_hist_mean16(k, &v))
      return false;
    sum += v;
  }
  *mean = (float)sum / (16.0f * (float)SCOPE_HIST_BINS);
  return true;
}

/// The end: an offset that was moved and not confirmed goes back; the motor stops, unless it is no longer ours.
static void oc_end(uint8_t state, bool stop)
{
  Scope_hist_end();
  oc_state = state;
  if (state != OFFCHECK_DONE && oc_pass > 0)
    controller.theta_offset = oc_offset_before;
  if (stop)
    oc_velocity(0);
}

bool Offcheck_start(bool correct)
{
  if (Offcheck_running())
    return false;
  oc_pass = 0;
  if (controller.Error || controller.wrong_product || controller.Calibrated == 0)
  {
    oc_state = OFFCHECK_FAILED_ERROR;
    return false;
  }
  oc_correct = correct;
  oc_offset_before = controller.theta_offset;
  const float kv = controller.KV; // rpm per volt, from the calibration
  float v = kv * OC_VOLTS * (float)CPR / 60.0f;
  if (!(v > (float)OC_SPEED_MIN)) // also where no KV is stored
    v = (float)OC_SPEED_MIN;
  if (v > (float)OC_SPEED_MAX)
    v = (float)OC_SPEED_MAX;
  // inside the drive's velocity limit: Velocity_mode() clamps the setpoint in place (see cc_velocity() in cogcal.cpp)
  if (PID.Velocity_limit > 0 && v > PID.Velocity_limit)
    v = PID.Velocity_limit;
  oc_speed = (int32_t)v;
  if (oc_speed < 1000)
  {
    oc_state = OFFCHECK_FAILED_STUCK;
    return false;
  }
  oc_state = OFFCHECK_RUNNING;
  oc_turn(oc_speed, 0);
  return true;
}

void Offcheck_abort()
{
  if (Offcheck_running())
    oc_end(OFFCHECK_FAILED_ABORTED, true);
}

/// All four records are in: the error, and what to do about it.
static void oc_evaluate()
{
  const float d = (oc_u[0] - oc_u[2]) * 0.5f, q = (oc_u[1] - oc_u[3]) * 0.5f; // the parts that flip
  if (q < OC_MIN_MV)
  {
    oc_end(OFFCHECK_FAILED_STUCK, true);
    return;
  }
  // The angle: atan(d / q) within 0.3 deg. Not qfp_fatan2(), which takes 2.7 KB of flash. Past 45 deg it reads 57.
  const float x = d / q;
  const float e = (x > 1.0f) ? 1.0f : (x < -1.0f) ? -1.0f : x / (1.0f + 0.28f * x * x);
  const int32_t e_x10 = (int32_t)(e * 572.957795f + (e >= 0.0f ? 0.5f : -0.5f));
  const int32_t size = e_x10 < 0 ? -e_x10 : e_x10;
  const int32_t before = offcheck_left_x10 < 0 ? -offcheck_left_x10 : offcheck_left_x10;
  if (oc_pass == 0)
    offcheck_found_x10 = e_x10;
  offcheck_left_x10 = e_x10;
  if (!oc_correct || size <= OFFCHECK_OK)
  {
    oc_end(OFFCHECK_DONE, true);
    return;
  }
  // Implausible, out of tries, or the last move did not help: the offset from before the check.
  if (size > OFFCHECK_MAX || oc_pass + 1 >= OC_PASSES || (oc_pass > 0 && size >= before))
  {
    oc_end(OFFCHECK_REJECTED, true);
    return;
  }
  float off = controller.theta_offset - e; // the drive's angle is ahead by e
  if (off >= PI2)
    off -= PI2;
  if (off < 0.0f)
    off += PI2;
  controller.theta_offset = off; // one aligned word: the control interrupt sees the old one or the new one
  oc_pass++;
  oc_turn(oc_speed, 0);
}

void Offcheck_run()
{
  if (!Offcheck_running())
    return;
  controller.watchdog_reset = 1; // the drive is moving on its own: keep the CAN watchdog fed
  if (controller.Error)
  {
    oc_end(OFFCHECK_FAILED_ERROR, false);
    return;
  }
  if (controller.Controller_mode != 2 || PID.Velocity_setpoint != oc_cmd)
  {
    oc_end(OFFCHECK_FAILED_ABORTED, false); // a host took over: leave the drive to it
    return;
  }
  const uint32_t ms = millis() - oc_t0;
  if (!oc_recording)
  {
    if (ms >= OC_SETTLE_MS)
      oc_record();
    return;
  }
  int32_t turned = controller.Position_Ticks - oc_from;
  if (turned < 0)
    turned = -turned;
  if (turned < OC_TURNS * CPR)
  {
    // a quarter longer than the speed asks for: it did not get there
    if (ms > (uint32_t)(OC_TURNS * CPR) * 1250UL / (uint32_t)oc_speed)
      oc_end(OFFCHECK_FAILED_STUCK, true);
    return;
  }
  Scope_hist_end();
  if (!oc_mean(&oc_u[oc_step]))
  {
    oc_end(OFFCHECK_FAILED_STUCK, true);
    return;
  }
  if (oc_step == 3)
    oc_evaluate();
  else if (oc_step == 1)
    oc_turn(-oc_speed, 2);
  else
  {
    oc_step++;
    oc_record();
  }
}
