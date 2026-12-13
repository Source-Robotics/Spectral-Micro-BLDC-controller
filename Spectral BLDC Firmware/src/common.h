
/* USER CODE BEGIN Header */
/**
 ******************************************************************************
 * @file    common.h
 * @brief   This file provides code where we declare global structures
 * @author Petar Crnjak
 ******************************************************************************
 * @attention
 *
 * Copyright (c) Source robotics.
 * All rights reserved.
 *
 * This software is licensed under terms that can be found in the LICENSE file
 * in the root directory of this software component.
 * If no LICENSE file comes with this software, it is provided AS-IS.
 *
 ******************************************************************************
 */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/

#ifndef COMMON_H
#define COMMON_H

#include "constants.h"
#include <stdint.h>

/// @brief  Structure for general controller variables
typedef struct
{

    volatile int SERIAL_NUMBER = 1;
    volatile int HARDWARE_VERSION = 1; // Version of the Spectral BLDC driver PCB
    volatile int BATCH_DATE = 1;       // Date the batch was produced
    volatile int SOFTWARE_VERSION = 1; // Software release
    volatile bool I_AM_GRIPPER = 1;    // Is motor controller gripper (1) or not (0)
    volatile int LED_ON_OFF = 1;       // Use LED for status indication

    volatile uint32_t interrupt_tick = 0; // Ticks of our interrupt routine

    volatile int Sense1_Raw; // RAW ADC measure of current 1
    volatile int Sense2_Raw; // RAW ADC measure of current 2
    volatile int VBUS_RAW;   // RAW ADC measure of VBUS
    volatile int TEMP_RAW;   // RAW ADC measure of temperature

    volatile int Sense1_mA;     // Current 1 in mA range
    volatile int Sense2_mA;     // Current 2 in mA range
    volatile int Sense3_mA;     // Current 3 in mA range (calculated from current 1 and 2)
    volatile int VBUS_mV;       // Vbus in mV range
    volatile int TEMP_DEG = 23; // Temperature in degrees celsius

    volatile uint16_t Position_Raw;                 // RAW position from sensor 0 - 16383
    volatile uint16_t Old_Position_Raw;             // RAW position from sensor from previous cycle
    volatile int Position_Ticks;                    // Position with multiple rotations
    volatile int Old_Position_Ticks;                // position with multiple rotations from previous cycle
    volatile float Position_RAD;                    // Raw position but in radians
    volatile float Electric_Angle;                  // Electrical angle - depends on number of pole pairs
    volatile float theta_offset = 0.0f; // will be determined at calibration
    float theta_offset_saved = 0.0f;    // the one in EEPROM: how far parameter 61 may move it is counted from here

    volatile int ROTATIONS;                         // Number of full rotations that motor did
    volatile int Velocity_Filter;                   // Filtered velocity of the motor
    volatile int Velocity_Average;                  // the 20-sample moving average, always: calibration and
                                                    // the gripper's stop detection were tuned with it
    volatile int Velocity;                          //  velocity of the motor
    volatile float Torque_estimate;                 // Kt * Iq
    volatile int pole_pairs = 11;                   // Number of pole pairs of your BLDC motor
    volatile float current_control_bandwidth = CURRENT_BANDWIDTH_DEFAULT; // Hz: the current PI gains come from R, L
                                    // and this (Current_gains_from_RL), at calibration or with parameter 49
                                                    // phase inductance and loop time
                                                    // RAD/s = HZ * 2pi

    volatile int sleep_pin_state = 0;
    volatile int reset_pin_state = 0;

    volatile float Crossover_frequency = 0.0; // Crossover frequency, in Radians per sample

    volatile int Magnet_warrning; // 0 is for detected magnet, 1 is no magnet or not detecting enough flux density
    volatile int MT6816_parity_check_pass;
    volatile int DIR_ = 1; // When looking at the magnetic encoder counter-clockwise is POSITIVE rotation.
    volatile int Phase_order = 2;
    volatile int commutation_dir = 1; // +1 or -1, auto-detected at calibration so +Iq/+velocity/+rotation map to +encoder rotation

    volatile int Thermistor_on_off = 0; // Are we taking termistor mesurements? 0 is off, 1 is on

    volatile int Controller_mode = 0; // 0 -> idle, 1 -> Positon, 2 -> Speed, 3 -> Current, 4 -> PD, 5 -> Open-loop speed, 6 -> Gripper mode, 7-> Calibrate gripper, 8 -> Voltage Torque mode
    // 7 -> Gripper calib mode

    volatile bool brake_coast = 0; // Idle-mode (Controller_mode == 0) phase behavior: 0 = coast (driver disabled, Hi-Z), 1 = brake (driver stays enabled, zero-voltage PWM vector shorts the phases together)

    volatile float Resistance = 0;       // Resistance of SINGLE PHASE of your BLDC motor
    volatile float Total_Resistance = 0; // = 2 * Resistance + 2 * R_sense + 2 *Rdson
    volatile float Inductance = 0;       // Inductance of SINGLE PHASE of your BLDC motor
    volatile float Kt = 0;               // Torque constant of your BLDC motor
    volatile float flux_linkage = 0;     // Flux linkage of your BLDC motor
    volatile float KV = 0;
    volatile float KV_runs[4] = {0, 0, 0, 0}; // each of the KV_RUNS spins
    volatile float KV_spread_pct = 0;         // largest gap between runs of the same direction, % of the mean

    volatile int Max_temperature = 75;  // Max temperature in degrees
    volatile int Min_temperature = -20; // Min temperature in degrees

    volatile int Max_Vbus = 29500; // Max vbus voltage in mV
    volatile int Min_Vbus = 9000;  // Min vbus voltage in mV

    volatile int execution_time = 0; // Execution time of our interrupt loops

    volatile int watchdog_time_ms = 0;
    volatile bool watchdog_reset = 1;
    volatile int watchdog_action = 0;   // 0 legacy, 1 hold, 2 brake, 3 coast, 4 descend (watchdog_action.h)
    // Watchdog fallback for hold/descend, settings block 2 (PARAM_WD_*, #WdFb)
    volatile int wd_fallback_time_ms = 2000; // how long hold/descend may run before the after-action
    volatile int wd_fallback_current = 0;    // mA, descend: the current applied (signed)
    volatile int wd_fallback_speed = 1000;   // ticks/s, descend: the speed cap in either direction
    volatile int wd_after_action = 0;        // after hold/descend: 0 legacy, 2 brake, 3 coast
    volatile uint32_t calibration_id = 0;    // parameter 87: new at every successful calibration
    volatile int speed_cap = 0;              // ticks/s, the speed limit of torque and PD modes (parameter 101); 0 none
    volatile int overspeed = 0;              // ticks/s, the speed error's threshold (parameter 103); 0 none
    volatile int id_follow = 0;              // mA of d current per A of |Iq setpoint| (parameter 104); 0 none
    volatile int vel_anti_windup = 0;        // 1: the speed loop's integral stops at the current limit (parameter 105)
    volatile int tool_id = 0;                // what the drive is built into: 0 none, 1 SSG-48, 11-33 MSG, 200-254 custom
    volatile bool eeprom_block2_ok = 0;      // the EEPROM has the bank settings block 2 lives in (0x51)
    volatile int board_product = 0;          // product lock stamp in block 2: 1 STEPFOC, 2 Spectral, 0 none
    volatile bool wrong_product = 0;         // this firmware is on the other product's board: it drives nothing
    volatile int sense1_offset = 0;          // current-sense zero of channel 1, ADC counts from 2048 (start-up)
    volatile int sense2_offset = 0;          // current-sense zero of channel 2
    volatile int sense1_offset_off = 0;      // the bridge-off zeros, kept for comparison (parameters 40, 41)
    volatile int sense2_offset_off = 0;
    volatile uint8_t sense_zero_switching = 0; // SENSE_ZERO_SW_*: the zero measured with the bridge switching
    volatile int sense1_offset_sw = 0;       // the switching zeros, when measured (parameters 47, 48)
    volatile int sense2_offset_sw = 0;
    volatile uint16_t comm_delay_us = COMM_DELAY_DEFAULT_US; // parameter 64: commutation delay compensation, us (0 = off)
    volatile uint16_t input_filter_hz = 0;  // parameter 74: the position input filter, Hz (0 = off)
    volatile uint16_t vel_int_deadband = 0; // parameter 75: the velocity integral's deadband, ticks (0 = off)
    volatile uint8_t setpoint_forward_ms = 0;     // parameter 94: how long the setpoint runs on after a command (0 = off)
    volatile uint16_t setpoint_forward_loops = 0; // the same in control loops
    volatile uint16_t setpoint_age = SETPOINT_AGE_NONE; // control loops since the last CAN position or PD command,
                                                  // counted to setpoint_forward_loops and held there; SETPOINT_AGE_NONE
                                                  // for a setpoint that stands still (UART, or none yet)
    volatile int32_t setpoint_forward_last = 0;   // how far the setpoint ran on in this loop, ticks (0 when it did not)
    volatile uint16_t overcurrent_mA = 0;         // parameter 96: the current error's threshold, mA (0 = off)
    volatile float overcurrent_mA2 = 0.0f;        // its square, which the control loop compares
    volatile int16_t sound_limit_mv = SOUND_LIMIT_DEFAULT_MV; // parameter 81: the sound's voltage at most (batch 22)
    volatile uint8_t sound_axis = 1;        // parameter 82: 1 the q axis (default: much louder on the bench), 0 the d axis
    volatile uint8_t fast_trig = 0;      // parameter 65: 1 the transforms' sin/cos from the integer table (it was
                                         // 1.6 us slower than qfplib on the bench, batch 13)
    volatile uint8_t speed_estimator = SPEED_ESTIMATOR_DEFAULT;          // parameter 50
    volatile uint16_t speed_pll_bandwidth = SPEED_PLL_BANDWIDTH_DEFAULT; // parameter 51, Hz
    volatile bool sense_zero_ok = 0;         // the start-up zero was measured and within SENSE_ZERO_MAX_DEV
    volatile bool sense_zero_wait_vbus = 0;  // no motor supply at start-up: the zero is measured once it comes
    volatile bool eeprom_block3_ok = 0;      // the EEPROM answers at 0x53, so anti-cogging block 3 can be saved
    volatile bool eeprom_block4_ok = 0;      // the EEPROM answers at 0x54, so the encoder block can be saved
    volatile bool cogging_saved = 0;         // the anti-cogging in RAM is the one in EEPROM block 3
    volatile int Heartbeat_rate_ms = 0; // Motor controller will send data every Heartbeat_rate_ms
    volatile bool Send_heartbeat = 0;

    volatile bool Activated = 0;         // If controller is activated or not
    volatile bool Error = 0;             // General error
    volatile bool temperature_error = 0; // Termistor reported error
    volatile bool encoder_error = 0;     // Encoder magnet is not alligned error
    volatile bool Vbus_error = 0;        // Vbus voltage is too small or too large
    volatile bool Driver_error = 0;      // Driver reported error. 3 possible conditions: Undervoltage, thermal shutdown, overcurrent
    volatile bool Velocity_error = 0;    // We are moving too fast
    volatile bool Current_error = 0;     // The measured current stayed above parameter 96 (from 111; never set before)
    volatile bool ESTOP_error = 0;       // If we received estop command
    volatile bool Watchdog_error = 0;    // If we pass watchdog timeout time
    volatile bool CAN_init_error = 0;    // Set if CAN peripheral failed to initialize; CAN bus is skipped, UART stays usable

    volatile int commutation = 0; // 0 is space vector, 1 is sine

    volatile int Calibration = 0;                    // 0 - outside of calibration, 1 inside of calibration, 2 failed calibration, 3 success calibration
    volatile bool Calibrated = 0;                    // 0 if motor is not calibrated, 1 if it is calibrated
    volatile int Resistance_calc_voltage = 1000;     // Voltage used to calculate resistance //1000
    volatile float Calibration_power = 12;           // Max power that can dissipate during inductance test.
    volatile int Calibration_Inductance_voltage = 0; // Calculated from Calibration power and resistance
    volatile int Open_loop_voltage = 5000;           // Voltage to use when spinning the motor open loop. In mV
    volatile float Open_loop_speed = 20.0;           // Speed to be used when spinning the motor open loop. In RAD/s
    volatile int Number_of_rotations = 8;            // Number of open loop electrical rotations during calibration
    volatile int Phase_voltage = 5000;               // Max voltage to be used during Kv calculation

    // Calibration steps
    // 0 is neutral, 1 is error, 2 is success
    volatile int Calib_error = 0;
    volatile int Magnet_cal_status = 0;
    volatile int Vbus_cal_status = 0;
    volatile int Resistance_cal_status = 0;
    volatile int Inductance_cal_status = 0;
    volatile int Open_loop_cal_status = 0;
    volatile int Kt_cal_status = 0;
    volatile int Phase_order_status = 0;
    volatile int KV_status = 0;

    // Cyclic UART
    volatile int cyclic = 0;        // If 1 we Periodically send messages without request from host.
    volatile int cyclic_a = 0;      // If 1 we Periodically send messages without request from host.
    volatile int cyclic_period = 0; // We send messages every cyclic_period

    // CAN bus
    // CAN ID is 4 bit variable. so it can be:
    // 0-15 in decimal system (DEC)
    // 0x0 - 0xF in hexadecimal system (HEX)
    volatile int CAN_ID = 0; // CAN id of THIS motor driver! No 2 motor drivers can share the same ID.
    volatile bool Wrong_DL = 0;

    // temporary test variables
    volatile float temp = 0;
    volatile float temp1 = 0;
    volatile float temp2 = 0;

    volatile bool handle_can = 0;

    volatile bool hall_trigger = 1; // used to record if hall sensor was triggered or not, normal state of hall is high (1)
    volatile bool trigger_value = 0;

    // temp / testing ?
    volatile int calibration_offset_current = 300;
    volatile int temp_var_offset_calib = 0;
    volatile int align_state = 0;
    volatile int align_counter = 0;
    volatile float aligned_angle = 0;
    volatile bool align_done = false;
    volatile bool calib_done = false;
    volatile bool calib_reset = false;
    volatile int Velocity_fwd = 0;
    volatile int Velocity_bwd = 0;
    volatile int Align_stage = 0; // Calibrate_Angle_Offset_Align() progress: state index (0 = not running)
    volatile bool Align_restart = 0; // a calibration was ended from outside (an E-stop): the alignment starts from its first stage next time
    volatile int Align_point = 0; // sweep index within the current stage
    volatile int Spin_confirm_delta = 0;   // diagnostic: encoder ticks moved during the "confirm commutation" spin test, on failure
    volatile int Spin_confirm_vbus_mV = 0; // diagnostic: VBUS_mV sampled at that same failure

    // Open loop movements
    volatile int microstep = 16;
    volatile int gosteps = 0;
    volatile int step_interval = 1000;    // step interval in microseconds
    volatile int open_loop_move_done = 0; // 1 = finished, cleared by user

} Measure;

extern Measure controller;

/// @brief Structure for FOC variables
typedef struct
{

    volatile float Iq;
    volatile float Id;

    volatile float Uq;
    volatile float Ud;

    volatile float U1;
    volatile float U2;
    volatile float U3;

    volatile float U1_normalized;
    volatile float U2_normalized;
    volatile float U3_normalized;

    volatile float delay_c = 1.0f; // the commutation delay rotation, cos and sin (Comm_delay_update)
    volatile float delay_s = 0.0f;
    volatile float sound_d = 0.0f; // the sound added to the output this loop, mV (batch 22)
    volatile float sound_q = 0.0f;
    volatile float sine_value;   // value of sine
    volatile float cosine_value; // value of cosine

    volatile float sin_sqrt3div2; // 0.86602540378f * sine_value
    volatile float cos_sqrt3div2; // 0.86602540378f * cosine_value

    volatile float sin_05; // 0.5 * sin_value
    volatile float cos_05; // 0.5 * cos_value

    // sin_sqrt3div2 - cos_05
    volatile float const1; // 0.86602540378f * sine_value - 0.5 * cos_value

    // cos_sqrt3div2 - sin_05
    volatile float const2; // 0.86602540378f * cosine_value - 0.5 * sin_value

    // -sin_sqrt3div2 - cos_05
    volatile float const3; // 0.86602540378f * sine_value - 0.5 * cos_value

    // -cos_sqrt3div2 - sin_05
    volatile float const4; // 0.86602540378f * cosine_value - 0.5 * sin_value

    volatile int PWM1;
    volatile int PWM2;
    volatile int PWM3;

} _FOC;

extern _FOC FOC;

/// @brief  Structure for PID variables
typedef struct
{

    volatile int Voltage_limit = 0; // Voltage limit for Ud and Uq voltages. If 0 value of controller.VBUS_mV will be used
    // if != 0 it will use that number (if bigger than controller.VBUS_mV it will use controller.VBUS_mV)
    // This is extremely important for proper operation of BLDC motor loops since their resistances can be less
    // than 1 ohm and using full range of 24V makes the loop unstable.
    // Usually it setting this to 0 is good (so using full controller.VBUS_mV range)
    // Use smaller numbers if you have really small phase resistances like 1 ohm or less

    // Do we want to reset integral accumulators after receiving new setopint. The gripper no longer needs 1:
    // Gripper_mode() drops the speed loop's integral itself when the jaws arrive (2026-11). At 1 a host that
    // repeats its command leaves the loops without their integral.
    volatile int Reset_integral_accumulator = 0;

    // Position loop PID
    // NOTE: these initializers must match Set_Default_config() (EEPROM.cpp) exactly --
    // that function is authoritative (what a #Default/factory-reset board actually gets).
    volatile float Kp_p = 11;
    volatile int Position_setpoint = 0;
    volatile float P_errSum = 0;

    // Speed loop PID
    volatile float Kp_v = 0.03;   //   0.006 basic values that work for most motors but not optimal
    volatile float Ki_v = 0.0003; //   0.0001 basic values that work for most motors but not optimal
    volatile float V_errSum = 0;
    volatile float Feedforward_speed = 0;
    volatile float Velocity_setpoint = 0; // -1.5

    volatile float Velocity_limit = 800000;         // Clamp integrals to this  [TICKS/s]
    volatile float Velocity_limit_error = 20000000; // [TICKS/s] ; Velocity when we will report error

    // current loop PID
    volatile float Ki = 0; // zero location

    volatile float Kp_id = 3;
    volatile float Ki_id = 1.5;
    volatile float Id_errSum;
    volatile float Id_setpoint = 0;

    volatile float Kp_iq = 3;
    volatile float Ki_iq = 1.5;
    volatile float Iq_errSum;
    volatile float Iq_setpoint;

    volatile float Iq_current_limit = 1000;
    volatile float Id_current_limit = 0;

    volatile float Feedforward_current = 0;

    // PD loop (Impedance controller)
    // https://en.wikipedia.org/wiki/Impedance_control
    volatile float KD = 0.002800; //  [Nm*s/rad]  KD 0.002800
    volatile float KP = 0.14000;  //  [Nm/rad] KP 0.14000

    volatile int Uq_setpoint = 0;
    volatile int Ud_setpoint = 0;

} PID_par;

extern PID_par PID;

typedef struct
{

    volatile uint8_t previousBytes[5] = {0, 0, 0, 0, 0};
    volatile bool Same_command = 0;
    volatile bool At_position = 0;

    volatile uint8_t position_setpoint = 0;
    volatile uint8_t speed_setpoint = 20;
    volatile int current_setpoint = 200;

    volatile uint8_t position = 0;
    volatile uint8_t speed = 0;
    volatile int current = 0;

    volatile bool calibrated = 0;
    volatile bool action_status = 0; // -0 Stopped(or performing activation /automatic release).
    volatile bool activated = 0;

    // 0 in motion, 1 object detected closing, 2 object detected opening, 3 at positon
    volatile int object_detection_status = 3;
    volatile bool temperature_error = 0;
    volatile bool timeout_error = 0;
    volatile bool estop_error = 0;

    volatile bool release_direction = 0;
    volatile bool estop_status = 0;

    // Map this to 255 and 0
    volatile int max_open_position = 10329;
    volatile int max_closed_position = -229;

    volatile int position_ticks = 0;

    // Map this to 255 and 0
    volatile int max_speed = 80000;
    volatile int min_speed = 40;

    volatile int In_calibration = 0;
    // Set by the commands that start a gripper calibration (CAN 62, #Gripcal): Calibrate_gripper() then starts
    // from its first step. A run that was cut short (idle, E-stop, an error) used to be resumed where it stopped.
    volatile bool cal_restart = 0;

} GRIPPER_STRUCT;

extern GRIPPER_STRUCT Gripper;

#endif
