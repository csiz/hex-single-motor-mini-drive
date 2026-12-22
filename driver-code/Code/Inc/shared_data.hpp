#pragma once

#include "hex_mini_drive_interface.hpp"

#include "parameters_store.hpp"
#include "circular_buffer.hpp"
#include "math_utils.hpp"

// Control data
// ------------

// Angle adjustment from the main loop.
extern int32_t external_angle_adjustment;

// Flag to reset the readout state to initial in case any number goes nan.
extern bool reset_readout_state;

// Runtime information.
extern hex_mini_drive::Info info;

// Calibration factors.
extern hex_mini_drive::Calibration calibration;

// Calibration parameters in use.
extern hex_mini_drive::CalibrationParameters calibration_parameters;

// Interrupt loop control parameters.
extern hex_mini_drive::ControlParameters control_parameters;

// Medium length data recording, taken continuously from the interrupt handler.
extern CircularQueue<hex_mini_drive::Readout, hex_mini_drive::HISTORY_SIZE> readout_history_queue;

// Command queue, the interrupt loop will always switch to the command on this queue, once per cycle.
extern CircularQueue<hex_mini_drive::DriveState, 2> drive_state_queue;


// Set an external angle adjustment for the motor control loop. Returns true if the adjustment was successfully set, false otherwise.
bool set_angle_adjustment(int32_t const& adjustment);
