#pragma once

#include "shared_data.hpp"
#include "constants.hpp"
#include "sine_tables.hpp"
#include <cmath>

// Calibration state
// -----------------

// Current calibration result/settings.
extern hex_mini_drive::CalibrationInstance calibration_instance;

constexpr uint32_t calibration_stability_check_period = 64;
constexpr float multiplier_minimum = 0.000'1f;
constexpr float multiplier_maximum = 10.f;


static inline hex_mini_drive::CalibrationInstance init_calibration_instance(
  float target_pwm,
  int32_t target_speed,
  bool zero_speed
) {
  return hex_mini_drive::CalibrationInstance {
    .count = 0,
    .target_pwm = target_pwm,
    .target_speed = target_speed,
    .zero_speed = zero_speed,
    .resistance_excited = false,
    .inductance_excited = false,
    .hysteresis_excited = false,
    .average_drive_voltage = 0.f,
    .average_current = 0.f,
    .average_residual_variance = 0.f,
    .gradients_dot = 0.f,
  };
}

// Update calibration from readout and return whether the series should end.
static inline void calibrate_from_readout(hex_mini_drive::Readout const& readout) {

  // Calibration checks
  // ------------------
  // 
  // For the remaining parameters we can only optimize them when there's no EMF voltage because
  // of the way we've set our equations. We detect the EMF voltage as basically the error term
  // of our electrical equations so if we optimize resistance and inductance while the motor spins
  // then we're going to slowly attribute all of the resistance and inductance voltage to the EMF.
  // 
  // It appears that it's really difficult to gauge when we can calibrate and when we cannot because
  // of EMF. Instead we will only calibrate when commanded and the driver is realatively certain the
  // motor is in a stopped state. We then run the calibration at various frequencies and check the
  // response assuming the motor is stationary and not generating any EMF voltage.

  // Because our best source of voltage information is the drive voltage we also need to make sure
  // we are driving with enough power to get any information.
  const bool idle = (readout.fast_pwm == 0) & (readout.static_pwm == 0);
  
  // Only track the zero offset while we are not actively driving.
  if (idle) {
    const auto currents = abc_transform(
      {readout.x_current, readout.y_current}, 
      readout.zero_current
    );

    // Finally if there's nothing unusual going on, we can update the zero offset for the currents.
    calibration_instance.u_current_zero = clip_to(
      -calibration_parameters.current_offset_maximum, calibration_parameters.current_offset_maximum, 
      calibration_instance.u_current_zero + std::get<0>(currents) * calibration_parameters.zero_current_ki
    );
    calibration_instance.v_current_zero = clip_to(
      -calibration_parameters.current_offset_maximum, calibration_parameters.current_offset_maximum, 
      calibration_instance.v_current_zero + std::get<1>(currents) * calibration_parameters.zero_current_ki
    );
    calibration_instance.w_current_zero = clip_to(
      -calibration_parameters.current_offset_maximum, calibration_parameters.current_offset_maximum, 
      calibration_instance.w_current_zero + std::get<2>(currents) * calibration_parameters.zero_current_ki
    );

    return;
  }
  // From now on we are definitely calibrating.

  // Calculate statistics
  // --------------------
  calibration_instance.count += 1;

  const float pwm_to_voltage = readout.vcc_voltage * pwm_base_inverse * sin_120;

  calibration_instance.average_drive_voltage = ewma(
    calibration_instance.average_drive_voltage,
    (readout.fast_pwm + readout.static_pwm) * pwm_to_voltage,
    calibration_parameters.stats_ki
  );
  
  calibration_instance.average_current = ewma(
    calibration_instance.average_current,
    readout.average_current,
    calibration_parameters.stats_ki
  );

  calibration_instance.average_residual_variance = ewma(
    calibration_instance.average_residual_variance,
    readout.residual_variance,
    calibration_parameters.stats_ki
  );

  
  // Update calibration parameters
  // -----------------------------


  // const bool zero_speed = calibration_instance.target_speed == 0.0f;

  // TODO: what to do about the checks, we can't edit the interrupt readout.
  // if(not std::isfinite(calibration_instance.resistance) {
  //   ...
  // }


  // Count how often we see enough current to meaningfully calibrate resistance (we still have to do it, but we mark it as uncertain).


  // Keep track of total unexplained variance.
  // const float gradients_dot = (
  //   square_current * square(readout.resistance_gradient) +
  //   square_inductance * (
  //     square(readout.inductance_gradient) +
  //     square(readout.inductance_saliency_gradient)
  //   ) +
  //   square_hysteresis * square(readout.hysteresis_loss_gradient)
  // );

  // calibration_instance.gradients_dot = ewma(calibration_instance.gradients_dot, gradients_dot, calibration_parameters.stats_ki);

  // calibration_instance.resistance = readout.resistance;
  // calibration_instance.inductance = readout.inductance;
  // calibration_instance.inductance_saliency = readout.inductance_saliency;
  // calibration_instance.hysteresis_loss = readout.hysteresis_loss;
  // calibration_instance.saliency_angle = readout.saliency_angle;
  // calibration_instance.hysteresis_angle = readout.hysteresis_angle;
  



  // Check for stability
  // -------------------
  
  // Haha, nope, the ewma should stabilize within 2 * 1/ki steps.
}
