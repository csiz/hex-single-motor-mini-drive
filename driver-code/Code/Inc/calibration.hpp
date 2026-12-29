#pragma once

#include "shared_data.hpp"
#include "constants.hpp"
#include "sine_tables.hpp"
#include "cordic_setup.hpp"

#include <cmath>

// Calibration state
// -----------------

// Current calibration result/settings.
extern hex_mini_drive::CalibrationInstance calibration_instance;

static inline hex_mini_drive::CalibrationInstance init_calibration_instance(
  float target_pwm,
  int32_t target_speed,
  bool zero_speed
) {
  return hex_mini_drive::CalibrationInstance {
    .target_pwm = target_pwm,
    .target_speed = target_speed,
    .zero_speed = zero_speed,
    .idle_count = 0,
    .u_current_zero = 0.f,
    .v_current_zero = 0.f,
    .w_current_zero = 0.f,
    .count = 0,
    .stable = false,
    .resistance_excited = false,
    .inductance_excited = false,
    .hysteresis_excited = false,
    .average_drive_voltage = 0.f,
    .average_current = 0.f,
    .average_residual_variance = 0.f,
    .average_variance_change = square(calibration_parameters.current_stdev),
    .convergence_progress = 0.f,
    .dc_resistance = 0.f,
    .ac_resistance = 0.f,
    .inductance = 0.f,
    .inductance_saliency = 0.f,
    .saliency_angle = 0.f,
    .hysteresis_factor = 0.f,
    .hysteresis_angle = 0.f
  };
}

// Update calibration from readout and return whether the series should end (stable).
static inline bool calibrate_from_readout(hex_mini_drive::Readout const& readout) {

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
    calibration_instance.idle_count += 1;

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

    return false;
  }
  // From now on we are definitely calibrating.

  // Calculate statistics
  // --------------------
  calibration_instance.count += 1;

  const float pwm_to_voltage = readout.vcc_voltage * pwm_to_voltage_scaling;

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

  const float variance_change = readout.residual_variance - calibration_instance.average_residual_variance;

  calibration_instance.average_residual_variance = ewma(
    calibration_instance.average_residual_variance,
    readout.residual_variance,
    calibration_parameters.stats_ki
  );

  calibration_instance.average_variance_change = ewma(
    calibration_instance.average_variance_change,
    variance_change,
    calibration_parameters.stats_ki
  );

  const bool inner_stable = std::fabs(calibration_instance.average_variance_change) < (calibration_parameters.variance_ki * square(0.5f * calibration_parameters.current_stdev));
  
  if (not inner_stable) return false;



  // Update calibration parameters
  // -----------------------------

  const float static_voltage = readout.static_pwm * pwm_to_voltage;
  
  const float static_current = readout.expected_static_d_current + get_cos(readout.static_angle - readout.emf_current_angle) * readout.emf_current_magnitude;

  const bool static_excited = (readout.static_pwm != 0) and square(static_current) > 4 * readout.residual_variance;

  const float dc_resistance = static_voltage / (static_excited ? static_current : std::numeric_limits<float>::infinity());

  const float fast_voltage = readout.fast_pwm * pwm_to_voltage;

  const float fast_d_current = readout.expected_fast_d_current + readout.correction_fast_d_current;
  const float fast_q_current = readout.expected_fast_q_current + readout.correction_fast_q_current;

  constexpr float current_cordic_scaling = 1'000'000.f;
  set_cordic(fast_d_current * current_cordic_scaling, fast_q_current * current_cordic_scaling);
  const auto [fast_current_angle, fast_current_magnitude] = get_cordic();

  const float square_fast_current = square(fast_d_current) + square(fast_q_current);

  const bool resistance_excited = square(square_fast_current) > 4 * readout.residual_variance;

  const float inverse_square_fast_current = 1.0f / (resistance_excited ? square_fast_current : std::numeric_limits<float>::infinity());

  const float ac_resistance = fast_voltage * inverse_square_fast_current * fast_d_current;

  const float fast_speed_radians_per_second = readout.fast_speed * speed_units_to_radians_per_second;

  const int32_t fast_speed_sign = sign(fast_speed_radians_per_second);

  const float abs_fast_speed_radians_per_second = fast_speed_radians_per_second * fast_speed_sign;

  // We are driving at too low of a speed if we're within the EMF observer rate.
  const bool low_speed = (abs_fast_speed_radians_per_second*seconds_per_pwm) > calibration_parameters.emf_ki;

  const float inductance_scaling = 1.f / (low_speed ? abs_fast_speed_radians_per_second : std::numeric_limits<float>::infinity());

  const float inductance = -fast_voltage * inverse_square_fast_current * inductance_scaling * fast_speed_sign * fast_q_current;

  const bool saliency_excited = square(readout.n1fast_current_magnitude) > 4 * readout.residual_variance;

  const float inductance_saliency = saliency_excited * fast_voltage * readout.n1fast_current_magnitude * inductance_scaling * inverse_square_fast_current;

  const int32_t saliency_angle = readout.n1fast_current_angle + 2 * fast_current_angle + quarter_circle * fast_speed_sign + quarter_circle;

  // For hysteresis we are only interested in the angle, but let's compute it anyway.
  const bool hysteresis_excited = square(readout.p2fast_current_magnitude) > readout.residual_variance;

  const float hysteresis_factor = hysteresis_excited * readout.p2fast_current_magnitude * inductance_scaling * inverse_square_fast_current;

  // TODO: Fix the hysteresis angle calculation, the one below isn't correct, but it's fairly close.
  // TODO: The last angle should be the resistance/inductance at 2x the speed, but it's close enough to use the measured one at 1x speed.
  const int32_t hysteresis_angle = half_circle + fast_current_angle + fast_speed_sign * (readout.p2fast_current_angle + 3 * fast_speed_radians_per_second * seconds_per_pwm);

  calibration_instance.resistance_excited = resistance_excited;
  calibration_instance.inductance_excited = saliency_excited;
  calibration_instance.hysteresis_excited = hysteresis_excited;

  const float alpha = calibration_parameters.parameters_ki;

  calibration_instance.dc_resistance = ewma(calibration_instance.dc_resistance, dc_resistance, alpha);
  calibration_instance.ac_resistance = ewma(calibration_instance.ac_resistance, ac_resistance, alpha);
  calibration_instance.inductance = ewma(calibration_instance.inductance, inductance, alpha);
  calibration_instance.inductance_saliency = ewma(calibration_instance.inductance_saliency, inductance_saliency, alpha);
  calibration_instance.hysteresis_factor = ewma(calibration_instance.hysteresis_factor, hysteresis_factor, alpha);
  calibration_instance.saliency_angle = saliency_angle;
  calibration_instance.hysteresis_angle = hysteresis_angle;
  

  // Check for stability
  // -------------------

  calibration_instance.convergence_progress = ewma(
    calibration_instance.convergence_progress,
    1.0f,
    calibration_parameters.parameters_ki
  );

  const float error_left = 1.0f - calibration_instance.convergence_progress;

  calibration_instance.stable = (
    calibration_instance.count > 16 && 
    error_left < calibration_parameters.stability_threshold
  );
  
  return calibration_instance.stable;
}
