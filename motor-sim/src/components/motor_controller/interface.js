import {
  PWM_BASE,
  CURRENT_UNITS_PER_AMP,
  VOLTAGE_UNITS_PER_VOLT,
  UNIT_TEST_OUTPUT_SIZE,
  VERSION_STRING_SIZE,
  millis_per_cycle,
  pwm_cycles_per_second,
  readout_base,
  calculate_temperature, 
  angle_units_to_radians, 
  radians_to_angle_units,
  speed_units_to_rotations_per_millisecond,
  rotations_per_millisecond_to_radians_per_cycle,
  parse_state_flags, get_hall_sector,
} from './constants.js';

import {normalize_radians} from './angular_math.js';
import {square, dq0_transform, abc_transform, rotator} from './math_utils.js';



// Post process a raw readout from the motor driver. We convert to useful units, add 
// timekeeping, and add calibration computations (that are too heavy to do on chip).
export function parse_readout(bare_readout, previous_readout) {

  // Get the readout number, a counter that increments with each readout & PWM cycle.
  const readout_number = bare_readout.readout_number;
  const cycle_start_tick = bare_readout.cycle_start_tick;
  const cycle_end_tick = bare_readout.cycle_end_tick;
  const {
    hall_state,
    current_detected,
    emf_fix,
    emf_detected,
    emf_angle_fix,
  } = parse_state_flags(bare_readout.state_flags);
  const duration_remaining = bare_readout.duration_remaining;
  const motor_flags = bare_readout.motor_flags;
  const ref_readout = bare_readout.ref_readout;

  // Time indexing
  // -------------
  const local_time = bare_readout.local_time;

  // It's the first readout in the series if the previous readout is older than the timeout duration.
  const is_first_readout = !previous_readout;

  // Accumulate the readout index across readouts because the readout number is reset every 65536 readouts (~3 seconds).
  const readout_number_diff = is_first_readout ? undefined : (readout_base + readout_number - previous_readout.readout_number) % readout_base;

  const readout_index = is_first_readout ? 0 : previous_readout.readout_index + readout_number_diff;

  const time = is_first_readout ? 0 : readout_index * millis_per_cycle;

  // Time units are milliseconds.
  const dt = is_first_readout ? undefined : time - previous_readout.time;


  // Unit Conversions
  // ----------------

  const vcc_voltage = bare_readout.vcc_voltage / VOLTAGE_UNITS_PER_VOLT;
  
  const rotations = bare_readout.rotations;
  // Get electric angle data. Angle 0 means the rotor North is aligned when holding positive current on the U phase.
  const angle = angle_units_to_radians(bare_readout.angle);
  const predicted_angle = angle_units_to_radians(bare_readout.predicted_angle);
  const angle_adjustment = normalize_radians(angle - predicted_angle);
  const rotor_speed = speed_units_to_rotations_per_millisecond(bare_readout.rotor_speed);

  // Get the raw readout values.

  const zero_current = bare_readout.zero_current / CURRENT_UNITS_PER_AMP;
  


  const fast_angle = angle_units_to_radians(bare_readout.fast_angle);
  const fast_pwm = bare_readout.fast_pwm;
  const fast_speed = speed_units_to_rotations_per_millisecond(bare_readout.fast_speed);
  const slow_angle = angle_units_to_radians(bare_readout.slow_angle);
  const slow_pwm = bare_readout.slow_pwm;
  const slow_speed = speed_units_to_rotations_per_millisecond(bare_readout.slow_speed);

  const current_magnitude = bare_readout.current_magnitude / CURRENT_UNITS_PER_AMP;
  const current_angle = angle_units_to_radians(bare_readout.current_angle);
  const current_angle_offset = normalize_radians(current_angle - predicted_angle);

  const slow_current_magnitude = bare_readout.slow_current_magnitude / CURRENT_UNITS_PER_AMP;
  const slow_current_angle = angle_units_to_radians(bare_readout.slow_current_angle);

  const emf_current_magnitude = bare_readout.emf_current_magnitude / CURRENT_UNITS_PER_AMP;
  const emf_current_angle = angle_units_to_radians(bare_readout.emf_current_angle);
  const emf_speed = speed_units_to_rotations_per_millisecond(bare_readout.emf_speed);
  const emf_angle_stdev = angle_units_to_radians(Math.sqrt(bare_readout.emf_angle_variance));
  const emf_speed_stdev = speed_units_to_rotations_per_millisecond(Math.sqrt(bare_readout.emf_angle_variance));

  const fast_current_magnitude = bare_readout.fast_current_magnitude / CURRENT_UNITS_PER_AMP;
  const fast_current_angle = angle_units_to_radians(bare_readout.fast_current_angle);

  const n1fast_current_magnitude = bare_readout.n1fast_current_magnitude / CURRENT_UNITS_PER_AMP;
  const n1fast_current_angle = angle_units_to_radians(bare_readout.n1fast_current_angle);
  const p2fast_current_magnitude = bare_readout.p2fast_current_magnitude / CURRENT_UNITS_PER_AMP;
  const p2fast_current_angle = angle_units_to_radians(bare_readout.p2fast_current_angle);
  const p3fast_current_magnitude = bare_readout.p3fast_current_magnitude / CURRENT_UNITS_PER_AMP;
  const p3fast_current_angle = angle_units_to_radians(bare_readout.p3fast_current_angle);

  const residual_stdev = Math.sqrt(bare_readout.residual_variance) / CURRENT_UNITS_PER_AMP;

  // Additional computations
  // -----------------------

  const x_current = current_magnitude * Math.cos(current_angle);
  const y_current = current_magnitude * Math.sin(current_angle);

  const [u_current, v_current, w_current] = abc_transform(x_current, y_current, 0);

  const adjusted_fast_angle = normalize_radians(fast_angle - 1.5 * rotations_per_millisecond_to_radians_per_cycle(fast_speed));
  const adjusted_slow_angle = normalize_radians(slow_angle - 1.5 * rotations_per_millisecond_to_radians_per_cycle(slow_speed));

  const fast_voltage = fast_pwm / PWM_BASE * vcc_voltage;
  const slow_voltage = slow_pwm / PWM_BASE * vcc_voltage;

  const x_drive_voltage = fast_voltage * Math.cos(adjusted_fast_angle) + slow_voltage * Math.cos(adjusted_slow_angle);
  const y_drive_voltage = fast_voltage * Math.sin(adjusted_fast_angle) + slow_voltage * Math.sin(adjusted_slow_angle);

  const drive_voltage_magnitude = Math.sqrt(square(x_drive_voltage) + square(y_drive_voltage));
  const drive_voltage_angle = Math.atan2(y_drive_voltage, x_drive_voltage);
  const drive_voltage_angle_offset = normalize_radians(drive_voltage_angle - predicted_angle);

  // Get the PWM voltage commands.
  const [u_drive_voltage, v_drive_voltage, w_drive_voltage] = abc_transform(x_drive_voltage, y_drive_voltage, 0);

  // Derive the PWM duty cycles given the VCC voltage. (Done this way to avoid duplicating calculations
  // on the microcontroller.)
  const min_drive_voltage = Math.min(u_drive_voltage, v_drive_voltage, w_drive_voltage);
  const u_pwm = (u_drive_voltage - min_drive_voltage) / vcc_voltage * PWM_BASE;
  const v_pwm = (v_drive_voltage - min_drive_voltage) / vcc_voltage * PWM_BASE;
  const w_pwm = (w_drive_voltage - min_drive_voltage) / vcc_voltage * PWM_BASE;


  const emf_current_angle_offset = normalize_radians(emf_current_angle - predicted_angle);

  // TODO: recalculate from filtered currents.
  const total_power_average = 0.0;
  const resistive_power_average = 0.0;

  const battery_current = total_power_average / vcc_voltage;


  // Rotating frames of reference
  // ----------------------------

  const emf_x_current = emf_current_magnitude * Math.cos(emf_current_angle);
  const emf_y_current = emf_current_magnitude * Math.sin(emf_current_angle);

  const absolute_slow_angle = normalize_radians(slow_current_angle + adjusted_slow_angle);
  
  const slow_x_current = slow_current_magnitude * Math.cos(absolute_slow_angle);
  const slow_y_current = slow_current_magnitude * Math.sin(absolute_slow_angle);

  const absolute_fast_angle = normalize_radians(fast_current_angle + adjusted_fast_angle);
  const fast_x_current = fast_current_magnitude * Math.cos(absolute_fast_angle);
  const fast_y_current = fast_current_magnitude * Math.sin(absolute_fast_angle);

  const absolute_n1fast_angle = normalize_radians(n1fast_current_angle - adjusted_fast_angle);
  const n1fast_x_current = n1fast_current_magnitude * Math.cos(absolute_n1fast_angle);
  const n1fast_y_current = n1fast_current_magnitude * Math.sin(absolute_n1fast_angle);

  const absolute_p2fast_angle = normalize_radians(p2fast_current_angle + 2 * adjusted_fast_angle);
  const p2fast_x_current = p2fast_current_magnitude * Math.cos(absolute_p2fast_angle);
  const p2fast_y_current = p2fast_current_magnitude * Math.sin(absolute_p2fast_angle);

  const absolute_p3fast_angle = normalize_radians(p3fast_current_angle + 3 * adjusted_fast_angle);
  const p3fast_x_current = p3fast_current_magnitude * Math.cos(absolute_p3fast_angle);
  const p3fast_y_current = p3fast_current_magnitude * Math.sin(absolute_p3fast_angle);

  const x_residual = (
    x_current -
    slow_x_current -
    fast_x_current -
    n1fast_x_current -
    p2fast_x_current -
    p3fast_x_current -
    emf_x_current
  );

  const y_residual = (
    y_current -
    slow_y_current -
    fast_y_current -
    n1fast_y_current -
    p2fast_y_current -
    p3fast_y_current -
    emf_y_current
  );

  const rotate_slow = rotator(-adjusted_slow_angle);
  const rotate_fast = rotator(-adjusted_fast_angle);
  const rotate_n1fast = rotator(adjusted_fast_angle);
  const rotate_p2fast = rotator(-2 * adjusted_fast_angle);
  const rotate_p3emf = rotator(-3 * emf_current_angle);
  const rotate_emf = rotator(-emf_current_angle);

  const [slow_expected_d_current, slow_expected_q_current] = rotate_slow(
    x_residual + slow_x_current, y_residual + slow_y_current);
  const [slow_d_current, slow_q_current] = rotate_slow(
    slow_x_current, slow_y_current);
  const [fast_expected_d_current, fast_expected_q_current] = rotate_fast(
    x_residual + fast_x_current, y_residual + fast_y_current);
  const [fast_d_current, fast_q_current] = rotate_fast(
    fast_x_current, fast_y_current);
  const [n1fast_expected_d_current, n1fast_expected_q_current] = rotate_n1fast(
    x_residual + n1fast_x_current, y_residual + n1fast_y_current);
  const [n1fast_d_current, n1fast_q_current] = rotate_n1fast(
    n1fast_x_current, n1fast_y_current);
  const [p2fast_expected_d_current, p2fast_expected_q_current] = rotate_p2fast(
    x_residual + p2fast_x_current, y_residual + p2fast_y_current);
  const [p2fast_d_current, p2fast_q_current] = rotate_p2fast(
    p2fast_x_current, p2fast_y_current);
  const [p3fast_expected_d_current, p3fast_expected_q_current] = rotate_p3emf(
    x_residual + p3fast_x_current, y_residual + p3fast_y_current);
  const [p3fast_d_current, p3fast_q_current] = rotate_p3emf(
    p3fast_x_current, p3fast_y_current);

  const [emf_expected_d_current, emf_expected_q_current] = rotate_emf(
    x_residual + emf_x_current, y_residual + emf_y_current);
  const [emf_d_current, emf_q_current] = rotate_emf(
    emf_x_current, emf_y_current);

  // Return the complete readout
  // ---------------------------

  return {
    ...bare_readout,
    local_time,
    // Index
    readout_number,
    readout_number_diff,
    readout_index,
    time,
    dt,
    cycle_start_tick,
    cycle_end_tick,
    duration_remaining,
    motor_flags,
    // Reference readout in adc units
    ref_readout,
    vcc_voltage,
    
    angle,
    predicted_angle,
    angle_adjustment,
    rotor_speed,
    rotations,

    // Readouts converted to physical dimensions
    x_current, y_current,
    
    u_current, v_current, w_current, zero_current,

    u_pwm, v_pwm, w_pwm,
    u_drive_voltage, v_drive_voltage, w_drive_voltage,
    x_drive_voltage, y_drive_voltage,
    drive_voltage_angle, drive_voltage_angle_offset,
    drive_voltage_magnitude,
    

    current_angle, current_angle_offset,
    current_magnitude,

    total_power_average,
    resistive_power_average,
    battery_current,

    current_detected,
    emf_detected,
    emf_angle_fix,
    emf_fix,

    fast_angle,
    fast_speed,
    fast_pwm,
    slow_angle,
    slow_pwm,

    slow_d_current, slow_q_current,
    slow_x_current, slow_y_current,
    slow_expected_d_current, slow_expected_q_current,
    emf_x_current, emf_y_current,
    x_residual, y_residual,

    residual_stdev,

    emf_current_magnitude, 
    emf_current_angle, emf_current_angle_offset,
    emf_angle_stdev,
    emf_speed,
    emf_speed_stdev,

    fast_d_current, fast_q_current,
    fast_expected_d_current, fast_expected_q_current,
    
    n1fast_d_current, n1fast_q_current,
    n1fast_expected_d_current, n1fast_expected_q_current,

    p2fast_d_current, p2fast_q_current,
    p2fast_expected_d_current, p2fast_expected_q_current,

    p3fast_d_current, p3fast_q_current,
    p3fast_expected_d_current, p3fast_expected_q_current,

    emf_expected_d_current, emf_expected_q_current,
    emf_d_current, emf_q_current,

    slow_current_magnitude,
    slow_current_angle,
    emf_current_magnitude,
    emf_current_angle,
    fast_current_magnitude,
    fast_current_angle,
    n1fast_current_magnitude,
    n1fast_current_angle,
    p2fast_current_magnitude,
    p2fast_current_angle,
    p3fast_current_magnitude,
    p3fast_current_angle,
  };
}


export function parse_unit_test_output(bare_unit_test) {
  // Convert number array to Uint8Array.
  const uint8_array = new Uint8Array(bare_unit_test);

  // Get dataview from test data buffer.
  const data_view = new DataView(uint8_array.buffer);

  // Get the length of the null terminated string.
  let len = 0;
  while (data_view.getUint8(len) !== 0 && len < UNIT_TEST_OUTPUT_SIZE) len++;

  // Return the output as an utf-8 string.
  return new TextDecoder().decode(data_view.buffer.slice(0, len));
}

export function parse_version(bare_version) {
  // Convert number array to Uint8Array.
  const uint8_array = new Uint8Array(bare_version);

  // Get dataview from test data buffer.
  const data_view = new DataView(uint8_array.buffer);

  // Get the length of the null terminated string.
  let len = 0;
  while (data_view.getUint8(len) !== 0 && len < VERSION_STRING_SIZE) len++;

  // Return the output as an utf-8 string.
  return new TextDecoder().decode(data_view.buffer.slice(0, len));
}

export function parse_info(bare_info) {
  // Are we giving up on hall sensors completely?
  // const {
  //   hall_state,
  //   emf_detected,
  //   emf_fix,
  //   current_detected,
  // } = parse_state_flags(state_flags);

  // const hall_u = Boolean(hall_state & 0b001) * 1;
  // const hall_v = Boolean(hall_state & 0b010) * 1;
  // const hall_w = Boolean(hall_state & 0b100) * 1;

  // const hall_sector = get_hall_sector({hall_u, hall_v, hall_w});

  return {
    ...bare_info,
    temperature: calculate_temperature(bare_info.temperature),
  };
}

export function parse_calibration(bare_calibration) {
  return {
    ...bare_calibration,
    u_current_zero: bare_calibration.u_current_zero / CURRENT_UNITS_PER_AMP,
    v_current_zero: bare_calibration.v_current_zero / CURRENT_UNITS_PER_AMP,
    w_current_zero: bare_calibration.w_current_zero / CURRENT_UNITS_PER_AMP,
  };
} 

export function make_calibration(calibration){
  return {
    ...calibration,
    u_current_zero: calibration.u_current_zero * CURRENT_UNITS_PER_AMP,
    v_current_zero: calibration.v_current_zero * CURRENT_UNITS_PER_AMP,
    w_current_zero: calibration.w_current_zero * CURRENT_UNITS_PER_AMP,
  };
}

export function parse_calibration_instance(bare_calibration_instance){
  return {
    ...bare_calibration_instance,
    target_speed: speed_units_to_rotations_per_millisecond(bare_calibration_instance.target_speed),
    avg_voltage: Math.sqrt(bare_calibration_instance.avg_square_voltage) / VOLTAGE_UNITS_PER_VOLT,
    avg_current: Math.sqrt(bare_calibration_instance.avg_square_current) / CURRENT_UNITS_PER_AMP,
    avg_error: Math.sqrt(bare_calibration_instance.avg_square_error) / VOLTAGE_UNITS_PER_VOLT,
    gradients_dot: Math.sign(bare_calibration_instance.gradients_dot) * Math.sqrt(Math.abs(bare_calibration_instance.gradients_dot)) / VOLTAGE_UNITS_PER_VOLT,
    saliency_angle: angle_units_to_radians(bare_calibration_instance.saliency_angle),
    hysteresis_angle: angle_units_to_radians(bare_calibration_instance.hysteresis_angle),
  }
}

export function parse_calibration_parameters(bare_calibration_parameters){
  return {
    ...bare_calibration_parameters,
  };
}

export function make_calibration_parameters(calibration_parameters){
  return {
    ...calibration_parameters,
  };
}

export function parse_control_parameters(bare_control_parameters){
  return {
    ...bare_control_parameters,
    angle_zero: angle_units_to_radians(bare_control_parameters.angle_zero),
  };
}

export function make_control_parameters(control_parameters){
  return {
    ...control_parameters,
    angle_zero: radians_to_angle_units(control_parameters.angle_zero),
  };
}