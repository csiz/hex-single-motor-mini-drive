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
  const mechanical_angle = angle_units_to_radians(bare_readout.mechanical_angle);

  // Get the raw readout values.
  const x_current = bare_readout.x_current / CURRENT_UNITS_PER_AMP;
  const y_current = bare_readout.y_current / CURRENT_UNITS_PER_AMP;
  const zero_current = bare_readout.zero_current / CURRENT_UNITS_PER_AMP;
  

  const live_max_pwm = bare_readout.live_max_pwm;

  const total_power_average = bare_readout.total_power_average;
  const resistive_power_average = bare_readout.resistive_power_average;

  const open_angle = angle_units_to_radians(bare_readout.open_angle);
  const open_pwm = bare_readout.open_pwm;
  const open_speed = speed_units_to_rotations_per_millisecond(bare_readout.open_speed);
  const static_angle = angle_units_to_radians(bare_readout.static_angle);
  const static_pwm = bare_readout.static_pwm;

  const current_magnitude = bare_readout.current_magnitude / CURRENT_UNITS_PER_AMP;
  const current_angle = angle_units_to_radians(bare_readout.current_angle);
  const current_angle_offset = normalize_radians(current_angle - predicted_angle);

  const static_d_current = bare_readout.static_d_current / CURRENT_UNITS_PER_AMP;
  const static_q_current = bare_readout.static_q_current / CURRENT_UNITS_PER_AMP;

  const emf_current_magnitude = bare_readout.emf_current_magnitude / CURRENT_UNITS_PER_AMP;
  const emf_current_angle = angle_units_to_radians(bare_readout.emf_current_angle);
  const emf_speed = speed_units_to_rotations_per_millisecond(bare_readout.emf_speed);
  const emf_angle_stdev = Math.sqrt(angle_units_to_radians(bare_readout.emf_angle_variance));

  const p1_open_d_current = bare_readout.p1_open_d_current / CURRENT_UNITS_PER_AMP;
  const p1_open_q_current = bare_readout.p1_open_q_current / CURRENT_UNITS_PER_AMP;
  const n1_open_d_current = bare_readout.n1_open_d_current / CURRENT_UNITS_PER_AMP;
  const n1_open_q_current = bare_readout.n1_open_q_current / CURRENT_UNITS_PER_AMP;
  const p2_open_d_current = bare_readout.p2_open_d_current / CURRENT_UNITS_PER_AMP;
  const p2_open_q_current = bare_readout.p2_open_q_current / CURRENT_UNITS_PER_AMP;
  const n3_open_d_current = bare_readout.n3_open_d_current / CURRENT_UNITS_PER_AMP;
  const n3_open_q_current = bare_readout.n3_open_q_current / CURRENT_UNITS_PER_AMP;
  const p3_open_d_current = bare_readout.p3_open_d_current / CURRENT_UNITS_PER_AMP;
  const p3_open_q_current = bare_readout.p3_open_q_current / CURRENT_UNITS_PER_AMP;
  const p3_open_half_mech_d_current = bare_readout.p3_open_half_mech_d_current / CURRENT_UNITS_PER_AMP;
  const p3_open_half_mech_q_current = bare_readout.p3_open_half_mech_q_current / CURRENT_UNITS_PER_AMP;
  const n1_open_half_mech_d_current = bare_readout.n1_open_half_mech_d_current / CURRENT_UNITS_PER_AMP;
  const n1_open_half_mech_q_current = bare_readout.n1_open_half_mech_q_current / CURRENT_UNITS_PER_AMP;

  const residual_stdev = Math.sqrt(bare_readout.residual_variance) / CURRENT_UNITS_PER_AMP;

  // Additional computations
  // -----------------------

  const [u_current, v_current, w_current] = abc_transform(x_current, y_current, 0);

  // TODO: recalculate from open_pwm and static_pwm.
  const x_drive_voltage = 0.0;
  const y_drive_voltage = 0.0;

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

  const battery_current = total_power_average / vcc_voltage;


  // Rotating frames of reference
  // ----------------------------

  const emf_x_current = emf_current_magnitude * Math.cos(emf_current_angle);
  const emf_y_current = emf_current_magnitude * Math.sin(emf_current_angle);
  
  const adjusted_probe_angle = normalize_radians(
    open_angle - 1.5 * rotations_per_millisecond_to_radians_per_cycle(open_speed));

  const rotate_p1_probe = rotator(-adjusted_probe_angle);
  const counter_rotate_p1 = rotator(adjusted_probe_angle);
  const rotate_n1_probe = rotator(adjusted_probe_angle);
  const counter_rotate_n1 = rotator(-adjusted_probe_angle);
  const rotate_p2_probe = rotator(-2 * adjusted_probe_angle);
  const counter_rotate_p2 = rotator(2 * adjusted_probe_angle);
  const rotate_n3_probe = rotator(3 * adjusted_probe_angle);
  const counter_rotate_n3 = rotator(-3 * adjusted_probe_angle);
  const rotate_p3_probe = rotator(-3 * adjusted_probe_angle);
  const counter_rotate_p3 = rotator(3 * adjusted_probe_angle);

  const p3_half_mech_angle = normalize_radians(3 * adjusted_probe_angle - mechanical_angle / 2);
  const rotate_p3_half_mech = rotator(-p3_half_mech_angle);
  const counter_rotate_p3_half_mech = rotator(p3_half_mech_angle);

  const n1_half_mech_angle = normalize_radians(-1 * adjusted_probe_angle + mechanical_angle / 2);
  const rotate_n1_half_mech = rotator(-n1_half_mech_angle);
  const counter_rotate_n1_half_mech = rotator(n1_half_mech_angle);

  const [p1_probe_d_current, p1_probe_q_current] = rotate_p1_probe(x_current, y_current);

  const [p1_open_x_current, p1_open_y_current] = counter_rotate_p1(p1_open_d_current, p1_open_q_current);

  const [n1_open_x_current, n1_open_y_current] = counter_rotate_n1(n1_open_d_current, n1_open_q_current);

  const [p2_open_x_current, p2_open_y_current] = counter_rotate_p2(p2_open_d_current, p2_open_q_current);

  const [n3_open_x_current, n3_open_y_current] = counter_rotate_n3(n3_open_d_current, n3_open_q_current);

  const [p3_open_x_current, p3_open_y_current] = counter_rotate_p3(p3_open_d_current, p3_open_q_current);

  const [p3_open_half_mech_x_current, p3_open_half_mech_y_current] = counter_rotate_p3_half_mech(p3_open_half_mech_d_current, p3_open_half_mech_q_current);
  const [n1_open_half_mech_x_current, n1_open_half_mech_y_current] = counter_rotate_n1_half_mech(n1_open_half_mech_d_current, n1_open_half_mech_q_current);

  const x_residual = (
    x_current -
    p1_open_x_current -
    n1_open_x_current -
    p2_open_x_current -
    n3_open_x_current -
    p3_open_x_current -
    p3_open_half_mech_x_current -
    n1_open_half_mech_x_current -
    emf_x_current
  );

  const y_residual = (
    y_current -
    p1_open_y_current -
    n1_open_y_current -
    p2_open_y_current -
    n3_open_y_current -
    p3_open_y_current -
    p3_open_half_mech_y_current -
    n1_open_half_mech_y_current -
    emf_y_current
  );

  const [p1_open_d_current_from_n1, p1_open_q_current_from_n1] = rotate_p1_probe(n1_open_x_current, n1_open_y_current);
  const [p1_expected_d_current, p1_expected_q_current] = rotate_p1_probe(
    x_residual + p1_open_x_current, y_residual + p1_open_y_current);

  const [n1_expected_d_current, n1_expected_q_current] = rotate_n1_probe(
    x_residual + n1_open_x_current, y_residual + n1_open_y_current);

  const [p2_expected_d_current, p2_expected_q_current] = rotate_p2_probe(
    x_residual + p2_open_x_current, y_residual + p2_open_y_current);
  const [n3_expected_d_current, n3_expected_q_current] = rotate_n3_probe(
    x_residual + n3_open_x_current, y_residual + n3_open_y_current);

  const [p3_expected_d_current, p3_expected_q_current] = rotate_p3_probe(
    x_residual + p3_open_x_current, y_residual + p3_open_y_current);

  const [p3_half_mech_expected_d_current, p3_half_mech_expected_q_current] = rotate_p3_half_mech(
    x_residual + p3_open_half_mech_x_current, y_residual + p3_open_half_mech_y_current);
  
  const [n1_half_mech_expected_d_current, n1_half_mech_expected_q_current] = rotate_n1_half_mech(
    x_residual + n1_open_half_mech_x_current, y_residual + n1_open_half_mech_y_current);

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
    
    live_max_pwm,
    total_power_average,
    resistive_power_average,
    battery_current,

    current_detected,
    emf_detected,
    emf_angle_fix,
    emf_fix,

    open_angle,
    open_speed,
    open_pwm,
    static_angle,
    static_pwm,

    static_d_current,
    static_q_current,
    emf_x_current, emf_y_current,
    x_residual,
    y_residual,

    residual_stdev,

    emf_current_magnitude, 
    emf_current_angle, emf_current_angle_offset,
    emf_angle_stdev,
    emf_speed,

    p1_open_d_current,
    p1_open_q_current,
    p1_probe_d_current,
    p1_probe_q_current,
    p1_open_d_current_from_n1,
    p1_open_q_current_from_n1,
    p1_expected_d_current,
    p1_expected_q_current,
    
    n1_open_d_current,
    n1_open_q_current,
    n1_expected_d_current,
    n1_expected_q_current,

    p2_open_d_current,
    p2_open_q_current,
    p2_expected_d_current,
    p2_expected_q_current,

    n3_open_d_current,
    n3_open_q_current,
    n3_expected_d_current,
    n3_expected_q_current,

    p3_open_d_current,
    p3_open_q_current,
    p3_expected_d_current,
    p3_expected_q_current,

    p3_open_half_mech_d_current,
    p3_open_half_mech_q_current,
    p3_half_mech_expected_d_current,
    p3_half_mech_expected_q_current,

    n1_open_half_mech_x_current,
    n1_open_half_mech_y_current,
    n1_half_mech_expected_d_current,
    n1_half_mech_expected_q_current,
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