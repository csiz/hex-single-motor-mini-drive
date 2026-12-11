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

  // Get the raw readout values.
  const x_current = bare_readout.x_current / CURRENT_UNITS_PER_AMP;
  const y_current = bare_readout.y_current / CURRENT_UNITS_PER_AMP;
  const zero_current = bare_readout.zero_current / CURRENT_UNITS_PER_AMP;
  
  const x_current_diff = bare_readout.x_current_diff / CURRENT_UNITS_PER_AMP;
  const y_current_diff = bare_readout.y_current_diff / CURRENT_UNITS_PER_AMP;

  // Get electric angle data. Angle 0 means the rotor North is aligned when holding positive current on the U phase.
  const angle = angle_units_to_radians(bare_readout.angle);
  const predicted_angle = angle_units_to_radians(bare_readout.predicted_angle);
  const angle_adjustment = normalize_radians(angle - predicted_angle);
  const angular_speed = speed_units_to_rotations_per_millisecond(bare_readout.angular_speed);
  const vcc_voltage = bare_readout.vcc_voltage / VOLTAGE_UNITS_PER_VOLT;

  const emf_voltage_angle = angle_units_to_radians(bare_readout.emf_voltage_angle);
  
  const emf_voltage_magnitude = bare_readout.emf_voltage_magnitude / VOLTAGE_UNITS_PER_VOLT;
  const emf_magnitude_stdev = Math.sqrt(bare_readout.emf_voltage_variance) / VOLTAGE_UNITS_PER_VOLT;
  const emf_voltage_angular_speed = speed_units_to_rotations_per_millisecond(bare_readout.emf_voltage_angular_speed);
  const emf_angle_stdev = angle_units_to_radians(Math.sqrt(bare_readout.emf_angle_variance));

  const x_drive_voltage = bare_readout.x_drive_voltage / VOLTAGE_UNITS_PER_VOLT;
  const y_drive_voltage = bare_readout.y_drive_voltage / VOLTAGE_UNITS_PER_VOLT;

  const emf_speed_constant = bare_readout.emf_speed_constant;
  const emf_speed_constant_stdev = Math.sqrt(bare_readout.emf_speed_constant_variance);


  const live_max_pwm = bare_readout.live_max_pwm;

  const total_power_average = bare_readout.total_power_average;
  const resistive_power_average = bare_readout.resistive_power_average;

  const rotations = bare_readout.rotations;
  
  const emf_stable_magnitude = bare_readout.emf_stable_magnitude / VOLTAGE_UNITS_PER_VOLT;

  const open_angle = angle_units_to_radians(bare_readout.open_angle);
  const open_pwm = bare_readout.open_pwm;
  const open_speed = speed_units_to_rotations_per_millisecond(bare_readout.open_speed);
  const closed_angle = angle_units_to_radians(bare_readout.closed_angle);
  const closed_pwm = bare_readout.closed_pwm;
  const resistance = bare_readout.resistance;
  const resistance_gradient = bare_readout.resistance_gradient;
  const inductance = bare_readout.inductance;
  const inductance_gradient = bare_readout.inductance_gradient;
  const inductance_saliency = bare_readout.inductance_saliency;
  const inductance_saliency_gradient = bare_readout.inductance_saliency_gradient;
  const hysteresis_loss = bare_readout.hysteresis_loss;
  const hysteresis_loss_gradient = bare_readout.hysteresis_loss_gradient;

  const saliency_angle = angle_units_to_radians(bare_readout.saliency_angle);
  const hysteresis_angle = angle_units_to_radians(bare_readout.hysteresis_angle);

  const target_current = bare_readout.target_current / CURRENT_UNITS_PER_AMP;
  const current_magnitude = bare_readout.current_magnitude / CURRENT_UNITS_PER_AMP;
  const current_angle = angle_units_to_radians(bare_readout.current_angle);
  const current_angle_offset = normalize_radians(current_angle - predicted_angle);

  const x_voltage_error = bare_readout.x_voltage_error / VOLTAGE_UNITS_PER_VOLT;
  const y_voltage_error = bare_readout.y_voltage_error / VOLTAGE_UNITS_PER_VOLT;

  const drive_voltage_magnitude = bare_readout.drive_voltage_magnitude / VOLTAGE_UNITS_PER_VOLT;
  const drive_voltage_angle = angle_units_to_radians(bare_readout.drive_voltage_angle);
  const drive_voltage_angle_offset = normalize_radians(drive_voltage_angle - predicted_angle);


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
  const special_angle = angle_units_to_radians(bare_readout.special_angle);
  const special_open_d_current = bare_readout.special_open_d_current / CURRENT_UNITS_PER_AMP;
  const special_open_q_current = bare_readout.special_open_q_current / CURRENT_UNITS_PER_AMP;

  // Additional computations
  // -----------------------
  

  const current_diff_angle = Math.atan2(y_current_diff, x_current_diff);
  const current_diff_magnitude = Math.sqrt(square(x_current_diff) + square(y_current_diff));

  const [u_current, v_current, w_current] = abc_transform(x_current, y_current, 0);

  const prev_x_current = x_current - x_current_diff;
  const prev_y_current = y_current - y_current_diff;
  const prev_current_magnitude = Math.sqrt(square(prev_x_current) + square(prev_y_current));
  const [prev_u_current, prev_v_current, prev_w_current] = abc_transform(prev_x_current, prev_y_current, 0);

  
  const u_current_diff = u_current - prev_u_current;
  const v_current_diff = v_current - prev_v_current;
  const w_current_diff = w_current - prev_w_current;

  const x_emf_voltage = emf_voltage_magnitude * Math.cos(emf_voltage_angle);
  const y_emf_voltage = emf_voltage_magnitude * Math.sin(emf_voltage_angle);
  

  // Get the PWM voltage commands.
  const [u_drive_voltage, v_drive_voltage, w_drive_voltage] = abc_transform(x_drive_voltage, y_drive_voltage, 0);

  // Derive the PWM duty cycles given the VCC voltage. (Done this way to avoid duplicating calculations
  // on the microcontroller.)
  const min_drive_voltage = Math.min(u_drive_voltage, v_drive_voltage, w_drive_voltage);
  const u_pwm = (u_drive_voltage - min_drive_voltage) / vcc_voltage * PWM_BASE;
  const v_pwm = (v_drive_voltage - min_drive_voltage) / vcc_voltage * PWM_BASE;
  const w_pwm = (w_drive_voltage - min_drive_voltage) / vcc_voltage * PWM_BASE;


  const emf_voltage_angle_offset = normalize_radians(emf_voltage_angle - predicted_angle);

  const battery_current = total_power_average / vcc_voltage;

  // Recalculate calibration stuff so we can vizualize it
  // ----------------------------------------------------


  // Calculate the resistive voltage drop across the coil and MOSFET resistance.
  const x_resistive_voltage = x_current * resistance;
  const y_resistive_voltage = y_current * resistance;

  // And the current diffs for calculating inductance.
  const x_inductance = x_current_diff * pwm_cycles_per_second;
  const y_inductance = y_current_diff * pwm_cycles_per_second;

  // Note: The saliency effect is due to the iron between magnets so it occurs twice per 
  // electrical revolution, once for each pole. Thus we must use the doubled rotor angle.
  const saliency_angle_thing = normalize_radians(
    saliency_angle - drive_voltage_angle - 1.5 * rotations_per_millisecond_to_radians_per_cycle(open_speed)
  );

  const sin_saliency = Math.sin(saliency_angle_thing);
  const cos_saliency = Math.cos(saliency_angle_thing);

  const inductance_magnitude = current_diff_magnitude * pwm_cycles_per_second;
  const x_inductance_saliency = -inductance_magnitude * cos_saliency;
  
  const y_inductance_saliency = -inductance_magnitude * sin_saliency;

  const x_inductance_saliency_voltage = inductance_saliency * x_inductance_saliency;
  const y_inductance_saliency_voltage = inductance_saliency * y_inductance_saliency;

  const x_inductance_voltage = x_inductance * inductance;
  const y_inductance_voltage = y_inductance * inductance;


  // Hysteresis is the cross product between current and inductance vectors, which simplifies to the sum of angles.
  const hysteresis_angle_thing = normalize_radians(
    -(hysteresis_angle - 2 * drive_voltage_angle + 3.0 * rotations_per_millisecond_to_radians_per_cycle(open_speed))
  );
  const sin_hysteresis_loss = Math.sin(hysteresis_angle_thing);
  const cos_hysteresis_loss = Math.cos(hysteresis_angle_thing);

  const hysteresis_scaling = (
    current_magnitude * 
    current_diff_magnitude * pwm_cycles_per_second
  );
  
  const x_hysteresis_loss = cos_hysteresis_loss * hysteresis_scaling;
  const y_hysteresis_loss = sin_hysteresis_loss * hysteresis_scaling;

  const x_hysteresis_loss_voltage = hysteresis_loss * x_hysteresis_loss;
  
  const y_hysteresis_loss_voltage = hysteresis_loss * y_hysteresis_loss;


  // Calibrate without EMF!!!
  // ------------------------
  // 
  // It's very important that we don't calibrate while the motor is rotating and generating EMF.
  // During sensorless running we infer the EMF as the error of the electrical equation, but
  // that means we can't use the inferred EMF to calibrate the electrical parameters accurately.
  // Especially because the resistance voltage and EMF voltage are covarying quantities.
  // Inductance and the saliency bias are also highly sensitive to any lag in the EMF estimation.

  const web_x_voltage_error = (
    x_resistive_voltage + 
    x_inductance_voltage + 
    x_inductance_saliency_voltage +
    x_hysteresis_loss_voltage +
    -x_drive_voltage
  );
  const web_y_voltage_error = (
    y_resistive_voltage + 
    y_inductance_voltage + 
    y_inductance_saliency_voltage +
    y_hysteresis_loss_voltage +
    -y_drive_voltage
  );


  // Defining the loss as the square(x_voltage_error) + square(y_voltage_error) we get the derivative gradients with 
  // respect to each of the parameters we're tracking. We only care about the sign so we should be careful to skip updates when 
  // there isn't enough energy in the error to warrant an update.
  const voltage_error = Math.sqrt(square(web_x_voltage_error) + square(web_y_voltage_error));

  // Rotating frames of reference
  // ----------------------------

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

  const rotate_special_probe = rotator(special_angle);
  const counter_rotate_special = rotator(special_angle);

  const [
    p1_probe_d_current,
    p1_probe_q_current
  ] = rotate_p1_probe(x_current, y_current);

  const [
    p1_probe_d_resistive_voltage,
    p1_probe_q_resistive_voltage
  ] = rotate_p1_probe(x_resistive_voltage, y_resistive_voltage);

  const [
    p1_probe_d_inductance_voltage,
    p1_probe_q_inductance_voltage
  ] = rotate_p1_probe(x_inductance_voltage, y_inductance_voltage);


  const [
    n1_probe_d_inductance_saliency_voltage,
    n1_probe_q_inductance_saliency_voltage
  ] = rotate_n1_probe(x_inductance_saliency_voltage, y_inductance_saliency_voltage);

  const [
    p2_probe_d_hysteresis_voltage,
    p2_probe_q_hysteresis_voltage
  ] = rotate_p2_probe(x_hysteresis_loss_voltage, y_hysteresis_loss_voltage);


  const [p1_open_x_current, p1_open_y_current] = counter_rotate_p1(p1_open_d_current, p1_open_q_current);

  const [n1_open_x_current, n1_open_y_current] = counter_rotate_n1(n1_open_d_current, n1_open_q_current);

  const [p2_open_x_current, p2_open_y_current] = counter_rotate_p2(p2_open_d_current, p2_open_q_current);

  const [n3_open_x_current, n3_open_y_current] = counter_rotate_n3(n3_open_d_current, n3_open_q_current);

  const [p3_open_x_current, p3_open_y_current] = counter_rotate_p3(p3_open_d_current, p3_open_q_current);

  const [special_open_x_current, special_open_y_current] = counter_rotate_special(special_open_d_current, special_open_q_current);

  const x_residual = (
    x_current -
    p1_open_x_current -
    n1_open_x_current -
    p2_open_x_current -
    n3_open_x_current -
    p3_open_x_current -
    special_open_x_current
  );

  const y_residual = (
    y_current -
    p1_open_y_current -
    n1_open_y_current -
    p2_open_y_current -
    n3_open_y_current -
    p3_open_y_current -
    special_open_y_current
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

  const [special_expected_d_current, special_expected_q_current] = rotate_special_probe(
    x_residual + special_open_x_current, y_residual + special_open_y_current);
  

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

    // Readouts converted to physical dimensions
    x_current, y_current,
    x_current_diff, y_current_diff,
    
    u_current, v_current, w_current, zero_current,


    prev_u_current, prev_v_current, prev_w_current,
    prev_x_current, prev_y_current,
    prev_current_magnitude,
    u_current_diff, v_current_diff, w_current_diff,

    u_pwm, v_pwm, w_pwm,
    u_drive_voltage, v_drive_voltage, w_drive_voltage,
    x_drive_voltage, y_drive_voltage,
    drive_voltage_angle, drive_voltage_angle_offset,
    drive_voltage_magnitude,
    angle,
    predicted_angle,
    angle_adjustment,
    angular_speed,
    vcc_voltage,
    emf_voltage_angle, emf_voltage_angle_offset,
    emf_angle_stdev,
    emf_voltage_angular_speed,
    emf_voltage_magnitude, 
    emf_magnitude_stdev,
    emf_speed_constant,
    emf_speed_constant_stdev,
    x_emf_voltage, y_emf_voltage,
    current_angle, current_angle_offset,
    current_magnitude,
    target_current,
    current_diff_angle,
    current_diff_magnitude,
    live_max_pwm,
    
    battery_current,
    total_power_average,
    resistive_power_average,
    rotations,

    emf_stable_magnitude,
    current_detected,
    emf_detected,
    emf_angle_fix,
    emf_fix,
    open_angle,
    open_speed,
    open_pwm,
    closed_angle,
    closed_pwm,

    // Calibration deduced voltages
    x_resistive_voltage,
    y_resistive_voltage,
    x_inductance_voltage,
    y_inductance_voltage,
    x_inductance_saliency_voltage,
    y_inductance_saliency_voltage,
    x_hysteresis_loss_voltage,
    y_hysteresis_loss_voltage,
    x_voltage_error,
    y_voltage_error,
    voltage_error,

    resistance,
    resistance_gradient,
    inductance,
    inductance_gradient,
    inductance_saliency,
    inductance_saliency_gradient,
    hysteresis_loss,
    hysteresis_loss_gradient,
    saliency_angle,
    hysteresis_angle,

    p1_open_d_current,
    p1_open_q_current,
    p1_probe_d_current,
    p1_probe_q_current,
    p1_probe_d_resistive_voltage,
    p1_probe_q_resistive_voltage,
    p1_probe_d_inductance_voltage,
    p1_probe_q_inductance_voltage,

    p1_open_d_current_from_n1,
    p1_open_q_current_from_n1,
    p1_expected_d_current,
    p1_expected_q_current,
    n1_open_d_current,
    n1_open_q_current,
    n1_probe_d_inductance_saliency_voltage,
    n1_probe_q_inductance_saliency_voltage,

    n1_expected_d_current,
    n1_expected_q_current,

    p2_open_d_current,
    p2_open_q_current,
    p2_expected_d_current,
    p2_expected_q_current,
    p2_probe_d_hysteresis_voltage,
    p2_probe_q_hysteresis_voltage,

    n3_open_d_current,
    n3_open_q_current,
    n3_expected_d_current,
    n3_expected_q_current,

    p3_open_d_current,
    p3_open_q_current,
    p3_expected_d_current,
    p3_expected_q_current,

    special_open_d_current,
    special_open_q_current,
    special_expected_d_current,
    special_expected_q_current,
    x_residual,
    y_residual,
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