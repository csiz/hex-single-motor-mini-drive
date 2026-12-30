// Motor driver constants to convert to standard units.
import {
  HISTORY_SIZE, 
  PWM_BASE,
  CLOCK_FREQUENCY,
  DISABLE_U_OUTPUT,
  DISABLE_V_OUTPUT,
  DISABLE_W_OUTPUT,
  DISABLE_Z_OUTPUT,
  UNIT_TEST_OUTPUT_SIZE,
  VERSION_STRING_SIZE,
} from "hex-mini-drive-interface";

import {normalize_radians} from "./angular_math.js";


export {
  HISTORY_SIZE, 
  PWM_BASE, 
  CLOCK_FREQUENCY,  
  DISABLE_U_OUTPUT,
  DISABLE_V_OUTPUT,
  DISABLE_W_OUTPUT,
  DISABLE_Z_OUTPUT,
  UNIT_TEST_OUTPUT_SIZE,
  VERSION_STRING_SIZE,
};

// Timing constants
// ----------------

export const pwm_period = 2 * PWM_BASE;

export const pwm_cycles_per_second = Math.floor(CLOCK_FREQUENCY / (2*PWM_BASE));

// PWM motor cycles per millisecond.
export const cycles_per_millisecond = pwm_cycles_per_second / 1000.0;

// Millisecond (fractions) per PWM motor cycle.
export const millis_per_cycle = 1.0/cycles_per_millisecond;

export const max_frequency = pwm_cycles_per_second / 12.0;

// Angle & speed units
// -------------------

export const angle_base = 2**32;

// Maximum angular speed that we can command the driver.
export const max_angular_speed = 1.0 * max_frequency * angle_base / pwm_cycles_per_second;

export const sin_120 = Math.sin(2 * Math.PI / 3);

export const two_thirds_sin_120 = 2/3 * sin_120;

// Convert degrees to angle units.
export function radians_to_angle_units(radians){
  return Math.round(radians * angle_base / (2 * Math.PI));
}

export function angle_units_to_radians(angle){
  return normalize_radians(angle * 2 * Math.PI / angle_base);
}

export function speed_units_to_rotations_per_second(speed){
  return speed * pwm_cycles_per_second / angle_base;
}

export function rotations_per_second_to_speed_units(speed){
  return angle_base * speed / pwm_cycles_per_second;
}

export function rotations_per_second_to_radians_per_cycle(speed){
  return angle_units_to_radians(rotations_per_second_to_speed_units(speed));
}


// Bit handling constants
// ----------------------
const hall_state_bit_offset = 0;
const saliency_detected_bit_offset = 3;
const current_detected_bit_offset = 4;
const emf_fix_bit_offset = 5;
const emf_detected_bit_offset = 6;
const emf_angle_fix_bit_offset = 7;

const hall_state_bit_mask = 0b111 << hall_state_bit_offset;

export function parse_state_flags(state_flags){
  return {
    hall_state: (state_flags & hall_state_bit_mask) >> hall_state_bit_offset,
    saliency_detected: (state_flags >> saliency_detected_bit_offset) & 0b1,
    current_detected: (state_flags >> current_detected_bit_offset) & 0b1,
    emf_fix: (state_flags >> emf_fix_bit_offset) & 0b1,
    emf_detected: (state_flags >> emf_detected_bit_offset) & 0b1,
    emf_angle_fix: (state_flags >> emf_angle_fix_bit_offset) & 0b1,
  };
}

export function get_hall_sector({hall_u, hall_v, hall_w}){
  const hall_state = (hall_u ? 0b001 : 0) | (hall_v ? 0b010 : 0) | (hall_w ? 0b100 : 0);
  switch(hall_state){
    case 0b001: return 0;
    case 0b011: return 1;
    case 0b010: return 2;
    case 0b110: return 3;
    case 0b100: return 4;
    case 0b101: return 5;
    default: return null;
  }
}


export const ENABLE_ALL_OUTPUTS = 0;


export const DISABLE_ALL_OUTPUTS = (
  DISABLE_U_OUTPUT |
  DISABLE_V_OUTPUT |
  DISABLE_W_OUTPUT |
  DISABLE_Z_OUTPUT
);

// Motor control constants
// -----------------------

export const max_timeout = 0xFFFF;

export const readout_base = 0x10000;

// Constants for the temperature sensor. This sensor isn't very accurate.
// TODO: do on chip side
const voltage_at_reference_temperature = 1.43; // V (varies between 1.34 and 1.52)
const temperature_slope = 4.3; // mV/C (varies between 4.0 and 4.6)
const temperature_celsius_reference = 25.0; // C

export function calculate_temperature(adc_reading){
  return (voltage_at_reference_temperature - adc_reading * 2.9 / 4096) * 1000 / temperature_slope + temperature_celsius_reference;
}

export const max_drive_current = 6.0;

export const max_drive_power = 12;
