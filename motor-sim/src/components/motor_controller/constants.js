// Motor driver constants to convert to standard units.
import {
  HISTORY_SIZE, 
  PWM_BASE,
  CLOCK_FREQUENCY,
  CURRENT_UNITS_PER_AMP,
  VOLTAGE_UNITS_PER_VOLT,
  ENABLE_U_OUTPUT,
  ENABLE_V_OUTPUT,
  ENABLE_W_OUTPUT,
  ENABLE_Z_OUTPUT,
  UNIT_TEST_OUTPUT_SIZE,
  VERSION_STRING_SIZE,
} from "hex-mini-drive-interface";

import {normalize_radians} from "./angular_math.js";


export {
  HISTORY_SIZE, 
  PWM_BASE, 
  CLOCK_FREQUENCY,  
  CURRENT_UNITS_PER_AMP,
  VOLTAGE_UNITS_PER_VOLT,
  ENABLE_U_OUTPUT,
  ENABLE_V_OUTPUT,
  ENABLE_W_OUTPUT,
  ENABLE_Z_OUTPUT,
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

export const max_frequency = pwm_cycles_per_second / 24.0;

// Angle & speed units
// -------------------

export const angle_base = 2**32;

// Maximum angular speed that we can command the driver.
export const max_angular_speed = 1.0 * max_frequency * angle_base / pwm_cycles_per_second;


// Convert degrees to angle units.
export function radians_to_angle_units(radians){
  return Math.round(radians * angle_base / (2 * Math.PI));
}

export function angle_units_to_radians(angle){
  return normalize_radians(angle * 2 * Math.PI / angle_base);
}

export function speed_units_to_rotations_per_millisecond(speed){
  return speed * cycles_per_millisecond / angle_base;
}

export function rotations_per_millisecond_to_speed_units(speed){
  return angle_base * speed / cycles_per_millisecond;
}

export function rotations_per_millisecond_squared_to_acceleration_units(acceleration){
  return rotations_per_millisecond_to_speed_units(acceleration / cycles_per_millisecond);
}



// Bit handling constants
// ----------------------
const hall_state_bit_offset = 0;
const current_detected_bit_offset = 4;
const emf_fix_bit_offset = 5;
const emf_detected_bit_offset = 6;
const emf_angle_fix_bit_offset = 7;

const hall_state_bit_mask = 0b111 << hall_state_bit_offset;

export function parse_state_flags(state_flags){
  return {
    hall_state: (state_flags & hall_state_bit_mask) >> hall_state_bit_offset,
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


export const ENABLE_ALL_OUTPUTS = (
  ENABLE_U_OUTPUT |
  ENABLE_V_OUTPUT |
  ENABLE_W_OUTPUT |
  ENABLE_Z_OUTPUT
);

export const DISABLE_ALL_OUTPUTS = 0;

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
