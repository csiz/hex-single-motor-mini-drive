#include "interrupts.hpp"

#include "hex_mini_drive_interface.hpp"

#include "shared_data.hpp"
#include "parameters_store.hpp"
#include "math_utils.hpp"
#include "io.hpp"
#include "constants.hpp"
#include "sine_tables.hpp"
#include "dq0_transform.hpp"

#include <stm32g4xx_ll_adc.h>
#include <stm32g4xx_ll_tim.h>
#include <stm32g4xx_ll_gpio.h>
#include <stm32g4xx_ll_cordic.h>

// Interrupt loop
// ==============

// Try really hard to keep interrupts fast. Use short inline functions that only rely 
// on chip primitives; don't use division, multiplication, or floating point operations.
// 
// For our sanity we also want to keep the loop state condensed into as few variables as possible.

static hex_mini_drive::Readout init_readout(
  hex_mini_drive::Calibration const& calibration
) {
  return hex_mini_drive::Readout {
    .resistance = calibration.resistance,
    .inductance = calibration.inductance,
    .inductance_saliency = calibration.inductance_saliency,
    .hysteresis_loss = calibration.hysteresis_loss,
  };
}

// Electrical and position state
hex_mini_drive::Readout readout = init_readout(get_calibration());


// Additional state
// ----------------
// 
// Unfortunately we need a tiny bit more state than the one we can serialize over the wire.
// Maybe there's a way around it, but the big problem is we have to average motor outputs
// over two PWM cycles to get the actual output.

// Settings for the 3 phase MOSFET PWM drivers.
MotorOutputs motor_outputs = breaking_motor_outputs;

// Our outputs are delayed 1 cycle; store the previous outputs here before we use them.
MotorOutputs previous_motor_outputs = breaking_motor_outputs;

size_t drive_states_queued = 0;


// Critical functions!! 23KHz PWM cycle
// ====================================

// Helper functions
// ----------------

static inline void set_cordic(int32_t const& x, int32_t const& y){
    LL_CORDIC_WriteData(CORDIC, std::bit_cast<uint32_t>(x));
    LL_CORDIC_WriteData(CORDIC, std::bit_cast<uint32_t>(y));
}

static inline std::pair<int32_t, int32_t> get_cordic(){
    return {
        std::bit_cast<int32_t>(LL_CORDIC_ReadData(CORDIC)),
        std::bit_cast<int32_t>(LL_CORDIC_ReadData(CORDIC))
    };
}

// ADC readings and calculation loop
// ---------------------------------

// Process ADC readings for phase currents when the injected conversion is done.
void ADC1_2_IRQHandler(void){
    // Note: a single float assignment will cost us 5% of the CPU time (on STM32F103C8T6). We can't use floats...

    // Check what time it is on the PWM cycle.
    readout.cycle_start_tick = LL_TIM_GetDirection(TIM1) == LL_TIM_COUNTERDIRECTION_UP ? LL_TIM_GetCounter(TIM1) : (pwm_period - LL_TIM_GetCounter(TIM1));
    
    
    // Start by reading sensor data
    // ----------------------------
    
    // Double check the ADC end of conversion flag was set for both ADCs.
    if (not (LL_ADC_IsActiveFlag_JEOS(ADC1) and LL_ADC_IsActiveFlag_JEOS(ADC2))) {
        // If we only get one set of readings it may be a startup timing issue, ignore it and
        // clear both flags to reset the ADCs.
        LL_ADC_ClearFlag_JEOS(ADC1);
        LL_ADC_ClearFlag_JEOS(ADC2);
        return;
    }
    
    // Get the ADC readings for the phase currents, temperature, and VCC voltage.
    const ADCReadings adc_readings = read_adc_values();
    
    // Increment the readout number.
    readout.readout_number += 1;

    readout.ref_readout = adc_readings.ref_readout;

    // Do the data calculations
    // ------------------------
    // 
    // !!! The inductor voltages cannot be neglected despite being very noisy... curses... They also cannot be 
    // filtered as it introduces additional phase lag and it's detrimental to add the lag to all the signals to
    // keep the math consistent. They can't even be filtered conceptually because some short-term variations are
    // real and similar to the fake jumps from noise. The noise can be determined in retrospect, but not live.
    // 
    // We can use an exponential filter on the current diffs and the equations remain invariant as long as we use
    // the exact same filter for drive_voltages and currents. However this filter introduces a phase lag and that
    // appears to be more detrimental than just ignoring the current diffs and inductor voltages altogether.
    // 
    // I've attempted to use the finite differences approach `diff(x) = ((x[n] - x[n-1]) + (x[n+1] - x[n])) / (2 * dt)`
    // but it doesn't work as well as exponential filtering.

    // Average out the VCC voltage; it should be relatively stable so we average to reduce our error.
    readout.vcc_voltage = ewma(readout.vcc_voltage, adc_readings.vcc_readout * voltage_conversion, 0.25f);

    // Calculate calibrated currents.
    // 
    // We need to flip the sign of the current readings. Our convention is to have settle on positive
    // current when we apply a positive PWM duty cycle to each respective phase.
    // 
    // Note that the reference voltage is only connected to the current sense amplifier, not the
    // microcontroller. The ADC reference voltage is 3.3V.
    const ThreePhase currents{
        -static_cast<float>(adc_readings.u_readout - adc_readings.ref_readout) * adc_to_current_units - calibration.u_current_zero,
        -static_cast<float>(adc_readings.v_readout - adc_readings.ref_readout) * adc_to_current_units - calibration.v_current_zero,
        -static_cast<float>(adc_readings.w_readout - adc_readings.ref_readout) * adc_to_current_units - calibration.w_current_zero
    };


    // Precompute the conversion coeffiecient for the motor duties.
    const float half_pwm_to_vcc = readout.vcc_voltage * half_pwm_base_inverse;

    // Calculate our outputs on the motor phases. The outputs kick in halfway through the PWM cycle,
    // so we average the previous and current outputs to get the effective output for this cycle.
    // 
    // ! I've tried multiple approaches to averaging the motor outputs, the latest set value absolutely
    // does not work. Exponentially averaging half-half or 0.75-0.25 or other alphas don't work! It must
    // be the average of the last 2 motor output values, and we must store 2 cycles of motor outputs.
    // 
    // Calculate the driven phase voltages from our PWM settings and the VCC voltage. We adjust our voltages
    // such that the 0 point corresponds to the voltage at the connection point of the three phases. The
    // motor stator coils are usually connected together by the manufacturer for a star configuration motor.
    const ThreePhase drive_voltages = {
        (motor_outputs.u_duty + previous_motor_outputs.u_duty) * half_pwm_to_vcc,
        (motor_outputs.v_duty + previous_motor_outputs.v_duty) * half_pwm_to_vcc,
        (motor_outputs.w_duty + previous_motor_outputs.w_duty) * half_pwm_to_vcc
    };

    // Store the active motor outputs for the next cycle.
    previous_motor_outputs = motor_outputs;

    // Switching to DQ0 Frame
    // ----------------------
    // 
    // Calculate the park transformed currents and voltages: https://en.wikipedia.org/wiki/Direct-quadrature-zero_transformation
    // 
    // We reduce the number of operations and allow for more uses of constants if we 
    // immediately transform to the dq0 frame at the fixed angle 0. We can always
    // rotate the frame afterwards using a 2D rotation matrix with just 4 elements.


    // And transform the drive voltages too.
    std::tie(readout.x_drive_voltage, readout.y_drive_voltage) = dq0_transform(drive_voltages);

    set_cordic(readout.x_drive_voltage, readout.y_drive_voltage);

    // Cast the angle speed to angle units per pwm cycle.
    const int32_t angle_traversed = readout.angular_speed;

    // Predict the position; keeping track of fractional angles at the same resolution as
    // the speed. By our definition the time unit is 1 per cycle; so the angle spanned by 
    // the rotor is exactly the angular speed.
    readout.predicted_angle = readout.angle + angle_traversed;

    std::tie(readout.drive_voltage_angle, readout.drive_voltage_magnitude) = get_cordic();

    // Current angle calculation
    // -------------------------
    // 
    // We calculate the angle of the current vector that is running through the motor coils.
    // 
    // In our convention the inductors driven with positive current form a south pole that attracts
    // the north pole of the rotor.

    // Transform the measured currents into the DQ0 frame at the fixed angle 0.
    const auto [x_current, y_current] = dq0_transform(currents);
    
    // Calculate the differential of the currents; this will be the real measurement of our model's prediction.
    readout.x_current_diff = x_current - readout.x_current;
    readout.y_current_diff = y_current - readout.y_current;

    readout.x_current = x_current;
    readout.y_current = y_current;

    // Invoke the CORDIC engine to compute atan2 and magnitude using the phase function.
    set_cordic(readout.x_current, readout.y_current);

    // Intermingle other calculations while the cordic calculates.

    // Get the common mode current. It should be 0 in theory, but of course it is not in practice...
    readout.zero_current = (std::get<0>(currents) + std::get<1>(currents) + std::get<2>(currents)) * one_third;

    // Calculate the angle at which the current is running on the motor coils, averaged the same way as we do for emf.
    std::tie(readout.current_angle, readout.current_magnitude) = get_cordic();

    const float square_current = square(readout.current_magnitude);
    const bool current_detected = square_current > calibration_parameters.current_variance;

    const int32_t current_angle_offset = readout.current_angle - readout.predicted_angle;


    // Rotating frame observers
    // ------------------------
    // Observe currents in the frames rotating with the open loop probing voltage.
    // 
    // The main effects occur with the drive angle itself, with a steady state
    // current from the resistance and inductance (and another bit described below).
    // 
    // The secondary effects are due to saliency in the motor because the magnetic
    // path is stronger between where the magnets sits on the rotor than through the
    // magnets themselves. This means the coils see a higher inductance when they are
    // aligned with the gaps of the rotor magnets, altering currents at the negative
    // speed of the driving angle. It also has a secondary harmonic effect due to current
    // interactions at +-2speed relative to the main saliency effect. And to get to the
    // point, this translates to a harmonic oscillation at -3speed and also at +1 speed.
    // The oscillation at +1 speed acts in the same direction as resistance, this is the
    // bit described above. We need to capture both -1speed current behaviour and -3speed
    // current behaviour to adjust +1 speed current correctly.
    // 
    // Finally a very small effect, but very useful to deterimine the direction of the
    // rotor in addition to the axis we get from saliency. We notice a 2nd harmonic of
    // the hysteresis. The main hysteresis effect acts as resistance but at +2speed of the
    // probing voltage we see a harmonic that is aligned with the rotor angle. I believe
    // this is due to the bias of the rotor magnet that affects the total hysteresis loss.

    const bool open_is_probing = readout.open_speed != 0;

    // Averaging rate for ewma.
    const float open_speed_scaling = 1.0f; //open_is_probing ? readout.open_speed * nominal_calibration_speed_inverse : 0.0625f;

    const float resistance_ki = open_speed_scaling * calibration_parameters.resistance_ki;
    const float inductance_saliency_ki = open_speed_scaling * calibration_parameters.inductance_saliency_ki;
    const float hysteresis_ki = open_speed_scaling * calibration_parameters.hysteresis_loss_ki;
    const float even_slower_ki = hysteresis_ki * 0.25f;


    // Our equations seem to be better aligned to the drive voltage angle one and a half steps ahead.
    const int32_t p1_angle = readout.open_angle - static_cast<int32_t>(0.5f * readout.open_speed);
    // const int32_t n1_angle = -p1_angle;
    const int32_t p2_angle = 2 * p1_angle;
    const int32_t p3_angle = 3 * p1_angle;
    const int32_t n3_angle = -p3_angle;
    readout.special_angle += static_cast<int32_t>(2.7142857f * readout.open_speed);

    const float p1_sin = get_sin(p1_angle);
    const float p1_cos = get_cos(p1_angle);
    const float n1_sin = -p1_sin;
    const float n1_cos = p1_cos;
    const float p2_sin = get_sin(p2_angle);
    const float p2_cos = get_cos(p2_angle);
    const float n3_sin = get_sin(n3_angle);
    const float n3_cos = get_cos(n3_angle);
    const float p3_sin = -n3_sin;
    const float p3_cos = n3_cos;
    const float special_sin = get_sin(readout.special_angle);
    const float special_cos = get_cos(readout.special_angle);

    const auto [p1_open_x_current, p1_open_y_current] = rotate(
        readout.p1_open_d_current,
        readout.p1_open_q_current,
        p1_cos,
        p1_sin
    );

    const auto [n1_open_x_current, n1_open_y_current] = rotate(
        readout.n1_open_d_current,
        readout.n1_open_q_current,
        n1_cos,
        n1_sin
    );

    const auto [p2_open_x_current, p2_open_y_current] = rotate(
        readout.p2_open_d_current,
        readout.p2_open_q_current,
        p2_cos,
        p2_sin
    );

    const auto [n3_open_x_current, n3_open_y_current] = rotate(
        readout.n3_open_d_current,
        readout.n3_open_q_current,
        n3_cos,
        n3_sin
    );

    const auto [p3_open_x_current, p3_open_y_current] = rotate(
        readout.p3_open_d_current,
        readout.p3_open_q_current,
        p3_cos,
        p3_sin
    );

    const auto [special_open_x_current, special_open_y_current] = rotate(
        readout.special_open_d_current,
        readout.special_open_q_current,
        special_cos,
        special_sin
    );

    const float x_residual = (
        readout.x_current -
        p1_open_x_current -
        n1_open_x_current -
        p2_open_x_current -
        n3_open_x_current -
        p3_open_x_current -
        special_open_x_current
    );
    const float y_residual = (
        readout.y_current -
        p1_open_y_current -
        n1_open_y_current -
        p2_open_y_current -
        n3_open_y_current -
        p3_open_y_current -
        special_open_y_current
    );

    const auto [p1_open_d_current, p1_open_q_current] = counter_rotate(
        x_residual + p1_open_x_current,
        y_residual + p1_open_y_current,
        p1_cos,
        p1_sin
    );

    readout.p1_open_d_current = ewma(
        readout.p1_open_d_current,
        p1_open_d_current,
        resistance_ki
    );
    readout.p1_open_q_current = ewma(
        readout.p1_open_q_current,
        p1_open_q_current,
        resistance_ki
    );

    const auto [n1_open_d_current, n1_open_q_current] = counter_rotate(
        x_residual + n1_open_x_current,
        y_residual + n1_open_y_current,
        n1_cos,
        n1_sin
    );
    readout.n1_open_d_current = ewma(
        readout.n1_open_d_current,
        open_is_probing * n1_open_d_current,
        inductance_saliency_ki
    );
    readout.n1_open_q_current = ewma(
        readout.n1_open_q_current,
        open_is_probing * n1_open_q_current,
        inductance_saliency_ki
    );

    const auto [p2_open_d_current, p2_open_q_current] = counter_rotate(
        x_residual + p2_open_x_current,
        y_residual + p2_open_y_current,
        p2_cos,
        p2_sin
    );
    readout.p2_open_d_current = ewma(
        readout.p2_open_d_current,
        open_is_probing * p2_open_d_current,
        hysteresis_ki
    );
    readout.p2_open_q_current = ewma(
        readout.p2_open_q_current,
        open_is_probing * p2_open_q_current,
        hysteresis_ki
    );

    const auto [n3_open_d_current, n3_open_q_current] = counter_rotate(
        x_residual + n3_open_x_current,
        y_residual + n3_open_y_current,
        n3_cos,
        n3_sin
    );
    readout.n3_open_d_current = ewma(
        readout.n3_open_d_current,
        open_is_probing * n3_open_d_current,
        even_slower_ki
    );
    readout.n3_open_q_current = ewma(
        readout.n3_open_q_current,
        open_is_probing * n3_open_q_current,
        even_slower_ki
    );

    const auto [p3_open_d_current, p3_open_q_current] = counter_rotate(
        x_residual + p3_open_x_current,
        y_residual + p3_open_y_current,
        p3_cos,
        p3_sin
    );
    readout.p3_open_d_current = ewma(
        readout.p3_open_d_current,
        open_is_probing * p3_open_d_current,
        hysteresis_ki
    );
    readout.p3_open_q_current = ewma(
        readout.p3_open_q_current,
        open_is_probing * p3_open_q_current,
        hysteresis_ki
    );

    const auto [special_open_d_current, special_open_q_current] = counter_rotate(
        x_residual + special_open_x_current,
        y_residual + special_open_y_current,
        special_cos,
        special_sin
    );
    readout.special_open_d_current = ewma(
        readout.special_open_d_current,
        open_is_probing * special_open_d_current,
        hysteresis_ki
    );
    readout.special_open_q_current = ewma(
        readout.special_open_q_current,
        open_is_probing * special_open_q_current,
        hysteresis_ki
    );


    // We can't calibrate this one because we have to do it for steady state while also changing the frequency.
    // Obviously, we can't really get a "steady state" while changing frequency, I mean we can barely call it
    // steady state at constant frequency. Anyway, there's an effect that makes resistance increase with the
    // driving speed. The magnitude of the effect is linear with angular speed, so we account for it via
    // what we call eddy_resistance which acts at the same angle as the current but is proportional to both
    // speed and current magnitude.
    // 
    // TODO: eddy resistance at high frequency
    // TODO: unrelated but still need doing: dead-time mosfet driving at low PWM


    // Using static coordinates
    // ------------------------

    // Calculate the resistive voltage drop across the coil and MOSFET resistance.
    const float x_resistive_voltage = readout.x_current * readout.resistance;
    const float y_resistive_voltage = readout.y_current * readout.resistance;

    // We need the inductance as an angle for saliency calculations.
    set_cordic(readout.x_current_diff, readout.y_current_diff);

    const int32_t target_angle_error = readout.target_angle_offset - current_angle_offset;

    const float cos_target = get_cos(target_angle_error);
    readout.target_current = ewma(
        readout.target_current,
        readout.current_magnitude * cos_target,
        control_parameters.loop_slow_ki
    );

    const float x_inductance = readout.x_current_diff * current_diff_to_voltage_units;
    const float y_inductance = readout.y_current_diff * current_diff_to_voltage_units;

    const auto [current_diff_angle, current_diff_magnitude] = get_cordic();

    // The saliency effect is due to rotor geometry. The magnetic path is stronger between magnets presenting
    // itself as an increase in inductance along that direction. This causes some interesting harmonics that
    // give us a very clean signal of the position of the rotor axis (although not the orientation of the magnet).

    const int32_t predicted_saliency_angle = readout.saliency_angle + 2 * angle_traversed;
    const int32_t saliency_angle_thing = predicted_saliency_angle - readout.drive_voltage_angle - static_cast<int32_t>(1.5f * readout.open_speed);

    const float sin_saliency = get_sin(saliency_angle_thing);
    const float cos_saliency = get_cos(saliency_angle_thing);

    const float inductance_magnitude = current_diff_magnitude * current_diff_to_voltage_units;

    const float square_inductance = square(inductance_magnitude);
    
    const float x_inductance_saliency = -inductance_magnitude * cos_saliency;
    const float y_inductance_saliency = -inductance_magnitude * sin_saliency;

    const float x_inductance_saliency_voltage = x_inductance_saliency * readout.inductance_saliency;
    const float y_inductance_saliency_voltage = y_inductance_saliency * readout.inductance_saliency;

    const float x_inductance_voltage = x_inductance * readout.inductance;
    const float y_inductance_voltage = y_inductance * readout.inductance;

    // We are capturing a harmonic of the hysteresis effect that depends on the rotor's magnetic bias.
    // This let's us extract the rotor angle, including the direction of the magnetic field, not just the axis.

    const int32_t predicted_hysteresis_angle = readout.hysteresis_angle + angle_traversed;
    const int32_t hysteresis_angle_thing = -(predicted_hysteresis_angle - 2 * readout.drive_voltage_angle + static_cast<int32_t>(3.0f * readout.open_speed));
    const float sin_hysteresis_loss = get_sin(hysteresis_angle_thing);
    const float cos_hysteresis_loss = get_cos(hysteresis_angle_thing);

    const float hysteresis = (
        readout.current_magnitude * 
        inductance_magnitude * 
        hysteresis_conversion
    );

    const float square_hysteresis = square(hysteresis);
    
    const float x_hysteresis_loss = cos_hysteresis_loss * hysteresis;
    const float y_hysteresis_loss = sin_hysteresis_loss * hysteresis;

    const float x_hysteresis_loss_voltage = readout.hysteresis_loss * x_hysteresis_loss;
    const float y_hysteresis_loss_voltage = readout.hysteresis_loss * y_hysteresis_loss;

    readout.x_voltage_error = (
        x_resistive_voltage +
        x_inductance_voltage + 
        x_inductance_saliency_voltage +
        x_hysteresis_loss_voltage +
        -readout.x_drive_voltage
    );
    readout.y_voltage_error = (
        y_resistive_voltage +
        y_inductance_voltage + 
        y_inductance_saliency_voltage +
        y_hysteresis_loss_voltage +
        -readout.y_drive_voltage
    );


    // Back EMF angle observer
    // -----------------------

    const int32_t predicted_emf_voltage_angle = readout.emf_voltage_angle + angle_traversed;

    const float cos_emf = get_cos(predicted_emf_voltage_angle);
    const float sin_emf = get_sin(predicted_emf_voltage_angle);

    const float predicted_x_emf_voltage = cos_emf * readout.emf_voltage_magnitude;
    const float predicted_y_emf_voltage = sin_emf * readout.emf_voltage_magnitude;

    const float x_emf_voltage_error = readout.x_voltage_error - predicted_x_emf_voltage;
    const float y_emf_voltage_error = readout.y_voltage_error - predicted_y_emf_voltage;

    const float x_emf_voltage = predicted_x_emf_voltage + x_emf_voltage_error * control_parameters.loop_fast_ki;
    const float y_emf_voltage = predicted_y_emf_voltage + y_emf_voltage_error * control_parameters.loop_fast_ki;

    // Send the emf values to the CORDIC asap.
    set_cordic(x_emf_voltage, y_emf_voltage);

    // More unrelated calculations intermingled.

    // Average the temperature readings since we are sampling quicker than the manufacturer indicates.
    // We can't extend the sampling time longer than it is set at the moment (about half the recommendation),
    // so we have to massage the readings for noise. Temperature varies slowly anyway.
    temperature_reading = (adc_readings.temp_readout * 0.25f + temperature_reading * 0.75f);


    // Get the angle measured from EMF relative to the predicted rotor angle.
    std::tie(readout.emf_voltage_angle, readout.emf_voltage_magnitude) = get_cordic();

    // Check if the EMF angle is relatively stable. This is a proxy for detecting emf because at 0 speed, 0 emf, and
    // random noise readings for the u, v, w phases we should detect a random emf voltage of very low magnitude. Which
    // causes the angle to jump wildy and stabilize at about 90degree sqrt(variance).
    const bool emf_detected = square(readout.emf_voltage_magnitude) > readout.emf_voltage_variance;

    const int32_t emf_angle_error = readout.emf_voltage_angle - predicted_emf_voltage_angle;
    
    // The variance will be the square of the angle error, it should fluctuate wildly at standstill when the emf vector is near 0.
    readout.emf_angle_variance = ewma(
        readout.emf_angle_variance,
        square(emf_angle_error),
        control_parameters.loop_fast_ki
    );
    
    // Use the worst of the instantaneous variance or the filtered variance to track the worst case variance.
    readout.emf_voltage_variance = ewma(
        readout.emf_voltage_variance,
        square(x_emf_voltage_error) + square(y_emf_voltage_error),
        control_parameters.loop_fast_ki
    );
    
    // We are computing the angle variance after averaging out the x and y components, so the angle error is proportionally smaller too.
    // Compensate by the square of the adjustment factor to get a scaled variance threshold.
    const float angle_variance_threshold = square(control_parameters.loop_fast_ki) * control_parameters.emf_angle_suspected_threshold;
    
    const bool emf_angle_fix = readout.emf_angle_variance < angle_variance_threshold;


    // Note that the sliding mode emf observer is based on the rotor angular_speed, so we are free to update the emf angular speed
    // estimate independently. We update it all the time so we can calculate the baseline variance for the angular speed.
    readout.emf_voltage_angular_speed = ewma(
        readout.emf_voltage_angular_speed,
        static_cast<int32_t>(emf_angle_fix) * (emf_angle_error + angle_traversed),
        control_parameters.loop_slow_ki
    );



    // Compute a second tracker for the emf magnitude that is lagged exactly the same as the angular speed estimate
    // so that we can compute an unbiased motor constant.
    readout.emf_stable_magnitude = ewma(
        readout.emf_stable_magnitude,
        readout.emf_voltage_magnitude,
        control_parameters.loop_slow_ki
    );



    // Calculate the instant motor constant
    // ------------------------------------
    // 
    // Instantaneous motor constant; ratio of EMF voltage magnitude to emf angular speed; 
    // gives an estimate of the motor's back-EMF constant in the interrupt control loop.
    // We use this faster estimate to deduce the real rotor angular speed because it looks
    // like it depends much more reliably on the EMF magnitude rather than the EMF angle
    // estimation. Because the EMF response is quite noisy around motor parameter shifts
    // the EMF angle is often distorted by a noise of comparable magnitude to the EMF signal.
    // When differentiated, this noise often oscillates to negative values, while the emf
    // magnitude changes much more slowly despite being optimized with the same learning rate.

    const float predicted_emf_speed_constant = (
        (readout.emf_voltage_angular_speed * emf_speed_constant_conversion_inverse) / 
        (readout.emf_stable_magnitude + voltage_output_stdev)
    );

    // Get the error (gradient) for the motor constant observer.
    const float emf_speed_constant_error = (predicted_emf_speed_constant - readout.emf_speed_constant);

    readout.emf_speed_constant += emf_speed_constant_error * control_parameters.emf_speed_constant_ki;

    const float instant_emf_speed_constant_variance = square(emf_speed_constant_error) + min_speed_constant_sq;

    readout.emf_speed_constant_variance = ewma(
        readout.emf_speed_constant_variance,
        instant_emf_speed_constant_variance,
        control_parameters.emf_speed_constant_ki
    );
    
    // Angle update
    // ------------

    // Declare that we have an EMF fix if our speed is greater than the measurment error.
    const bool emf_fix = square(readout.emf_speed_constant) > readout.emf_speed_constant_variance * control_parameters.emf_speed_constant_confirmed_threshold;
    
    // Integrate the EMF position error only if we're detecting EMF.
    const int32_t emf_angle_adjustment = emf_fix * control_parameters.angle_from_emf_ki *
        (readout.emf_voltage_angle + sign(readout.emf_speed_constant) * quarter_circle - readout.predicted_angle);


    const int32_t saliency_angle_adjustment = readout.inductance_excited * (readout.saliency_angle - 2 * readout.predicted_angle) * control_parameters.angle_from_saliency_ki;

    const int32_t angle_adjustment = emf_angle_adjustment + saliency_angle_adjustment + external_angle_adjustment;
    
    // Clear the external angle adjustment after applying it.
    external_angle_adjustment = 0;

    const int32_t old_angle = readout.angle;

    // Calculate the new predicted_angle based on all the angle adjustments.
    readout.angle = readout.predicted_angle + angle_adjustment;

    // Calculate the rotor speed as a low pass of the detected emf speed., but decay to 0 on loss of EMF certainty.
    readout.angular_speed = ewma(
        readout.angular_speed,
        emf_fix * (readout.emf_speed_constant * emf_speed_constant_conversion * readout.emf_voltage_magnitude),
        control_parameters.angle_from_emf_ki
    );

    // Check if the angle overflowed and count rotations. Note, we need to flag the compiler to treat
    // integer overflow as well defined behaviour!
    readout.rotations += ((readout.angle - old_angle) > 0 ? 
        (readout.angle < old_angle ? +1 : 0) :
        (readout.angle > old_angle ? -1 : 0)
    );

    readout.state_flags = (
        (current_detected << current_detected_bit_offset) |
        (emf_fix << emf_fix_bit_offset) |
        (emf_detected << emf_detected_bit_offset) |
        (emf_angle_fix << emf_angle_fix_bit_offset)
    );

    // Update calibration parameters
    // -----------------------------
    // 
    // Yes, we do it in the tight loop so we don't have to recalulate in the main loop later.

    const float square_drive_voltage = square(readout.x_drive_voltage) + square(readout.y_drive_voltage);
    
    // Because our best source of voltage information is the drive_voltage we also need to make sure
    // we are driving with enough power to get any information.
    // 
    // Because our best source of voltage information is the drive_voltage we also need to make sure
    // we are driving with enough power to get any information.
    readout.drive_voltage_excited = square_drive_voltage > calibration_parameters.voltage_variance;

    const bool enable_learning = readout.drive_voltage_excited & (not emf_fix);
    
    const float learning_rate = enable_learning * active_learning_rate;

    // Note we don't scale the angle updates by the variable learning_rate_multiplier.
    
    readout.resistance_excited = enable_learning & current_detected;
    const float resistance_sensitivity = square_current + calibration_parameters.current_variance;
    const float resistance_scaling = readout.resistance_excited / resistance_sensitivity;

    readout.resistance_gradient = ewma(
    readout.resistance_gradient,
    resistance_scaling * (
        readout.x_voltage_error * readout.x_current +
        readout.y_voltage_error * readout.y_current
    ),
    calibration_parameters.stats_ki
    );
    readout.resistance -= readout.resistance_gradient * learning_rate * calibration_parameters.resistance_ki;

    readout.inductance_excited = enable_learning & (square_inductance > calibration_parameters.inductance_variance);
    const float inductance_sensitivity = square_inductance + calibration_parameters.inductance_variance;
    const float inductance_scaling = readout.inductance_excited / inductance_sensitivity;

    readout.inductance_gradient = ewma(
        readout.inductance_gradient,
        inductance_scaling * (
            readout.x_voltage_error * x_inductance +
            readout.y_voltage_error * y_inductance
        ),
        calibration_parameters.stats_ki
    );
    readout.inductance -= readout.inductance_gradient * learning_rate * calibration_parameters.inductance_ki;

    readout.inductance_saliency_gradient = ewma(
        readout.inductance_saliency_gradient,
        inductance_scaling * (
            readout.x_voltage_error * x_inductance_saliency +
            readout.y_voltage_error * y_inductance_saliency
        ),
        calibration_parameters.stats_ki
    );
    readout.inductance_saliency -= readout.inductance_saliency_gradient * learning_rate * calibration_parameters.inductance_saliency_ki;
    
    // Saliency angle update.
    const float saliency_angle_gradient = readout.inductance_excited * -(
        (readout.x_voltage_error - x_inductance_saliency_voltage) * -sin_saliency +
        (readout.y_voltage_error - y_inductance_saliency_voltage) * cos_saliency
    ) * voltage_error_to_angle_units_scaling;
    readout.saliency_angle = predicted_saliency_angle - static_cast<int32_t>(saliency_angle_gradient * calibration_parameters.saliency_angle_ki);

    // Note that if inductance_saliency is greater than inductance, total inductance can go negative, whatever that means.
    // This usually happens when the motor is being super noisy and has to be held down, so it's clearly an error from emf,
    // but I do not know how to combine the calibration terms to extract a meaningful value from them in that case.

    readout.hysteresis_excited = enable_learning & (square_hysteresis > calibration_parameters.hysteresis_variance);
    const float hysteresis_sensitivity = square_hysteresis + calibration_parameters.hysteresis_variance;
    const float hysteresis_scaling = readout.hysteresis_excited / hysteresis_sensitivity;

    // And gradients for micro rotor vibrations.
    readout.hysteresis_loss_gradient = ewma(
        readout.hysteresis_loss_gradient,
        hysteresis_scaling * (
            readout.x_voltage_error * x_hysteresis_loss + 
            readout.y_voltage_error * y_hysteresis_loss
        ),
        calibration_parameters.stats_ki
    );
    readout.hysteresis_loss -= readout.hysteresis_loss_gradient * learning_rate * calibration_parameters.hysteresis_loss_ki;

    // An extra negative sign because it enters our equation as a negative term.
    const float hysteresis_angle_gradient = readout.hysteresis_excited * -(
        (readout.x_voltage_error - x_hysteresis_loss_voltage) * -sin_hysteresis_loss + 
        (readout.y_voltage_error - y_hysteresis_loss_voltage) * cos_hysteresis_loss
    ) * voltage_error_to_angle_units_scaling;
    readout.hysteresis_angle = predicted_hysteresis_angle - static_cast<int32_t>(hysteresis_angle_gradient * calibration_parameters.hysteresis_angle_ki);



    // Calculate the power use
    // -----------------------

    // Resistive power is the power dissipated in the motor coils and MOSFETs.
    const float resistive_power = (
        x_resistive_voltage * readout.x_current + 
        y_resistive_voltage * readout.y_current
    ) * dq0_voltage_mul_current_to_power;

    // EMF power is the power transferred into the rotor movement, driving the motor.
    const float emf_power = -(
        readout.emf_voltage_magnitude * 
        readout.current_magnitude * 
        get_cos(readout.emf_voltage_angle - readout.current_angle)
    ) * dq0_voltage_mul_current_to_power;

    // The total power is the power used from the battery. It will be positive when driving
    // the motor, meaning that we drain the battery. If this is negative it means we are charging
    // the battery by slowing down the motor (regenerative breaking).
    // 
    // The balance of all powers must be zero assuming no other source or sink of power. Thus
    // we can compute the total power from the others; mostly determined by EMF. The resistive
    // power is quite reliable and inductive_power is usually small (and sums to 0) but is 
    // very noisy so we will omit it.
    const float total_power = resistive_power + emf_power;


    // Limits!
    // -------

    // Calculate slowly varying averages of the resistive power; this represents the energy
    // dissipated in the motor coils which should be proportional to the temperature rise.
    // Update the higher resolution observer.
    readout.resistive_power_average = (
        readout.resistive_power_average + 
        (resistive_power - readout.resistive_power_average) * control_parameters.resistive_power_ki
    );

    // Calculate slowly varying averages of the total power; this represents the energy
    // drawn from the battery. At constant voltage, this is proportional to the current drawn.
    readout.total_power_average = (
        readout.total_power_average + 
        (total_power - readout.total_power_average) * control_parameters.power_draw_ki
    );

    // Safety Limits
    // -------------
    // Reduce the maximum output PWM to keep within safe limits:
    // 1. The MOSFET drivers need to be kept in their operating voltage range. Reduce PWM to
    // let the battery recharge our local capacitors.
    // 2. The resistive power heats up the motor coils. Keep it under a threshold to avoid overheating.
    // 3. The total power is a good proxy for total current consumed from the battery.
    // 
    // The penalty should normally be negative indicating we can increase the PWM.
    const bool pwm_too_high = (
        (readout.vcc_voltage < control_parameters.vcc_undervoltage) or
        (readout.resistive_power_average > control_parameters.max_resistive_power) or
        (readout.total_power_average > control_parameters.max_power_draw)
    );

    const float pwm_penalty = (0.1f - 1.f * pwm_too_high);

    readout.live_max_pwm = clip_to(0, pwm_max, readout.live_max_pwm + pwm_penalty);


    // Calculate and set motor outputs!!
    // ---------------------------------


    // Check if there is a command from the main loop.
    const size_t drive_states_available = drive_state_queue.read_available();

    const size_t drive_states_done = (
        drive_states_available > drive_states_queued ? drive_states_queued :
        drive_states_queued and not readout.duration_remaining ? 1 : 0
    );
    if (drive_states_done) {
        drive_state_queue.mark_read(drive_states_done);
        readout.duration_remaining = 0;
    }
    drive_states_queued = drive_states_available - drive_states_done;

    auto const& drive_state = drive_states_queued ? drive_state_queue.peek() : default_drive_state;

    if (readout.duration_remaining) {
        readout.duration_remaining -= 1;
    } else {
        readout.duration_remaining = drive_state.duration;
    }

    readout.open_speed = drive_state.open_speed;

    // Drive the inductors around a circle at the specified PWM and speed.
    readout.open_angle += static_cast<int32_t>(readout.open_speed);

    // Copy the commanded PWM value from the drive command to our readout state.
    readout.open_pwm = clip_to(0, readout.live_max_pwm, drive_state.open_pwm);

    // Drive in closed loop control relative to the rotor angle and targetting a max torque and speed.

    // Get the rotation direction from the target speed.
    const int32_t target_sign = (drive_state.closed_speed < 0) ? -1 : 1;
    // Use the previous sign to determine the absolute value of the target speed.
    const float target_abs_speed = drive_state.closed_speed * target_sign;
    // Adjust the actual speed based on the target direction (it's cheaper to reuse
    // the target_sign this way than to compute the absolute speed, it also
    // gives us the correct distance in speed units betwen target and actual speed).
    const float sign_adjusted_speed = readout.angular_speed * target_sign;
    // Use the sign of the target speed to determine the direction of the angle offset.
    readout.target_angle_offset = quarter_circle * target_sign;
        
    const float current_error = drive_state.closed_current - readout.target_current;

    // Get the pwm adjustment to obtain the desired current magnitude.
    const float pwm_current_adjustment = current_error * control_parameters.torque_control_ki;

    // Get the speed adjustment to obtain the desired speed.
    const float pwm_speed_adjustment = (
        (target_abs_speed - sign_adjusted_speed) * 
        control_parameters.speed_control_ki
    );

    // Use the conservative PWM to achieve either the target speed or commanded current magnitude, whichever comes first.
    readout.closed_pwm = clip_to(0, readout.live_max_pwm - readout.open_pwm, readout.closed_pwm + min(pwm_speed_adjustment, pwm_current_adjustment));
    
    // Target the sign adjusted angle_value normally.
    readout.closed_angle += static_cast<int32_t>(
        readout.angular_speed + 
        target_angle_error * control_parameters.lead_angle_control_ki
    );
    
    
    // TODO: fix the breaking logic or maybe make it a special command from the main loop.
    // Hmm, maybe we can use the driver_state.angle_value being opposite of angular_speed
    // as a signal that we want to achieve breaking.
    
    // // We're breaking if the motor is moving the opposite direction the target speed.
    // const bool breaking = emf_fix and sign_adjusted_speed < 0;
    
    // // We need to treat breaking case separately because all behaviour reverses sign
    // // when we try to absorb energy from the rotor (regenerative braking).
    // if (breaking) {
    //     // If breaking we need to reverse our pwm and angle adjustments to max out on the
    //     // commanded current magnitude (regenerative breaking). Because to reduce current
    //     // absorbed during breaking, we need to increase PWM! So that we compensate for
    //     // the back EMF harder.
    //     active_pwm = clip_to(0, live_max_pwm, active_pwm - pwm_current_adjustment);
    //     // Target the mirror current angle if breaking.
    //     active_angle += static_cast<int32_t>(readout.angular_speed + (
    //         (target_angle_offset - current_angle_offset + half_circle) * 
    //         control_parameters.lead_angle_control_ki
    //     ));
    // }
    // Drive in open loop control.

    const auto [motor_a, motor_b, motor_c] = triple_int_cast(abc_transform({
        readout.open_pwm * get_cos(readout.open_angle) + readout.closed_pwm * get_cos(readout.closed_angle),
        readout.open_pwm * get_sin(readout.open_angle) + readout.closed_pwm * get_sin(readout.closed_angle)
    }));

    const int32_t motor_min = min_i32_no_branch(
        min_i32_no_branch(
            motor_a, 
            motor_b), 
            motor_c);

    // Calculate and store desired motor pwm;
    motor_outputs = MotorOutputs{
        motor_a - motor_min,
        motor_b - motor_min,
        motor_c - motor_min
    };

    // Send the command to the timer compare registers. Set the registers close to when cycle_end_tick 
    // is set so we can properly track the value for the next cycle. There's a half cycle delay if
    // we set the output registers too late in the cycle.
    // 
    // ! We do not need to compensate for the turn on delay on each motor phase. The MOSFETs switch
    // proportionally to the PWM frequency even at very low values. Very reliable!
    // 
    // Also note that we want to write all zeroes when the motor is actually breaking so we don't
    // drain extra power trying to half-switch the mosfets for a tiny amount of time.
    set_motor_outputs(motor_outputs);

    readout.motor_flags = drive_state.motor_flags;

    // Enable phases based on the motor_flags settings.
    set_motor_status(readout.motor_flags);


    // End of cycle
    // ------------

    // Get the tick after we've written the motor control, we need to make sure this one is 
    // within the half cycle before the pwm registers update.
    readout.cycle_end_tick = LL_TIM_GetDirection(TIM1) == LL_TIM_COUNTERDIRECTION_UP ? LL_TIM_GetCounter(TIM1) : (pwm_period - LL_TIM_GetCounter(TIM1));

    // Write the latest readout to the history buffer for the main loop to read.
    readout_history_queue.write_if_available(readout);

    // Clear the ADC end of conversion flag so we're ready for the next conversion.
    LL_ADC_ClearFlag_JEOS(ADC1);
    LL_ADC_ClearFlag_JEOS(ADC2);
}