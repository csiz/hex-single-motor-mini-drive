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


// Electrical and position state
hex_mini_drive::Readout readout = {};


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

static inline void set_cordic(int32_t const x, int32_t const y){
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
    // const float half_pwm_to_vcc = readout.vcc_voltage * half_pwm_base_inverse;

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
    // const ThreePhase drive_voltages = {
    //     (motor_outputs.u_duty + previous_motor_outputs.u_duty) * half_pwm_to_vcc,
    //     (motor_outputs.v_duty + previous_motor_outputs.v_duty) * half_pwm_to_vcc,
    //     (motor_outputs.w_duty + previous_motor_outputs.w_duty) * half_pwm_to_vcc
    // };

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


    // Predict the position; keeping track of fractional angles at the same resolution as
    // the speed. By our definition the time unit is 1 per cycle; so the angle spanned by 
    // the rotor is exactly the angular speed.
    readout.predicted_angle = readout.angle + static_cast<int32_t>(readout.rotor_speed);

    // Current angle calculation
    // -------------------------
    // 
    // We calculate the angle of the current vector that is running through the motor coils.
    // 
    // In our convention the inductors driven with positive current form a south pole that attracts
    // the north pole of the rotor.

    // Transform the measured currents into the DQ0 frame at the fixed angle 0.
    auto const [x_current, y_current] = dq0_transform(currents);
    
    // Invoke the CORDIC engine to compute atan2 and magnitude using the phase function.
    set_cordic(x_current, y_current);

    // Intermingle other calculations while the cordic calculates.

    // Get the common mode current. It should be 0 in theory, but of course it is not in practice...
    readout.zero_current = (std::get<0>(currents) + std::get<1>(currents) + std::get<2>(currents)) * one_third;

    // Calculate the angle at which the current is running on the motor coils, averaged the same way as we do for emf.
    std::tie(readout.current_angle, readout.current_magnitude) = get_cordic();

    const float square_current = square(x_current) + square(y_current);
    const bool current_detected = square_current > calibration_parameters.current_variance;

    // TODO: gotta re-write the angle finding with good ol' gradient descent because the cordic precision is too low...
    // gradient will look like 
    // const float sensitivity = square_current + calibration_parameters.current_variance;
    // const float scaling = 1.0f / sensitivity;
    // const float angle_scaling = radians_to_angle_units * sensitivity;
    // // Saliency angle update.
    // const float fast_angle_gradient = (
    //     x_residual * -fast_y_current +
    //     y_residual * fast_x_current
    // ) * angle_scaling;
    // readout.fast_current_angle -= static_cast<int32_t>(fast_angle_gradient * calibration_parameters.resistance_ki);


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

    const bool fast_is_active = readout.fast_pwm != 0;
    const bool slow_is_active = readout.slow_pwm != 0;
    const bool emf_tracking = false;

    const int32_t predicted_emf_current_angle = readout.emf_current_angle + static_cast<int32_t>(readout.emf_speed);
    
    const float cos_emf = get_cos(predicted_emf_current_angle);
    const float sin_emf = get_sin(predicted_emf_current_angle);
    
    // Our equations seem to be better aligned to the drive voltage angle one and a half steps ahead.
    const int32_t adjusted_fast_angle = readout.fast_angle - static_cast<int32_t>(0.5f * readout.fast_speed);
    const int32_t adjusted_slow_angle = readout.slow_angle - static_cast<int32_t>(0.5f * readout.slow_speed);

    const int32_t absolute_slow_angle = adjusted_slow_angle + readout.slow_current_angle;
    const int32_t absolute_fast_angle = adjusted_fast_angle + readout.fast_current_angle;
    const int32_t absolute_n1fast_angle = -adjusted_fast_angle + readout.n1fast_current_angle;
    const int32_t absolute_p2fast_angle = 2 * adjusted_fast_angle + readout.p2fast_current_angle;
    const int32_t absolute_p3fast_angle = 3 * adjusted_fast_angle + readout.p3fast_current_angle;

    const float fast_sin = get_sin(absolute_fast_angle);
    const float fast_cos = get_cos(absolute_fast_angle);
    const float n1fast_sin = get_sin(absolute_n1fast_angle);
    const float n1fast_cos = get_cos(absolute_n1fast_angle);
    const float p2fast_sin = get_sin(absolute_p2fast_angle);
    const float p2fast_cos = get_cos(absolute_p2fast_angle);
    const float p3fast_sin = get_sin(absolute_p3fast_angle);
    const float p3fast_cos = get_cos(absolute_p3fast_angle);

    const float slow_sin = get_sin(absolute_slow_angle);
    const float slow_cos = get_cos(absolute_slow_angle);

    const float slow_x_current = slow_cos * readout.slow_current_magnitude;
    const float slow_y_current = slow_sin * readout.slow_current_magnitude;
    
    const float fast_x_current = fast_cos * readout.fast_current_magnitude;
    const float fast_y_current = fast_sin * readout.fast_current_magnitude;

    const float n1fast_x_current = n1fast_cos * readout.n1fast_current_magnitude;
    const float n1fast_y_current = n1fast_sin * readout.n1fast_current_magnitude;

    const float p2fast_x_current = p2fast_cos * readout.p2fast_current_magnitude;
    const float p2fast_y_current = p2fast_sin * readout.p2fast_current_magnitude;

    const float p3fast_x_current = p3fast_cos * readout.p3fast_current_magnitude;
    const float p3fast_y_current = p3fast_sin * readout.p3fast_current_magnitude;

    const float emf_x_current = cos_emf * readout.emf_current_magnitude;
    const float emf_y_current = sin_emf * readout.emf_current_magnitude;

    const float x_residual = (
        x_current -
        slow_x_current -
        fast_x_current -
        n1fast_x_current -
        p2fast_x_current -
        p3fast_x_current -
        emf_x_current
    );
    const float y_residual = (
        y_current -
        slow_y_current -
        fast_y_current -
        n1fast_y_current -
        p2fast_y_current -
        p3fast_y_current -
        emf_y_current
    );

    
    // Send the emf values to the CORDIC asap.
    set_cordic(
        ewma(emf_x_current, emf_tracking * (emf_x_current + x_residual), control_parameters.loop_slow_ki),
        ewma(emf_y_current, emf_tracking * (emf_y_current + y_residual), control_parameters.loop_slow_ki)
    );

    // Use the worst of the instantaneous variance or the filtered variance to track the worst case variance.
    readout.residual_variance = ewma(
        readout.residual_variance,
        square(x_residual) + square(y_residual),
        control_parameters.loop_fast_ki
    );

    // More unrelated calculations intermingled.

    // Average the temperature readings since we are sampling quicker than the manufacturer indicates.
    // We can't extend the sampling time longer than it is set at the moment (about half the recommendation),
    // so we have to massage the readings for noise. Temperature varies slowly anyway.
    temperature_reading = ewma(temperature_reading, adc_readings.temp_readout, 0.125f);


    // Get the angle measured from EMF relative to the predicted rotor angle.
    std::tie(readout.emf_current_angle, readout.emf_current_magnitude) = get_cordic();

    // Check if the EMF angle is relatively stable. This is a proxy for detecting emf because at 0 speed, 0 emf, and
    // random noise readings for the u, v, w phases we should detect a random emf voltage of very low magnitude. Which
    // causes the angle to jump wildy and stabilize at about 90degree sqrt(variance).
    const bool emf_detected = square(readout.emf_current_magnitude) > 4 * readout.residual_variance;

    const int32_t emf_angle_error = readout.emf_current_angle - predicted_emf_current_angle;
    
    // The variance will be the square of the angle error, it should fluctuate wildly at standstill when the emf vector is near 0.
    readout.emf_angle_variance = ewma(
        readout.emf_angle_variance,
        square(emf_detected ? emf_angle_error : quarter_circle),
        control_parameters.loop_fast_ki
    );
    
    // We are computing the angle variance after averaging out the x and y components, so the angle error is proportionally smaller too.
    // Compensate by the square of the adjustment factor to get a scaled variance threshold.
    const float angle_variance_threshold = square(control_parameters.loop_fast_ki) * control_parameters.emf_angle_suspected_threshold;
    
    const bool emf_angle_fix = readout.emf_angle_variance < angle_variance_threshold;

    readout.emf_speed = ewma(
        readout.emf_speed,
        emf_angle_fix * (readout.emf_speed + emf_angle_error),
        control_parameters.loop_slow_ki
    );

    // Declare that we have an EMF fix if our speed is greater than the measurment error.
    const bool emf_fix = square(readout.emf_speed) > readout.emf_angle_variance;
    
    set_cordic(
        ewma(slow_x_current, slow_is_active * (x_residual + slow_x_current), calibration_parameters.dc_resistance_ki),
        ewma(slow_y_current, slow_is_active * (y_residual + slow_y_current), calibration_parameters.dc_resistance_ki)
    );

    const auto [new_slow_angle, new_slow_magnitude] = get_cordic();
    readout.slow_current_angle += new_slow_angle - absolute_slow_angle;
    readout.slow_current_magnitude = new_slow_magnitude;

    set_cordic(
        ewma(fast_x_current, fast_is_active * (x_residual + fast_x_current), calibration_parameters.resistance_ki),
        ewma(fast_y_current, fast_is_active * (y_residual + fast_y_current), calibration_parameters.resistance_ki)
    );

    const auto [new_fast_angle, new_fast_magnitude] = get_cordic();
    readout.fast_current_angle += new_fast_angle - absolute_fast_angle;
    readout.fast_current_magnitude = new_fast_magnitude;

    set_cordic(
        ewma(n1fast_x_current, fast_is_active * (x_residual + n1fast_x_current), calibration_parameters.inductance_saliency_ki),
        ewma(n1fast_y_current, fast_is_active * (y_residual + n1fast_y_current), calibration_parameters.inductance_saliency_ki)
    );
    
    const auto [new_n1fast_angle, new_n1fast_magnitude] = get_cordic();
    readout.n1fast_current_angle += new_n1fast_angle - absolute_n1fast_angle;
    readout.n1fast_current_magnitude = new_n1fast_magnitude;

    set_cordic(
        ewma(p2fast_x_current, 0 * (x_residual + p2fast_x_current), calibration_parameters.hysteresis_loss_ki),
        ewma(p2fast_y_current, 0 * (y_residual + p2fast_y_current), calibration_parameters.hysteresis_loss_ki)
    );
    const auto [new_p2fast_angle, new_p2fast_magnitude] = get_cordic();
    readout.p2fast_current_angle += new_p2fast_angle - absolute_p2fast_angle;
    readout.p2fast_current_magnitude = new_p2fast_magnitude;

    set_cordic(
        ewma(p3fast_x_current, 0 * (x_residual + p3fast_x_current), calibration_parameters.hysteresis_loss_ki),
        ewma(p3fast_y_current, 0 * (y_residual + p3fast_y_current), calibration_parameters.hysteresis_loss_ki)
    );
    const auto [new_p3fast_angle, new_p3fast_magnitude] = get_cordic();
    readout.p3fast_current_angle += new_p3fast_angle - absolute_p3fast_angle;
    readout.p3fast_current_magnitude = new_p3fast_magnitude;

    // Angle update
    // ------------

    // Integrate the EMF position error only if we're detecting EMF.
    const int32_t emf_angle_adjustment = emf_fix * control_parameters.angle_from_emf_ki *
        (readout.emf_current_angle + sign(readout.emf_speed) * quarter_circle - readout.predicted_angle);


    const int32_t angle_adjustment = emf_angle_adjustment + external_angle_adjustment;
    
    // Clear the external angle adjustment after applying it.
    external_angle_adjustment = 0;

    const int32_t old_angle = readout.angle;

    // Calculate the new predicted_angle based on all the angle adjustments.
    readout.angle = readout.predicted_angle + angle_adjustment;

    // Calculate the rotor speed as a low pass of the detected emf speed., but decay to 0 on loss of EMF certainty.
    readout.rotor_speed = ewma(
        readout.rotor_speed,
        emf_fix * readout.emf_speed,
        control_parameters.angle_from_emf_ki
    );

    const int32_t total_angle_change = readout.angle - old_angle;

    // Check if the angle overflowed and count rotations. Note, we need to flag the compiler to treat
    // integer overflow as well defined behaviour!
    readout.rotations += (total_angle_change > 0 ? 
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

    // Because our best source of voltage information is the drive_voltage we also need to make sure
    // we are driving with enough power to get any information.
    // 
    // Because our best source of voltage information is the drive_voltage we also need to make sure
    // we are driving with enough power to get any information.
    readout.drive_voltage_excited = (readout.fast_pwm != 0) | (readout.slow_pwm != 0);

    const bool enable_learning = readout.drive_voltage_excited & (not emf_fix);
    
    // Note we don't scale the angle updates by the variable learning_rate_multiplier.
    
    readout.resistance_excited = enable_learning & current_detected;

    // Note that if inductance_saliency is greater than inductance, total inductance can go negative, whatever that means.
    // This usually happens when the motor is being super noisy and has to be held down, so it's clearly an error from emf,
    // but I do not know how to combine the calibration terms to extract a meaningful value from them in that case.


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

    readout.fast_speed = drive_state.fast_speed;

    // Drive the inductors around a circle at the specified PWM and speed.
    readout.fast_angle += static_cast<int32_t>(readout.fast_speed);

    // Copy the commanded PWM value from the drive command to our readout state.
    readout.fast_pwm = drive_state.fast_pwm;

    readout.slow_pwm = drive_state.slow_pwm;
    
    readout.slow_angle += static_cast<int32_t>(drive_state.slow_speed);
    
    

    // Drive in open loop control.

    const auto [motor_a, motor_b, motor_c] = triple_int_cast(abc_transform({
        readout.fast_pwm * get_cos(readout.fast_angle) + readout.slow_pwm * get_cos(readout.slow_angle),
        readout.fast_pwm * get_sin(readout.fast_angle) + readout.slow_pwm * get_sin(readout.slow_angle)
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