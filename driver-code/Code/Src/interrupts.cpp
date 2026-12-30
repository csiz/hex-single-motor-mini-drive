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


// Interrupt loop
// ==============

// Try really hard to keep interrupts fast. Use short inline functions that only rely 
// on chip primitives; don't use division, multiplication, or floating point operations.
// 
// For our sanity we also want to keep the loop state condensed into as few variables as possible.

// Electrical and position state
hex_mini_drive::Readout readout = {};


// Critical functions!! 23KHz PWM cycle
// ====================================

static inline std::tuple<float, int32_t> normalize_vector(const float magnitude, const int32_t angle){
    const bool is_neg = (std::bit_cast<std::uint32_t>(magnitude) >> 31) != 0U;
    return {
        is_neg ? 0.0f : magnitude,
        angle + (is_neg ? half_circle : 0)
    };
}

static inline std::tuple<float, int32_t> vector_gradient_descent(
    const float magnitude,
    const int32_t angle,
    const float residual_x, 
    const float residual_y,
    const float cos,
    const float sin,
    const float angle_scaling,
    const float learning_rate,
    const bool enable_tracking
){
    const float magnitude_gradient = -(residual_x * cos + residual_y * sin);
    const float neg_angle_gradient = (residual_x * -sin + residual_y * cos) * angle_scaling;
    return normalize_vector(
        // Zero out the vector when tracking is off.
        magnitude - learning_rate * (enable_tracking ? magnitude_gradient : magnitude), 
        angle + static_cast<int32_t>(learning_rate * neg_angle_gradient)
    );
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

    // Average the temperature readings since we are sampling quicker than the manufacturer indicates.
    // We can't extend the sampling time longer than it is set at the moment (about half the recommendation),
    // so we have to massage the readings for noise.
    readout.temperature = ewma(readout.temperature, adc_readings.temp_readout, 0.125f);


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


    // Switching to DQ0 Frame
    // ----------------------
    // 
    // Calculate the park transformed currents and voltages: https://en.wikipedia.org/wiki/Direct-quadrature-zero_transformation
    // 
    // We reduce the number of operations and allow for more uses of constants if we 
    // immediately transform to the dq0 frame at the fixed angle 0. We can always
    // rotate the frame afterwards using a 2D rotation matrix with just 4 elements.



    // Current angle calculation
    // -------------------------
    // 
    // We calculate the angle of the current vector that is running through the motor coils.
    // 
    // In our convention the inductors driven with positive current form a south pole that attracts
    // the north pole of the rotor.

    // Transform the measured currents into the DQ0 frame at the fixed angle 0.
    std::tie(readout.x_current, readout.y_current) = dq0_transform(currents);
    
    // Get the common mode current. It should be 0 in theory, but of course it is not in practice...
    readout.zero_current = (std::get<0>(currents) + std::get<1>(currents) + std::get<2>(currents)) * one_third;
    const float square_current = square(readout.x_current) + square(readout.y_current);
    const float current_magnitude = std::sqrt(square_current);
    const bool current_detected = current_magnitude > calibration_parameters.current_stdev;

    readout.average_current = ewma(
        readout.average_current,
        current_magnitude,
        calibration_parameters.stats_ki
    );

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

    // We will compute angle gradients using the gradients in current units x radians, so we scale by current magnitude.
    const float angle_scaling = radians_to_angle_units / (current_magnitude + calibration_parameters.current_stdev);

    // Advance the emf current angle by the emf speed itself.
    const int32_t predicted_emf_current_angle = readout.emf_current_angle + static_cast<int32_t>(readout.emf_speed);

    // Eh, saliency barely tracks speed well, but it does help a little.
    const int32_t predicted_saliency_angle = readout.n1fast_current_angle + static_cast<int32_t>(readout.saliency_speed);

    const int32_t absolute_fast_angle = readout.fast_current_angle + readout.fast_angle;
    const int32_t absolute_n1fast_angle = predicted_saliency_angle - readout.fast_angle;
    const int32_t absolute_p2fast_angle = readout.p2fast_current_angle + 2 * readout.fast_angle;
    
    const float sin_static = get_sin(readout.static_angle);
    const float cos_static = get_cos(readout.static_angle);
    // TODO: super confusing naming here, gotta clean it up in a way that makes sense.
    const float sin_fast = get_sin(readout.fast_angle);
    const float cos_fast = get_cos(readout.fast_angle);

    const float sin_emf = get_sin(predicted_emf_current_angle);
    const float cos_emf = get_cos(predicted_emf_current_angle);
    
    const float fast_sin = get_sin(absolute_fast_angle);
    const float fast_cos = get_cos(absolute_fast_angle);
    const float n1fast_sin = get_sin(absolute_n1fast_angle);
    const float n1fast_cos = get_cos(absolute_n1fast_angle);
    const float p2fast_sin = get_sin(absolute_p2fast_angle);
    const float p2fast_cos = get_cos(absolute_p2fast_angle);

    
    const float pwm_to_voltage = readout.vcc_voltage * pwm_to_voltage_scaling;

    readout.expected_static_d_current = ewma(
        readout.expected_static_d_current,
        readout.static_pwm * pwm_to_voltage * calibration.base_resistance_inverse,
        calibration.expected_ki
    );
    readout.expected_static_q_current = ewma(
        readout.expected_static_q_current,
        0.f,
        calibration.expected_ki
    );

    const float fast_voltage = readout.fast_pwm * pwm_to_voltage;
    const float fast_speed_radians_per_second = readout.fast_speed * speed_units_to_radians_per_second;
    const float inductance_impedance = calibration.inductance * fast_speed_radians_per_second;
    const float resistance = calibration.base_resistance + calibration.eddy_resistance_factor * std::fabs(fast_speed_radians_per_second);
    const float impedance_square = square(inductance_impedance) + square(resistance);
    const float fast_scaling = fast_voltage / impedance_square;
    
    readout.expected_fast_d_current = ewma(
        readout.expected_fast_d_current,
        resistance * fast_scaling,
        calibration.expected_ki
    );
    readout.expected_fast_q_current = ewma(
        readout.expected_fast_q_current,
        -inductance_impedance * fast_scaling,
        calibration.expected_ki
    );

    auto const [static_x_current, static_y_current] = rotate(
        readout.expected_static_d_current,
        readout.expected_static_q_current,
        cos_static,
        sin_static
    );
    auto const [expected_fast_x_current, expected_fast_y_current] = rotate(
        readout.expected_fast_d_current,
        readout.expected_fast_q_current,
        cos_fast,
        sin_fast
    );

    const float fast_x_current = fast_cos * readout.fast_current_magnitude;
    const float fast_y_current = fast_sin * readout.fast_current_magnitude;

    const float n1fast_x_current = n1fast_cos * readout.n1fast_current_magnitude;
    const float n1fast_y_current = n1fast_sin * readout.n1fast_current_magnitude;

    const float p2fast_x_current = p2fast_cos * readout.p2fast_current_magnitude;
    const float p2fast_y_current = p2fast_sin * readout.p2fast_current_magnitude;

    const float emf_x_current = cos_emf * readout.emf_current_magnitude;
    const float emf_y_current = sin_emf * readout.emf_current_magnitude;

    const float x_residual = (
        readout.x_current -
        static_x_current -
        fast_x_current -
        n1fast_x_current -
        p2fast_x_current -
        emf_x_current
    );
    const float y_residual = (
        readout.y_current -
        static_y_current -
        fast_y_current -
        n1fast_y_current -
        p2fast_y_current -
        emf_y_current
    );

    // Use the worst of the instantaneous variance or the filtered variance to track the worst case variance.
    readout.residual_variance = ewma(
        readout.residual_variance,
        square(x_residual) + square(y_residual),
        calibration_parameters.variance_ki
    );

    // First disambiguation
    // --------------------
    // We can only track either the static current or EMF, the values blow up if both are active.
    // So we just use the EMF tracker as a perturbation to the expected static current when static_pwm
    // is active.
        
    const bool emf_independent_of_static = readout.static_pwm == 0;

    // EMF frame tracking
    // ------------------
    // Track the EMF current vector and rotate the emf frame with it. Do some statistics on the angle
    // to figure out when we have reliable EMF tracking including the movement direction.


    std::tie(readout.emf_current_magnitude, readout.emf_current_angle) = vector_gradient_descent(
        readout.emf_current_magnitude,
        predicted_emf_current_angle,
        x_residual,
        y_residual,
        cos_emf,
        sin_emf,
        angle_scaling,
        calibration_parameters.emf_ki,
        true
    );

    // Detect if EMF is present based on magnitude of the emf tracker, but ignore if we are driving
    // a static current, in that case EMF most likely oscillates around the current setpoint, and is
    // very hard to disambiguate from the static current.
    const bool emf_detected = (
        emf_independent_of_static and
        (square(readout.emf_current_magnitude) > (readout.residual_variance * calibration_parameters.emf_detected_threshold))
    );

    const int32_t emf_angle_error = readout.emf_current_angle - predicted_emf_current_angle;
    const float square_emf_angle_error = square(emf_angle_error);
    
    // The variance will be the square of the angle error, it should fluctuate wildly at standstill when the emf vector is near 0.
    readout.emf_angle_variance = ewma(
        readout.emf_angle_variance,
        square_emf_angle_error,
        calibration_parameters.emf_ki
    );
    
    // We are computing the angle variance after averaging out the x and y components, so the angle error is proportionally smaller too.
    // Compensate by the square of the adjustment factor to get a scaled variance threshold.
    const float angle_variance_threshold = square(calibration_parameters.emf_ki) * calibration_parameters.emf_angle_fix_threshold;
    
    // Check if the EMF angle is relatively stable. This is a proxy for detecting emf because at 0 speed, 0 emf, and
    // random noise readings for the u, v, w phases we should detect a random emf voltage of very low magnitude. Which
    // causes the angle to jump wildy and stabilize at about 90degree sqrt(variance).
    const bool emf_angle_fix = readout.emf_angle_variance < angle_variance_threshold;

    readout.emf_speed = ewma(
        readout.emf_speed,
        emf_angle_fix * (readout.emf_speed + emf_angle_error),
        calibration_parameters.emf_speed_ki
    );

    // Declare that we have an EMF fix if our speed is greater than the measurment error.
    const bool emf_fix = (square(readout.emf_speed) > readout.emf_angle_variance) and emf_detected;
    

    // Second disambiguation
    // ---------------------
    
    const float speed_diff = std::fabs(readout.emf_speed - readout.fast_speed);
    const float signal_mixing_speed = calibration_parameters.ac_resistance_ki * radians_to_angle_units;
    const bool emf_mixed_with_fast = speed_diff < signal_mixing_speed;

    const bool fast_is_active = (readout.fast_pwm != 0) & (not emf_mixed_with_fast);

    // Probing and fast drive tracking
    // -------------------------------
    // Now track the current respone to our probing voltage. Or the motor reaction from the frame
    // of the driving voltage when we're driving the motor fast enough to have an emf fix.

    
    // Note that we must freeze the fast current tracking when emf is messing up our readings.
    std::tie(readout.fast_current_magnitude, readout.fast_current_angle) = vector_gradient_descent(
        readout.fast_current_magnitude,
        readout.fast_current_angle,
        fast_is_active ? x_residual : (expected_fast_x_current - fast_x_current),
        fast_is_active ? y_residual : (expected_fast_y_current - fast_y_current),
        fast_cos,
        fast_sin,
        angle_scaling,
        calibration_parameters.ac_resistance_ki,
        true
    );

    std::tie(readout.n1fast_current_magnitude, readout.n1fast_current_angle) = vector_gradient_descent(
        readout.n1fast_current_magnitude,
        predicted_saliency_angle,
        x_residual,
        y_residual,
        n1fast_cos,
        n1fast_sin,
        angle_scaling,
        calibration_parameters.saliency_ki,
        fast_is_active
    );

    const bool saliency_detected = (square(readout.n1fast_current_magnitude) > readout.residual_variance) and fast_is_active;

    readout.saliency_speed = ewma(
        readout.saliency_speed,
        // Note, we want to update the saliency speed based on the on-axis angle change, ignore the jumps.
        fast_is_active * (readout.saliency_speed + (2 * readout.n1fast_current_angle - 2 * predicted_saliency_angle)),
        calibration_parameters.saliency_speed_ki
    );

    std::tie(readout.p2fast_current_magnitude, readout.p2fast_current_angle) = vector_gradient_descent(
        readout.p2fast_current_magnitude,
        readout.p2fast_current_angle,
        x_residual,
        y_residual,
        p2fast_cos,
        p2fast_sin,
        angle_scaling,
        calibration_parameters.hysteresis_ki,
        fast_is_active
    );

    // Angle update
    // ------------
    
    // Predict the position; keeping track of fractional angles at the same resolution as
    // the speed. By our definition the time unit is 1 per cycle; so the angle spanned by 
    // the rotor is exactly the angular speed.
    readout.predicted_angle = readout.angle + static_cast<int32_t>(readout.speed);


    // TODO: when we're mixing emf with driving pwm, we should apply the impedance_angle correction from the current
    // impedance timing in the calibration (we get it via readout.fast_current_angle).
    const int32_t emf_angle = readout.emf_current_angle + sign(readout.emf_speed) * quarter_circle;

    // Integrate the EMF position error only if we're detecting EMF.
    const int32_t emf_angle_adjustment = emf_fix * calibration_parameters.angle_from_emf_ki * (
        2 * emf_angle - 2 * readout.predicted_angle
    );
    const bool wrong_direction_suspected = ((emf_angle - readout.predicted_angle) + quarter_circle) & half_circle;
    
    readout.angle_wrong_direction = max(0, readout.angle_wrong_direction - 1 + 2 * (emf_fix and wrong_direction_suspected));
    const bool wrong_direction = readout.angle_wrong_direction > calibration_parameters.angle_wrong_direction_threshold;
    readout.angle_wrong_direction *= wrong_direction;

    const int32_t saliency_angle = readout.n1fast_current_angle + 2 * readout.fast_current_angle + quarter_circle * sign(readout.fast_speed);

    const int32_t saliency_angle_adjustment = saliency_detected * calibration_parameters.angle_from_saliency_ki * 
        (saliency_angle - 2 * readout.predicted_angle);
    
    const int32_t angle_adjustment = (
        external_angle_adjustment + 
        emf_angle_adjustment + 
        saliency_angle_adjustment
    );
    
    // Clear the external angle adjustment after applying it.
    external_angle_adjustment = 0;

    // We need to remember the old angle so we can which way the integer overflowed in order to count rotations.
    const int32_t old_angle = readout.angle;

    // Calculate the new predicted_angle based on all the angle adjustments.
    readout.angle = readout.predicted_angle + angle_adjustment + (wrong_direction ? half_circle : 0);

    const bool any_angle_fix = emf_fix or saliency_detected;

    // Calculate the rotor speed as a low pass of the detected emf speed., but decay to 0 on loss of EMF certainty.
    readout.speed = ewma(
        readout.speed,
        any_angle_fix * (readout.speed + angle_adjustment),
        calibration_parameters.speed_ki
    );

    const int32_t total_angle_change = readout.angle - old_angle;

    // Check if the angle overflowed and count rotations. 
    // 
    // ! Note, we need to flag the compiler to treat integer overflow as well defined behaviour!
    readout.rotations += (total_angle_change > 0 ? 
        (readout.angle < old_angle ? +1 : 0) :
        (readout.angle > old_angle ? -1 : 0)
    );

    readout.angle_fix_counter = add_u16_sat(
        readout.angle_fix_counter, 
        any_angle_fix ? calibration_parameters.angle_detection_increment : 
        // Lose the angle fix much quicker if we have emf detection without emf_fix.
        -(emf_detected ? calibration_parameters.angle_detection_increment : calibration_parameters.angle_non_detection_decrement)
    );

    readout.state_flags = (
        (saliency_detected << saliency_detected_bit_offset) |
        (current_detected << current_detected_bit_offset) |
        (emf_fix << emf_fix_bit_offset) |
        (emf_detected << emf_detected_bit_offset) |
        (emf_angle_fix << emf_angle_fix_bit_offset)
    );

    
    // Get next command
    // ----------------

    // Check if there is a command from the main loop.
    if (drive_state_queue.read_available()) {
        auto const& drive_state = drive_state_queue.peek();

        int32_t static_angle_delta = drive_state.static_angle - readout.static_angle;

        // Rotate the current expected static current to the new angle.
        std::tie(readout.expected_static_d_current, readout.expected_static_q_current) = counter_rotate(
            readout.expected_static_d_current,
            readout.expected_static_q_current,
            get_cos(static_angle_delta),
            get_sin(static_angle_delta)
        );

        readout.duration_remaining = drive_state.duration;
        readout.motor_flags = drive_state.motor_flags;
        readout.fast_pwm = drive_state.fast_pwm;
        readout.fast_speed = drive_state.fast_speed;
        readout.fast_angle = drive_state.reset_angle ? drive_state.static_angle : readout.fast_angle;
        readout.static_pwm = drive_state.static_pwm;
        readout.static_angle = drive_state.static_angle;

        drive_state_queue.mark_read(1);

    // Otherwise check if we've finished the current command.
    } else if (not readout.duration_remaining) {
        readout.motor_flags = 0;
        readout.fast_pwm = 0;
        readout.fast_speed = 0;
        readout.static_pwm = 0;

    // Carry on with current command and countdown duration.
    } else {
        readout.duration_remaining -= 1;
    }

    // Calculate and set motor outputs!!
    // ---------------------------------

    // Drive the inductors around a circle at the specified speed.
    readout.fast_angle += static_cast<int32_t>(readout.fast_speed);

    // Compute the summed PWM values in DQ0 coordinates then transform to ABC for the actual values we put on the motor.
    const auto [motor_a, motor_b, motor_c] = triple_int_cast(abc_transform({
        readout.fast_pwm * get_cos(readout.fast_angle) + readout.static_pwm  * get_cos(readout.static_angle),
        readout.fast_pwm * get_sin(readout.fast_angle) + readout.static_pwm  * get_sin(readout.static_angle)
    }));
    
    // The outputs are in the ABC frame sum to 0, therefore some of them are negative. We need to find
    // the baseline value to set it as ground. The other values will then be relative to the ground phase.
    const int32_t motor_min = min(motor_a, motor_b, motor_c);
    

    // Calculate the compensated motor outputs.
    // 
    // First we set the 0 point, then we add the bias and dead-time compensation offsets.
    // The HIGH side MOSFETs turn on at a minimum PWM duty cycle because of the dead-time
    // protection logic on the H-bridge driver IC. We need to add this bias so our voltage
    // commands appear linear at low duty cycles. However, the dead-time is exacerbated
    // when current is driven towards the motor and aleviated when current is received
    // from the motor. Basing the compensation on the measured current turned out to be
    // too noisy, so instead we guess which PWM phase will receive current based on
    // whether they are negative in the ABC frame and partially drop the offset.
    const MotorOutputs motor_outputs = {
        motor_a - motor_min + calibration.baseline_pwm_offset + clip_to(calibration.negative_pwm_offset, 0, motor_a),
        motor_b - motor_min + calibration.baseline_pwm_offset + clip_to(calibration.negative_pwm_offset, 0, motor_b),
        motor_c - motor_min + calibration.baseline_pwm_offset + clip_to(calibration.negative_pwm_offset, 0, motor_c)
    };

    // Send the command to the timer compare registers. Set the registers close to when cycle_end_tick 
    // is set so we can properly track the value for the next cycle. There's a half cycle delay if
    // we set the output registers too late in the cycle.
    set_motor_outputs(motor_outputs);

    // Enable phases based on the motor_flags settings.
    set_motor_status(readout.motor_flags);

    // Get the tick after we've written the motor control, we need to make sure this one is within the half cycle before the pwm registers update.
    readout.cycle_output_tick = LL_TIM_GetDirection(TIM1) == LL_TIM_COUNTERDIRECTION_UP ? LL_TIM_GetCounter(TIM1) : (pwm_period - LL_TIM_GetCounter(TIM1));

    // End of cycle
    // ------------
    
    if (reset_readout_state) {
        readout = hex_mini_drive::Readout{};
        reset_readout_state = false;
    }


    // Write the latest readout to the history buffer for the main loop to read.
    readout_history_queue.write_if_available(readout);

    // Clear the ADC end of conversion flag so we're ready for the next conversion.
    LL_ADC_ClearFlag_JEOS(ADC1);
    LL_ADC_ClearFlag_JEOS(ADC2);

    // Get the tick at the very end.
    readout.cycle_end_tick = LL_TIM_GetDirection(TIM1) == LL_TIM_COUNTERDIRECTION_UP ? LL_TIM_GetCounter(TIM1) : (pwm_period - LL_TIM_GetCounter(TIM1));
}