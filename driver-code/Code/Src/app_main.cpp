#include "app_main.hpp"

#include "calibration.hpp"
#include "shared_data.hpp"
#include "interrupts.hpp"
#include "io.hpp"
#include "stm32g4xx.h"
#include "usb_com.hpp"
#include "parameters_store.hpp"
#include "math_utils.hpp"
#include "constants.hpp"
#include "sine_tables.hpp"
#include "dq0_transform.hpp"

#include <cmath>
#include <cstdint>
#include <cstring>
#include <limits>
#include <memory>
#include <stm32g4xx_hal.h>
#include <stm32g4xx_ll_cordic.h>



// Main loop stats tracking
// ------------------------

// Keep track of how many readouts we see.
uint16_t last_readout_number = 0;

// A number for the main loop iterations.
uint32_t main_loop_number = 0;

// Loop number the last time we counted run time stats.
uint32_t timing_loop_number = 0;

// Readout number the last time we counted run time stats.
uint16_t timing_readout_number = 0;

// Minimum period between timing updates in milliseconds.
const uint32_t min_timing_period_millis = 2;

// Time of the last run time stats calculation.
uint32_t last_update_time_millis = 0;


// Communication buffers and connection state
// ------------------------------------------

const uint32_t partial_message_timeout_ms = 500;

hex_mini_drive::ConsistentOverheadByteStuffing<hex_mini_drive::MAX_MESSAGE_SIZE> encoder = {};

// Time of the last USB packet received; used to detect timeouts.
uint32_t last_receive_time = 0;

// Number of bytes discarded due to invalid messages.
uint32_t bytes_discarded = 0;

// Count the number of bytes sent successfully.
uint32_t bytes_sent = 0;

// Whether we should stream data continuously.
uint32_t stream_state = 0;

// Number of readouts to snapshot and send over USB.
uint32_t readouts_to_send = 0;




// Main loop control modes
// -----------------------

enum struct ControlMode : uint8_t {
  IDLE,
  DRIVE_SCHEDULE,
  SEEK_ANGLE,
  CALIBRATE,
};

ControlMode control_mode = ControlMode::DRIVE_SCHEDULE;

// Switch to idle control mode and cancel any ongoing mode.
static inline void control_mode_idle(){
  while(drive_state_queue.write_available() < 1) {/* block until space */};
  drive_state_queue.write(hex_mini_drive::DriveState{});
  control_mode = ControlMode::IDLE;
}

static inline void control_mode_drive_state(hex_mini_drive::DriveState const& drive_state) {
  while(drive_state_queue.write_available() < 1) {/* block until space */};
  drive_state_queue.write(drive_state);
  control_mode = ControlMode::DRIVE_SCHEDULE;
}

static inline void start_calibration_series() {
  // For static case we queue one command with static angle.
  if (calibration_instance.zero_speed) {
    while(drive_state_queue.write_available() < 1) {/* block until space */};

    drive_state_queue.write(hex_mini_drive::DriveState{
      .duration = calibration_parameters.instance_duration,
      .motor_flags = ENABLE_ALL_OUTPUTS,
      .fast_pwm = 0,
      .fast_speed = 0,
      .static_pwm = calibration_instance.target_pwm,
      .static_angle = calibration_instance.target_speed,
    });

  // For the fast speed case we only queue one command and carry over the fast_angle.
  } else {
    while(drive_state_queue.write_available() < 1) {/* block until space */};
  
    drive_state_queue.write(hex_mini_drive::DriveState{
      .duration = calibration_parameters.instance_duration,
      .motor_flags = ENABLE_ALL_OUTPUTS,
      .fast_pwm = calibration_instance.target_pwm,
      .fast_speed = calibration_instance.target_speed,
      .static_pwm = 0,
      .static_angle = 0,
    });
  }
}

static inline void control_mode_calibrate_chirp(hex_mini_drive::Calibration const& active_calibration){
  // Reset the instance count and tracking sums.
  calibration.resistance_count = 0;
  calibration.sum_resistance = 0;
  calibration.sum_inductance = 0;
  calibration.sum_speed = 0;
  calibration.sum_resistance_speed = 0;
  calibration.sum_square_resistance = 0;
  calibration.sum_square_speed = 0;
  calibration.saliency_count = 0;
  calibration.sum_inductance_saliency = 0;
  calibration.hysteresis_count = 0;
  calibration.sum_hysteresis_factor = 0;
  
  calibration_instance = init_calibration_instance(
    calibration_parameters.target_pwm_base, 
    calibration_parameters.speed_base,
    false
  );
  start_calibration_series();
  control_mode = ControlMode::CALIBRATE;
}

static inline void control_mode_calibrate_static(hex_mini_drive::Calibration const& active_calibration){
  calibration_instance = init_calibration_instance(
    calibration_parameters.zero_speed_pwm_base,
    0,
    true
  );
  start_calibration_series();
  control_mode = ControlMode::CALIBRATE;
}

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

// Initialization
// --------------


void app_init() {

  // Setup the CORDIC engine to compute atan2 using 32bit parameters.
  LL_CORDIC_Config(
    CORDIC, 
    LL_CORDIC_FUNCTION_PHASE,     // Calculates phase and magnitude
    LL_CORDIC_PRECISION_6CYCLES,   // Balance of precision vs execution speed
    LL_CORDIC_SCALE_0,            // Scale factor 0 (Input bounds: [-1, 1])
    LL_CORDIC_NBWRITE_2,          // Expecting 2 writes: X then Y
    LL_CORDIC_NBREAD_2,           // Yields 2 reads: Phase then Magnitude
    LL_CORDIC_INSIZE_32BITS,       // 32-bit Q1.31 fixed-point input
    LL_CORDIC_OUTSIZE_32BITS     // 32-bit Q1.31 fixed-point output
  );
  
  io_init();

  set_GREEN_LED(0xFF);

  usb_init();
}



// Communications and commands
// ---------------------------

static inline hex_mini_drive::Version make_version_object() {
  hex_mini_drive::Version result;
  std::strncpy(
    reinterpret_cast<char*>(result.data()), 
    hex_mini_drive::VERSION_STRING, hex_mini_drive::VERSION_STRING_SIZE);
  return result;
}

// Queue a message to the USB send buffer if there's enough space for it.
static inline bool queue_message(hex_mini_drive::Message const& message) {
  // Check if we have space before pushing the message on the buffer.
  // To speed up the check we will assume we write the maximum sized message.
  uint8_t * write_buffer = usb_reserve_send_pointer(hex_mini_drive::MAX_MESSAGE_SIZE);

  // Not enough space in the USB send buffer; bail out early.
  if (write_buffer == nullptr) return false;

  // Serialize the message as bytes into the encoder's buffer.
  encoder.encoding_buffer_size = hex_mini_drive::write_message(
    encoder.encoding_buffer, 
    hex_mini_drive::MAX_MESSAGE_SIZE, 
    message
  );

  // COBS encode the message and get the actual size used (it will be 0 for errors).
  const size_t write_size = encoder.encode_message(write_buffer, hex_mini_drive::MAX_MESSAGE_SIZE);

  // Tell the USB controller that we've written data to the buffer.
  usb_mark_written(write_size);

  bytes_sent += write_size;

  return true;
}

// Handle the command on the buffer; returns whether there was an error.
static inline void handle_message(hex_mini_drive::Message const& message) {

  using namespace hex_mini_drive;

  switch (message.message_code) {
    case NULL_MESSAGE_CODE:
      // No command received; ignore it.
      return;

    case GET_VERSION: {
      queue_message(hex_mini_drive::Message{
        .message_code = hex_mini_drive::MessageCode::VERSION,
        .message_data = make_version_object()
      });
      return;
    }

    case STREAM_READOUTS: {
      // Continuously stream data if duration > 0.
      stream_state = std::get<StreamReadouts>(message.message_data).stream_state;
      // We should also stop the snapshot behaviour.
      readouts_to_send = 0;
      return;
    }

    case GET_READOUTS_SNAPSHOT: {
      // Get the number of readouts to snapshot and send over USB.
      readouts_to_send = min(
        hex_mini_drive::HISTORY_SIZE, 
        std::get<StreamReadouts>(message.message_data).stream_state
      );
      // We should also stop the continuous streaming behaviour.
      stream_state = false;
      return;
    }

    case GET_INFO: {
      queue_message(hex_mini_drive::Message{
        .message_code = hex_mini_drive::MessageCode::INFO,
        .message_data = info
      });
      return;
    }

    case SET_STATE_OFF: {
      control_mode_idle();
      return;
    }

    case SET_STATE_FREEWHEEL: {
      control_mode_drive_state(freewheel_drive_state);
      return;
    }

    case SET_DRIVE_STATE: {
      control_mode_drive_state(std::get<DriveState>(message.message_data));
      return;
    }

    case SET_STATE_DRIVE_6_SECTOR: {
      // set_motor_command(DriveState{ 
      //   .mode = DriverMode::DRIVE_6_SECTOR, 
      //   .duration = std::get<BasicDriveCommand>(message.message_data).duration, 
      //   .active_pwm = std::get<BasicDriveCommand>(message.message_data).pwm_value * control_parameters.motor_direction,
      // });
      return;
    }

    case SET_STATE_SEEK_ANGLE: {
      // set_motor_command(DriveState{
      //   .mode = DriverMode::SEEK_ANGLE, 
      //   .duration = std::get<SetStateSeekAngle>(message.message_data).duration,
      //   .speed_target = std::get<SetStateSeekAngle>(message.message_data).target_speed * control_parameters.motor_direction,
      //   .target = std::get<SetStateSeekAngle>(message.message_data).target_current * control_parameters.motor_direction,
      //   .seek_angle = SeekAngle{
      //     .target_angle = std::get<SetStateSeekAngle>(message.message_data).target_angle * control_parameters.motor_direction,
      //     .target_rotation = std::get<SetStateSeekAngle>(message.message_data).target_rotation * control_parameters.motor_direction,
      //   }
      // });
      return;
    }

    case GET_CALIBRATION:
      queue_message(hex_mini_drive::Message{
        .message_code = hex_mini_drive::MessageCode::CALIBRATION,
        .message_data = calibration
      });
      return;

    case SET_CALIBRATION:
      calibration = std::get<Calibration>(message.message_data);
      queue_message(hex_mini_drive::Message{
        .message_code = hex_mini_drive::MessageCode::CALIBRATION,
        .message_data = calibration
      });
      return;
        
    case RESET_CALIBRATION:
      // Reset the current factors to the default values.
      calibration = default_calibration;
      queue_message(hex_mini_drive::Message{
        .message_code = hex_mini_drive::MessageCode::CALIBRATION,
        .message_data = calibration
      });
      return;


    case GET_CALIBRATION_PARAMETERS:
      queue_message(hex_mini_drive::Message{
        .message_code = hex_mini_drive::MessageCode::CALIBRATION_PARAMETERS,
        .message_data = calibration_parameters
      });
      return;
    
    case SET_CALIBRATION_PARAMETERS:
      calibration_parameters = std::get<CalibrationParameters>(message.message_data);
      queue_message(hex_mini_drive::Message{
        .message_code = hex_mini_drive::MessageCode::CALIBRATION_PARAMETERS,
        .message_data = calibration_parameters
      });
      return;
    
    case RESET_CALIBRATION_PARAMETERS:
      calibration_parameters = default_calibration_parameters;
      queue_message(hex_mini_drive::Message{
        .message_code = hex_mini_drive::MessageCode::CALIBRATION_PARAMETERS,
        .message_data = calibration_parameters
      });
      return;

    case GET_CONTROL_PARAMETERS:
      queue_message(hex_mini_drive::Message{
        .message_code = hex_mini_drive::MessageCode::CONTROL_PARAMETERS,
        .message_data = control_parameters
      });
      return;

    case SET_CONTROL_PARAMETERS:
      control_parameters = std::get<ControlParameters>(message.message_data);
      queue_message(hex_mini_drive::Message{
        .message_code = hex_mini_drive::MessageCode::CONTROL_PARAMETERS,
        .message_data = control_parameters
      });
      return;

    case RESET_CONTROL_PARAMETERS:
      control_parameters = default_control_parameters;
      queue_message(hex_mini_drive::Message{
        .message_code = hex_mini_drive::MessageCode::CONTROL_PARAMETERS,
        .message_data = control_parameters
      });
      return;

    case SAVE_SETTINGS_TO_FLASH:
      save_settings_to_flash(calibration, calibration_parameters, control_parameters);

      calibration = get_calibration();
      control_parameters = get_control_parameters();
      
      queue_message(hex_mini_drive::Message{
        .message_code = hex_mini_drive::MessageCode::SETTINGS_SAVED_TO_FLASH,
        .message_data = {}
      });
      return;

    
    case RUN_CALIBRATION_CHIRP: {
      control_mode_calibrate_chirp(calibration);
      return;
    }

    case RUN_CALIBRATION_STATIC: {
      // Run calibration routine initialized with the currently active calibration parameters.
      control_mode_calibrate_static(calibration);
      return;
    }

    // We shouldn't receive these messages; the driver only sends them.
    case VERSION:
    case SETTINGS_SAVED_TO_FLASH:
    case CALIBRATION:
    case CALIBRATION_INSTANCE:
    case CALIBRATION_PARAMETERS:
    case CONTROL_PARAMETERS:
    case READOUT:
    case INFO:
    case UNIT_TEST_OUTPUT:
      return;
  }
}

// Called when the calibration function indicates an end.
static inline void finish_calibration_series(){
  queue_message(hex_mini_drive::Message{
    .message_code = hex_mini_drive::MessageCode::CALIBRATION_INSTANCE,
    .message_data = calibration_instance
  });

  if (calibration_instance.zero_speed){
    calibration_instance.target_pwm += 1;
    // Finish calibration mode and return to idle when we have scanned through all target PWM values.
    if (calibration_instance.target_pwm > calibration_parameters.zero_speed_pwm_max) {
      // Now we must rotate around the circle and drive from pwm 1 again.
      calibration_instance.target_pwm = calibration_parameters.zero_speed_pwm_base;
      calibration_instance.target_speed += static_cast<int32_t>(calibration_parameters.zero_speed_angle_increment);
      // We must've rotated all the way around if we end up within the first angle increment, including back at 0.
      if ((calibration_instance.target_speed >= 0) and (calibration_instance.target_speed < calibration_parameters.zero_speed_angle_increment)){
        return control_mode_idle();
      }
    }
  } else {
    // Store the running average of calibration instance to the main calibration store.
    if (calibration_instance.stable and calibration_instance.resistance_excited) {
      const float abs_speed_radians_per_second = faster_abs(calibration_instance.target_speed * speed_units_to_radians_per_second);

      calibration.resistance_count += 1;
      calibration.sum_resistance += calibration_instance.ac_resistance;
      calibration.sum_inductance += calibration_instance.inductance;
      calibration.sum_speed += abs_speed_radians_per_second;
      calibration.sum_resistance_speed += calibration_instance.ac_resistance * abs_speed_radians_per_second;
      calibration.sum_square_resistance += square(calibration_instance.ac_resistance);
      calibration.sum_square_speed += square(abs_speed_radians_per_second);

      const float slope_nominator = calibration.resistance_count * calibration.sum_resistance_speed - calibration.sum_resistance * calibration.sum_speed;
      const float slope_denominator = calibration.resistance_count * calibration.sum_square_speed - square(calibration.sum_speed);

      if (slope_denominator > std::numeric_limits<float>::epsilon()) {
        const float eddy_resistance_factor = slope_nominator / slope_denominator;
        calibration.eddy_resistance_factor = clip_to(minimum_eddy_resistance_factor, maximum_eddy_resistance_factor, eddy_resistance_factor);
        const float base_resistance = (calibration.sum_resistance - eddy_resistance_factor * calibration.sum_speed) / static_cast<float>(calibration.resistance_count);
        calibration.base_resistance = clip_to(minimum_resistance, maximum_resistance, base_resistance);
      }
      const float inductance = calibration.sum_inductance / static_cast<float>(calibration.resistance_count);
      calibration.inductance = clip_to(minimum_inductance, maximum_inductance, inductance);

      if ((calibration.inductance > 0.0f) and (calibration.base_resistance > 0.0f)) {
        calibration.expected_ki = 1.0f - std::exp(-calibration.base_resistance * seconds_per_pwm / calibration.inductance);
        calibration.base_resistance_inverse = 1.0f / calibration.base_resistance;
      }
    }

    if (calibration_instance.stable and calibration_instance.inductance_excited) {
      calibration.saliency_count += 1;
      calibration.sum_inductance_saliency += calibration_instance.inductance_saliency;
      calibration.inductance_saliency = calibration.sum_inductance_saliency / static_cast<float>(calibration.saliency_count);
    }
    if (calibration_instance.stable and calibration_instance.hysteresis_excited) {
      calibration.hysteresis_count += 1;
      calibration.sum_hysteresis_factor += calibration_instance.hysteresis_factor;
      calibration.hysteresis_factor = calibration.sum_hysteresis_factor / static_cast<float>(calibration.hysteresis_count);
    }

    // Multiply speed so we go through a whole octave scale.
    calibration_instance.target_speed *= calibration_parameters.speed_multiplier;

    if (faster_abs(calibration_instance.target_speed) > calibration_parameters.speed_max) {
      // Increment target pwm if we reach the end of the speed scanning.
      calibration_instance.target_speed = calibration_parameters.speed_base;
      calibration_instance.target_pwm += calibration_parameters.target_pwm_increment;

      // Finish calibration mode and return to idle when we have scanned through all target PWM values.
      if (calibration_instance.target_pwm > calibration_parameters.target_pwm_max) {
        return control_mode_idle();
      }
    }
  }

  calibration_instance = init_calibration_instance(
    calibration_instance.target_pwm, 
    calibration_instance.target_speed,
    calibration_instance.zero_speed
  );

  start_calibration_series();
}

static inline void process_readout(hex_mini_drive::Readout const& readout) {
  // Count if we skip any readouts.
  // const uint16_t readouts_since_last_tick = (readout_number_base + readout.readout_number - last_readout_number) % readout_number_base;

  last_readout_number = readout.readout_number;

  // Check if the readout values are valid.
  if(not (
    std::isfinite(readout.emf_current_magnitude) and
    std::isfinite(readout.correction_fast_d_current) and
    std::isfinite(readout.correction_fast_q_current) and
    std::isfinite(readout.n1fast_current_magnitude) and
    std::isfinite(readout.p2fast_current_magnitude)
  )) {
    reset_readout_state = true;
    control_mode_idle();
    return;
  }

  // Limits!
  // -------

  // Calculate slowly varying averages of the current. This is resistive power and represents
  // the energy dissipated in the motor coils which should be proportional to temperature rise.
  info.continuous_current = ewma(
    info.continuous_current,
    readout.average_current,
    control_parameters.continuous_current_ki
  );


  // Safety Limits
  // -------------

  // The MOSFETs won't be working correctly if the driver doesn't have enough voltage.
  const bool undervoltage = readout.vcc_voltage < control_parameters.vcc_undervoltage;

  // Our current sensors can't read over the max current limit.
  const bool overcurrent = readout.average_current > max_drive_current;

  // Our motor is likely overheating if the slowly averaging current reaches this point.
  const bool overheating = info.continuous_current > control_parameters.max_continuous_current;
  
  // Switch to idle mode if the limit is hit, it's the job of the control mode to prepare before
  // the limit is overcome. But once it's hit we full emergency stop.
  if (undervoltage or overcurrent or overheating) control_mode_idle();
  
  // Calibration calculations
  // ------------------------

  const bool calibration_stable = calibrate_from_readout(readout);

  const bool emf_fix = readout.state_flags & emf_fix_bit_mask;

  // EMF will invalidate the zero current readings, we want to wait for a certain
  // amount of time on idle with no emf fix to stabilize zero current readings before
  // updating the main calibration store.
  if (emf_fix or undervoltage) {
    calibration_instance.idle_count = 0;
  } else if (calibration_instance.idle_count > 4096) {
    calibration_instance.idle_count = 0;
    calibration.u_current_zero = calibration_instance.u_current_zero;
    calibration.v_current_zero = calibration_instance.v_current_zero;
    calibration.w_current_zero = calibration_instance.w_current_zero;
    if (stream_state) {
      queue_message(hex_mini_drive::Message{
        .message_code = hex_mini_drive::MessageCode::CALIBRATION,
        .message_data = calibration
      });
    }
  }

  // Update control
  // --------------

  const bool is_idle = not readout.duration_remaining and not drive_state_queue.read_available();

  // Keep track of the control mode and send drive_state commands to the interrupt loop if required.
  switch(control_mode) {
    // Do nothing while in IDLE mode.
    case ControlMode::IDLE: {
      break;
    }
    
    // Switch back to idle when the drive schedule has completed.
    case ControlMode::DRIVE_SCHEDULE: {
      if (is_idle) control_mode = ControlMode::IDLE;
      break;
    }
    // Seek a particular position.
    case ControlMode::SEEK_ANGLE: {
      // TODO: implement
      break;
    }
    // Run calibration routine.
    case ControlMode::CALIBRATE: {
      if (calibration_stable or (is_idle and calibration_instance.count != 0)) finish_calibration_series();
      break;
    }
  }

  // Readout processed.
}


static inline void runtime_info_update(uint32_t milliseconds_time){
  // Run time stats
  // --------------

  // Count loop iterations.
  main_loop_number += 1;

  const uint32_t duration_since_timing_update = milliseconds_time - last_update_time_millis;
  if (duration_since_timing_update > min_timing_period_millis) {
    last_update_time_millis = milliseconds_time;
    
    float seconds = duration_since_timing_update / 1000.f;

    info.main_loop_rate = ewma(
      info.main_loop_rate,
      (main_loop_number - timing_loop_number) / seconds,
      0.1f
    );
    info.adc_update_rate = ewma(
      info.adc_update_rate,
      ((readout_number_base + last_readout_number - timing_readout_number) % readout_number_base) / seconds,
      0.1f
    );

    timing_loop_number = main_loop_number;
    timing_readout_number = last_readout_number;

    if (stream_state) {
      queue_message(hex_mini_drive::Message{
        .message_code = hex_mini_drive::MessageCode::INFO,
        .message_data = info
      });
    }
  }
}

// Main app loop
// -------------

void app_tick() {
  // Get the current time in milliseconds.
  const uint32_t milliseconds_time = HAL_GetTick();
  
  // Update timing information.
  runtime_info_update(milliseconds_time);

  // Slow sensor updates
  // -------------------



  // Comms update
  // ------------

  usb_update();

  // It's been too long since we have received anything, discard any partial message.
  if (milliseconds_time - last_receive_time > partial_message_timeout_ms) {
    encoder.decode_reset();
  }

  size_t rx_size = usb_read_available();
  
  if (rx_size > 0) {
    // We have data to read! Let's read up to the first message, or first error, or store the partial chunk.
    const uint8_t * rx_buffer = usb_get_read_pointer();

    // Read part of the message.
    size_t rx_decoded_size = encoder.decode_chunk(rx_buffer, rx_size);
    // And mark how much we've read to free up space in the usb buffer.
    usb_mark_read(rx_decoded_size);
    
    if (encoder.decode_ready()) {
      // Handle a message if the decoder is ready (we received the appropriately null terminated COBS encoded message).
      hex_mini_drive::Message message;
      if(hex_mini_drive::read_message(message, encoder.decoding_buffer, encoder.decoding_buffer_size)){
        // We have a valid message; handle it.
        handle_message(message);
      } else {
        // Invalid message; ignore it.
        bytes_discarded += rx_decoded_size;
      }
      // We've handled the message, now we can free the encoder for the next message.
      encoder.decode_reset();

    } else if (encoder.decode_empty()){
      
      // The decoder is empty; but we've received data... Either we decoded 0 bytes, in which case the
      // op below doesn't do anything. Or we've decoded some bytes but wrote nothing out because there was an error.
      bytes_discarded += rx_decoded_size;
    }

    // Mark that we've received data at this time; we'll use this to timeout partial messages.
    last_receive_time = milliseconds_time;
  }


  // Readout post-processing and streaming
  // -------------------------------------

  const size_t readouts_available = readout_history_queue.read_available();

  info.average_buffer_fill_rate += (readouts_available - info.average_buffer_fill_rate) * 0.1f;


  // TODO: Adjust readout?
  // --------------
  // Adjust readout to reflect the direction and offset settings from the user.


  if (readouts_to_send) {
    // We need to keep consecutive readouts in memory while we send them out.

    for (size_t i = 0; i < readouts_to_send; i++) {
      auto const& readout = readout_history_queue.peek();

      if (queue_message(hex_mini_drive::Message{
        .message_code = hex_mini_drive::MessageCode::READOUT,
        .message_data = readout
      })) {
        readouts_to_send -= 1;
        readout_history_queue.mark_read(1);
      } else if (readouts_available == hex_mini_drive::HISTORY_SIZE and i == 0){
        // Post process for the safety limits, but otherwise skip sending despite the request.
        process_readout(readout);
        readout_history_queue.mark_read(1);
      } else {
        // Stop processing readouts until we send all requested ones.
        break;
      }
    }
  } else if (readouts_available) {
    // Otherwise, we only need to process the latest readout.
    
    auto const& readout = readout_history_queue.peek_at_offset(readouts_available - 1);

    if (stream_state) {
      // Also queue up info with each readout.
      queue_message(hex_mini_drive::Message{
        .message_code = hex_mini_drive::MessageCode::READOUT,
        .message_data = readout
      });

      if (control_mode == ControlMode::CALIBRATE) {
        queue_message(hex_mini_drive::Message{
          .message_code = hex_mini_drive::MessageCode::CALIBRATION_INSTANCE,
          .message_data = calibration_instance
        });
      }
    }

    // Post process for calibration, safety limits and advanced control.
    process_readout(readout);

    // Mark all readouts as read after only processing the latest.
    readout_history_queue.mark_read(readouts_available);
  }
}



// TODO: Reimplement the advanced motor control algorithms in the main loop.
// -------------------------------------------------------------------------

// static inline MotorOutputs update_motor_seek_angle(
//     DriveState & drive_state,
//     hex_mini_drive::FullReadout const& readout
// ){
//     // The derivative of the error is negative the angular speed.
//     const float position_error_derivative = -readout.angular_speed;
    
//     // Get the error between the target angle and the current angle; predicted to
//     // a future position determined by prediction parameter.
//     const float rotations_error = drive_state.seek_angle.target_rotation - readout.rotations;

//     // Cap to the maximum seek error which is set to 2x the maximum control output so
//     // that the position term can overcome the derivative term. The cap is applied
//     // here so we can use the position_error for the integral term as well.
//     const float position_error = clip_to(
//         -max_seek_position_control, 
//         +max_seek_position_control, 
//         rotations_error * max_seek_rotations_error_inverse
//     );

//     // Proportional term with respect to the maximum position error (control maxes out at greater errors).
//     const float proportional = control_parameters.seek_kp * position_error;
        
//     // Derivative term with respect to the reference speed.
//     const float derivative = clip_to(
//         -max_seek_derivative_control, 
//         +max_seek_derivative_control,
//         control_parameters.seek_kd * position_error_derivative
//     );

    
//     // Calculate the new integral term using the predicted position error (to minimize oscillations).
//     // 
//     // Note that we don't update the integral term just yet, we will update it if the output isn't saturated.
//     const float integral = clip_to(
//         -max_seek_integral_control, 
//         +max_seek_integral_control,
//         drive_state.seek_integral + control_parameters.seek_ki * position_error
//     );

//     // Update the output of the Proportional Integral Derivative (PID) control.
//     float output = (proportional + integral + derivative);
    
//     // Only accumulate the integral if the output isn't saturated.

//     if (output > +1.0) {
//         // Decay the integral if we are saturating the output.
//         drive_state.seek_integral -= drive_state.seek_integral * seek_integral_decay_fraction;
//         // Maximum output.
//         output = +1.0;
//     } else if (output < -1.0) {
//         // Decay the integral if we are saturating the output negatively.
//         drive_state.seek_integral -= drive_state.seek_integral * seek_integral_decay_fraction;
//         // Minimum output.
//         output = -1.0;
//     } else {
//         // Output is not saturated, we can update the integral either direction.
//         drive_state.seek_integral = integral;
//     }

//     drive_state.current_target = output * drive_state.target;
//     drive_state.speed_target = sign(drive_state.current_target) * faster_abs(drive_state.speed_target);

//     return update_motor_torque_speed(drive_state, readout);
// }

// // Calculate the power use
// // -----------------------

// // Resistive power is the power dissipated in the motor coils and MOSFETs.
// // TODO: recalculate...
// const float resistive_power = 0 * dq0_voltage_mul_current_to_power;

// // EMF power is the power transferred into the rotor movement, driving the motor.
// const float emf_power = 0 * dq0_voltage_mul_current_to_power;

// // The total power is the power used from the battery. It will be positive when driving
// // the motor, meaning that we drain the battery. If this is negative it means we are charging
// // the battery by slowing down the motor (regenerative breaking).
// // 
// // The balance of all powers must be zero assuming no other source or sink of power. Thus
// // we can compute the total power from the others; mostly determined by EMF. The resistive
// // power is quite reliable and inductive_power is usually small (and sums to 0) but is 
// // very noisy so we will omit it.
// const float total_power = resistive_power + emf_power;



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
//     active_angle += static_cast<int32_t>(readout.rotor_speed + (
//         (target_angle_offset - current_angle_offset + half_circle) * 
//         control_parameters.lead_angle_control_ki
//     ));
// }


// TODO: now we can do this in main loop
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
