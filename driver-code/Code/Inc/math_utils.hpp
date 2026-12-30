#pragma once

// Square a number.
#include <cstdint>
#include <tuple>
#include "stm32g4xx.h" // Includes CMSIS core intrinsics

// Safe Increment or Decrement by any step
static inline uint8_t add_u8_sat(uint8_t val, int32_t delta) {
    // Adds delta (can be positive or negative) and saturates to 8-bit unsigned (0..255)
    return (uint8_t)__USAT((int32_t)val + delta, 8);
}

static inline uint16_t add_u16_sat(uint16_t val, int32_t delta) {
    return (uint16_t)__USAT((int32_t)val + delta, 16);
}

static inline uint8_t add_u7_sat(uint8_t val, int32_t delta) {
    // Adds delta (can be positive or negative) and saturates to 7-bit unsigned (0..127)
    return (uint8_t)__USAT((int32_t)val + delta, 7);
}


static inline constexpr float ewma(float const previous, float const value, float const alpha) {
    return previous + alpha * (value - previous);
}

static inline constexpr int32_t ewma_int32(int32_t const previous, int32_t const value, float const alpha) {
    return previous + static_cast<int32_t>(alpha * (value - previous));
}

static inline constexpr float square(float x){
    return x * x;
}

// Get the smaller between two numbers.
static inline constexpr int32_t min(int32_t a, int32_t b){
    return a < b ? a : b;
}

static inline constexpr int32_t min(int32_t a, int32_t b, int32_t c){
    return min(min(a, b), c);
}

// Get the smaller between two numbers.
static inline constexpr uint32_t min(uint32_t a, uint32_t b){
    return a < b ? a : b;
}

// Get the smaller between two numbers.
static inline constexpr float min(float a, float b){
    return a < b ? a : b;
}

// Get the larger between two numbers.
static inline constexpr int32_t max(int32_t a, int32_t b){
    return a > b ? a : b;
}

// Get the larger between two numbers.
static inline constexpr uint32_t max(uint32_t a, uint32_t b){
    return a > b ? a : b;
}

// Get the larger between two numbers.
static inline constexpr float max(float a, float b){
    return a > b ? a : b;
}

static inline constexpr float max(float a, float b, float c, float d){
    return max(max(a, b), max(c, d));
}

// Clip a value between two limits; params are (low, high, value).
static inline constexpr int32_t clip_to(int32_t low, int32_t high, int32_t value){
    return min(high, max(low, value));
}

// Clip a value between two limits; params are (low, high, value).
static inline constexpr float clip_to(float const low, float const high, float const value){
    return min(high, max(low, value));
}

// Sign of x or 0 if x is 0.
static inline constexpr int32_t sign(float const x){
    const uint32_t ux = std::bit_cast<uint32_t>(x);
    const int32_t is_neg = static_cast<int32_t>(ux >> 31);
    const int32_t is_non_zero = static_cast<int32_t>(ux != 0);
    return is_non_zero | (-is_neg);
    // return (x > 0.f) - (x < 0.f);
}

// Divide x by y and round to the nearest integer.
static inline constexpr int round_div(const int x, const int y) {
    return (x + y / 2) / y;
}


// Get the absolute value of a number; somehow the std implementation is slower.
static inline constexpr int32_t faster_abs(int32_t value) {
    return value < 0 ? -value : value;
}

// Get the absolute value of a number; somehow the std implementation is slower.
static inline constexpr int16_t faster_abs(int16_t value) {
    return value < 0 ? -value : value;
}

// Get the absolute value of a number; somehow the std implementation is slower.
static inline constexpr float faster_abs(float value) {
    return value < 0.f ? -value : value;
}

struct StateVariableFilterCoefficients {
    float a1 = 0.91158667f;
    float a2 = 0.05974855f;
    float a3 = 0.00391613f;
    float k = 1.41421356f;
};

static inline StateVariableFilterCoefficients generate_coefficients(const float f_cutoff, const float f_sampling_inverse) {
    float x  = 3.14159265f * f_cutoff * f_sampling_inverse;
    float x2 = x * x;
    
    // 2-term Taylor approximation of tan(x), accurate to < 0.015% for fc < fs/10
    float g  = x * (1.0f + 0.33333334f * x2);
    
    const float k  = 1.41421356f;
    const float a1 = 1.0f / (1.0f + g * (g + k));
    const float a2 = g * a1;
    const float a3 = g * a2;
    return {a1, a2, a3, k};
}

static inline float state_variable_filter(
    const float input, 
    float & filter_1, 
    float & filter_2, 
    StateVariableFilterCoefficients const& coeffs
) {
    // 1. Subtract stored low-pass state from the new input
    const float high_pass_feedback = input - filter_2;

    // 2. Compute current band-pass and low-pass node outputs
    const float band_pass = (coeffs.a1 * filter_1) + (coeffs.a2 * high_pass_feedback);
    const float low_pass  = filter_2 + (coeffs.a2 * filter_1) + (coeffs.a3 * high_pass_feedback);

    // 3. Update the two integrator memories for the next sample tick
    filter_1 = (2.0f * band_pass) - filter_1;
    filter_2 = (2.0f * low_pass)  - filter_2;

    // 4. Return the separated outputs (no need to store these between calls)
    return low_pass;
}

static inline std::tuple<float, float> rotate(float const x, float const y, float const cos_angle, float const sin_angle){
    return {
        x * cos_angle - y * sin_angle, 
        x * sin_angle + y * cos_angle
    };
}

static inline std::tuple<float, float> counter_rotate(float const x, float const y, float const cos_angle, float const sin_angle){
    return {
        x * cos_angle + y * sin_angle,
        -x * sin_angle + y * cos_angle
    };
}