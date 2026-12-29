#pragma once

#include <bit>
#include <tuple>

#include <stm32g4xx_ll_cordic.h>

static inline void set_cordic(int32_t const x, int32_t const y){
  LL_CORDIC_WriteData(CORDIC, std::bit_cast<uint32_t>(x));
  LL_CORDIC_WriteData(CORDIC, std::bit_cast<uint32_t>(y));
}

static inline std::tuple<int32_t, int32_t> get_cordic(){
  return {
    std::bit_cast<int32_t>(LL_CORDIC_ReadData(CORDIC)),
    std::bit_cast<int32_t>(LL_CORDIC_ReadData(CORDIC))
  };
}

static inline void setup_cordic(){
  // Setup the CORDIC engine to compute atan2 using 32bit parameters.
  LL_CORDIC_Config(
    CORDIC, 
    LL_CORDIC_FUNCTION_PHASE,     // Calculates phase and magnitude
    LL_CORDIC_PRECISION_15CYCLES,   // Balance of precision vs execution speed
    LL_CORDIC_SCALE_0,            // Scale factor 0 (Input bounds: [-1, 1])
    LL_CORDIC_NBWRITE_2,          // Expecting 2 writes: X then Y
    LL_CORDIC_NBREAD_2,           // Yields 2 reads: Phase then Magnitude
    LL_CORDIC_INSIZE_32BITS,       // 32-bit Q1.31 fixed-point input
    LL_CORDIC_OUTSIZE_32BITS     // 32-bit Q1.31 fixed-point output
  );
}