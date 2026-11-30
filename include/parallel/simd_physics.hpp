#pragma once

#include "vehicles/idm_mobil.hpp"
#include <vector>
#include <cstddef>

namespace traffic {

/**
 * @brief High-performance SIMD-vectorized physics computation (AVX2 with scalar fallback)
 */
class SIMDPhysics {
public:
    /// Check if AVX2 instructions are enabled at compile-time and runtime
    static bool isAVX2Supported();

    /**
     * @brief Batch compute IDM longitudinal accelerations for N vehicles concurrently
     * 
     * Uses AVX2 256-bit registers (processing 4 double-precision floats per instruction)
     * with an automatic scalar fallback for tail elements or non-AVX2 hardware.
     */
    static void computeIDMBatch(
        const double* __restrict speeds,
        const double* __restrict lead_speeds,
        const double* __restrict gaps,
        const int* __restrict has_leaders,
        double* __restrict accelerations,
        std::size_t count,
        const IDMParameters& params
    );

    /**
     * @brief Reference scalar batch compute for correctness verification and performance baseline
     */
    static void computeIDMBatchScalar(
        const double* __restrict speeds,
        const double* __restrict lead_speeds,
        const double* __restrict gaps,
        const int* __restrict has_leaders,
        double* __restrict accelerations,
        std::size_t count,
        const IDMParameters& params
    );
};

} // namespace traffic
