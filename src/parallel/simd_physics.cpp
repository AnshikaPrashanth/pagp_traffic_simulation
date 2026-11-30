#include "parallel/simd_physics.hpp"
#include <cmath>
#include <algorithm>
#if defined(_MSC_VER)
#include <intrin.h>
#endif

#if defined(__AVX2__) || defined(_M_AMD64) || defined(_M_X64)
#include <immintrin.h>
#define HAS_X86_INTRINSICS 1
#endif

namespace traffic {

bool SIMDPhysics::isAVX2Supported() {
#if defined(HAS_X86_INTRINSICS)
    #if defined(_MSC_VER)
    int regs[4]{};
    __cpuid(regs, 1);
    const bool avx = (regs[2] & (1 << 28)) != 0;
    const bool osxsave = (regs[2] & (1 << 27)) != 0;
    if (!avx || !osxsave) return false;
    if ((_xgetbv(0) & 0x6) != 0x6) return false;
    __cpuidex(regs, 7, 0);
    return (regs[1] & (1 << 5)) != 0;
    #elif defined(__GNUC__) || defined(__clang__)
    return __builtin_cpu_supports("avx2");
    #else
    return false;
    #endif
#else
    return false;
#endif
}

void SIMDPhysics::computeIDMBatchScalar(
    const double* __restrict speeds,
    const double* __restrict lead_speeds,
    const double* __restrict gaps,
    const int* __restrict has_leaders,
    double* __restrict accelerations,
    std::size_t count,
    const IDMParameters& params) {

    for (std::size_t i = 0; i < count; ++i) {
        accelerations[i] = MicroscopicPhysics::computeIDM(
            speeds[i], lead_speeds[i], gaps[i], has_leaders[i] != 0, params);
    }
}

void SIMDPhysics::computeIDMBatch(
    const double* __restrict speeds,
    const double* __restrict lead_speeds,
    const double* __restrict gaps,
    const int* __restrict has_leaders,
    double* __restrict accelerations,
    std::size_t count,
    const IDMParameters& params) {

    std::size_t i = 0;

#if defined(HAS_X86_INTRINSICS)
    if (isAVX2Supported()) {
    const __m256d v0 = _mm256_set1_pd(std::max(0.1, params.desired_speed));
    const __m256d a_max = _mm256_set1_pd(params.max_acceleration);
    const __m256d s0 = _mm256_set1_pd(params.min_distance);
    const __m256d T = _mm256_set1_pd(params.time_headway);
    const __m256d ones = _mm256_set1_pd(1.0);
    const __m256d zeros = _mm256_set1_pd(0.0);
    const __m256d max_brake = _mm256_set1_pd(-params.max_braking);
    const double denom_val = 2.0 * std::sqrt(std::max(0.1, params.max_acceleration * params.comfortable_decel));
    const __m256d two_sqrt_ab = _mm256_set1_pd(denom_val);

    // Process 4 doubles per vector instruction
    for (; i + 4 <= count; i += 4) {
        __m256d v = _mm256_max_pd(zeros, _mm256_loadu_pd(speeds + i));
        __m256d v_lead = _mm256_loadu_pd(lead_speeds + i);
        __m256d gap = _mm256_max_pd(_mm256_set1_pd(0.1), _mm256_loadu_pd(gaps + i));

        // Free flow term: 1 - (v / v0)^4 = 1 - ((v/v0)^2)^2
        __m256d v_ratio = _mm256_div_pd(v, v0);
        __m256d v_ratio2 = _mm256_mul_pd(v_ratio, v_ratio);
        __m256d v_ratio4 = _mm256_mul_pd(v_ratio2, v_ratio2);
        __m256d free_term = _mm256_sub_pd(ones, v_ratio4);

        // Interaction term: s* = s0 + v*T + max(0, (v * delta_v) / (2 * sqrt(ab)))
        __m256d delta_v = _mm256_sub_pd(v, v_lead);
        __m256d dyn_term = _mm256_max_pd(zeros, _mm256_div_pd(_mm256_mul_pd(v, delta_v), two_sqrt_ab));
        __m256d s_star = _mm256_add_pd(_mm256_add_pd(s0, _mm256_mul_pd(v, T)), dyn_term);

        // (s* / gap)^2
        __m256d s_ratio = _mm256_div_pd(s_star, gap);
        __m256d s_ratio2 = _mm256_mul_pd(s_ratio, s_ratio);

        // Mask by has_leaders[i..i+3]
        double has_lead_buf[4];
        for (int k = 0; k < 4; ++k) {
            has_lead_buf[k] = (has_leaders[i + k] != 0) ? 1.0 : 0.0;
        }
        __m256d lead_mask = _mm256_loadu_pd(has_lead_buf);
        __m256d interaction_term = _mm256_mul_pd(lead_mask, s_ratio2);

        // accel = a_max * (free_term - interaction_term)
        __m256d accel = _mm256_mul_pd(a_max, _mm256_sub_pd(free_term, interaction_term));

        // Clamp between -max_braking and a_max
        accel = _mm256_max_pd(max_brake, _mm256_min_pd(a_max, accel));

        _mm256_storeu_pd(accelerations + i, accel);
    }
    }
#endif

    // Scalar fallback for remaining tail elements
    for (; i < count; ++i) {
        accelerations[i] = MicroscopicPhysics::computeIDM(
            speeds[i], lead_speeds[i], gaps[i], has_leaders[i] != 0, params);
    }
}

} // namespace traffic
