#pragma once

#include <cmath>
#include <cstddef>
#include <string>
#include <vector>

namespace pi_common
{

/**
 * @brief Verify that every measured joint angle is finite and within tolerance [rad]
 *        of the expected pose before handing over control to an RL policy.
 */
inline bool nearPose(const std::vector<double>& measured,
                     const std::vector<double>& expected,
                     double toleranceRad = 0.35,
                     int* worstIdxOut = nullptr,
                     double* worstDiffOut = nullptr)
{
    if (measured.size() != expected.size() || measured.empty()) return false;
    int worstIdx = 0;
    double worstDiff = 0.0;
    bool ok = true;
    for (size_t i = 0; i < measured.size(); ++i)
    {
        if (!std::isfinite(measured[i]) || !std::isfinite(expected[i]))
        {
            if (worstIdxOut) *worstIdxOut = static_cast<int>(i);
            if (worstDiffOut) *worstDiffOut = NAN;
            return false;
        }
        const double diff = std::abs(measured[i] - expected[i]);
        if (diff > worstDiff)
        {
            worstDiff = diff;
            worstIdx = static_cast<int>(i);
        }
        if (diff > toleranceRad) ok = false;
    }
    if (worstIdxOut) *worstIdxOut = worstIdx;
    if (worstDiffOut) *worstDiffOut = worstDiff;
    return ok;
}

/**
 * @brief Verify that indexMap is a duplicate-free injection into [0, upperBound).
 */
inline bool validateUniqueIndices(const std::vector<int>& indexMap,
                                  size_t upperBound,
                                  std::string* errOut = nullptr)
{
    if (indexMap.empty() || upperBound < indexMap.size())
    {
        if (errOut) *errOut = "Index map size exceeds available slots";
        return false;
    }
    std::vector<bool> seen(upperBound, false);
    for (size_t i = 0; i < indexMap.size(); ++i)
    {
        const int idx = indexMap[i];
        if (idx < 0 || static_cast<size_t>(idx) >= upperBound)
        {
            if (errOut)
            {
                *errOut = "Index[" + std::to_string(i) + "]=" + std::to_string(idx) +
                          " out of range [0, " + std::to_string(upperBound) + ")";
            }
            return false;
        }
        if (seen[static_cast<size_t>(idx)])
        {
            if (errOut)
            {
                *errOut = "Duplicate index " + std::to_string(idx) + " at position " + std::to_string(i);
            }
            return false;
        }
        seen[static_cast<size_t>(idx)] = true;
    }
    return true;
}

} // namespace pi_common
