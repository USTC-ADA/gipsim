#ifndef COMMON_MOMENT_ACCUMULATOR_HPP
#define COMMON_MOMENT_ACCUMULATOR_HPP

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <type_traits>

namespace common {

template <size_t MaxOrder, typename T = uint64_t> class MomentAccumulator;

template <size_t MaxOrder, typename T>
requires std::is_integral_v<T>
class MomentAccumulator<MaxOrder, T> {
private:
    std::array<T, MaxOrder + 1> moments_{};

public:
    void reset() { std::ranges::fill(moments_, T{}); }

    void add_sample(T value) {
        T power = 1;

        for (auto & moment : moments_) {
            moment += power;
            power *= value;
        }
    }
    void add_sample()
    requires (MaxOrder == 0)
    {
        moments_[0]++;
    }

    template <size_t Order>
    requires (Order <= MaxOrder)
    T raw_moment() const {
        return moments_[Order];
    }

    T count() const { return moments_[0]; }

    double mean() const
    requires (MaxOrder >= 1)
    {
        double n = double(moments_[0]);
        double m1 = double(moments_[1]) / n;
        return m1;
    }

    double variance() const
    requires (MaxOrder >= 2)
    {
        double n = double(moments_[0]);
        double m1 = double(moments_[1]) / n;
        double m2 = double(moments_[2]) / n;
        return m2 - m1 * m1;
    }

    double skewness() const
    requires (MaxOrder >= 3)
    {
        double n = double(moments_[0]);
        double m1 = double(moments_[1]) / n;
        double m2 = double(moments_[2]) / n;
        double m3 = double(moments_[3]) / n;

        double mu2 = m2 - m1 * m1;
        double mu3 = m3 - 3 * m1 * m2 + 2 * m1 * m1 * m1;

        return mu3 / std::pow(mu2, 1.5);
    }

    double kurtosis() const
    requires (MaxOrder >= 4)
    {
        double n = double(moments_[0]);
        double m1 = double(moments_[1]) / n;
        double m2 = double(moments_[2]) / n;
        double m3 = double(moments_[3]) / n;
        double m4 = double(moments_[4]) / n;

        double mu2 = m2 - m1 * m1;
        double mu4 = m4 - 4 * m1 * m3 + 6 * m1 * m1 * m2 - 3 * m1 * m1 * m1 * m1;

        return mu4 / (mu2 * mu2);
    }

    MomentAccumulator & operator+=(const MomentAccumulator & other) {
        for (size_t i = 0; i <= MaxOrder; ++i) { moments_[i] += other.moments_[i]; }
        return *this;
    }

    friend MomentAccumulator operator+(MomentAccumulator lhs, const MomentAccumulator & rhs) {
        lhs += rhs;
        return lhs;
    }
};

template <size_t MaxOrder, typename T>
requires std::is_floating_point_v<T>
class MomentAccumulator<MaxOrder, T> {
private:
    std::array<T, MaxOrder + 1> moments_{};
    std::array<T, MaxOrder + 1> compensations_{};

public:
    void reset() {
        std::ranges::fill(moments_, T{});
        std::ranges::fill(compensations_, T{});
    }

    void add_sample(T value) {
        T power = 1;

        for (size_t i = 0; i <= MaxOrder; ++i) {
            T y = power + compensations_[i];
            T tmp = moments_[i] + y;
            compensations_[i] = y - (tmp - moments_[i]);
            moments_[i] = tmp;

            power *= value;
        }
    }

    template <size_t Order>
    requires (Order <= MaxOrder)
    T raw_moment() const {
        return moments_[Order];
    }

    T count() const { return moments_[0]; }

    double mean() const
    requires (MaxOrder >= 1)
    {
        double n = double(moments_[0]);
        double m1 = double(moments_[1]) / n;
        return m1;
    }

    double variance() const
    requires (MaxOrder >= 2)
    {
        double n = double(moments_[0]);
        double m1 = double(moments_[1]) / n;
        double m2 = double(moments_[2]) / n;
        return m2 - m1 * m1;
    }

    double skewness() const
    requires (MaxOrder >= 3)
    {
        double n = double(moments_[0]);
        double m1 = double(moments_[1]) / n;
        double m2 = double(moments_[2]) / n;
        double m3 = double(moments_[3]) / n;

        double mu2 = m2 - m1 * m1;
        double mu3 = m3 - 3 * m1 * m2 + 2 * m1 * m1 * m1;

        return mu3 / std::pow(mu2, 1.5);
    }

    double kurtosis() const
    requires (MaxOrder >= 4)
    {
        double n = double(moments_[0]);
        double m1 = double(moments_[1]) / n;
        double m2 = double(moments_[2]) / n;
        double m3 = double(moments_[3]) / n;
        double m4 = double(moments_[4]) / n;

        double mu2 = m2 - m1 * m1;
        double mu4 = m4 - 4 * m1 * m3 + 6 * m1 * m1 * m2 - 3 * m1 * m1 * m1 * m1;

        return mu4 / (mu2 * mu2);
    }

    MomentAccumulator & operator+=(const MomentAccumulator & other) {
        for (size_t i = 0; i <= MaxOrder; ++i) {
            moments_[i] += other.moments_[i];
            compensations_[i] += other.compensations_[i];
        }
        return *this;
    }

    friend MomentAccumulator operator+(MomentAccumulator lhs, const MomentAccumulator & rhs) {
        lhs += rhs;
        return lhs;
    }
};

} // namespace common

#endif // COMMON_MOMENT_ACCUMULATOR_HPP
