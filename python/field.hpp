#pragma once

#include <voxengine/api/field.h>
#include <voxengine/math/eno2.h>
#include <voxengine/math/hamilton_jacobi.h>
#include <voxengine/math/rk2.h>
#include <voxengine/math/time_step.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <limits>
#include <stdexcept>
#include <vector>

namespace voxpython {

using Index = std::array<std::ptrdiff_t, 3>;
using Point = std::array<double, 3>;
using Values = std::vector<double>;

inline double Finite(double value) {
    if (!std::isfinite(value))
        throw std::invalid_argument("field values and parameters must be finite");
    return value;
}

inline std::size_t CheckedCount(Index shape, double spacing) {
    if (Finite(spacing) <= 0)
        throw std::invalid_argument("spacing must be positive");
    std::size_t count = 1;
    // Buffer sizes, strides and stencil offsets must fit Py_ssize_t.
    constexpr auto limit = std::numeric_limits<std::ptrdiff_t>::max() / sizeof(double);
    for (auto n : shape) {
        if (n <= 0)
            throw std::invalid_argument("shape must have three positive dimensions");
        if (count > limit / static_cast<std::size_t>(n))
            throw std::overflow_error("field is too large");
        count *= static_cast<std::size_t>(n);
        Finite((n - 1) * spacing);
    }
    return count;
}

inline std::size_t Offset(Index shape, Index p) {
    return static_cast<std::size_t>((p[0] * shape[1] + p[1]) * shape[2] + p[2]);
}

// Borrow one RK stage. Extend the nearest sample across both ENO halo layers.
struct ClampedView {
    static constexpr unsigned Dim = 3;
    using Value = double;
    using Coordinate = Index;
    Index shape;
    const Values& values;

    double Sample(Index p) const {
        for (unsigned axis = 0; axis < Dim; ++axis)
            p[axis] = std::clamp(p[axis], std::ptrdiff_t{0}, shape[axis] - 1);
        return values[Offset(shape, p)];
    }
};

struct Field {
    Index shape;
    double spacing;
    Values values;

    Field(Index dimensions, double value, double h)
        : shape(dimensions), spacing(h), values(CheckedCount(shape, h), Finite(value)) {}

    double At(Index p) const {
        for (unsigned axis = 0; axis < 3; ++axis)
            if (p[axis] < 0 || p[axis] >= shape[axis])
                throw std::out_of_range("voxel index outside field");
        return values[Offset(shape, p)];
    }

    static Field Sphere(Index shape, Point center, double radius, double spacing) {
        if (Finite(radius) <= 0)
            throw std::invalid_argument("radius must be positive");
        for (auto c : center) Finite(c);
        Field result(shape, 0, spacing);
        result.ForEach([&](Index p, std::size_t i) {
            result.values[i] = Finite(std::hypot(p[0] * spacing - center[0],
                                                p[1] * spacing - center[1],
                                                p[2] * spacing - center[2]) - radius);
        });
        return result;
    }

    template<class Op>
    Field Combine(const Field& other, Op op) const {
        if (shape != other.shape || spacing != other.spacing)
            throw std::invalid_argument("both fields must have identical shape and spacing");
        Field result(shape, 0, spacing);
        std::transform(values.begin(), values.end(), other.values.begin(), result.values.begin(), op);
        return result;
    }

    Field Evolve(double speed, double duration) const {
        Finite(speed);
        if (Finite(duration) < 0)
            throw std::invalid_argument("duration cannot be negative");
        if (duration == 0 || speed == 0) return *this;

        // In grid units, phi_t = -(speed / spacing) * norm(grad phi).
        // Dissipation stays positive in both directions.
        const double rate = Finite(speed / spacing);
        if (rate == 0) return *this;
        const double a = std::abs(rate);
        const Point alpha{a, a, a};
        const auto bounds = veng::NormalMotionSpeedBounds3(rate, alpha);
        const auto step = veng::SelectCflTimestep<double, double>(
            {duration, 0.9}, bounds.effective, bounds.actual);
        const double count = std::ceil(duration / step.retainedDt);
        if (count > std::numeric_limits<int>::max())
            throw std::overflow_error("too many CFL substeps");
        const double dt = duration / count;
        Field result = *this;
        Values stage(values.size()), rhs(values.size());
        auto& current = result.values;
        for (int n = 0; n < static_cast<int>(count); ++n) {
            Evaluate(current, rate, alpha, rhs);
            veng::RungeKutta2Stage1(current.begin(), current.end(), rhs.begin(), dt,
                                    stage.begin(), veng::AdvanceEveryValue{}, Finite);
            Evaluate(stage, rate, alpha, rhs);
            veng::RungeKutta2Stage2(current.begin(), current.end(), rhs.begin(), stage.begin(),
                                    dt, current.begin(), veng::AdvanceEveryValue{}, Finite);
        }
        return result;
    }

private:
    template<class Visit>
    void ForEach(Visit visit) const {
        std::size_t i = 0;
        for (std::ptrdiff_t x = 0; x < shape[0]; ++x)
            for (std::ptrdiff_t y = 0; y < shape[1]; ++y)
                for (std::ptrdiff_t z = 0; z < shape[2]; ++z)
                    visit(Index{x, y, z}, i++);
    }

    void Evaluate(const Values& input, double rate, const Point& alpha, Values& rhs) const {
        const auto view = veng::api::MakeField(ClampedView{shape, input});
        ForEach([&](Index p, std::size_t i) {
            std::array<veng::OneSidedDerivativePair<double>, 3> gradient;
            for (unsigned axis = 0; axis < 3; ++axis) {
                auto sample = [&](int offset) {
                    auto q = p;
                    q[axis] += offset;
                    return view.Sample(q);
                };
                gradient[axis] = veng::Eno2OneSidedDerivatives(
                    sample(-2), sample(-1), input[i], sample(1), sample(2));
            }
            rhs[i] = veng::NormalMotionLaxFriedrichs3(gradient, -rate, alpha);
        });
    }
};

}  // namespace voxpython
