// Random numbers from the standard normal distribution, repeatable: restart() begins the same sequence again.
#pragma once

#include <array>

#include "math3d.hpp"

namespace sim {

class Normals {
public:
    virtual ~Normals() = default;

    void restart() {
        seed();
        used_ = kBlock;
    }
    double next() {
        if (used_ == kBlock) {
            fill(block_.data(), kBlock);
            used_ = 0;
        }
        return block_[used_++];
    }
    fw::Vec3 next3() {
        const double x = next(), y = next(), z = next();
        return {x, y, z};
    }

protected:
    static constexpr int kBlock = 1024;         // a block at a time, because the generator is numpy's
    virtual void seed() = 0;
    virtual void fill(double* out, int count) = 0;

private:
    std::array<double, kBlock> block_{};
    int used_ = kBlock;
};

}  // namespace sim
