/*
 * Pure allocation kernel for the fixed tilted HEXA X vehicle.
 *
 * This file has no dependency on the live motor-output path. Wrench units are
 * per-motor maximum thrust, with moments divided by the 0.165 m arm radius.
 */
#pragma once

#include <cstdint>

class AP_MotorsTiltedHexaX {
public:
    static constexpr uint8_t MOTOR_COUNT = 6;
    static constexpr float ARM_RADIUS_M = 0.165f;
    // Placeholder, dimensionless reaction torque / (thrust * arm radius).
    // It is deliberately labelled uncalibrated until measured data exists.
    static constexpr float DEFAULT_UNCALIBRATED_DRAG_RATIO = 0.08f;
    // Per-axis request bound; input values are dimensionless and normalised.
    static constexpr float MAX_REQUEST_AXIS = 10.0f;
    static constexpr uint16_t SOLVER_SWEEPS = 512;

    enum class Spin : int8_t {
        CW = -1,
        CCW = 1,
    };

    struct Motor {
        uint8_t node;
        char arm;
        float angle_deg;
        Spin spin;
        int8_t tilt_sigma;
        uint8_t motor_test_order;
    };

    // Fx/Fy/Fz are normalised by one motor's maximum thrust. Mx/My/Mz are
    // normalised by that thrust times ARM_RADIUS_M.
    struct Wrench {
        float axis[6];
    };

    struct Result {
        float thrust[MOTOR_COUNT];
        float residual[6]; // requested minus achieved, in Wrench units
        bool saturated;
        bool residual_exceeds_tolerance;
    };

    struct Matrix {
        float axis[6][MOTOR_COUNT];
    };

    static const Motor *motor(uint8_t slot);

    // Build the body-FRD wrench matrix. Drag is signed from AP's established
    // convention (CW=-1, CCW=+1); its magnitude is uncalibrated by default.
    static bool build_matrix(float drag_ratio, Matrix &matrix);

    // Bounded weighted least-squares with soft relative axis preferences.
    // No dynamic allocation; fixed 256 sweeps. Invalid requests produce a
    // zero-thrust result and return false. Fixed 512 sweeps is a bounded
    // convergence budget, not a proof that every feasible request converges.
    static bool allocate(const Wrench &request, float drag_ratio, Result &result);

    static Wrench wrench_from_thrust(const float thrust[MOTOR_COUNT], float drag_ratio);
};
