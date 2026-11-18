#include "AP_MotorsTiltedHexaX.h"

#include <cmath>

namespace {

constexpr float PI = 3.14159265358979323846f;
constexpr float DEG_TO_RAD = PI / 180.0f;
constexpr float SIN_30 = 0.5f;
constexpr float COS_30 = 0.86602540378443864676f;
constexpr float RESIDUAL_TOLERANCE = 1.0e-3f;

// Rows are Fx,Fy,Fz,Mx/arm,My/arm,Mz/arm; columns are ESC Node / AP slot.
constexpr AP_MotorsTiltedHexaX::Motor MOTORS[] = {
    {1, 'B', 90.0f,  AP_MotorsTiltedHexaX::Spin::CW,  1, 2},
    {2, 'E', -90.0f, AP_MotorsTiltedHexaX::Spin::CCW, -1, 5},
    {3, 'F', -30.0f, AP_MotorsTiltedHexaX::Spin::CW,  1, 6},
    {4, 'C', 150.0f, AP_MotorsTiltedHexaX::Spin::CCW, -1, 3},
    {5, 'A', 30.0f,  AP_MotorsTiltedHexaX::Spin::CCW, -1, 1},
    {6, 'D', -150.0f,AP_MotorsTiltedHexaX::Spin::CW,  1, 4},
};

// Weight relative importance. Axis residuals are expressed in normalised
// request units; lower priority cannot distort the high-priority solution.
constexpr float AXIS_WEIGHTS[6] = {0.05f, 0.05f, 1.0f, 0.8f, 0.8f, 0.2f};

bool finite(float value)
{
    return std::isfinite(value);
}

float clamp01(float value)
{
    return value < 0.0f ? 0.0f : (value > 1.0f ? 1.0f : value);
}

} // namespace

const AP_MotorsTiltedHexaX::Motor *AP_MotorsTiltedHexaX::motor(uint8_t slot)
{
    return slot < MOTOR_COUNT ? &MOTORS[slot] : nullptr;
}

bool AP_MotorsTiltedHexaX::build_matrix(float drag_ratio, Matrix &matrix)
{
    if (!finite(drag_ratio) || drag_ratio < 0.0f || drag_ratio > 1.0f) {
        return false;
    }

    for (uint8_t i = 0; i < MOTOR_COUNT; i++) {
        const float theta = MOTORS[i].angle_deg * DEG_TO_RAD;
        const float radial_x = std::cos(theta);
        const float radial_y = std::sin(theta);
        const float tangent_x = -radial_y;
        const float tangent_y = radial_x;
        const float down_x = MOTORS[i].tilt_sigma * tangent_x * SIN_30;
        const float down_y = MOTORS[i].tilt_sigma * tangent_y * SIN_30;
        const float down_z = COS_30;

        // Propulsive force points opposite the down-pointing thrust axis.
        const float force_x = -down_x;
        const float force_y = -down_y;
        const float force_z = -down_z;

        // r x f; moment rows are normalised by the arm radius. Rotor drag
        // torque acts along the tilted shaft axis and follows the established
        // CW=-1/CCW=+1 AP convention.
        const float spin = static_cast<int8_t>(MOTORS[i].spin);
        const float roll = radial_y * force_z + spin * drag_ratio * down_x;
        const float pitch = -radial_x * force_z + spin * drag_ratio * down_y;
        const float yaw = radial_x * force_y - radial_y * force_x + spin * drag_ratio * down_z;

        matrix.axis[0][i] = force_x;
        matrix.axis[1][i] = force_y;
        matrix.axis[2][i] = force_z;
        matrix.axis[3][i] = roll;
        matrix.axis[4][i] = pitch;
        matrix.axis[5][i] = yaw;
    }
    return true;
}

AP_MotorsTiltedHexaX::Wrench AP_MotorsTiltedHexaX::wrench_from_thrust(
    const float thrust[MOTOR_COUNT], float drag_ratio)
{
    Matrix matrix{};
    Wrench wrench{};
    if (!build_matrix(drag_ratio, matrix)) {
        for (float &axis : wrench.axis) {
            axis = NAN;
        }
        return wrench;
    }
    for (uint8_t axis = 0; axis < 6; axis++) {
        for (uint8_t i = 0; i < MOTOR_COUNT; i++) {
            wrench.axis[axis] += matrix.axis[axis][i] * thrust[i];
        }
    }
    return wrench;
}

bool AP_MotorsTiltedHexaX::allocate(const Wrench &request, float drag_ratio, Result &result)
{
    for (float &thrust : result.thrust) {
        thrust = 0.0f;
    }
    for (float &residual : result.residual) {
        residual = 0.0f;
    }
    result.saturated = false;
    result.residual_exceeds_tolerance = false;

    Matrix matrix{};
    if (!build_matrix(drag_ratio, matrix)) {
        return false;
    }
    for (const float requested_axis : request.axis) {
        if (!finite(requested_axis) || std::fabs(requested_axis) > MAX_REQUEST_AXIS) {
            return false;
        }
    }

    // Projected gradient on a weighted least-squares residual. The weights
    // express relative preference, not a strict lexicographic priority. The
    // maximum eigenvalue of A'WA is bounded by this conservative Gershgorin
    // estimate. Fixed sweeps, no heap, and box projection make the solver
    // deterministic; residual_exceeds_tolerance reports incomplete convergence.
    float lipschitz = 0.0f;
    for (uint8_t i = 0; i < MOTOR_COUNT; i++) {
        float row_sum = 0.0f;
        for (uint8_t j = 0; j < MOTOR_COUNT; j++) {
            float value = 0.0f;
            for (uint8_t axis = 0; axis < 6; axis++) {
                value += AXIS_WEIGHTS[axis] * matrix.axis[axis][i] * matrix.axis[axis][j];
            }
            row_sum += std::fabs(value);
        }
        if (row_sum > lipschitz) {
            lipschitz = row_sum;
        }
    }
    if (!finite(lipschitz) || lipschitz <= 0.0f) {
        return false;
    }
    const float step = 1.0f / lipschitz;

    float current[MOTOR_COUNT]{};
    float extrapolated[MOTOR_COUNT]{};
    float next[MOTOR_COUNT]{};
    float momentum = 1.0f;
    for (uint16_t iteration = 0; iteration < SOLVER_SWEEPS; iteration++) {
        float error[6]{};
        for (uint8_t axis = 0; axis < 6; axis++) {
            error[axis] = -request.axis[axis];
            for (uint8_t i = 0; i < MOTOR_COUNT; i++) {
                error[axis] += matrix.axis[axis][i] * extrapolated[i];
            }
        }

        for (uint8_t i = 0; i < MOTOR_COUNT; i++) {
            float gradient = 0.0f;
            for (uint8_t axis = 0; axis < 6; axis++) {
                gradient += AXIS_WEIGHTS[axis] * matrix.axis[axis][i] * error[axis];
            }
            next[i] = clamp01(extrapolated[i] - step * gradient);
        }

        const float next_momentum = 0.5f * (1.0f + std::sqrt(1.0f + 4.0f * momentum * momentum));
        const float acceleration = (momentum - 1.0f) / next_momentum;
        for (uint8_t i = 0; i < MOTOR_COUNT; i++) {
            extrapolated[i] = next[i] + acceleration * (next[i] - current[i]);
            current[i] = next[i];
        }
        momentum = next_momentum;
    }

    result.saturated = false;
    for (uint8_t i = 0; i < MOTOR_COUNT; i++) {
        result.thrust[i] = current[i];
        result.saturated |= current[i] <= RESIDUAL_TOLERANCE || current[i] >= 1.0f - RESIDUAL_TOLERANCE;
    }

    for (uint8_t axis = 0; axis < 6; axis++) {
        float achieved = 0.0f;
        for (uint8_t i = 0; i < MOTOR_COUNT; i++) {
            achieved += matrix.axis[axis][i] * result.thrust[i];
        }
        result.residual[axis] = request.axis[axis] - achieved;
        result.residual_exceeds_tolerance |= std::fabs(result.residual[axis]) > RESIDUAL_TOLERANCE;
    }
    return true;
}
