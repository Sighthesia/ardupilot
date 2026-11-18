#include <AP_gtest.h>
#include <AP_Motors/AP_MotorsTiltedHexaX.h>

#include <algorithm>
#include <cmath>

namespace {

using Allocator = AP_MotorsTiltedHexaX;

uint8_t matrix_rank(const Allocator::Matrix &matrix)
{
    float work[6][6]{};
    for (uint8_t row = 0; row < 6; row++) {
        for (uint8_t col = 0; col < 6; col++) {
            work[row][col] = matrix.axis[row][col];
        }
    }

    uint8_t rank = 0;
    for (uint8_t col = 0; col < 6; col++) {
        uint8_t pivot = rank;
        for (uint8_t row = rank; row < 6; row++) {
            if (std::fabs(work[row][col]) > std::fabs(work[pivot][col])) {
                pivot = row;
            }
        }
        if (rank == 6 || std::fabs(work[pivot][col]) < 1.0e-4f) {
            continue;
        }
        for (uint8_t j = col; j < 6; j++) {
            const float tmp = work[rank][j];
            work[rank][j] = work[pivot][j];
            work[pivot][j] = tmp;
        }
        const float divisor = work[rank][col];
        for (uint8_t j = col; j < 6; j++) {
            work[rank][j] /= divisor;
        }
        for (uint8_t row = 0; row < 6; row++) {
            if (row == rank) {
                continue;
            }
            const float factor = work[row][col];
            for (uint8_t j = col; j < 6; j++) {
                work[row][j] -= factor * work[rank][j];
            }
        }
        rank++;
    }
    return rank;
}

float gram_condition_number(const Allocator::Matrix &matrix)
{
    float gram[6][6]{};
    for (uint8_t row = 0; row < 6; row++) {
        for (uint8_t col = 0; col < 6; col++) {
            for (uint8_t i = 0; i < Allocator::MOTOR_COUNT; i++) {
                gram[row][col] += matrix.axis[row][i] * matrix.axis[col][i];
            }
        }
    }

    // Jacobi rotations diagonalise this small symmetric Gram matrix.
    for (uint8_t iteration = 0; iteration < 100; iteration++) {
        uint8_t p = 0;
        uint8_t q = 1;
        float largest = 0.0f;
        for (uint8_t row = 0; row < 6; row++) {
            for (uint8_t col = row + 1; col < 6; col++) {
                if (std::fabs(gram[row][col]) > largest) {
                    largest = std::fabs(gram[row][col]);
                    p = row;
                    q = col;
                }
            }
        }
        if (largest < 1.0e-7f) {
            break;
        }
        const float angle = 0.5f * std::atan2(2.0f * gram[p][q], gram[q][q] - gram[p][p]);
        const float cosine = std::cos(angle);
        const float sine = std::sin(angle);
        const float pp = gram[p][p];
        const float qq = gram[q][q];
        const float pq = gram[p][q];
        gram[p][p] = cosine * cosine * pp - 2.0f * sine * cosine * pq + sine * sine * qq;
        gram[q][q] = sine * sine * pp + 2.0f * sine * cosine * pq + cosine * cosine * qq;
        gram[p][q] = 0.0f;
        gram[q][p] = 0.0f;
        for (uint8_t k = 0; k < 6; k++) {
            if (k == p || k == q) {
                continue;
            }
            const float kp = gram[k][p];
            const float kq = gram[k][q];
            gram[k][p] = cosine * kp - sine * kq;
            gram[p][k] = gram[k][p];
            gram[k][q] = sine * kp + cosine * kq;
            gram[q][k] = gram[k][q];
        }
    }

    float eigenvalue_min = INFINITY;
    float eigenvalue_max = 0.0f;
    for (uint8_t i = 0; i < 6; i++) {
        eigenvalue_min = std::min(eigenvalue_min, gram[i][i]);
        eigenvalue_max = std::max(eigenvalue_max, gram[i][i]);
    }
    return std::sqrt(eigenvalue_max / eigenvalue_min);
}

} // namespace

TEST(AP_MotorsTiltedHexaX, NodeSlotArmSpinAndMotorTestMapping)
{
    constexpr uint8_t nodes[] = {1, 2, 3, 4, 5, 6};
    constexpr char arms[] = {'B', 'E', 'F', 'C', 'A', 'D'};
    constexpr float angles[] = {90.0f, -90.0f, -30.0f, 150.0f, 30.0f, -150.0f};
    constexpr int8_t spins[] = {-1, 1, -1, 1, 1, -1};
    constexpr int8_t tilt_sigma[] = {1, -1, 1, -1, -1, 1};
    constexpr uint8_t test_orders[] = {2, 5, 6, 3, 1, 4};

    for (uint8_t slot = 0; slot < Allocator::MOTOR_COUNT; slot++) {
        const auto *m = Allocator::motor(slot);
        ASSERT_NE(m, nullptr);
        EXPECT_EQ(m->node, nodes[slot]);
        EXPECT_EQ(m->arm, arms[slot]);
        EXPECT_FLOAT_EQ(m->angle_deg, angles[slot]);
        EXPECT_EQ(static_cast<int8_t>(m->spin), spins[slot]);
        EXPECT_EQ(m->tilt_sigma, tilt_sigma[slot]);
        EXPECT_EQ(m->motor_test_order, test_orders[slot]);
    }
    EXPECT_EQ(Allocator::motor(Allocator::MOTOR_COUNT), nullptr);
}

TEST(AP_MotorsTiltedHexaX, MatrixHasSixAxesAndBalancedHorizontalForce)
{
    Allocator::Matrix matrix{};
    ASSERT_TRUE(Allocator::build_matrix(Allocator::DEFAULT_UNCALIBRATED_DRAG_RATIO, matrix));
    EXPECT_EQ(matrix_rank(matrix), 6);

    EXPECT_NEAR(gram_condition_number(matrix), 2.45f, 0.03f);

    float equal_thrust[Allocator::MOTOR_COUNT] = {0.5f, 0.5f, 0.5f, 0.5f, 0.5f, 0.5f};
    const auto wrench = Allocator::wrench_from_thrust(equal_thrust, Allocator::DEFAULT_UNCALIBRATED_DRAG_RATIO);
    EXPECT_NEAR(wrench.axis[0], 0.0f, 1.0e-5f);
    EXPECT_NEAR(wrench.axis[1], 0.0f, 1.0e-5f);
}

TEST(AP_MotorsTiltedHexaX, DragTorqueUsesApSpinSign)
{
    Allocator::Matrix without_drag{};
    Allocator::Matrix with_drag{};
    ASSERT_TRUE(Allocator::build_matrix(0.0f, without_drag));
    ASSERT_TRUE(Allocator::build_matrix(Allocator::DEFAULT_UNCALIBRATED_DRAG_RATIO, with_drag));

    // Motor 1 is CW and motor 2 CCW; their pure shaft reaction contribution
    // therefore changes the body-axis wrench in opposite yaw directions.
    const float cw_yaw_delta = with_drag.axis[5][0] - without_drag.axis[5][0];
    const float ccw_yaw_delta = with_drag.axis[5][1] - without_drag.axis[5][1];
    EXPECT_LT(cw_yaw_delta, 0.0f);
    EXPECT_GT(ccw_yaw_delta, 0.0f);
}

TEST(AP_MotorsTiltedHexaX, ReconstructsReachableUnsaturatedWrench)
{
    const float expected_thrust[Allocator::MOTOR_COUNT] = {0.25f, 0.40f, 0.35f, 0.50f, 0.45f, 0.30f};
    const auto request = Allocator::wrench_from_thrust(expected_thrust, Allocator::DEFAULT_UNCALIBRATED_DRAG_RATIO);
    Allocator::Result result{};

    ASSERT_TRUE(Allocator::allocate(request, Allocator::DEFAULT_UNCALIBRATED_DRAG_RATIO, result));
    for (uint8_t i = 0; i < Allocator::MOTOR_COUNT; i++) {
        EXPECT_NEAR(result.thrust[i], expected_thrust[i], 2.0e-3f);
    }
    for (float residual : result.residual) {
        EXPECT_NEAR(residual, 0.0f, 2.0e-3f);
    }
    EXPECT_FALSE(result.residual_exceeds_tolerance);
}

TEST(AP_MotorsTiltedHexaX, ReconstructsSeveralReachableWrenchesWithinBounds)
{
    const float thrust_vectors[][Allocator::MOTOR_COUNT] = {
        {0.05f, 0.10f, 0.15f, 0.20f, 0.25f, 0.30f},
        {0.60f, 0.20f, 0.45f, 0.15f, 0.35f, 0.55f},
        {0.90f, 0.80f, 0.70f, 0.60f, 0.50f, 0.40f},
        {0.12f, 0.88f, 0.22f, 0.78f, 0.32f, 0.68f},
    };

    uint8_t vector_index = 0;
    for (const auto &thrust : thrust_vectors) {
        const auto request = Allocator::wrench_from_thrust(
            thrust, Allocator::DEFAULT_UNCALIBRATED_DRAG_RATIO);
        Allocator::Result result{};
        ASSERT_TRUE(Allocator::allocate(
            request, Allocator::DEFAULT_UNCALIBRATED_DRAG_RATIO, result));
        for (uint8_t i = 0; i < Allocator::MOTOR_COUNT; i++) {
            EXPECT_GE(result.thrust[i], 0.0f);
            EXPECT_LE(result.thrust[i], 1.0f);
        }
        for (float residual : result.residual) {
            EXPECT_TRUE(std::isfinite(residual));
            EXPECT_NEAR(residual, 0.0f, 1.0e-2f);
        }
        EXPECT_FALSE(result.residual_exceeds_tolerance) << "vector " << unsigned(vector_index);
        vector_index++;
    }
}

TEST(AP_MotorsTiltedHexaX, SaturatesAndReportsInfeasibleRequest)
{
    Allocator::Wrench request{};
    request.axis[2] = -5.0f;
    request.axis[3] = 5.0f;
    request.axis[5] = -5.0f;
    Allocator::Result result{};

    ASSERT_TRUE(Allocator::allocate(request, Allocator::DEFAULT_UNCALIBRATED_DRAG_RATIO, result));
    bool at_upper_bound = false;
    for (float thrust : result.thrust) {
        EXPECT_GE(thrust, 0.0f);
        EXPECT_LE(thrust, 1.0f);
        at_upper_bound |= thrust >= 1.0f - 1.0e-3f;
    }
    EXPECT_TRUE(result.saturated);
    EXPECT_TRUE(at_upper_bound);
    EXPECT_TRUE(result.residual_exceeds_tolerance);
    EXPECT_GT(std::fabs(result.residual[2]), 1.0f);
}

TEST(AP_MotorsTiltedHexaX, RejectsInvalidParametersAndProducesSafeZeroOutput)
{
    Allocator::Wrench request{};
    request.axis[0] = NAN;
    Allocator::Result result{};
    result.thrust[0] = 0.8f;
    result.saturated = true;
    EXPECT_FALSE(Allocator::allocate(request, Allocator::DEFAULT_UNCALIBRATED_DRAG_RATIO, result));
    for (float thrust : result.thrust) {
        EXPECT_FLOAT_EQ(thrust, 0.0f);
    }

    request.axis[0] = 0.0f;
    request.axis[2] = Allocator::MAX_REQUEST_AXIS + 1.0f;
    EXPECT_FALSE(Allocator::allocate(request, Allocator::DEFAULT_UNCALIBRATED_DRAG_RATIO, result));
    for (float thrust : result.thrust) {
        EXPECT_FLOAT_EQ(thrust, 0.0f);
    }

    request.axis[2] = 0.0f;
    EXPECT_FALSE(Allocator::allocate(request, 1.5f, result));
    for (float thrust : result.thrust) {
        EXPECT_FLOAT_EQ(thrust, 0.0f);
    }
}

AP_GTEST_MAIN()
