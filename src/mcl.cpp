// mcl_4sensors.hpp/.cpp combined
// Monte Carlo Localization for PROS V5 + lemlib using 4 distance sensors (front, right, back, left)

#include "main.h"
#include "lemlib/api.hpp"
#include <random>
#include <vector>
#include <algorithm>
#include <cmath>
#include <numeric>
#include <chrono>

// ---------------------------
// Config / constants (EDIT THESE)
// ---------------------------
static constexpr int FRONT_DIST_PORT = 11;
static constexpr int RIGHT_DIST_PORT = 12;
static constexpr int BACK_DIST_PORT  = 13;
static constexpr int LEFT_DIST_PORT  = 14;

// Field dims in mm (edit to your competition field)
static constexpr double FIELD_WIDTH_MM  = 2240.0; // X dimension (left->right)
static constexpr double FIELD_LENGTH_MM = 3580.0; // Y dimension (bottom->top)

// Sensor offsets relative to robot origin (mm). Edit these to match your robot.
// Convention: +X right, +Y forward.
static constexpr double FRONT_SENSOR_X = 0.0;
static constexpr double FRONT_SENSOR_Y = 160.0;

static constexpr double RIGHT_SENSOR_X = 150.0;
static constexpr double RIGHT_SENSOR_Y = 0.0;

static constexpr double BACK_SENSOR_X  = 0.0;
static constexpr double BACK_SENSOR_Y  = -160.0;

static constexpr double LEFT_SENSOR_X  = -150.0;
static constexpr double LEFT_SENSOR_Y  = 0.0;

// Sensor angles relative to robot frame (radians).
static constexpr double FRONT_SENSOR_ANGLE = 0.0;
static constexpr double RIGHT_SENSOR_ANGLE = -M_PI_2; // -90 deg (points to robot right)
static constexpr double BACK_SENSOR_ANGLE  = M_PI;     // 180 deg
static constexpr double LEFT_SENSOR_ANGLE  = M_PI_2;  // +90 deg

// PF settings
static constexpr size_t N_PARTICLES = 600;
static constexpr double MIN_WEIGHT = 1e-12;

static constexpr double MOTION_NOISE_XY_STD = 10.0;
static constexpr double MOTION_NOISE_THETA_STD = 0.015;

static constexpr double SENSOR_NOISE_STD = 40.0;

static constexpr int SENSOR_MIN_MM = 20;
static constexpr int SENSOR_MAX_MM = 2000;

static constexpr double RESAMPLE_NEFF_RATIO = 0.5;

static std::mt19937 rng((unsigned)std::chrono::high_resolution_clock::now().time_since_epoch().count());

// ---------------------------
// Structures & utilities
// ---------------------------
struct Pose { double x; double y; double theta; };
struct Particle { Pose pose; double weight; };

static double wrapAngle(double a) {
    while (a >= M_PI) a -= 2.0 * M_PI;
    while (a < -M_PI) a += 2.0 * M_PI;
    return a;
}

static double gaussianProb(double diff, double sigma) {
    double var = sigma * sigma;
    double denom = std::sqrt(2.0 * M_PI * var);
    return std::exp(- (diff * diff) / (2.0 * var)) / denom;
}

// ---------------------------
// Ray-rectangle intersection (same as earlier)
// ---------------------------
static double rayRectIntersection(double ox, double oy, double dx, double dy) {
    constexpr double INF_T = 1e9;
    double bestT = INF_T;
    if (std::fabs(dx) > 1e-9) {
        double t = (0.0 - ox) / dx;
        if (t > 1e-6) {
            double y = oy + t * dy;
            if (y >= -1e-6 && y <= FIELD_LENGTH_MM + 1e-6) bestT = std::min(bestT, t);
        }
        t = (FIELD_WIDTH_MM - ox) / dx;
        if (t > 1e-6) {
            double y = oy + t * dy;
            if (y >= -1e-6 && y <= FIELD_LENGTH_MM + 1e-6) bestT = std::min(bestT, t);
        }
    }
    if (std::fabs(dy) > 1e-9) {
        double t = (0.0 - oy) / dy;
        if (t > 1e-6) {
            double x = ox + t * dx;
            if (x >= -1e-6 && x <= FIELD_WIDTH_MM + 1e-6) bestT = std::min(bestT, t);
        }
        t = (FIELD_LENGTH_MM - oy) / dy;
        if (t > 1e-6) {
            double x = ox + t * dx;
            if (x >= -1e-6 && x <= FIELD_WIDTH_MM + 1e-6) bestT = std::min(bestT, t);
        }
    }
    if (bestT > INF_T / 2.0) return INF_T;
    return bestT;
}

// expected range from particle for a sensor pose relative to robot origin
static double expectedRangeToWalls(const Pose& particle, double sensor_rel_x, double sensor_rel_y, double sensor_rel_angle) {
    double c = std::cos(particle.theta);
    double s = std::sin(particle.theta);
    double sx_world = particle.x + (c * sensor_rel_x - s * sensor_rel_y);
    double sy_world = particle.y + (s * sensor_rel_x + c * sensor_rel_y);
    double dir_angle = wrapAngle(particle.theta + sensor_rel_angle);
    double dx = std::sin(dir_angle);
    double dy = std::cos(dir_angle);
    double t = rayRectIntersection(sx_world, sy_world, dx, dy);
    if (t > 1e8) return SENSOR_MAX_MM;
    double range_mm = t;
    if (range_mm < SENSOR_MIN_MM) range_mm = SENSOR_MIN_MM;
    if (range_mm > SENSOR_MAX_MM) range_mm = SENSOR_MAX_MM;
    return range_mm;
}

// ---------------------------
// MCL class (4 sensors)
// ---------------------------
class MCL4 {
public:
    MCL4(lemlib::Chassis& chassisRef,
         pros::Distance& frontRef,
         pros::Distance& rightRef,
         pros::Distance& backRef,
         pros::Distance& leftRef)
    : chassis(chassisRef), frontDist(frontRef), rightDist(rightRef), backDist(backRef), leftDist(leftRef) {
        particles.reserve(N_PARTICLES);
        initUniformParticles();
    }

    void initUniformParticles() {
        particles.clear();
        std::uniform_real_distribution<double> ux(0.0, FIELD_WIDTH_MM);
        std::uniform_real_distribution<double> uy(0.0, FIELD_LENGTH_MM);
        std::uniform_real_distribution<double> utheta(-M_PI, M_PI);
        for (size_t i = 0; i < N_PARTICLES; ++i) {
            Particle p;
            p.pose.x = ux(rng);
            p.pose.y = uy(rng);
            p.pose.theta = utheta(rng);
            p.weight = 1.0 / static_cast<double>(N_PARTICLES);
            particles.push_back(p);
        }
    }

    void initAroundPose(const Pose& center, double radius_mm = 200.0, double ang_std = 0.25) {
        particles.clear();
        std::normal_distribution<double> nar(0.0, radius_mm / 3.0);
        std::normal_distribution<double> nang(0.0, ang_std);
        for (size_t i = 0; i < N_PARTICLES; ++i) {
            Particle p;
            p.pose.x = center.x + nar(rng);
            p.pose.y = center.y + nar(rng);
            p.pose.theta = wrapAngle(center.theta + nang(rng));
            p.weight = 1.0 / static_cast<double>(N_PARTICLES);
            particles.push_back(p);
        }
    }

    void motionUpdate(double dx_robot, double dy_robot, double dtheta) {
        std::normal_distribution<double> noise_x(0.0, MOTION_NOISE_XY_STD);
        std::normal_distribution<double> noise_y(0.0, MOTION_NOISE_XY_STD);
        std::normal_distribution<double> noise_theta(0.0, MOTION_NOISE_THETA_STD);
        for (auto &p : particles) {
            double c = std::cos(p.pose.theta);
            double s = std::sin(p.pose.theta);
            double dx_world = c * dx_robot - s * dy_robot;
            double dy_world = s * dx_robot + c * dy_robot;
            p.pose.x += dx_world + noise_x(rng);
            p.pose.y += dy_world + noise_y(rng);
            p.pose.theta = wrapAngle(p.pose.theta + dtheta + noise_theta(rng));
            if (p.pose.x < 0.0) p.pose.x = 0.0;
            if (p.pose.x > FIELD_WIDTH_MM) p.pose.x = FIELD_WIDTH_MM;
            if (p.pose.y < 0.0) p.pose.y = 0.0;
            if (p.pose.y > FIELD_LENGTH_MM) p.pose.y = FIELD_LENGTH_MM;
        }
    }

    void measurementUpdateAndNormalize() {
        int front_read = frontDist.get();
        int right_read = rightDist.get();
        int back_read  = backDist.get();
        int left_read  = leftDist.get();

        bool validFront = (front_read >= SENSOR_MIN_MM && front_read <= SENSOR_MAX_MM);
        bool validRight = (right_read >= SENSOR_MIN_MM && right_read <= SENSOR_MAX_MM);
        bool validBack  = (back_read  >= SENSOR_MIN_MM && back_read  <= SENSOR_MAX_MM);
        bool validLeft  = (left_read  >= SENSOR_MIN_MM && left_read  <= SENSOR_MAX_MM);

        if (!validFront && !validRight && !validBack && !validLeft) return;

        double total_weight = 0.0;
        for (auto &p : particles) {
            double w = p.weight;
            if (validFront) {
                double expected = expectedRangeToWalls(p.pose, FRONT_SENSOR_X, FRONT_SENSOR_Y, FRONT_SENSOR_ANGLE);
                double diff = static_cast<double>(front_read) - expected;
                double like = gaussianProb(diff, SENSOR_NOISE_STD);
                w *= like;
            }
            if (validRight) {
                double expected = expectedRangeToWalls(p.pose, RIGHT_SENSOR_X, RIGHT_SENSOR_Y, RIGHT_SENSOR_ANGLE);
                double diff = static_cast<double>(right_read) - expected;
                double like = gaussianProb(diff, SENSOR_NOISE_STD);
                w *= like;
            }
            if (validBack) {
                double expected = expectedRangeToWalls(p.pose, BACK_SENSOR_X, BACK_SENSOR_Y, BACK_SENSOR_ANGLE);
                double diff = static_cast<double>(back_read) - expected;
                double like = gaussianProb(diff, SENSOR_NOISE_STD);
                w *= like;
            }
            if (validLeft) {
                double expected = expectedRangeToWalls(p.pose, LEFT_SENSOR_X, LEFT_SENSOR_Y, LEFT_SENSOR_ANGLE);
                double diff = static_cast<double>(left_read) - expected;
                double like = gaussianProb(diff, SENSOR_NOISE_STD);
                w *= like;
            }

            if (w <= 0.0 || std::isnan(w)) w = MIN_WEIGHT;
            p.weight = w;
            total_weight += p.weight;
        }

        if (total_weight <= 0.0) {
            double uniform = 1.0 / static_cast<double>(particles.size());
            for (auto &p : particles) p.weight = uniform;
            return;
        }

        for (auto &p : particles) {
            p.weight /= total_weight;
        }
    }

    double effectiveSampleSize() const {
        double sumsq = 0.0;
        for (const auto &p : particles) sumsq += (p.weight * p.weight);
        if (sumsq <= 0.0) return 0.0;
        return 1.0 / sumsq;
    }

    void resampleIfNeeded() {
        double neff = effectiveSampleSize();
        if (neff < RESAMPLE_NEFF_RATIO * static_cast<double>(particles.size())) {
            systematicResample();
        }
    }

    void systematicResample() {
        std::vector<Particle> newParticles;
        newParticles.reserve(particles.size());
        std::vector<double> cdf(particles.size(), 0.0);
        cdf[0] = particles[0].weight;
        for (size_t i = 1; i < particles.size(); ++i) cdf[i] = cdf[i-1] + particles[i].weight;
        std::uniform_real_distribution<double> u(0.0, 1.0 / static_cast<double>(particles.size()));
        double start = u(rng);
        double step = 1.0 / static_cast<double>(particles.size());
        size_t idx = 0;
        for (size_t i = 0; i < particles.size(); ++i) {
            double target = start + i * step;
            while (idx < cdf.size() && target > cdf[idx]) ++idx;
            Particle p = particles[std::min(idx, particles.size()-1)];
            p.weight = 1.0 / static_cast<double>(particles.size());
            std::normal_distribution<double> jx(0.0, MOTION_NOISE_XY_STD * 0.05);
            std::normal_distribution<double> jy(0.0, MOTION_NOISE_XY_STD * 0.05);
            std::normal_distribution<double> jt(0.0, MOTION_NOISE_THETA_STD * 0.05);
            p.pose.x = std::clamp(p.pose.x + jx(rng), 0.0, FIELD_WIDTH_MM);
            p.pose.y = std::clamp(p.pose.y + jy(rng), 0.0, FIELD_LENGTH_MM);
            p.pose.theta = wrapAngle(p.pose.theta + jt(rng));
            newParticles.push_back(p);
        }
        particles.swap(newParticles);
    }

    Pose estimatePose() const {
        double x = 0.0, y = 0.0, sinSum = 0.0, cosSum = 0.0;
        for (const auto &p : particles) {
            x += p.pose.x * p.weight;
            y += p.pose.y * p.weight;
            sinSum += std::sin(p.pose.theta) * p.weight;
            cosSum += std::cos(p.pose.theta) * p.weight;
        }
        Pose est; est.x = x; est.y = y; est.theta = std::atan2(sinSum, cosSum);
        return est;
    }

    void step(double dx_robot, double dy_robot, double dtheta) {
        motionUpdate(dx_robot, dy_robot, dtheta);
        measurementUpdateAndNormalize();
        resampleIfNeeded();
        Pose est = estimatePose();
        chassis.setPose(est.x, est.y, est.theta);
    }

    Pose getEstimate() const { return estimatePose(); }

    // Absolute pose reset using sensor pairs:
    // - X from left/right pair (if both valid, average; if one valid, use it)
    // - Y from front/back pair similarly
    bool absoluteSensorPoseReset() {
        int front_read = frontDist.get();
        int right_read = rightDist.get();
        int back_read  = backDist.get();
        int left_read  = leftDist.get();

        bool validF = (front_read >= SENSOR_MIN_MM && front_read <= SENSOR_MAX_MM);
        bool validR = (right_read >= SENSOR_MIN_MM && right_read <= SENSOR_MAX_MM);
        bool validB = (back_read  >= SENSOR_MIN_MM && back_read  <= SENSOR_MAX_MM);
        bool validL = (left_read  >= SENSOR_MIN_MM && left_read  <= SENSOR_MAX_MM);

        // Need at least one of each axis (x and y)
        if (!( (validL || validR) && (validF || validB) )) return false;

        // Compute robot_to_left_wall using left sensor: left_read - (-LEFT_SENSOR_X)  where -LEFT_SENSOR_X is leftwards offset
        double x_from_left = NAN;
        double x_from_right = NAN;
        if (validL) {
            double left_sensor_world = static_cast<double>(left_read);
            double robot_left_to_wall = left_sensor_world - (-LEFT_SENSOR_X); // left sensor X negative => -LEFT_SENSOR_X is distance from origin toward left wall
            x_from_left = robot_left_to_wall;
        }
        if (validR) {
            double right_sensor_world = static_cast<double>(right_read);
            double robot_right_to_wall = right_sensor_world - RIGHT_SENSOR_X; // RIGHT_SENSOR_X positive distance from origin to right sensor
            // distance from left wall to robot origin = FIELD_WIDTH - robot_right_to_wall
            x_from_right = FIELD_WIDTH_MM - robot_right_to_wall;
        }

        double x_est;
        if (!std::isnan(x_from_left) && !std::isnan(x_from_right)) {
            // average for robustness
            x_est = 0.5 * (x_from_left + x_from_right);
        } else if (!std::isnan(x_from_left)) {
            x_est = x_from_left;
        } else {
            x_est = x_from_right;
        }

        // Y estimates via front/back
        double y_from_front = NAN;
        double y_from_back = NAN;
        if (validF) {
            double front_sensor_world = static_cast<double>(front_read);
            double robot_front_to_wall = front_sensor_world - FRONT_SENSOR_Y;
            // robot origin Y = FIELD_LENGTH - robot_front_to_wall
            y_from_front = FIELD_LENGTH_MM - robot_front_to_wall;
        }
        if (validB) {
            double back_sensor_world = static_cast<double>(back_read);
            double robot_back_to_wall = back_sensor_world - (-BACK_SENSOR_Y); // BACK_SENSOR_Y negative => -BACK_SENSOR_Y distance behind origin
            // robot origin Y = robot_back_to_wall
            y_from_back = robot_back_to_wall;
        }

        double y_est;
        if (!std::isnan(y_from_front) && !std::isnan(y_from_back)) {
            y_est = 0.5 * (y_from_front + y_from_back);
        } else if (!std::isnan(y_from_front)) {
            y_est = y_from_front;
        } else {
            y_est = y_from_back;
        }

        if (x_est < 0.0 || x_est > FIELD_WIDTH_MM || y_est < 0.0 || y_est > FIELD_LENGTH_MM) {
            return false;
        }

        Pose current = getEstimate();
        Pose p; p.x = x_est; p.y = y_est; p.theta = current.theta;
        chassis.setPose(p.x, p.y, p.theta);
        initAroundPose(p, 120.0, 0.12);
        return true;
    }

    const std::vector<Particle>& getParticles() const { return particles; }

private:
    lemlib::Chassis& chassis;
    pros::Distance& frontDist;
    pros::Distance& rightDist;
    pros::Distance& backDist;
    pros::Distance& leftDist;
    std::vector<Particle> particles;

    // methods below are same as public ones but accessible in class
};

// ---------------------------
// Example usage glue (create sensors & instance)
// ---------------------------
static pros::Distance frontDist(FRONT_DIST_PORT);
static pros::Distance rightDist(RIGHT_DIST_PORT);
static pros::Distance backDist(BACK_DIST_PORT);
static pros::Distance leftDist(LEFT_DIST_PORT);

// Provide your actual lemlib::Chassis named 'chassis' in your project.
// extern lemlib::Chassis chassis;
static MCL4* globalMCL4 = nullptr;

static Pose lastOdoPose = {0.0, 0.0, 0.0};
static bool odoInitialized = false;

static void mcl4UpdateFromOdometryLoop(lemlib::Chassis& chassisRef) {
    if (!globalMCL4) return;
    Pose current = { chassisRef.getPose().x, chassisRef.getPose().y, chassisRef.getPose().theta };
    if (!odoInitialized) {
        lastOdoPose = current;
        odoInitialized = true;
        return;
    }
    double dx_world = current.x - lastOdoPose.x;
    double dy_world = current.y - lastOdoPose.y;
    double dtheta   = wrapAngle(current.theta - lastOdoPose.theta);

    double c = std::cos(lastOdoPose.theta);
    double s = std::sin(lastOdoPose.theta);
    double dx_robot =  c * dx_world + s * dy_world;
    double dy_robot = -s * dx_world + c * dy_world;

    globalMCL4->step(dx_robot, dy_robot, dtheta);
    lastOdoPose = current;
}

static void setupMCL4(lemlib::Chassis& chassisRef) {
    if (globalMCL4) { delete globalMCL4; globalMCL4 = nullptr; }
    globalMCL4 = new MCL4(chassisRef, frontDist, rightDist, backDist, leftDist);
    // Optionally init around known start pose:
    // Pose start = { 200.0, 200.0, 0.0 };
    // globalMCL4->initAroundPose(start, 100.0, 0.1);
}
