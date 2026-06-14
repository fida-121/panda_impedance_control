// =============================================================================
// impedance_ga_tuner.cpp
//
// Genetic Algorithm Auto-Tuner for Cartesian Impedance Control
// Franka Emika Panda | libfranka | Eigen
//
// Architecture:
//   Individual         – one parameter set (Ks, Kr, Dt, Dr) + fitness
//   Population         – vector of Individuals + GA bookkeeping
//   FitnessEvaluator   – scores a logged trial
//   TrialRunner        – executes one robot experiment
//   GeneticAlgorithm   – orchestrates evolution
//   Logger             – CSV logging for every trial and generation summary
//
// Usage:
//   ./impedance_ga_tuner <robot_ip>
//
// Safety: all parameter bounds are hard-clamped before execution.
//         Runtime oscillation detector aborts dangerous trials.
//         Infeasible/aborted individuals receive fitness = 1e9.
// =============================================================================

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <ctime>
#include <fstream>
#include <functional>
#include <iomanip>
#include <iostream>
#include <limits>
#include <numeric>
#include <random>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

#include <Eigen/Dense>

#include <franka/duration.h>
#include <franka/exception.h>
#include <franka/model.h>
#include <franka/robot.h>

#include "examples_common.h"

// =============================================================================
// ── Constants & Configuration ─────────────────────────────────────────────────
// =============================================================================

struct GAConfig {
    // ── GA Hyperparameters ────────────────────────────────────────────────
    int    population_size    = 12;
    int    max_generations    = 15;
    double crossover_rate     = 0.85;
    double mutation_rate      = 0.15;   // per-gene probability
    double mutation_sigma_frac= 0.05;   // fraction of range
    double blx_alpha          = 0.3;    // BLX-α extrapolation
    int    tournament_k       = 3;
    int    elite_count        = 2;

    // ── Parameter Bounds ─────────────────────────────────────────────────
    //   gene index: 0=Ks, 1=Kr, 2=Dt, 3=Dr
    std::array<double, 4> lower = { 100.0,  5.0, 1.5, 1.5 };
    std::array<double, 4> upper = { 250.0, 20.0, 2.7, 2.7 };

    // ── Safety Thresholds ─────────────────────────────────────────────────
    // max_position_error_abort must exceed the initial excitation displacement
    // (~0.45 m for this q_away config). Set to 0.55 m so the check only fires
    // if the robot actively diverges BEYOND its starting excitation distance.
    double max_position_error_abort = 0.55;   // m
    double min_damping_ratio        = 0.65;   // zeta = D/2; reject if below
    double max_torque_norm          = 50.0;   // Nm
    // Oscillation limit: counts sign-reversals in error derivative, but only
    // when the change exceeds noise_deadband_m. Noise at 1 kHz would trivially
    // trigger hundreds of crossings per second without a deadband.
    // 20 real oscillations in 5 s = clearly unstable. Noise crossings filtered out.
    int    osc_zero_cross_limit     = 20;
    double osc_noise_deadband_m     = 0.002;  // m — ignore derivative changes < 2 mm
    // Grace period: skip position-error + oscillation checks for first N ticks.
    // At 1 kHz: 1500 ticks = 1.5 s. Lets the initial transient develop.
    // Torque abort is always active from tick 0.
    int    safety_grace_ticks       = 1500;

    // ── Fitness Weights ───────────────────────────────────────────────────
    double w_rms       = 1.0;
    double w_max       = 0.5;
    double w_settle    = 0.3;
    double w_osc       = 0.2;
    double w_overshoot = 0.3;
    double settle_threshold = 0.005;   // m

    // ── Robot / Trial Settings ────────────────────────────────────────────
    double impedance_duration_sec = 5.0;
    double infeasible_penalty     = 1e9;
};

// =============================================================================
// ── Data Structures ────────────────────────────────────────────────────────────
// =============================================================================

struct EEDataPoint {
    double time_ms;
    double x, y, z;
    double eq_x, eq_y, eq_z;
};

struct Individual {
    // genes: [Ks, Kr, Dt, Dr]
    std::array<double, 4> genes = {150.0, 10.0, 2.0, 2.0};
    double fitness    = std::numeric_limits<double>::max();
    bool   evaluated  = false;
    bool   aborted    = false;
    std::vector<EEDataPoint> log;   // filled after trial execution

    double Ks() const { return genes[0]; }
    double Kr() const { return genes[1]; }
    double Dt() const { return genes[2]; }
    double Dr() const { return genes[3]; }
};

// =============================================================================
// ── Logger ─────────────────────────────────────────────────────────────────────
// =============================================================================

class Logger {
public:
    explicit Logger(const std::string& csv_path)
        : csv_file_(csv_path), gen_file_(csv_path + "_generations.csv") {
        csv_file_ << "generation,trial_id,phase,Ks,Kr,Dt,Dr,"
                     "time_ms,x,y,z,eq_x,eq_y,eq_z\n";
        csv_file_.flush();

        gen_file_ << "generation,best_Ks,best_Kr,best_Dt,best_Dr,best_fitness,"
                     "mean_fitness,worst_fitness\n";
        gen_file_.flush();
    }

    void logRow(int gen, int trial_id, const std::string& phase,
                const Individual& ind,
                double x, double y, double z,
                double eq_x, double eq_y, double eq_z,
                double time_ms) {
        std::lock_guard<std::mutex> lk(mtx_);
        csv_file_ << gen << "," << trial_id << "," << phase << ","
                  << ind.Ks() << "," << ind.Kr() << ","
                  << ind.Dt() << "," << ind.Dr() << ","
                  << time_ms << ","
                  << x << "," << y << "," << z << ","
                  << eq_x << "," << eq_y << "," << eq_z << "\n";
        csv_file_.flush();
    }

    void logGeneration(int gen, const std::vector<Individual>& pop) {
        // assumes pop is sorted ascending by fitness
        double best  = pop.front().fitness;
        double worst = pop.back().fitness;
        double mean  = 0;
        int    valid = 0;
        for (auto& ind : pop) {
            if (ind.fitness < 1e8) { mean += ind.fitness; valid++; }
        }
        if (valid) mean /= valid;

        gen_file_ << gen << ","
                  << pop.front().Ks() << "," << pop.front().Kr() << ","
                  << pop.front().Dt() << "," << pop.front().Dr() << ","
                  << best << "," << mean << "," << worst << "\n";
        gen_file_.flush();

        std::cout << "  Generation " << gen
                  << " | Best=" << std::fixed << std::setprecision(5) << best
                  << " | Mean=" << mean
                  << " | [Ks=" << pop.front().Ks()
                  << " Kr=" << pop.front().Kr()
                  << " Dt=" << pop.front().Dt()
                  << " Dr=" << pop.front().Dr() << "]\n";
    }

private:
    std::ofstream csv_file_;
    std::ofstream gen_file_;
    std::mutex    mtx_;
};

// =============================================================================
// ── FitnessEvaluator ──────────────────────────────────────────────────────────
// =============================================================================

class FitnessEvaluator {
public:
    explicit FitnessEvaluator(const GAConfig& cfg) : cfg_(cfg) {}

    // Compute composite fitness from logged EE data.
    // Lower fitness = better.
    double evaluate(const std::vector<EEDataPoint>& data) const {
        if (data.size() < 5) return cfg_.infeasible_penalty;

        // 1. Position errors (scalar distance from equilibrium)
        std::vector<double> errors;
        errors.reserve(data.size());
        for (const auto& p : data) {
            double dx = p.x - p.eq_x;
            double dy = p.y - p.eq_y;
            double dz = p.z - p.eq_z;
            errors.push_back(std::sqrt(dx*dx + dy*dy + dz*dz));
        }

        // 2. RMS error
        double rms = 0;
        for (double e : errors) rms += e * e;
        rms = std::sqrt(rms / errors.size());

        // 3. Max error
        double e_max = *std::max_element(errors.begin(), errors.end());

        // 4. Settling time
        //    First time index where error drops and stays below threshold
        double t_settle = cfg_.impedance_duration_sec;
        {
            double threshold = cfg_.settle_threshold;
            int    n = static_cast<int>(errors.size());
            int    window = std::max(5, n / 20);   // last 5% of samples
            for (int i = 0; i < n - window; i++) {
                bool settled = true;
                for (int j = i; j < i + window; j++) {
                    if (errors[j] > threshold) { settled = false; break; }
                }
                if (settled) {
                    t_settle = data[i].time_ms / 1000.0;
                    break;
                }
            }
        }

        // 5. Oscillation penalty — count direction reversals
        int reversals = 0;
        for (int i = 1; i + 1 < static_cast<int>(errors.size()); i++) {
            double d1 = errors[i]   - errors[i-1];
            double d2 = errors[i+1] - errors[i];
            if (d1 * d2 < 0) reversals++;
        }
        double p_osc = static_cast<double>(reversals) / errors.size();

        // 6. Overshoot penalty
        //    Relative to initial displacement at start of impedance phase
        double e0 = errors.empty() ? 1.0 : errors.front();
        double overshoot = (e0 > 1e-6)
            ? std::max(0.0, (e_max - e0) / e0)
            : 0.0;

        double fitness = cfg_.w_rms       * rms
                       + cfg_.w_max       * e_max
                       + cfg_.w_settle    * t_settle
                       + cfg_.w_osc       * p_osc
                       + cfg_.w_overshoot * overshoot;

        return fitness;
    }

private:
    const GAConfig& cfg_;
};

// =============================================================================
// ── TrialRunner ───────────────────────────────────────────────────────────────
// =============================================================================

class TrialRunner {
public:
    TrialRunner(franka::Robot& robot, franka::Model& model, const GAConfig& cfg)
        : robot_(robot), model_(model), cfg_(cfg) {}

    // Joint configurations — same as original code.
    // Declared as non-static const to avoid the C++14 ODR requirement for
    // out-of-class definitions of static constexpr aggregate members.
    const std::array<double, 7> Q_HOME = {{
        0, -M_PI_4, 0, -3 * M_PI_4, 0, M_PI_2, M_PI_4
    }};
    const std::array<double, 7> Q_AWAY = {{
        0.00662497, -0.752687, 0.641444, -2.26682, 0.452981, 1.57079, 1.28147
    }};

    // Set equilibrium (called once after moving to home)
    void captureEquilibrium() {
        franka::RobotState s = robot_.readOnce();
        Eigen::Affine3d T(Eigen::Matrix4d::Map(s.O_T_EE.data()));
        position_d_    = T.translation();
        orientation_d_ = Eigen::Quaterniond(T.rotation());
        eq_captured_   = true;
    }

    // Move robot using MotionGenerator with optional per-tick callback
    void moveToJoints(const std::array<double, 7>& q_target,
                      std::function<void(const franka::RobotState&)> tick_cb = nullptr) {
        MotionGenerator generator(0.5, q_target);
        size_t count = 0;
        robot_.control([&](const franka::RobotState& state,
                           franka::Duration period) -> franka::JointPositions {
            if (tick_cb && count % 100 == 0) tick_cb(state);
            count++;
            return generator(state, period);
        });
    }

    // Execute one full impedance trial for an Individual.
    // Fills ind.log with impedance-phase EE data.
    // Returns true if trial completed normally, false if aborted.
    bool runTrial(Individual& ind, int gen, int trial_id, Logger& logger,
                  std::chrono::steady_clock::time_point experiment_start) {
        if (!eq_captured_) {
            std::cerr << "ERROR: equilibrium not captured before runTrial\n";
            ind.aborted = true;
            return false;
        }

        auto elapsed_ms = [&]() -> double {
            return std::chrono::duration<double, std::milli>(
                std::chrono::steady_clock::now() - experiment_start).count();
        };

        double eq_x = position_d_.x();
        double eq_y = position_d_.y();
        double eq_z = position_d_.z();

        // ── MOVE_AWAY ─────────────────────────────────────────────────────
        std::cout << "  [Trial " << trial_id << "] MOVE_AWAY\n";
        moveToJoints(Q_AWAY, [&](const franka::RobotState& s) {
            logger.logRow(gen, trial_id, "MOVE_AWAY", ind,
                          s.O_T_EE[12], s.O_T_EE[13], s.O_T_EE[14],
                          eq_x, eq_y, eq_z, elapsed_ms());
        });

        // ── Build stiffness / damping matrices ────────────────────────────
        Eigen::MatrixXd stiffness(6,6), damping(6,6);
        stiffness.setZero();
        stiffness.topLeftCorner(3,3)     = ind.Ks() * Eigen::MatrixXd::Identity(3,3);
        stiffness.bottomRightCorner(3,3) = ind.Kr() * Eigen::MatrixXd::Identity(3,3);
        damping.setZero();
        damping.topLeftCorner(3,3)     = ind.Dt() * std::sqrt(ind.Ks()) * Eigen::MatrixXd::Identity(3,3);
        damping.bottomRightCorner(3,3) = ind.Dr() * std::sqrt(ind.Kr()) * Eigen::MatrixXd::Identity(3,3);

        // ── IMPEDANCE phase ───────────────────────────────────────────────
        std::cout << "  [Trial " << trial_id << "] IMPEDANCE "
                  << "[Ks=" << ind.Ks() << " Kr=" << ind.Kr()
                  << " Dt=" << ind.Dt() << " Dr=" << ind.Dr() << "]\n";

        std::atomic<bool> running{true};
        std::atomic<bool> safety_abort{false};
        size_t count = 0;
        int    zero_crossings = 0;
        double prev_error_dot = 0.0;
        double prev_error_norm = 0.0;
        double initial_error_norm = -1.0;   // set on first tick; used as abort baseline

        std::thread timer_thread([&]() {
            std::this_thread::sleep_for(
                std::chrono::duration<double>(cfg_.impedance_duration_sec));
            running = false;
        });

        ind.log.clear();

        try {
            robot_.control([&](const franka::RobotState& rs,
                               franka::Duration) -> franka::Torques {

                if (!running || safety_abort) {
                    return franka::MotionFinished(
                        franka::Torques(std::array<double,7>{0,0,0,0,0,0,0}));
                }

                // ── Kinematics ────────────────────────────────────────────
                std::array<double,7>  coriolis_arr = model_.coriolis(rs);
                std::array<double,42> jacobian_arr =
                    model_.zeroJacobian(franka::Frame::kEndEffector, rs);

                Eigen::Map<const Eigen::Matrix<double,7,1>> coriolis(coriolis_arr.data());
                Eigen::Map<const Eigen::Matrix<double,6,7>> jacobian(jacobian_arr.data());
                Eigen::Map<const Eigen::Matrix<double,7,1>> dq(rs.dq.data());
                Eigen::Affine3d    T(Eigen::Matrix4d::Map(rs.O_T_EE.data()));
                Eigen::Vector3d    position(T.translation());
                Eigen::Quaterniond orientation(T.rotation());

                // ── Error ─────────────────────────────────────────────────
                Eigen::Matrix<double,6,1> error;
                error.head(3) << position - position_d_;
                if (orientation_d_.coeffs().dot(orientation.coeffs()) < 0.0)
                    orientation.coeffs() << -orientation.coeffs();
                Eigen::Quaterniond eq(orientation.inverse() * orientation_d_);
                error.tail(3) << eq.x(), eq.y(), eq.z();
                error.tail(3) << -T.rotation() * error.tail(3);

                double pos_error_norm = error.head(3).norm();

                // ── Record initial displacement on first tick ─────────────
                if (initial_error_norm < 0.0)
                    initial_error_norm = pos_error_norm;

                // ── Safety: torque norm (always active, no grace period) ───
                Eigen::VectorXd tau_task(7);
                tau_task << jacobian.transpose() *
                            (-stiffness * error - damping * (jacobian * dq));
                Eigen::VectorXd tau_d = tau_task + coriolis;
                if (tau_d.norm() > cfg_.max_torque_norm) {
                    safety_abort = true;
                    std::cerr << "\n  [SAFETY] Torque norm " << tau_d.norm()
                              << " Nm exceeded limit. Aborting trial.\n";
                    return franka::MotionFinished(
                        franka::Torques(std::array<double,7>{0,0,0,0,0,0,0}));
                }

                // ── Safety checks after grace period only ─────────────────
                if (static_cast<int>(count) > cfg_.safety_grace_ticks) {

                    // Abort if error has GROWN beyond initial displacement + margin.
                    // This catches divergence while ignoring the expected large
                    // initial offset when starting from the excitation position.
                    double abort_limit = initial_error_norm + cfg_.max_position_error_abort;
                    if (pos_error_norm > abort_limit) {
                        safety_abort = true;
                        std::cerr << "\n  [SAFETY] Position error " << pos_error_norm
                                  << " m (limit=" << abort_limit
                                  << " m). Aborting trial.\n";
                        return franka::MotionFinished(
                            franka::Torques(std::array<double,7>{0,0,0,0,0,0,0}));
                    }

                    // Oscillation detection — sampled at 100 Hz (every 10 ticks)
                    // and gated by a deadband to reject encoder noise.
                    if (count % 10 == 0) {
                        double delta = pos_error_norm - prev_error_norm;
                        // Only count a reversal when the change is larger than
                        // the noise deadband — filters out sub-millimetre jitter.
                        if (std::abs(delta) > cfg_.osc_noise_deadband_m) {
                            if (prev_error_dot * delta < 0.0) zero_crossings++;
                            prev_error_dot = delta;
                        }
                        prev_error_norm = pos_error_norm;
                    }
                    if (zero_crossings > cfg_.osc_zero_cross_limit) {
                        safety_abort = true;
                        std::cerr << "\n  [SAFETY] Excessive oscillations ("
                                  << zero_crossings << ") detected. Aborting trial.\n";
                        return franka::MotionFinished(
                            franka::Torques(std::array<double,7>{0,0,0,0,0,0,0}));
                    }
                }

                // ── Logging ───────────────────────────────────────────────
                if (count % 100 == 0) {
                    EEDataPoint pt;
                    pt.time_ms = elapsed_ms();
                    pt.x = rs.O_T_EE[12]; pt.y = rs.O_T_EE[13]; pt.z = rs.O_T_EE[14];
                    pt.eq_x = eq_x; pt.eq_y = eq_y; pt.eq_z = eq_z;
                    ind.log.push_back(pt);

                    logger.logRow(gen, trial_id, "IMPEDANCE", ind,
                                  pt.x, pt.y, pt.z, eq_x, eq_y, eq_z, pt.time_ms);
                }
                count++;

                // ── Control output ────────────────────────────────────────
                std::array<double,7> out{};
                Eigen::VectorXd::Map(out.data(), 7) = tau_d;
                return out;
            });
        } catch (const franka::Exception& ex) {
            std::cerr << "  [FRANKA EXCEPTION] " << ex.what() << "\n";
            safety_abort = true;
        }

        if (timer_thread.joinable()) timer_thread.join();

        if (safety_abort.load()) {
            ind.aborted = true;
            // ── MOVE_RETURN even after abort ──────────────────────────────
            std::cout << "  [Trial " << trial_id << "] Returning home after abort...\n";
            try { moveToJoints(Q_HOME); } catch (...) {}
            return false;
        }

        // ── MOVE_RETURN ───────────────────────────────────────────────────
        std::cout << "  [Trial " << trial_id << "] MOVE_RETURN\n";
        moveToJoints(Q_HOME, [&](const franka::RobotState& s) {
            logger.logRow(gen, trial_id, "MOVE_RETURN", ind,
                          s.O_T_EE[12], s.O_T_EE[13], s.O_T_EE[14],
                          eq_x, eq_y, eq_z, elapsed_ms());
        });

        return true;
    }

private:
    franka::Robot&     robot_;
    franka::Model&     model_;
    const GAConfig&    cfg_;
    Eigen::Vector3d    position_d_{Eigen::Vector3d::Zero()};
    Eigen::Quaterniond orientation_d_{Eigen::Quaterniond::Identity()};
    bool               eq_captured_ = false;
};

// =============================================================================
// ── GeneticAlgorithm ──────────────────────────────────────────────────────────
// =============================================================================

class GeneticAlgorithm {
public:
    explicit GeneticAlgorithm(const GAConfig& cfg)
        : cfg_(cfg), rng_(std::random_device{}()) {}

    // ── Population initialization ──────────────────────────────────────────
    std::vector<Individual> initPopulation() const {
        std::vector<Individual> pop;
        pop.reserve(cfg_.population_size);

        std::mt19937 rng(42);  // deterministic seed for reproducibility
        for (int i = 0; i < cfg_.population_size; i++) {
            Individual ind;
            for (int g = 0; g < 4; g++) {
                std::uniform_real_distribution<double> dist(
                    cfg_.lower[g], cfg_.upper[g]);
                ind.genes[g] = dist(rng);
            }
            pop.push_back(ind);
        }
        return pop;
    }

    // ── Feasibility check ──────────────────────────────────────────────────
    bool isFeasible(const Individual& ind) const {
        for (int g = 0; g < 4; g++) {
            if (ind.genes[g] < cfg_.lower[g] || ind.genes[g] > cfg_.upper[g])
                return false;
        }
        // Damping ratio check: ζ = D/2 >= min_damping_ratio
        if (ind.Dt() / 2.0 < cfg_.min_damping_ratio) return false;
        if (ind.Dr() / 2.0 < cfg_.min_damping_ratio) return false;
        return true;
    }

    // ── Clamp to bounds ────────────────────────────────────────────────────
    void clampToBounds(Individual& ind) const {
        for (int g = 0; g < 4; g++) {
            if (ind.genes[g] < cfg_.lower[g]) ind.genes[g] = cfg_.lower[g];
            if (ind.genes[g] > cfg_.upper[g]) ind.genes[g] = cfg_.upper[g];
        }
    }

    // ── Tournament selection (k=cfg_.tournament_k) ────────────────────────
    //    Assumes lower fitness = better
    const Individual& tournamentSelect(const std::vector<Individual>& pop) {
        std::uniform_int_distribution<int> dist(0, static_cast<int>(pop.size())-1);
        int best_idx = dist(rng_);
        for (int i = 1; i < cfg_.tournament_k; i++) {
            int idx = dist(rng_);
            if (pop[idx].fitness < pop[best_idx].fitness)
                best_idx = idx;
        }
        return pop[best_idx];
    }

    // ── BLX-α crossover ───────────────────────────────────────────────────
    std::pair<Individual,Individual> blxCrossover(const Individual& p1,
                                                   const Individual& p2) {
        Individual c1, c2;
        std::uniform_real_distribution<double> u01(0.0, 1.0);

        for (int g = 0; g < 4; g++) {
            double lo  = std::min(p1.genes[g], p2.genes[g]);
            double hi  = std::max(p1.genes[g], p2.genes[g]);
            double rng = hi - lo;
            double ext_lo = lo - cfg_.blx_alpha * rng;
            double ext_hi = hi + cfg_.blx_alpha * rng;

            std::uniform_real_distribution<double> dist(ext_lo, ext_hi);
            c1.genes[g] = dist(rng_);
            c2.genes[g] = dist(rng_);
        }
        clampToBounds(c1);
        clampToBounds(c2);
        return {c1, c2};
    }

    // ── Gaussian mutation ─────────────────────────────────────────────────
    void mutate(Individual& ind, int generation) {
        std::uniform_real_distribution<double> u01(0.0, 1.0);

        // Adaptive sigma: linear decay from sigma_0 to 0.2*sigma_0
        double progress = static_cast<double>(generation) / cfg_.max_generations;
        double sigma_scale = 1.0 - 0.8 * progress;

        for (int g = 0; g < 4; g++) {
            if (u01(rng_) < cfg_.mutation_rate) {
                double range  = cfg_.upper[g] - cfg_.lower[g];
                double sigma  = cfg_.mutation_sigma_frac * range * sigma_scale;
                std::normal_distribution<double> ndist(0.0, sigma);
                ind.genes[g] += ndist(rng_);
            }
        }
        clampToBounds(ind);
    }

    // ── Evolve one generation ─────────────────────────────────────────────
    //    pop must be sorted ascending by fitness before calling
    std::vector<Individual> evolve(const std::vector<Individual>& pop, int generation) {
        std::vector<Individual> next_pop;
        next_pop.reserve(cfg_.population_size);

        // Elitism: carry top elite_count individuals unchanged
        for (int i = 0; i < cfg_.elite_count && i < static_cast<int>(pop.size()); i++) {
            next_pop.push_back(pop[i]);
            next_pop.back().log.clear();      // free memory
            next_pop.back().evaluated = false; // will not be re-run (already has fitness)
            next_pop.back().evaluated = true;  // already evaluated — skip re-trial
        }

        std::uniform_real_distribution<double> u01(0.0, 1.0);

        while (static_cast<int>(next_pop.size()) < cfg_.population_size) {
            const Individual& parent1 = tournamentSelect(pop);
            const Individual& parent2 = tournamentSelect(pop);

            Individual child1, child2;
            if (u01(rng_) < cfg_.crossover_rate) {
                std::pair<Individual,Individual> children = blxCrossover(parent1, parent2);
                child1 = children.first;
                child2 = children.second;
            } else {
                child1 = parent1;
                child2 = parent2;
            }

            mutate(child1, generation);
            mutate(child2, generation);

            // Reset evaluation state for new children
            child1.evaluated = false;
            child1.aborted   = false;
            child1.fitness   = std::numeric_limits<double>::max();
            child1.log.clear();

            child2.evaluated = false;
            child2.aborted   = false;
            child2.fitness   = std::numeric_limits<double>::max();
            child2.log.clear();

            // Feasibility check: reject and re-initialize if infeasible
            if (!isFeasible(child1)) child1.fitness = cfg_.infeasible_penalty;
            if (!isFeasible(child2)) child2.fitness = cfg_.infeasible_penalty;

            if (static_cast<int>(next_pop.size()) < cfg_.population_size)
                next_pop.push_back(child1);
            if (static_cast<int>(next_pop.size()) < cfg_.population_size)
                next_pop.push_back(child2);
        }

        return next_pop;
    }

private:
    const GAConfig& cfg_;
    std::mt19937    rng_;
};

// =============================================================================
// ── main ──────────────────────────────────────────────────────────────────────
// =============================================================================

int main(int argc, char** argv) {
    if (argc != 2) {
        std::cerr << "Usage: " << argv[0] << " <robot_ip>\n";
        return -1;
    }

    // ── Timestamped log filename ────────────────────────────────────────────
    auto now_t  = std::chrono::system_clock::now();
    auto t      = std::chrono::system_clock::to_time_t(now_t);
    std::tm* tm = std::localtime(&t);
    char fname[64];
    std::strftime(fname, sizeof(fname), "ga_log_%Y%m%d_%H%M%S.csv", tm);

    GAConfig           cfg;
    Logger             logger(fname);
    GeneticAlgorithm   ga(cfg);
    FitnessEvaluator   evaluator(cfg);

    auto experiment_start = std::chrono::steady_clock::now();

    std::cout << "==============================================\n"
              << "  Cartesian Impedance GA Auto-Tuner\n"
              << "  Population=" << cfg.population_size
              << " | Generations=" << cfg.max_generations << "\n"
              << "  Estimated time: ~"
              << (cfg.population_size * cfg.max_generations * 30 / 60)
              << " minutes\n"
              << "==============================================\n"
              << "Make sure the robot workspace is clear.\n"
              << "Press Enter to begin...\n";
    std::cin.ignore();

    try {
        franka::Robot robot(argv[1]);
        setDefaultBehavior(robot);
        franka::Model model = robot.loadModel();

        // ── Tighter collision thresholds for safe GA tuning ───────────────
        robot.setCollisionBehavior(
            {{ 40.0, 40.0, 36.0, 36.0, 32.0, 28.0, 24.0 }},
            {{ 40.0, 40.0, 36.0, 36.0, 32.0, 28.0, 24.0 }},
            {{ 40.0, 40.0, 40.0, 50.0, 50.0, 50.0 }},
            {{ 40.0, 40.0, 40.0, 50.0, 50.0, 50.0 }});

        TrialRunner runner(robot, model, cfg);

        // ── Move to home and capture equilibrium ──────────────────────────
        std::cout << "Moving to HOME position...\n";
        MotionGenerator home_gen(0.5, runner.Q_HOME);
        robot.control([&](const franka::RobotState& s,
                          franka::Duration p) -> franka::JointPositions {
            return home_gen(s, p);
        });
        runner.captureEquilibrium();
        std::cout << "Equilibrium captured.\n";

        // ── Initialize population ─────────────────────────────────────────
        std::vector<Individual> population = ga.initPopulation();

        // ── Generation loop ───────────────────────────────────────────────
        Individual global_best;
        global_best.fitness = std::numeric_limits<double>::max();

        for (int gen = 0; gen < cfg.max_generations; gen++) {
            std::cout << "\n══════════════════════════════════════════\n"
                      << "  Generation " << gen + 1
                      << " / " << cfg.max_generations << "\n"
                      << "══════════════════════════════════════════\n";

            int trial_id = gen * cfg.population_size;

            for (auto& ind : population) {
                trial_id++;

                if (ind.evaluated) {
                    std::cout << "  [Trial " << trial_id
                              << "] Skipping (elite, fitness="
                              << ind.fitness << ")\n";
                    continue;
                }

                // ── Safety pre-check ──────────────────────────────────────
                if (!ga.isFeasible(ind)) {
                    std::cout << "  [Trial " << trial_id
                              << "] INFEASIBLE — skipping\n";
                    ind.fitness   = cfg.infeasible_penalty;
                    ind.evaluated = true;
                    continue;
                }

                // ── Execute trial ─────────────────────────────────────────
                bool ok = runner.runTrial(ind, gen + 1, trial_id, logger,
                                          experiment_start);

                if (!ok || ind.aborted) {
                    ind.fitness   = cfg.infeasible_penalty;
                    ind.evaluated = true;
                    std::cout << "  [Trial " << trial_id << "] ABORTED — fitness=1e9\n";
                } else {
                    ind.fitness   = evaluator.evaluate(ind.log);
                    ind.evaluated = true;
                    std::cout << "  [Trial " << trial_id
                              << "] fitness=" << ind.fitness << "\n";
                }

                // ── Update global best ────────────────────────────────────
                if (ind.fitness < global_best.fitness) {
                    global_best = ind;
                    std::cout << "  ★ New global best! fitness="
                              << global_best.fitness << "\n";
                }
            }

            // ── Sort population by fitness ────────────────────────────────
            std::sort(population.begin(), population.end(),
                      [](const Individual& a, const Individual& b) {
                          return a.fitness < b.fitness;
                      });

            logger.logGeneration(gen + 1, population);

            // ── Evolve next generation (skip on last) ─────────────────────
            if (gen + 1 < cfg.max_generations) {
                population = ga.evolve(population, gen + 1);
            }
        }

        // ── Final result ──────────────────────────────────────────────────
        std::cout << "\n==============================================\n"
                  << "  GA OPTIMIZATION COMPLETE\n"
                  << "==============================================\n"
                  << "  Best parameters found:\n"
                  << "    Ks = " << global_best.Ks() << "\n"
                  << "    Kr = " << global_best.Kr() << "\n"
                  << "    Dt = " << global_best.Dt() << "\n"
                  << "    Dr = " << global_best.Dr() << "\n"
                  << "    Fitness = " << global_best.fitness << "\n"
                  << "==============================================\n"
                  << "  Logs saved to:\n"
                  << "    " << fname << "  (per-trial EE data)\n"
                  << "    " << fname << "_generations.csv  (per-gen summary)\n";

    } catch (const franka::Exception& ex) {
        std::cerr << "Franka exception: " << ex.what() << "\n";
        return -1;
    }

    return 0;
}
