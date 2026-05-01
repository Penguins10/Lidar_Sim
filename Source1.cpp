
#include <iostream>
#include <vector>
#include <string>
#include <cmath>
#include <algorithm>
#include <random>
#include <limits>
#include <chrono>
#include <thread>
#include <iomanip>

class FakeRoverScenario
{
public:
    FakeRoverScenario()
        : start_distance_m_(2.50),
        closest_distance_m_(0.75),
        tof_trigger_distance_m_(1.50),
        backup_trigger_distance_m_(0.80),
        speed_mps_(0.25),
        rng_(std::random_device{}()),
        noise_dist_(-0.03, 0.03)
    {
        total_time_s_ = ((start_distance_m_ - closest_distance_m_) / speed_mps_) * 2.0;
    }

    void run()
    {
        std::cout << "=== Rover ToF + LiDAR Simulation ===\n\n";

        double elapsed_s = 0.0;
        const double dt = 0.1;

        bool backing_up = false;
        double object_distance_m = start_distance_m_;

        while (elapsed_s <= total_time_s_)
        {
            updateSimulation(elapsed_s, dt, object_distance_m, backing_up);
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
            elapsed_s += dt;
        }

        std::cout << "\nSimulation complete.\n";
    }

private:
    std::string last_hazard_ = "NONE";
    bool tof_was_triggered_ = false;
    bool backup_started_ = false;
    bool safe_stop_printed_ = false;

    struct ScanSummary
    {
        double min_distance;
        int min_angle_deg;
        std::string hazard_level;
    };

    static double clampValue(double v, double min, double max)
    {
        if (v < min) return min;
        if (v > max) return max;
        return v;
    }

    void updateSimulation(double t, double dt, double& dist, bool& backing_up)
    {
        if (!backing_up)
        {
            dist -= speed_mps_ * dt;

            if (dist <= backup_trigger_distance_m_)
            {
                dist = backup_trigger_distance_m_;
                backing_up = true;

                if (!backup_started_)
                {
                    std::cout << "Time: " << t << " s | BACKUP INITIATED\n";
                    backup_started_ = true;
                }
            }
        }
        else
        {
            dist += speed_mps_ * dt;

            if (dist >= start_distance_m_ && !safe_stop_printed_)
            {
                std::cout << "Time: " << t << " s | SAFE STOP REACHED\n";
                safe_stop_printed_ = true;
            }
        }

        dist = clampValue(dist, closest_distance_m_, start_distance_m_);

        double tof = applyNoise(dist, 0.05, 6.0);
        bool tof_triggered = (tof <= tof_trigger_distance_m_);

        // ToF trigger event
        if (tof_triggered && !tof_was_triggered_)
        {
            std::cout << "Time: " << t << " s | ToF TRIGGERED at " << tof << " m\n";
            std::cout << "   -> Performing simulated 3D LiDAR scan...\n";
            tof_was_triggered_ = true;
        }

        if (!tof_triggered) return;

        std::vector<double> scan = buildScan(dist);
        ScanSummary summary = summarize(scan);

        // Print when hazard changes
        if (summary.hazard_level != last_hazard_)
        {
            std::cout << std::fixed << std::setprecision(2)
                << "Time: " << t << " s | "
                << "Min Distance: " << summary.min_distance << " m @ "
                << summary.min_angle_deg << " deg | Hazard: "
                << summary.hazard_level << "\n";

            last_hazard_ = summary.hazard_level;
        }
    }

    std::vector<double> buildScan(double dist)
    {
        std::vector<double> scan(181, 4.5);

        for (double& v : scan)
            v = applyNoise(v, 0.05, 6.0);

        for (int a = -20; a <= 20; a++)
            scan[a + 90] = applyNoise(dist, 0.05, 6.0);

        return scan;
    }

    ScanSummary summarize(const std::vector<double>& scan)
    {
        ScanSummary s{};
        s.min_distance = std::numeric_limits<double>::infinity();

        for (int a = -90; a <= 90; a++)
        {
            double v = scan[a + 90];
            if (v < s.min_distance)
            {
                s.min_distance = v;
                s.min_angle_deg = a;
            }
        }

        if (s.min_distance < 0.8)
            s.hazard_level = "HIGH";
        else if (s.min_distance < 1.5)
            s.hazard_level = "MEDIUM";
        else
            s.hazard_level = "LOW";

        return s;
    }

    double applyNoise(double v, double min, double max)
    {
        double n = v + noise_dist_(rng_);
        return clampValue(n, min, max);
    }

    double start_distance_m_;
    double closest_distance_m_;
    double tof_trigger_distance_m_;
    double backup_trigger_distance_m_;
    double speed_mps_;
    double total_time_s_;

    std::mt19937 rng_;
    std::uniform_real_distribution<double> noise_dist_;
};

int main()
{
    FakeRoverScenario sim;
    sim.run();
    return 0;
}
