#ifndef HELICOPTER_H
#define HELICOPTER_H

#include "village.h"
#include <vector>
#include <algorithm>
#include <numeric>
#include <string>
#include <iostream>

// Forward declarations
class ProblemInstance;
class Solution;

// Multi-objective optimization structures - MOVED UP before usage
struct TripQuality {
    double efficiency;      // Value per cost
    double coverage;        // Percentage of needs met
    double urgency;         // Priority based on village states
    double balance;         // How evenly distributed the aid is
    
    double overall_score() const {
        return efficiency * 0.4 + coverage * 0.3 + urgency * 0.2 + balance * 0.1;
    }
};

// Main scheduler for individual helicopter
class HelicopterScheduler {
private:
    ProblemInstance& problem;
    
public:
    HelicopterScheduler(ProblemInstance& problem);
    
    // Schedule trips for a specific helicopter
    std::vector<Trip> schedule_helicopter(int helicopter_id);
    
    // Create an optimal trip for the helicopter
    Trip create_optimal_trip(const Helicopter& helicopter, const City& home_city);
    
    // Scoring structure for villages
    struct VillageScore {
        int village_idx;
        double score;
        double distance;
        double potential_value;
    };
    
    // Helper methods
    std::vector<VillageScore> score_villages(const Helicopter& helicopter, const City& home_city);
    std::vector<int> select_villages_for_trip(const Helicopter& helicopter, 
                                             const City& home_city,
                                             const std::vector<VillageScore>& village_scores);
    std::vector<int> optimize_route(const City& home_city, const std::vector<int>& villages);
    
private:
    // Route optimization methods
    std::vector<int> nearest_neighbor_route(const City& home_city, const std::vector<int>& villages);
    void improve_route_2opt(std::vector<int>& route, const City& home_city);
    
    // Package allocation and distribution
    PackageAllocation calculate_package_allocation(const std::vector<int>& route, double weight_capacity);
    void distribute_packages_along_route(Trip& trip, const std::vector<int>& route, 
                                       const PackageAllocation& allocation);
    
    // Distance calculations
    double calculate_trip_distance(const City& home_city, const Trip& trip);
    double calculate_route_distance(const City& home_city, const std::vector<int>& route);
};

// Fleet coordinator for multiple helicopters
class HelicopterFleet {
private:
    ProblemInstance& problem;
    
public:
    HelicopterFleet(ProblemInstance& problem);
    
    // Coordinate all helicopters
    Solution create_coordinated_solution();
    
    // Assignment structure
    struct HelicopterAssignment {
        int helicopter_id;
        std::vector<int> assigned_villages;
        double total_distance;
        double total_weight;
    };
    
    // Fleet coordination methods
    std::vector<HelicopterAssignment> assign_villages_to_helicopters();
    void balance_workload(std::vector<HelicopterAssignment>& assignments);
    
private:
    void recalculate_assignment_distances(std::vector<HelicopterAssignment>& assignments);
};

// Utility functions for helicopter operations
double calculate_helicopter_efficiency(const Helicopter& helicopter, 
                                     const ProblemInstance& problem);

bool can_helicopter_serve_village(const Helicopter& helicopter,
                                const Village& village,
                                const City& home_city);

double estimate_trips_needed(const Helicopter& helicopter,
                           const std::vector<Village>& villages);

// Advanced scheduling strategies
Solution parallel_helicopter_scheduling(ProblemInstance& problem);

Trip create_trip_for_villages(const Helicopter& helicopter,
                            const std::vector<int>& village_indices,
                            const ProblemInstance& problem);

// Route optimization functions
double calculate_tsp_distance(const City& home, 
                            const std::vector<int>& villages,
                            const ProblemInstance& problem);

void optimize_route_tsp(std::vector<int>& villages,
                       const City& home,
                       const ProblemInstance& problem);

// Package allocation optimization
PackageAllocation calculate_optimal_allocation(const std::vector<int>& village_indices,
                                             double weight_capacity,
                                             const ProblemInstance& problem);

void distribute_packages_optimally(Trip& trip,
                                 const std::vector<int>& village_indices,
                                 const PackageAllocation& allocation,
                                 const ProblemInstance& problem);

// Geographic utility functions
std::vector<int> get_villages_in_radius(const City& center, 
                                       double radius,
                                       const ProblemInstance& problem);

// Time and urgency estimation
double estimate_delivery_time(const Trip& trip, const Helicopter& helicopter);
bool is_trip_urgent(const Trip& trip, const ProblemInstance& problem);

// Trip quality evaluation - now after TripQuality is defined
TripQuality evaluate_trip_quality(const Trip& trip, const ProblemInstance& problem);

// Helicopter state management
class HelicopterState {
public:
    int helicopter_id;
    double distance_used;
    double time_used;
    Location current_location;
    std::vector<int> trips_completed;
    
    HelicopterState(int id, const City& home);
    
    bool can_make_trip(const Trip& trip, const Helicopter& helicopter, double max_distance) const;
    void update_after_trip(const Trip& trip, const City& home);
    double get_remaining_capacity(const Helicopter& helicopter, double max_distance) const;
};

// Trip generation strategies
namespace TripGeneration {
    // Different strategies for creating trips
    Trip greedy_trip(const Helicopter& helicopter, const ProblemInstance& problem);
    Trip cluster_based_trip(const Helicopter& helicopter, const ProblemInstance& problem);
    Trip urgency_based_trip(const Helicopter& helicopter, const ProblemInstance& problem);
    Trip balanced_trip(const Helicopter& helicopter, const ProblemInstance& problem);
    
    // Trip combination and splitting
    std::vector<Trip> split_large_trip(const Trip& trip, const Helicopter& helicopter);
    Trip merge_small_trips(const std::vector<Trip>& trips, const Helicopter& helicopter);
}

// Fleet optimization algorithms
namespace FleetOptimization {
    // Different fleet coordination strategies
    Solution sequential_scheduling(ProblemInstance& problem);
    Solution parallel_scheduling(ProblemInstance& problem);
    Solution auction_based_scheduling(ProblemInstance& problem);
    Solution priority_based_scheduling(ProblemInstance& problem);
    
    // Workload balancing
    void balance_fleet_workload(Solution& solution, ProblemInstance& problem);
    void optimize_fleet_routes(Solution& solution, ProblemInstance& problem);
}

// Performance metrics
struct HelicopterMetrics {
    int helicopter_id;
    int trips_completed;
    double total_distance;
    double utilization_rate;    // Percentage of capacity used
    double efficiency;          // Value delivered per cost
    int villages_served;
    double avg_trip_distance;
    double total_value_delivered;
    
    static HelicopterMetrics calculate(int helicopter_id, 
                                      const Solution& solution,
                                      const ProblemInstance& problem);
};

struct FleetMetrics {
    double total_value;
    double total_cost;
    double coverage_percentage;    // Percentage of needs met
    double balance_score;         // How evenly work is distributed
    std::vector<HelicopterMetrics> helicopter_metrics;
    
    static FleetMetrics calculate(const Solution& solution,
                                 const ProblemInstance& problem);
    void print_summary() const;
};

// Constraint checking utilities
namespace ConstraintChecker {
    bool is_trip_feasible(const Trip& trip, const Helicopter& helicopter);
    bool is_solution_feasible(const Solution& solution, const ProblemInstance& problem);
    std::vector<std::string> get_constraint_violations(const Solution& solution,
                                                      const ProblemInstance& problem);
}

// Helicopter scheduling parameters
struct SchedulingParameters {
    // Trip generation parameters
    int max_villages_per_trip = 5;
    double min_village_score = 0.1;
    double distance_penalty_factor = 1.2;
    
    // Fleet coordination parameters
    double workload_balance_threshold = 0.2;
    int max_rebalancing_iterations = 10;
    
    // Optimization parameters
    bool use_2opt = true;
    bool use_clustering = true;
    bool prioritize_urgent = true;
    
    // Default parameters
    static SchedulingParameters get_default();
    static SchedulingParameters get_aggressive();  // Maximize coverage
    static SchedulingParameters get_efficient();   // Minimize cost
};

// Global scheduling parameters  
extern SchedulingParameters g_scheduling_params;

// Global search configuration (declared in cpp file)
struct SearchConfig;
extern SearchConfig g_search_config;

#endif // HELICOPTER_H