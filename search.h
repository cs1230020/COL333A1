#ifndef SEARCH_H
#define SEARCH_H

#include "village.h"
#include <vector>
#include <random>
#include <queue>
#include <chrono>
#include <map>
#include <set>

// Forward declarations
class ProblemInstance;
class Solution;

// Main search function that selects algorithm based on string parameter
Solution solve_problem(ProblemInstance& problem,
                       const std::string& algorithm = "local_search");

// --------------------------------------------------------------------------
// Search algorithms
// --------------------------------------------------------------------------
Solution greedy_baseline   (ProblemInstance& problem);
Solution local_search      (ProblemInstance& problem, double time_limit_seconds);
Solution a_star_search     (ProblemInstance& problem, double time_limit_seconds);
Solution branch_and_bound  (ProblemInstance& problem, double time_limit_seconds);

// --------------------------------------------------------------------------
// Local–search neighbourhood helpers   (signatures unchanged)
// --------------------------------------------------------------------------
Solution generate_neighbor       (const Solution& cur , ProblemInstance& p, std::mt19937& g);
Solution generate_random_solution(      ProblemInstance& p, std::mt19937& g);
// Neighborhood operations for local search
void swap_deliveries_within_trip (Solution&, ProblemInstance&, std::mt19937&);
void move_delivery_between_trips (Solution&, ProblemInstance&, std::mt19937&);
void change_package_mix          (Solution&, ProblemInstance&, std::mt19937&);
void merge_trips                 (Solution&, ProblemInstance&, std::mt19937&);
void split_trip                  (Solution&, ProblemInstance&, std::mt19937&);
void optimize_single_trip        (Solution&, ProblemInstance&, std::mt19937&);
// Package allocation functions
PackageAllocation calculate_total_needs   (const std::vector<Village>&);
PackageAllocation allocate_packages_for_trip(const PackageAllocation&, double);
Delivery           calculate_delivery     (Village&, const PackageAllocation&);

std::vector<int> plan_greedy_route(const Helicopter&, const City&,
                                   const std::vector<Village>&,
                                   const PackageAllocation&);

void   recalculate_trip_distance(Trip&, const ProblemInstance&);
double calculate_route_distance (const City&, const std::vector<int>&,
                                 const ProblemInstance&);

// A* search structures and helpers
struct AStarState {
    Solution            partial_solution;
    std::vector<bool>   village_served;
    double              g_cost;   // cost so far
    double              h_cost;   // heuristic
    double              f_cost;   // g+h
    bool operator<(const AStarState& o) const { return f_cost > o.f_cost; }
};

double calculate_heuristic(const ProblemInstance&,
                           const std::vector<bool>& );
std::vector<AStarState> generate_astar_successors(const AStarState&,
                                                  const ProblemInstance&);
std::vector<Trip> generate_candidate_trips(const Helicopter&,
                                           const ProblemInstance&,
                                           const std::vector<int>&,
                                           const std::vector<bool>&);
// Branch and Bound structures and helpers
struct BBNode {
    Solution            partial_solution;
    std::vector<bool>   village_visited;
    int                 current_helicopter;
    int                 current_village;
    double              lower_bound;
    double              upper_bound;
    int                 depth;
};

double calculate_lower_bound (const BBNode&, const ProblemInstance&);
double calculate_upper_bound (const BBNode&, const ProblemInstance&);
bool   is_complete_solution  (const BBNode&, const ProblemInstance&);
std::vector<BBNode> generate_bb_children(const BBNode&,
                                         const ProblemInstance&);
std::vector<Trip>  generate_feasible_trips(const Helicopter&,
                                           const ProblemInstance&,
                                           const std::vector<bool>&);

std::vector<int> find_tsp_route(const City&, const std::vector<int>&,
                                const ProblemInstance&);
void   optimize_route_2opt(std::vector<int>&, const City&,
                            const ProblemInstance&);
double estimate_mst_distance(const std::vector<int>&,
                             const ProblemInstance&);
// Utility functions for evaluation
struct SearchStats {
    int nodes_explored;
    int solutions_evaluated;
    double best_objective;
    double runtime_seconds;
    std::string algorithm_name;
};

// Performance monitoring
class SearchMonitor {
private:
    std::chrono::steady_clock::time_point start_time;
    SearchStats stats;
    
public:
    SearchMonitor(const std::string& algorithm_name);
    void update_best_solution(double objective);
    void increment_nodes();
    void increment_solutions();
    SearchStats get_stats() const;
    bool time_limit_exceeded(double limit_seconds) const;
};

// Solution improvement strategies
class SolutionImprover {
public:
    static Solution apply_local_optimizations(const Solution& solution, 
                                            const ProblemInstance& problem);
    static Solution remove_redundant_trips(const Solution& solution,
                                         const ProblemInstance& problem);
    static Solution rebalance_loads(const Solution& solution,
                                   const ProblemInstance& problem);
};

// Heuristic functions for different algorithms
class Heuristics {
public:
    // For A* - admissible heuristic
    static double minimum_cost_to_serve_remaining(const ProblemInstance& problem,
                                                 const std::vector<bool>& served);
    
    // For greedy - village selection
    static double village_priority_score(const Village& village, 
                                       const Location& current_location,
                                       double remaining_capacity);
    
    // For local search - solution quality
    static double solution_balance_score(const Solution& solution,
                                       const ProblemInstance& problem);
};

// Configuration parameters for algorithms
struct AlgoSearchConfig {
    /* Local search */
    double initial_temperature        = 100.0;
    double cooling_rate               = 0.995;
    double min_temperature            = 0.1;
    int    max_iterations_no_improve  = 1000;

    /* A* */
    int max_queue_size  = 10000;
    int beam_width      = 100;

    /* Branch&Bound */
    int max_stack_size  = 5000;
    int max_branch_fact = 10;

    /* General */
    double time_limit_buffer = 0.9;   // 90 % of wall-clock
    bool   verbose           = false;
};
extern AlgoSearchConfig g_algo_search_config;
// Global configuration


// Algorithm selection and comparison
class AlgorithmSelector {
public:
    static std::string select_best_algorithm(const ProblemInstance& problem);
    static std::vector<Solution> run_all_algorithms(ProblemInstance& problem,
                                                   double time_limit_seconds);
    static void compare_algorithms(const std::vector<Solution>& solutions,
                                 const std::vector<SearchStats>& stats);
};

// Problem analysis functions
struct ProblemCharacteristics {
    int num_villages;
    int num_helicopters;
    int total_stranded;
    double avg_village_distance;
    double problem_spread;  // Geographic spread of villages
    double capacity_ratio;  // Total capacity vs total need
    double distance_constraint_tightness;
    
    static ProblemCharacteristics analyze(const ProblemInstance& problem);
};

// Advanced local search variants
namespace LocalSearchVariants {
    Solution variable_neighborhood_search(ProblemInstance& problem, 
                                        double time_limit_seconds);
    Solution tabu_search(ProblemInstance& problem, 
                        double time_limit_seconds);
    Solution genetic_algorithm(ProblemInstance& problem, 
                             double time_limit_seconds);
}

#endif // SEARCH_H