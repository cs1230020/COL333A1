#ifndef HELICOPTER_H
#define HELICOPTER_H

#include "village.h"
#include <vector>
#include <algorithm>
#include <string>
#include <iostream>

// ─────────────────────────────────────────────────────────────────────────
// Forward declarations
// ─────────────────────────────────────────────────────────────────────────
class ProblemInstance;
class Solution;

/*=======================================================================*/
/*  Quality structure                                                    */
/*=======================================================================*/
struct TripQuality {
    double efficiency;   // value / cost
    double coverage;     // % of remaining demand served
    double urgency;      // 1 − avg. satisfaction
    double balance;      // equity across villages

    double overall_score() const {
        return 0.4*efficiency + 0.3*coverage + 0.2*urgency + 0.1*balance;
    }
};

/*=======================================================================*/
/*  HelicopterScheduler (one helicopter)                                 */
/*=======================================================================*/
class HelicopterScheduler
{
private:
    ProblemInstance& problem;

public:
    explicit HelicopterScheduler(ProblemInstance& problem);

    std::vector<Trip> schedule_helicopter(int helicopter_id);
    Trip              create_optimal_trip(const Helicopter& heli,
                                          const City&       home);

    struct VillageScore {
        int    village_idx;
        double score;
        double distance;
        double potential_value;
    };

    std::vector<VillageScore> score_villages(const Helicopter& heli,
                                             const City&       home);
    std::vector<int> select_villages_for_trip(const Helicopter& heli,
                                              const City&       home,
                                              const std::vector<VillageScore>&);
    std::vector<int> optimize_route(const City& home,
                                    const std::vector<int>& villages);

private:
    // route helpers
    std::vector<int> nearest_neighbor_route(const City& home,
                                            const std::vector<int>& villages);
    void             improve_route_2opt(std::vector<int>& route,
                                        const City&       home);

    // packages
    PackageAllocation calculate_package_allocation(const std::vector<int>& route,
                                                   double weight_capacity);
    void distribute_packages_along_route(Trip&                  trip,
                                         const std::vector<int>& route,
                                         const PackageAllocation& alloc);

    // distance helpers
    double calculate_trip_distance (const City& home, const Trip& trip);
    double calculate_route_distance(const City& home,
                                    const std::vector<int>& route);
};

/*=======================================================================*/
/*  HelicopterFleet (all helicopters)                                    */
/*=======================================================================*/
class HelicopterFleet
{
private:
    ProblemInstance& problem;

public:
    explicit HelicopterFleet(ProblemInstance& problem);

    Solution create_coordinated_solution();

    struct HelicopterAssignment {
        int              helicopter_id;
        std::vector<int> assigned_villages;
        double           total_distance = 0.0;
        double           total_weight   = 0.0;
    };

    std::vector<HelicopterAssignment> assign_villages_to_helicopters();
    void balance_workload(std::vector<HelicopterAssignment>&);

private:
    void recalculate_assignment_distances(std::vector<HelicopterAssignment>&);
};

/*=======================================================================*/
/*  Stand-alone helpers                                                  */
/*=======================================================================*/
double calculate_helicopter_efficiency(const Helicopter& heli,
                                       const ProblemInstance& prob);

bool can_helicopter_serve_village(const Helicopter& heli,
                                  const Village&    village,
                                  const City&       home);

double estimate_trips_needed(const Helicopter& heli,
                             const std::vector<Village>& villages);

/*  Higher-level scheduling utilities (declared elsewhere)  */
Solution parallel_helicopter_scheduling(ProblemInstance& problem);
Trip     create_trip_for_villages(const Helicopter& heli,
                                  const std::vector<int>& v_idx,
                                  const ProblemInstance& problem);

/*  Misc. optimisation helpers                                           */
double calculate_tsp_distance(const City& home, const std::vector<int>& v,
                              const ProblemInstance& problem);
void   optimize_route_tsp(std::vector<int>& v, const City& home,
                          const ProblemInstance& problem);

PackageAllocation calculate_optimal_allocation(const std::vector<int>& v_idx,
                                               double weight_cap,
                                               const ProblemInstance& problem);
void distribute_packages_optimally(Trip& trip,
                                   const std::vector<int>& v_idx,
                                   const PackageAllocation& alloc,
                                   const ProblemInstance& problem);

std::vector<int> get_villages_in_radius(const City& center, double radius,
                                        const ProblemInstance& problem);

double estimate_delivery_time(const Trip& trip, const Helicopter& heli);
bool   is_trip_urgent        (const Trip& trip, const ProblemInstance& prob);

TripQuality evaluate_trip_quality(const Trip& trip,
                                  const ProblemInstance& prob);

/*=======================================================================*/
/*  Scheduling parameters & globals                                      */
/*=======================================================================*/
struct SchedulingParameters {
    int    max_villages_per_trip      = 5;
    double min_village_score          = 0.1;
    double distance_penalty_factor    = 1.2;

    double workload_balance_threshold = 0.2;
    int    max_rebalancing_iterations = 10;

    bool   use_2opt        = true;
    bool   use_clustering  = true;
    bool   prioritize_urgent = true;

    static SchedulingParameters get_default();
    static SchedulingParameters get_aggressive();
    static SchedulingParameters get_efficient();
};

extern SchedulingParameters g_scheduling_params;

/* SearchConfig is defined in helicopter.cpp and made global there */
struct SearchConfig;
extern SearchConfig g_search_config;

#endif  // HELICOPTER_H