#include "helicopter.h"
#include <algorithm>
#include <limits>
#include <cmath>
#include <numeric>


// Define SearchConfig structure
struct SearchConfig {
    int    max_iterations         = 100;
    double improvement_threshold  = 0.001;
    bool   use_local_search       = true;
};

// Global configuration
SearchConfig g_search_config;
SchedulingParameters g_scheduling_params;

// Helicopter constructor implementation
Helicopter::Helicopter(int id, int home_city, double wcap, double dcap, double F, double alpha)
    : id(id), home_city_id(home_city), weight_capacity(wcap), 
      distance_capacity(dcap), fixed_cost(F), alpha(alpha), total_distance_used(0.0) {}

bool Helicopter::can_make_trip(double trip_distance,
                               double max_total_distance) const {
    return (total_distance_used + trip_distance <= max_total_distance) &&
           (trip_distance <= distance_capacity);
}

void   Helicopter::add_trip_distance(double d)     { total_distance_used += d; }
double Helicopter::get_remaining_distance(double m) const {
    return m - total_distance_used;
}
void   Helicopter::reset()                         { total_distance_used = 0.0; }

// HelicopterScheduler implementation
HelicopterScheduler::HelicopterScheduler(ProblemInstance& p) : problem(p) {}

std::vector<Trip> HelicopterScheduler::schedule_helicopter(int heli_id)
{
    std::vector<Trip> trips;
    Helicopter& heli = problem.get_helicopter(heli_id);
    const City& home = problem.get_city(heli.home_city_id);
    heli.reset();

    while (heli.get_remaining_distance(problem.max_distance) >
           0.3 * heli.distance_capacity)
    {
        Trip t = create_optimal_trip(heli, home);
        if (t.deliveries.empty()) break;
        if (!heli.can_make_trip(t.distance_traveled, problem.max_distance)) break;

        heli.add_trip_distance(t.distance_traveled);
        trips.push_back(t);

        for (const auto& d : t.deliveries) {
            Village& v = problem.get_village(d.village_id);
            v.deliver_packages(d.dry_delivered,
                               d.perishable_delivered,
                               d.other_delivered);
        }
    }
    return trips;
}


Trip HelicopterScheduler::create_optimal_trip(const Helicopter& helicopter, const City& home_city) {
    Trip trip(helicopter.id);
    trip.fixed_cost = helicopter.fixed_cost;
    trip.alpha = helicopter.alpha;
    
    // Find villages that need supplies
    std::vector<VillageScore> village_scores = score_villages(helicopter, home_city);
    
    if (village_scores.empty()) {
        return trip; // Empty trip
    }
    
    // Select villages for this trip using a greedy approach
    std::vector<int> selected_villages = select_villages_for_trip(
        helicopter, home_city, village_scores
    );
    
    if (selected_villages.empty()) {
        return trip;
    }
    
    // Optimize the route (TSP)
    std::vector<int> optimized_route = optimize_route(home_city, selected_villages);
    
    // Calculate package allocation
    PackageAllocation allocation = calculate_package_allocation(
        optimized_route, helicopter.weight_capacity
    );
    
    trip.dry_packets = allocation.dry_count;
    trip.perishable_packets = allocation.perishable_count;
    trip.other_packets = allocation.other_count;
    
    // Distribute packages among villages
    distribute_packages_along_route(trip, optimized_route, allocation);
    
    // Calculate total distance
    trip.distance_traveled = calculate_trip_distance(home_city, trip);
    
    return trip;
}

std::vector<HelicopterScheduler::VillageScore> HelicopterScheduler::score_villages(
    const Helicopter& helicopter, const City& home_city) {
    
    std::vector<VillageScore> scores;
    
    for (size_t i = 0; i < problem.villages.size(); ++i) {
        const Village& village = problem.villages[i];
        
        if (village.is_fully_served()) continue;
        
        double distance = home_city.distance_to(village);
        double round_trip = distance * 2;
        
        // Skip if too far for this helicopter
        if (round_trip > helicopter.distance_capacity) continue;
        
        // Calculate potential value
        int meals_needed = village.get_meals_still_needed();
        int other_needed = village.get_other_supplies_still_needed();
        
        double potential_value = meals_needed * Package::perishable_value + 
                               other_needed * Package::other_value;
        
        // Calculate score (value per distance)
        double score = potential_value / (distance + 1.0);
        
        // Adjust score based on urgency (satisfaction ratio)
        double urgency_factor = 2.0 - village.get_satisfaction_ratio();
        score *= urgency_factor;
        
        scores.push_back({static_cast<int>(i), score, distance, potential_value});
    }
    
    // Sort by score (highest first)
    std::sort(scores.begin(), scores.end(), 
              [](const VillageScore& a, const VillageScore& b) {
                  return a.score > b.score;
              });
    
    return scores;
}

std::vector<int> HelicopterScheduler::select_villages_for_trip(
    const Helicopter& helicopter, const City& home_city,
    const std::vector<VillageScore>& village_scores) {
    
    std::vector<int> selected;
    double current_distance = 0.0;
    
    for (const auto& vs : village_scores) {
        std::vector<int> temp_route = selected;
        temp_route.push_back(vs.village_idx);
        
        // Calculate distance for new route
        double new_distance = calculate_route_distance(home_city, temp_route);
        
        if (new_distance <= helicopter.distance_capacity * 0.9) {
            selected.push_back(vs.village_idx);
            current_distance = new_distance;
            
            // Limit number of villages per trip for efficiency
            if (selected.size() >= 5) break;
        }
    }
    
    return selected;
}

std::vector<int> HelicopterScheduler::optimize_route(const City& home_city, 
                                                   const std::vector<int>& villages) {
    if (villages.size() <= 2) return villages;
    
    // Use nearest neighbor heuristic followed by 2-opt
    std::vector<int> route = nearest_neighbor_route(home_city, villages);
    improve_route_2opt(route, home_city);
    
    return route;
}

std::vector<int> HelicopterScheduler::nearest_neighbor_route(const City& home_city,
                                                           const std::vector<int>& villages) {
    std::vector<int> route;
    std::vector<bool> visited(villages.size(), false);
    Location current = home_city;
    
    while (route.size() < villages.size()) {
        int nearest_idx = -1;
        double min_distance = std::numeric_limits<double>::infinity();
        
        for (size_t i = 0; i < villages.size(); ++i) {
            if (!visited[i]) {
                double dist = current.distance_to(problem.villages[villages[i]]);
                if (dist < min_distance) {
                    min_distance = dist;
                    nearest_idx = i;
                }
            }
        }
        
        if (nearest_idx == -1) break;
        
        route.push_back(villages[nearest_idx]);
        visited[nearest_idx] = true;
        current = problem.villages[villages[nearest_idx]];
    }
    
    return route;
}

void HelicopterScheduler::improve_route_2opt(std::vector<int>& route, const City& home_city) {
    if (route.size() < 4) return;
    
    bool improved = true;
    while (improved) {
        improved = false;
        
        for (size_t i = 0; i < route.size() - 1; ++i) {
            for (size_t j = i + 2; j < route.size(); ++j) {
                double current_dist = calculate_route_distance(home_city, route);
                
                // Try 2-opt swap
                std::reverse(route.begin() + i + 1, route.begin() + j + 1);
                double new_dist = calculate_route_distance(home_city, route);
                
                if (new_dist < current_dist) {
                    improved = true;
                } else {
                    // Revert
                    std::reverse(route.begin() + i + 1, route.begin() + j + 1);
                }
            }
        }
    }
}

// ---------------------------------------------------------------------------
//  NEW  value–density based allocator
// ---------------------------------------------------------------------------
PackageAllocation HelicopterScheduler::calculate_package_allocation(
        const std::vector<int>& route, double weight_cap)
{
    PackageAllocation alloc{0, 0, 0};

    // Aggregate needs on this route
    long meals_needed = 0;
    long other_needed = 0;
    for (int vid : route) {
        const Village& v = problem.villages[vid];
        meals_needed += v.get_meals_still_needed();
        other_needed += v.get_other_supplies_still_needed();
    }

    // Calculate value densities
    const double value_per_kg_dry = Package::dry_value / Package::dry_weight;
    const double value_per_kg_perishable = Package::perishable_value / Package::perishable_weight;
    const double value_per_kg_other = Package::other_value / Package::other_weight;

    double remaining_weight = weight_cap;
    
    // EXTREME GREED: Always prefer highest value/weight ratio
    // For your test cases:
    // Case 1: perishable=7/0.4=17.5 vs dry=5/0.3=16.67 → prefer perishable
    // Case 2: perishable=5/0.5=10 vs dry=3/0.2=15 → prefer dry
    
    if (value_per_kg_perishable >= value_per_kg_dry) {
        // Perishable is better - take as much as possible first
        long max_perishable = static_cast<long>(std::floor(remaining_weight / Package::perishable_weight));
        alloc.perishable_count = std::min<long>(meals_needed, max_perishable);
        remaining_weight -= alloc.perishable_count * Package::perishable_weight;
        meals_needed -= alloc.perishable_count;
        
        // Then take dry for remaining meals
        if (meals_needed > 0 && remaining_weight > 0) {
            long max_dry = static_cast<long>(std::floor(remaining_weight / Package::dry_weight));
            alloc.dry_count = std::min<long>(meals_needed, max_dry);
            remaining_weight -= alloc.dry_count * Package::dry_weight;
        }
    } else {
        // Dry is better - take as much as possible first
        long max_dry = static_cast<long>(std::floor(remaining_weight / Package::dry_weight));
        alloc.dry_count = std::min<long>(meals_needed, max_dry);
        remaining_weight -= alloc.dry_count * Package::dry_weight;
        meals_needed -= alloc.dry_count;
        
        // Then take perishable for remaining meals
        if (meals_needed > 0 && remaining_weight > 0) {
            long max_perishable = static_cast<long>(std::floor(remaining_weight / Package::perishable_weight));
            alloc.perishable_count = std::min<long>(meals_needed, max_perishable);
            remaining_weight -= alloc.perishable_count * Package::perishable_weight;
        }
    }
    
    // Finally, add other supplies with remaining capacity
    if (other_needed > 0 && remaining_weight > 0) {
        long max_other = static_cast<long>(std::floor(remaining_weight / Package::other_weight));
        alloc.other_count = std::min<long>(other_needed, max_other);
    }
    
    return alloc;
}
void HelicopterScheduler::distribute_packages_along_route(Trip& trip,
                                                        const std::vector<int>& route,
                                                        const PackageAllocation& allocation) {
    PackageAllocation remaining = allocation;
    
    // Distribute proportionally based on needs
    for (int village_idx : route) {
        Village& village = problem.villages[village_idx];
        
        int meals_needed = village.get_meals_still_needed();
        int other_needed = village.get_other_supplies_still_needed();
        
        if (meals_needed == 0 && other_needed == 0) continue;
        
        Delivery delivery;
        delivery.village_id = village.id;
        
        // Deliver other supplies
        delivery.other_delivered = std::min(remaining.other_count, other_needed);
        remaining.other_count -= delivery.other_delivered;
        
        // Deliver meals (prefer perishable)
        delivery.perishable_delivered = std::min(remaining.perishable_count, meals_needed);
        remaining.perishable_count -= delivery.perishable_delivered;
        
        int meals_still_needed = meals_needed - delivery.perishable_delivered;
        delivery.dry_delivered = std::min(remaining.dry_count, meals_still_needed);
        remaining.dry_count -= delivery.dry_delivered;
        
        trip.add_delivery(village.id, delivery.dry_delivered,
                         delivery.perishable_delivered, delivery.other_delivered);
    }
}

double HelicopterScheduler::calculate_trip_distance(const City& home_city, const Trip& trip) {
    if (trip.deliveries.empty()) return 0.0;
    
    double total_distance = 0.0;
    Location current = home_city;
    
    for (const auto& delivery : trip.deliveries) {
        const Village& village = problem.get_village(delivery.village_id);
        total_distance += current.distance_to(village);
        current = village;
    }
    
    total_distance += current.distance_to(home_city);
    return total_distance;
}

double HelicopterScheduler::calculate_route_distance(const City& home_city,
                                                   const std::vector<int>& route) {
    if (route.empty()) return 0.0;
    
    double total_distance = 0.0;
    Location current = home_city;
    
    for (int village_idx : route) {
        const Village& village = problem.villages[village_idx];
        total_distance += current.distance_to(village);
        current = village;
    }
    
    total_distance += current.distance_to(home_city);
    return total_distance;
}

// HelicopterFleet implementation
HelicopterFleet::HelicopterFleet(ProblemInstance& problem) : problem(problem) {}

Solution HelicopterFleet::create_coordinated_solution() {
    Solution solution;
    
    // Sort helicopters by efficiency (alpha)
    std::vector<int> heli_order(problem.helicopters.size());
    std::iota(heli_order.begin(), heli_order.end(), 0);
    
    std::sort(heli_order.begin(), heli_order.end(),
              [this](int a, int b) {
                  return problem.helicopters[a].alpha < problem.helicopters[b].alpha;
              });
    
    // Schedule each helicopter
    HelicopterScheduler scheduler(problem);
    
    for (int heli_idx : heli_order) {
        std::vector<Trip> trips = scheduler.schedule_helicopter(heli_idx + 1);
        for (const auto& trip : trips) {
            solution.add_trip(heli_idx + 1, trip);
        }
    }
    
    solution.calculate_objective(problem.villages);
    return solution;
}

std::vector<HelicopterFleet::HelicopterAssignment> HelicopterFleet::assign_villages_to_helicopters() {
    std::vector<HelicopterAssignment> assignments(problem.helicopters.size());
    
    // Initialize assignments
    for (size_t i = 0; i < assignments.size(); ++i) {
        assignments[i].helicopter_id = i + 1;
        assignments[i].total_distance = 0.0;
        assignments[i].total_weight = 0.0;
    }
    
    // Group villages by proximity to helicopter home bases
    for (size_t v = 0; v < problem.villages.size(); ++v) {
        const Village& village = problem.villages[v];
        
        if (village.is_fully_served()) continue;
        
        // Find closest helicopter
        int best_heli = -1;
        double min_cost = std::numeric_limits<double>::infinity();
        
        for (size_t h = 0; h < problem.helicopters.size(); ++h) {
            const Helicopter& heli = problem.helicopters[h];
            const City& home = problem.get_city(heli.home_city_id);
            
            double distance = home.distance_to(village) * 2;
            double cost = heli.fixed_cost + heli.alpha * distance;
            
            // Check if helicopter can reach this village
            if (distance <= heli.distance_capacity && cost < min_cost) {
                min_cost = cost;
                best_heli = h;
            }
        }
        
        if (best_heli != -1) {
            assignments[best_heli].assigned_villages.push_back(v);
            assignments[best_heli].total_distance += min_cost;
        }
    }
    
    return assignments;
}

void HelicopterFleet::balance_workload(std::vector<HelicopterAssignment>& assignments) {
    // Calculate average workload
    double total_work = 0.0;
    for (const auto& assignment : assignments) {
        total_work += assignment.total_distance;
    }
    double avg_work = total_work / assignments.size();
    
    // Try to balance by moving villages between helicopters
    bool changed = true;
    while (changed) {
        changed = false;
        
        // Find most and least loaded helicopters
        int max_loaded = -1, min_loaded = -1;
        double max_load = 0.0, min_load = std::numeric_limits<double>::infinity();
        
        for (size_t i = 0; i < assignments.size(); ++i) {
            if (assignments[i].total_distance > max_load) {
                max_load = assignments[i].total_distance;
                max_loaded = i;
            }
            if (assignments[i].total_distance < min_load) {
                min_load = assignments[i].total_distance;
                min_loaded = i;
            }
        }
        
        // Try to move a village from max to min
        if (max_loaded != -1 && min_loaded != -1 && max_load - min_load > avg_work * 0.2) {
            for (int village_idx : assignments[max_loaded].assigned_villages) {
                const Village& village = problem.villages[village_idx];
                const Helicopter& target_heli = problem.helicopters[min_loaded];
                const City& target_home = problem.get_city(target_heli.home_city_id);
                
                double distance = target_home.distance_to(village) * 2;
                
                // Check if target helicopter can handle this village
                if (distance <= target_heli.distance_capacity) {
                    // Move village
                    assignments[min_loaded].assigned_villages.push_back(village_idx);
                    assignments[max_loaded].assigned_villages.erase(
                        std::remove(assignments[max_loaded].assigned_villages.begin(),
                                  assignments[max_loaded].assigned_villages.end(),
                                  village_idx),
                        assignments[max_loaded].assigned_villages.end()
                    );
                    
                    // Update distances
                    recalculate_assignment_distances(assignments);
                    changed = true;
                    break;
                }
            }
        }
    }
}

void HelicopterFleet::recalculate_assignment_distances(
    std::vector<HelicopterAssignment>& assignments) {
    
    for (size_t i = 0; i < assignments.size(); ++i) {
        assignments[i].total_distance = 0.0;
        
        const Helicopter& heli = problem.helicopters[i];
        const City& home = problem.get_city(heli.home_city_id);
        
        for (int village_idx : assignments[i].assigned_villages) {
            const Village& village = problem.villages[village_idx];
            double distance = home.distance_to(village) * 2;
            assignments[i].total_distance += distance;
        }
    }
}

// Utility functions for helicopter operations
double calculate_helicopter_efficiency(const Helicopter& helicopter, 
                                     const ProblemInstance& problem) {
    // Efficiency based on capacity, range, and cost
    double capacity_score = helicopter.weight_capacity / 100.0;
    double range_score = helicopter.distance_capacity / 100.0;
    double cost_score = 1.0 / (helicopter.fixed_cost + helicopter.alpha * 50.0);
    
    return (capacity_score + range_score + cost_score) / 3.0;
}

bool can_helicopter_serve_village(const Helicopter& helicopter,
                                const Village& village,
                                const City& home_city) {
    double round_trip_distance = home_city.distance_to(village) * 2;
    return round_trip_distance <= helicopter.distance_capacity;
}

double estimate_trips_needed(const Helicopter& helicopter,
                           const std::vector<Village>& villages) {
    // Calculate total weight needed
    double total_weight_needed = 0.0;
    
    for (const auto& village : villages) {
        int meals_needed = village.get_meals_still_needed();
        int other_needed = village.get_other_supplies_still_needed();
        
        // Assume mix of dry and perishable
        double meal_weight = meals_needed * 0.5 * (Package::dry_weight + Package::perishable_weight);
        double other_weight = other_needed * Package::other_weight;
        
        total_weight_needed += meal_weight + other_weight;
    }
    
    // Estimate trips based on weight capacity
    return std::ceil(total_weight_needed / helicopter.weight_capacity);
}

// Advanced helicopter scheduling strategies
Solution parallel_helicopter_scheduling(ProblemInstance& problem) {
    Solution solution;
    HelicopterFleet fleet(problem);
    
    // Get initial assignments
    std::vector<HelicopterFleet::HelicopterAssignment> assignments = fleet.assign_villages_to_helicopters();
    fleet.balance_workload(assignments);
    
    // Schedule each helicopter based on assignments
    HelicopterScheduler scheduler(problem);
    
    for (const auto& assignment : assignments) {
        if (assignment.assigned_villages.empty()) continue;
        
        Helicopter& heli = problem.get_helicopter(assignment.helicopter_id);
        heli.reset();
        
        // Create trips for assigned villages
        while (!assignment.assigned_villages.empty() && 
               heli.get_remaining_distance(problem.max_distance) > 0) {
            
            Trip trip = create_trip_for_villages(heli, assignment.assigned_villages, problem);
            
            if (trip.deliveries.empty()) break;
            
            solution.add_trip(heli.id, trip);
            heli.add_trip_distance(trip.distance_traveled);
            
            // Update villages
            for (const auto& delivery : trip.deliveries) {
                Village& village = problem.get_village(delivery.village_id);
                village.deliver_packages(delivery.dry_delivered,
                                       delivery.perishable_delivered,
                                       delivery.other_delivered);
            }
        }
    }
    
    solution.calculate_objective(problem.villages);
    return solution;
}

Trip create_trip_for_villages(const Helicopter& helicopter,
                            const std::vector<int>& village_indices,
                            const ProblemInstance& problem) {
    Trip trip(helicopter.id);
    trip.fixed_cost = helicopter.fixed_cost;
    trip.alpha = helicopter.alpha;
    
    const City& home = problem.get_city(helicopter.home_city_id);
    
    // Select subset of villages for this trip
    std::vector<int> selected_villages;
    double current_distance = 0.0;
    
    for (int v_idx : village_indices) {
        const Village& village = problem.villages[v_idx];
        
        if (village.is_fully_served()) continue;
        
        // Check if adding this village is feasible
        std::vector<int> temp_route = selected_villages;
        temp_route.push_back(v_idx);
        
        double new_distance = calculate_tsp_distance(home, temp_route, problem);
        
        if (new_distance <= helicopter.distance_capacity) {
            selected_villages.push_back(v_idx);
            current_distance = new_distance;
            
            if (selected_villages.size() >= 5) break;
        }
    }
    
    if (selected_villages.empty()) return trip;
    
    // Optimize route
    optimize_route_tsp(selected_villages, home, problem);
    
    // Allocate packages
    PackageAllocation allocation = calculate_optimal_allocation(
        selected_villages, helicopter.weight_capacity, problem
    );
    
    trip.dry_packets = allocation.dry_count;
    trip.perishable_packets = allocation.perishable_count;
    trip.other_packets = allocation.other_count;
    
    // Distribute packages
    distribute_packages_optimally(trip, selected_villages, allocation, problem);
    
    trip.distance_traveled = current_distance;
    
    return trip;
}

double calculate_tsp_distance(const City& home, 
                            const std::vector<int>& villages,
                            const ProblemInstance& problem) {
    if (villages.empty()) return 0.0;
    
    double total = 0.0;
    Location current = home;
    
    for (int v_idx : villages) {
        total += current.distance_to(problem.villages[v_idx]);
        current = problem.villages[v_idx];
    }
    
    total += current.distance_to(home);
    return total;
}

void optimize_route_tsp(std::vector<int>& villages,
                       const City& home,
                       const ProblemInstance& problem) {
    // Simple 2-opt optimization
    if (villages.size() < 4) return;
    
    bool improved = true;
    while (improved) {
        improved = false;
        double current_distance = calculate_tsp_distance(home, villages, problem);
        
        for (size_t i = 0; i < villages.size() - 1; ++i) {
            for (size_t j = i + 2; j < villages.size(); ++j) {
                // Try 2-opt swap
                std::reverse(villages.begin() + i + 1, villages.begin() + j + 1);
                
                double new_distance = calculate_tsp_distance(home, villages, problem);
                
                if (new_distance < current_distance) {
                    improved = true;
                    current_distance = new_distance;
                } else {
                    // Revert the swap
                    std::reverse(villages.begin() + i + 1, villages.begin() + j + 1);
                }
            }
        }
    }
}

PackageAllocation calculate_optimal_allocation(const std::vector<int>& village_indices,
                                             double weight_capacity,
                                             const ProblemInstance& problem) {
    PackageAllocation allocation;
    allocation.dry_count = 0;
    allocation.perishable_count = 0;
    allocation.other_count = 0;
    
    // Calculate total needs
    int total_meals = 0;
    int total_other = 0;
    
    for (int idx : village_indices) {
        const Village& village = problem.villages[idx];
        total_meals += village.get_meals_still_needed();
        total_other += village.get_other_supplies_still_needed();
    }
    
    double remaining_weight = weight_capacity;
    
    // Allocate other supplies first (lightest)
    int max_other = static_cast<int>(remaining_weight / Package::other_weight);
    allocation.other_count = std::min(max_other, total_other);
    remaining_weight -= allocation.other_count * Package::other_weight;
    
    // Prefer perishable food
    int max_perishable = static_cast<int>(remaining_weight / Package::perishable_weight);
    allocation.perishable_count = std::min(max_perishable, total_meals);
    remaining_weight -= allocation.perishable_count * Package::perishable_weight;
    
    // Fill remainder with dry food
    if (allocation.perishable_count < total_meals) {
        int meals_remaining = total_meals - allocation.perishable_count;
        int max_dry = static_cast<int>(remaining_weight / Package::dry_weight);
        allocation.dry_count = std::min(max_dry, meals_remaining);
    }
    
    return allocation;
}

void distribute_packages_optimally(Trip& trip,
                                 const std::vector<int>& village_indices,
                                 const PackageAllocation& allocation,
                                 const ProblemInstance& problem) {
    // Calculate total needs for fair distribution
    std::vector<double> village_weights;
    double total_weight = 0.0;
    
    for (int idx : village_indices) {
        const Village& village = problem.villages[idx];
        double weight = village.stranded_people * (1.0 - village.get_satisfaction_ratio());
        village_weights.push_back(weight);
        total_weight += weight;
    }
    
    // Distribute packages proportionally
    PackageAllocation remaining = allocation;
    
    for (size_t i = 0; i < village_indices.size(); ++i) {
        const Village& village = problem.villages[village_indices[i]];
        double proportion = (total_weight > 0) ? village_weights[i] / total_weight : 1.0 / village_indices.size();
        
        Delivery delivery;
        delivery.village_id = village.id;
        
        // Calculate proportional share
        int other_share = static_cast<int>(allocation.other_count * proportion);
        int perishable_share = static_cast<int>(allocation.perishable_count * proportion);
        int dry_share = static_cast<int>(allocation.dry_count * proportion);
        
        // Cap by actual needs
        delivery.other_delivered = std::min(other_share, village.get_other_supplies_still_needed());
        delivery.other_delivered = std::min(delivery.other_delivered, remaining.other_count);
        
        int meals_needed = village.get_meals_still_needed();
        delivery.perishable_delivered = std::min(perishable_share, meals_needed);
        delivery.perishable_delivered = std::min(delivery.perishable_delivered, remaining.perishable_count);
        
        int meals_remaining = meals_needed - delivery.perishable_delivered;
        delivery.dry_delivered = std::min(dry_share, meals_remaining);
        delivery.dry_delivered = std::min(delivery.dry_delivered, remaining.dry_count);
        
        // Update remaining
        remaining.other_count -= delivery.other_delivered;
        remaining.perishable_count -= delivery.perishable_delivered;
        remaining.dry_count -= delivery.dry_delivered;
        
        trip.add_delivery(village.id, delivery.dry_delivered,
                         delivery.perishable_delivered, delivery.other_delivered);
    }
    
    // Distribute any remaining packages to villages that still need them
    for (size_t i = 0; i < village_indices.size() && 
         (remaining.other_count > 0 || remaining.perishable_count > 0 || remaining.dry_count > 0); ++i) {
        
        const Village& village = problem.villages[village_indices[i]];
        auto& delivery = trip.deliveries[i];
        
        // Add remaining other supplies
        int extra_other = std::min(remaining.other_count, 
                                  village.get_other_supplies_still_needed() - delivery.other_delivered);
        delivery.other_delivered += extra_other;
        remaining.other_count -= extra_other;
        
        // Add remaining meals
        int current_meals = delivery.dry_delivered + delivery.perishable_delivered;
        int extra_meals_needed = village.get_meals_still_needed() - current_meals;
        
        int extra_perishable = std::min(remaining.perishable_count, extra_meals_needed);
        delivery.perishable_delivered += extra_perishable;
        remaining.perishable_count -= extra_perishable;
        extra_meals_needed -= extra_perishable;
        
        int extra_dry = std::min(remaining.dry_count, extra_meals_needed);
        delivery.dry_delivered += extra_dry;
        remaining.dry_count -= extra_dry;
    }
}

// Additional utility functions
std::vector<int> get_villages_in_radius(const City& center, 
                                       double radius,
                                       const ProblemInstance& problem) {
    std::vector<int> villages_in_radius;
    
    for (size_t i = 0; i < problem.villages.size(); ++i) {
        if (center.distance_to(problem.villages[i]) <= radius) {
            villages_in_radius.push_back(i);
        }
    }
    
    return villages_in_radius;
}

double estimate_delivery_time(const Trip& trip, const Helicopter& helicopter) {
    // Simple estimation: distance / average_speed + loading_time_per_stop
    const double average_speed = 100.0; // km/h
    const double loading_time = 0.25; // 15 minutes per stop
    
    return trip.distance_traveled / average_speed + trip.deliveries.size() * loading_time;
}

bool is_trip_urgent(const Trip& trip, const ProblemInstance& problem) {
    // Check if any village in the trip has low satisfaction
    for (const auto& delivery : trip.deliveries) {
        const Village& village = problem.get_village(delivery.village_id);
        if (village.get_satisfaction_ratio() < 0.3) {
            return true;
        }
    }
    return false;
}

// Trip quality evaluation function
TripQuality evaluate_trip_quality(const Trip& trip, const ProblemInstance& problem) {
    TripQuality quality;
    
    // Calculate efficiency
    double trip_value = trip.get_delivered_value();
    double trip_cost = trip.calculate_trip_cost(trip.fixed_cost, trip.alpha);
    quality.efficiency = (trip_cost > 0) ? trip_value / trip_cost : 0.0;
    
    // Calculate coverage
    int total_needs = 0;
    int total_delivered = 0;
    
    for (const auto& delivery : trip.deliveries) {
        const Village& village = problem.get_village(delivery.village_id);
        total_needs += village.total_meals_needed + village.other_supplies_needed;
        total_delivered += delivery.dry_delivered + delivery.perishable_delivered + 
                          delivery.other_delivered;
    }
    
    quality.coverage = (total_needs > 0) ? 
        static_cast<double>(total_delivered) / total_needs : 0.0;
    
    // Calculate urgency
    double urgency_sum = 0.0;
    for (const auto& delivery : trip.deliveries) {
        const Village& village = problem.get_village(delivery.village_id);
        urgency_sum += 1.0 - village.get_satisfaction_ratio();
    }
    quality.urgency = trip.deliveries.empty() ? 0.0 : 
        urgency_sum / trip.deliveries.size();
    
    // Calculate balance
    if (trip.deliveries.size() > 1) {
        std::vector<double> satisfaction_gains;
        for (const auto& delivery : trip.deliveries) {
            const Village& village = problem.get_village(delivery.village_id);
            double gain = static_cast<double>(delivery.dry_delivered + 
                                            delivery.perishable_delivered) / 
                         (village.total_meals_needed + 1.0);
            satisfaction_gains.push_back(gain);
        }
        
        // Calculate standard deviation
        double mean = std::accumulate(satisfaction_gains.begin(), 
                                    satisfaction_gains.end(), 0.0) / 
                     satisfaction_gains.size();
        double variance = 0.0;
        for (double gain : satisfaction_gains) {
            variance += (gain - mean) * (gain - mean);
        }
        variance /= satisfaction_gains.size();
        
        // Convert to balance score (lower variance = higher balance)
        quality.balance = 1.0 / (1.0 + std::sqrt(variance));
    } else {
        quality.balance = 1.0;
    }
    
    return quality;
}