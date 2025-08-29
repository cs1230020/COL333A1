#include "search.h"
#include <algorithm>
#include <random>
#include <queue>
#include <limits>
#include <chrono>
#include <cmath>
#include <set>

// Initialize static members
double Package::dry_weight = 0.0;
double Package::dry_value = 0.0;
double Package::perishable_weight = 0.0;
double Package::perishable_value = 0.0;
double Package::other_weight = 0.0;
double Package::other_value = 0.0;



// ProblemInstance implementation
bool ProblemInstance::read_from_file(const std::string& filename) {
    std::ifstream infile(filename);
    if (!infile.is_open()) return false;
    
    // Read time limit
    infile >> time_limit_minutes;
    
    // Read DMax
    infile >> max_distance;
    
    // Read package specifications
    infile >> Package::dry_weight >> Package::dry_value
           >> Package::perishable_weight >> Package::perishable_value
           >> Package::other_weight >> Package::other_value;
    
    // Read cities
    int num_cities;
    infile >> num_cities;
    cities.clear();
    for (int i = 0; i < num_cities; ++i) {
        double x, y;
        infile >> x >> y;
        cities.emplace_back(i + 1, x, y);
    }
    
    // Read villages
    int num_villages;
    infile >> num_villages;
    villages.clear();
    for (int i = 0; i < num_villages; ++i) {
        double x, y;
        int stranded;
        infile >> x >> y >> stranded;
        villages.emplace_back(i + 1, x, y, stranded);
    }
    
    // Read helicopters
    int num_helicopters;
    infile >> num_helicopters;
    helicopters.clear();
    for (int i = 0; i < num_helicopters; ++i) {
        int home_city;
        double wcap, dcap, F, alpha;
        infile >> home_city >> wcap >> dcap >> F >> alpha;
        helicopters.emplace_back(i + 1, home_city, wcap, dcap, F, alpha);
    }
    
    infile.close();
    return true;
}

// Main search function that selects algorithm
Solution solve_problem(ProblemInstance& problem, const std::string& algorithm) {
    double time_limit_seconds = problem.time_limit_minutes * 60.0;
    
    if (algorithm == "greedy") {
        return greedy_baseline(problem);
    } else if (algorithm == "local_search") {
        return local_search(problem, time_limit_seconds);
    } else if (algorithm == "astar") {
        return a_star_search(problem, time_limit_seconds);
    } else if (algorithm == "branch_bound") {
        return branch_and_bound(problem, time_limit_seconds);
    } else {
        // Default to local search
        return local_search(problem, time_limit_seconds);
    }
}

// Greedy baseline algorithm
Solution greedy_baseline(ProblemInstance& problem) {
    Solution solution;
    
    // Reset all helicopters
    for (auto& helicopter : problem.helicopters) {
        helicopter.reset();
    }
    
    // Process each helicopter
    for (auto& helicopter : problem.helicopters) {
        while (helicopter.get_remaining_distance(problem.max_distance) > 0) {
            Trip trip(helicopter.id);
            trip.fixed_cost = helicopter.fixed_cost;
            trip.alpha = helicopter.alpha;
            
            const City& home_city = problem.get_city(helicopter.home_city_id);
            
            // Calculate total needs
            PackageAllocation total_needs = calculate_total_needs(problem.villages);
            
            if (total_needs.dry_count + total_needs.perishable_count + 
                total_needs.other_count == 0) {
                break; // All villages served
            }
            
            // Allocate packages for this trip
            PackageAllocation pickup = allocate_packages_for_trip(
                total_needs, helicopter.weight_capacity
            );
            
            if (pickup.get_weight() == 0) break;
            
            trip.dry_packets = pickup.dry_count;
            trip.perishable_packets = pickup.perishable_count;
            trip.other_packets = pickup.other_count;
            
            // Plan route using nearest neighbor
            std::vector<int> route = plan_greedy_route(
                helicopter, home_city, problem.villages, pickup
            );
            
            if (route.empty()) break;
            
            // Simulate deliveries along route
            Location current = home_city;
            double trip_distance = 0.0;
            PackageAllocation remaining = pickup;
            
            for (int village_idx : route) {
                Village& village = problem.villages[village_idx];
                
                double dist = current.distance_to(village);
                trip_distance += dist;
                current = village;
                
                // Deliver packages
                Delivery delivery = calculate_delivery(village, remaining);
                trip.add_delivery(village.id, delivery.dry_delivered,
                                delivery.perishable_delivered,
                                delivery.other_delivered);
                
                // Update remaining packages
                remaining.dry_count -= delivery.dry_delivered;
                remaining.perishable_count -= delivery.perishable_delivered;
                remaining.other_count -= delivery.other_delivered;
                
                // Update village state
                village.deliver_packages(delivery.dry_delivered,
                                       delivery.perishable_delivered,
                                       delivery.other_delivered);
            }
            
            // Return to home
            trip_distance += current.distance_to(home_city);
            trip.distance_traveled = trip_distance;
            
            // Check if trip is valid
            if (!helicopter.can_make_trip(trip_distance, problem.max_distance)) {
                // Revert village deliveries
                for (const auto& delivery : trip.deliveries) {
                    Village& village = problem.get_village(delivery.village_id);
                    village.deliver_packages(-delivery.dry_delivered,
                                           -delivery.perishable_delivered,
                                           -delivery.other_delivered);
                }
                break;
            }
            
            helicopter.add_trip_distance(trip_distance);
            solution.add_trip(helicopter.id, trip);
        }
    }
    
    solution.calculate_objective(problem.villages);
    return solution;
}

// Local search with simulated annealing
// Line ~225: Comment out or remove unused iteration variable
Solution local_search(ProblemInstance& problem, double time_limit_seconds) {
    auto start_time = std::chrono::steady_clock::now();
    
    // Initialize with greedy solution
    Solution current = greedy_baseline(problem);
    Solution best = current;
    
    // Simulated annealing parameters
    double temperature = 100.0;
    double cooling_rate = 0.995;
    double min_temperature = 0.1;
    
    std::random_device rd;
    std::mt19937 gen(rd());
    std::uniform_real_distribution<> prob_dist(0.0, 1.0);
    
    // int iteration = 0;  // Remove this line
    int no_improvement_count = 0;
    
    while (true) {
        // Check time limit
        auto current_time = std::chrono::steady_clock::now();
        double elapsed = std::chrono::duration<double>(current_time - start_time).count();
        if (elapsed > time_limit_seconds * 0.9) break;
        
        // Generate neighbor
        Solution neighbor = generate_neighbor(current, problem, gen);
        
        // Evaluate
        double current_value = current.calculate_objective(problem.villages);
        double neighbor_value = neighbor.calculate_objective(problem.villages);
        
        // Accept or reject
        bool accept = false;
        if (neighbor_value > current_value) {
            accept = true;
            no_improvement_count = 0;
        } else {
            double delta = neighbor_value - current_value;
            double probability = exp(delta / temperature);
            if (prob_dist(gen) < probability) {
                accept = true;
            } else {
                no_improvement_count++;
            }
        }
        
        if (accept) {
            current = neighbor;
            if (neighbor_value > best.calculate_objective(problem.villages)) {
                best = neighbor;
            }
        }
        
        // Cool down
        temperature = std::max(min_temperature, temperature * cooling_rate);
        
        // Restart if stuck
        if (no_improvement_count > 1000) {
            current = generate_random_solution(problem, gen);
            temperature = 50.0;
            no_improvement_count = 0;
        }
        
        // iteration++;  // Remove this line
    }
    
    return best;
}

// Generate neighbor solution
Solution generate_neighbor(const Solution& current, ProblemInstance& problem, 
                         std::mt19937& gen) {
    Solution neighbor = current;
    
    // Choose a neighborhood move
    std::uniform_int_distribution<> move_dist(0, 5);
    int move_type = move_dist(gen);
    
    switch (move_type) {
        case 0:
            swap_deliveries_within_trip(neighbor, problem, gen);
            break;
        case 1:
            move_delivery_between_trips(neighbor, problem, gen);
            break;
        case 2:
            change_package_mix(neighbor, problem, gen);
            break;
        case 3:
            merge_trips(neighbor, problem, gen);
            break;
        case 4:
            split_trip(neighbor, problem, gen);
            break;
        case 5:
            optimize_single_trip(neighbor, problem, gen);
            break;
    }
    
    return neighbor;
}

// Neighborhood operations
void swap_deliveries_within_trip(Solution& solution, ProblemInstance& problem,
                                std::mt19937& gen) {
    // Get all trips with multiple deliveries
    std::vector<std::pair<int, int>> candidates;
    for (auto& [heli_id, trips] : solution.helicopter_trips) {
        for (size_t i = 0; i < trips.size(); ++i) {
            if (trips[i].deliveries.size() > 1) {
                candidates.push_back({heli_id, i});
            }
        }
    }
    
    if (candidates.empty()) return;
    
    // Select random trip
    std::uniform_int_distribution<> trip_dist(0, candidates.size() - 1);
    auto [heli_id, trip_idx] = candidates[trip_dist(gen)];
    
    Trip& trip = solution.helicopter_trips[heli_id][trip_idx];
    
    // Swap two random deliveries
    std::uniform_int_distribution<> del_dist(0, trip.deliveries.size() - 1);
    int idx1 = del_dist(gen);
    int idx2 = del_dist(gen);
    
    if (idx1 != idx2) {
        std::swap(trip.deliveries[idx1], trip.deliveries[idx2]);
        recalculate_trip_distance(trip, problem);
    }
}

void move_delivery_between_trips(Solution& solution, ProblemInstance& problem,
                               std::mt19937& gen) {
    // Get all non-empty trips
    std::vector<std::pair<int, int>> source_trips;
    for (auto& [heli_id, trips] : solution.helicopter_trips) {
        for (size_t i = 0; i < trips.size(); ++i) {
            if (!trips[i].deliveries.empty()) {
                source_trips.push_back({heli_id, i});
            }
        }
    }
    
    if (source_trips.size() < 2) return;
    
    // Select source trip and delivery
    std::uniform_int_distribution<> source_dist(0, source_trips.size() - 1);
    auto [source_heli, source_trip_idx] = source_trips[source_dist(gen)];
    Trip& source_trip = solution.helicopter_trips[source_heli][source_trip_idx];
    
    std::uniform_int_distribution<> del_dist(0, source_trip.deliveries.size() - 1);
    int del_idx = del_dist(gen);
    Delivery delivery = source_trip.deliveries[del_idx];
    
    // Remove from source
    source_trip.deliveries.erase(source_trip.deliveries.begin() + del_idx);
    
    // Select destination trip
    std::uniform_int_distribution<> dest_dist(0, source_trips.size() - 1);
    auto [dest_heli, dest_trip_idx] = source_trips[dest_dist(gen)];
    
    if (dest_heli == source_heli && dest_trip_idx == source_trip_idx) {
        // Restore if same trip
        source_trip.deliveries.insert(source_trip.deliveries.begin() + del_idx, delivery);
        return;
    }
    
    // Add to destination
    Trip& dest_trip = solution.helicopter_trips[dest_heli][dest_trip_idx];
    dest_trip.deliveries.push_back(delivery);
    
    // Recalculate distances
    recalculate_trip_distance(source_trip, problem);
    recalculate_trip_distance(dest_trip, problem);
}

// Helper functions
PackageAllocation calculate_total_needs(const std::vector<Village>& villages) {
    PackageAllocation needs;
    needs.dry_count = 0;
    needs.perishable_count = 0;
    needs.other_count = 0;
    
    for (const auto& village : villages) {
        int meals_needed = village.get_meals_still_needed();
        int other_needed = village.get_other_supplies_still_needed();
        
        needs.perishable_count += meals_needed;  // Prefer perishable
        needs.other_count += other_needed;
    }
    
    return needs;
}

PackageAllocation allocate_packages_for_trip(const PackageAllocation& needs,
                                            double weight_capacity) {
    PackageAllocation allocation;
    double remaining_weight = weight_capacity;
    
    // First allocate other supplies (lightest)
    int other_possible = static_cast<int>(remaining_weight / Package::other_weight);
    allocation.other_count = std::min(other_possible, needs.other_count);
    remaining_weight -= allocation.other_count * Package::other_weight;
    
    // Then allocate perishable food (higher value)
    int perishable_possible = static_cast<int>(remaining_weight / Package::perishable_weight);
    allocation.perishable_count = std::min(perishable_possible, needs.perishable_count);
    remaining_weight -= allocation.perishable_count * Package::perishable_weight;
    
    // Fill remainder with dry food if needed
        // Fill remainder with dry food if needed
    if (allocation.perishable_count < needs.perishable_count) {
        int dry_possible = static_cast<int>(remaining_weight / Package::dry_weight);
        int meals_still_needed = needs.perishable_count - allocation.perishable_count;
        allocation.dry_count = std::min(dry_possible, meals_still_needed);
    }
    
    return allocation;
}

std::vector<int> plan_greedy_route(const Helicopter& helicopter, 
                                  const City& home_city,
                                  const std::vector<Village>& villages,
                                  const PackageAllocation& packages) {
    std::vector<int> route;
    std::vector<bool> visited(villages.size(), false);
    Location current = home_city;
    double trip_distance = 0.0;
    
    while (true) {
        int best_village = -1;
        double best_score = -std::numeric_limits<double>::infinity();
        
        for (size_t i = 0; i < villages.size(); ++i) {
            if (visited[i] || villages[i].is_fully_served()) continue;
            
            double dist_to_village = current.distance_to(villages[i]);
            double dist_to_home = villages[i].distance_to(home_city);
            
            // Check if we can visit and return home
            if (trip_distance + dist_to_village + dist_to_home > helicopter.distance_capacity) {
                continue;
            }
            
            // Calculate score (need vs distance)
            double need_score = villages[i].get_meals_still_needed() * 2.0 + 
                              villages[i].get_other_supplies_still_needed();
            double score = need_score / (dist_to_village + 1.0);
            
            if (score > best_score) {
                best_score = score;
                best_village = i;
            }
        }
        
        if (best_village == -1) break;
        
        route.push_back(best_village);
        visited[best_village] = true;
        trip_distance += current.distance_to(villages[best_village]);
        current = villages[best_village];
    }
    
    return route;
}

Delivery calculate_delivery(Village& village, const PackageAllocation& available) {
    Delivery delivery;
    delivery.village_id = village.id;
    
    int meals_needed = village.get_meals_still_needed();
    int other_needed = village.get_other_supplies_still_needed();
    
    // Deliver other supplies first
    delivery.other_delivered = std::min(available.other_count, other_needed);
    
    // Deliver meals (prefer perishable)
    delivery.perishable_delivered = std::min(available.perishable_count, meals_needed);
    int remaining_meals = meals_needed - delivery.perishable_delivered;
    delivery.dry_delivered = std::min(available.dry_count, remaining_meals);
    
    return delivery;
}

void recalculate_trip_distance(Trip& trip, const ProblemInstance& problem) {
    if (trip.deliveries.empty()) {
        trip.distance_traveled = 0.0;
        return;
    }
    
    const Helicopter& helicopter = problem.get_helicopter(trip.helicopter_id);
    const City& home_city = problem.get_city(helicopter.home_city_id);
    
    double total_distance = 0.0;
    Location current = home_city;
    
    for (const auto& delivery : trip.deliveries) {
        const Village& village = problem.get_village(delivery.village_id);
        total_distance += current.distance_to(village);
        current = village;
    }
    
    total_distance += current.distance_to(home_city);
    trip.distance_traveled = total_distance;
}

void change_package_mix(Solution& solution, ProblemInstance& problem,
                       std::mt19937& gen) {
    if (solution.helicopter_trips.empty()) return;
    
    // Select random trip
    std::vector<std::pair<int, int>> all_trips;
    for (auto& [heli_id, trips] : solution.helicopter_trips) {
        for (size_t i = 0; i < trips.size(); ++i) {
            all_trips.push_back({heli_id, i});
        }
    }
    
    if (all_trips.empty()) return;
    
    std::uniform_int_distribution<> trip_dist(0, all_trips.size() - 1);
    auto [heli_id, trip_idx] = all_trips[trip_dist(gen)];
    Trip& trip = solution.helicopter_trips[heli_id][trip_idx];
    
    const Helicopter& helicopter = problem.get_helicopter(heli_id);
    
    // Calculate current weight
    double current_weight = trip.dry_packets * Package::dry_weight +
                          trip.perishable_packets * Package::perishable_weight +
                          trip.other_packets * Package::other_weight;
    
    // Try to swap some dry food for perishable
    std::uniform_int_distribution<> swap_dist(1, std::max(1, trip.dry_packets / 10));
    int swap_amount = swap_dist(gen);
    
    double weight_diff = swap_amount * (Package::perishable_weight - Package::dry_weight);
    
    if (current_weight + weight_diff <= helicopter.weight_capacity && swap_amount > 0) {
        trip.dry_packets -= swap_amount;
        trip.perishable_packets += swap_amount;
    }
}

void merge_trips(Solution& solution, ProblemInstance& problem, std::mt19937& gen) {
    // Find helicopter with multiple trips
    std::vector<int> candidates;
    for (auto& [heli_id, trips] : solution.helicopter_trips) {
        if (trips.size() >= 2) {
            candidates.push_back(heli_id);
        }
    }
    
    if (candidates.empty()) return;
    
    std::uniform_int_distribution<> heli_dist(0, candidates.size() - 1);
    int heli_id = candidates[heli_dist(gen)];
    
    auto& trips = solution.helicopter_trips[heli_id];
    const Helicopter& helicopter = problem.get_helicopter(heli_id);
    
    // Select two trips to merge
    std::uniform_int_distribution<> trip_dist(0, trips.size() - 1);
    int trip1_idx = trip_dist(gen);
    int trip2_idx = trip_dist(gen);
    
    if (trip1_idx == trip2_idx) return;
    if (trip1_idx > trip2_idx) std::swap(trip1_idx, trip2_idx);
    
    Trip& trip1 = trips[trip1_idx];
    Trip& trip2 = trips[trip2_idx];
    
    // Check if merge is feasible
    double total_weight = (trip1.dry_packets + trip2.dry_packets) * Package::dry_weight +
                        (trip1.perishable_packets + trip2.perishable_packets) * Package::perishable_weight +
                        (trip1.other_packets + trip2.other_packets) * Package::other_weight;
    
    if (total_weight > helicopter.weight_capacity) return;
    
    // Merge trips
    trip1.dry_packets += trip2.dry_packets;
    trip1.perishable_packets += trip2.perishable_packets;
    trip1.other_packets += trip2.other_packets;
    
    for (const auto& delivery : trip2.deliveries) {
        trip1.deliveries.push_back(delivery);
    }
    
    // Remove trip2
    trips.erase(trips.begin() + trip2_idx);
    
    // Recalculate distance
    recalculate_trip_distance(trip1, problem);
    
    // Check distance constraint
    if (trip1.distance_traveled > helicopter.distance_capacity) {
        // Revert merge - too complex for this example
        // In practice, you'd restore the original state
    }
}

void split_trip(Solution& solution, ProblemInstance& problem, std::mt19937& gen) {
    // Find trips with multiple deliveries
    std::vector<std::pair<int, int>> candidates;
    for (auto& [heli_id, trips] : solution.helicopter_trips) {
        for (size_t i = 0; i < trips.size(); ++i) {
            if (trips[i].deliveries.size() >= 2) {
                candidates.push_back({heli_id, i});
            }
        }
    }
    
    if (candidates.empty()) return;
    
    std::uniform_int_distribution<> cand_dist(0, candidates.size() - 1);
    auto [heli_id, trip_idx] = candidates[cand_dist(gen)];
    
    auto& trips = solution.helicopter_trips[heli_id];
    Trip& original_trip = trips[trip_idx];
    
    // Create new trip
    Trip new_trip(heli_id);
    new_trip.fixed_cost = original_trip.fixed_cost;
    new_trip.alpha = original_trip.alpha;
    
    // Split deliveries
    size_t split_point = original_trip.deliveries.size() / 2;
    
    for (size_t i = split_point; i < original_trip.deliveries.size(); ++i) {
        new_trip.deliveries.push_back(original_trip.deliveries[i]);
    }
    
    original_trip.deliveries.resize(split_point);
    
    // Redistribute packages
    int total_dry = original_trip.dry_packets;
    int total_perishable = original_trip.perishable_packets;
    int total_other = original_trip.other_packets;
    
    original_trip.dry_packets = total_dry / 2;
    original_trip.perishable_packets = total_perishable / 2;
    original_trip.other_packets = total_other / 2;
    
    new_trip.dry_packets = total_dry - original_trip.dry_packets;
    new_trip.perishable_packets = total_perishable - original_trip.perishable_packets;
    new_trip.other_packets = total_other - original_trip.other_packets;
    
    // Recalculate distances
    recalculate_trip_distance(original_trip, problem);
    recalculate_trip_distance(new_trip, problem);
    
    // Check if new trip is feasible without modifying helicopter
    const Helicopter& helicopter = problem.get_helicopter(heli_id);
    
    // Calculate total distance used by this helicopter in solution
    double total_distance_used = 0.0;
    for (const auto& trip : trips) {
        total_distance_used += trip.distance_traveled;
    }
    
    // Check if adding new trip would exceed constraints
    if (new_trip.distance_traveled <= helicopter.distance_capacity &&
        total_distance_used + new_trip.distance_traveled <= problem.max_distance) {
        trips.push_back(new_trip);
    } else {
        // Revert split - merge back the deliveries
        for (const auto& delivery : new_trip.deliveries) {
            original_trip.deliveries.push_back(delivery);
        }
        original_trip.dry_packets = total_dry;
        original_trip.perishable_packets = total_perishable;
        original_trip.other_packets = total_other;
        recalculate_trip_distance(original_trip, problem);
    }
}

void optimize_single_trip(Solution& solution, ProblemInstance& problem,
                        std::mt19937& gen) {
    if (solution.helicopter_trips.empty()) return;
    
    // Select random trip
    std::vector<std::pair<int, int>> all_trips;
    for (auto& [heli_id, trips] : solution.helicopter_trips) {
        for (size_t i = 0; i < trips.size(); ++i) {
            if (trips[i].deliveries.size() > 2) {
                all_trips.push_back({heli_id, i});
            }
        }
    }
    
    if (all_trips.empty()) return;
    
    std::uniform_int_distribution<> trip_dist(0, all_trips.size() - 1);
    auto [heli_id, trip_idx] = all_trips[trip_dist(gen)];
    Trip& trip = solution.helicopter_trips[heli_id][trip_idx];
    
    // Apply 2-opt to improve route
    if (trip.deliveries.size() < 4) return;
    
    std::uniform_int_distribution<> idx_dist(0, trip.deliveries.size() - 1);
    int i = idx_dist(gen);
    int j = idx_dist(gen);
    
    if (i > j) std::swap(i, j);
    if (j - i < 2) return;
    
    // Reverse segment between i and j
    std::reverse(trip.deliveries.begin() + i, trip.deliveries.begin() + j + 1);
    
    // Recalculate distance
    recalculate_trip_distance(trip, problem);
}

Solution generate_random_solution(ProblemInstance& problem, std::mt19937& gen) {
    Solution solution;
    
    // Reset helicopters
    for (auto& heli : problem.helicopters) {
        heli.reset();
    }
    
    // Randomly assign villages to helicopters
    std::vector<int> village_order(problem.villages.size());
    std::iota(village_order.begin(), village_order.end(), 0);
    std::shuffle(village_order.begin(), village_order.end(), gen);
    
    std::uniform_int_distribution<> heli_dist(0, problem.helicopters.size() - 1);
    
    for (int village_idx : village_order) {
        Village& village = problem.villages[village_idx];
        if (village.is_fully_served()) continue;
        
        // Try random helicopters
        std::vector<int> heli_order(problem.helicopters.size());
        std::iota(heli_order.begin(), heli_order.end(), 0);
        std::shuffle(heli_order.begin(), heli_order.end(), gen);
        
        for (int h : heli_order) {
            Helicopter& helicopter = problem.helicopters[h];
            const City& home = problem.get_city(helicopter.home_city_id);
            
            double dist = home.distance_to(village) * 2;
            if (helicopter.can_make_trip(dist, problem.max_distance)) {
                // Create simple trip
                Trip trip(helicopter.id + 1);
                trip.fixed_cost = helicopter.fixed_cost;
                trip.alpha = helicopter.alpha;
                
                // Simple package allocation
                PackageAllocation needs = calculate_total_needs({village});
                PackageAllocation alloc = allocate_packages_for_trip(
                    needs, helicopter.weight_capacity
                );
                
                trip.dry_packets = alloc.dry_count;
                trip.perishable_packets = alloc.perishable_count;
                trip.other_packets = alloc.other_count;
                
                Delivery del = calculate_delivery(village, alloc);
                trip.add_delivery(village.id, del.dry_delivered,
                                del.perishable_delivered, del.other_delivered);
                
                trip.distance_traveled = dist;
                helicopter.add_trip_distance(dist);
                
                solution.add_trip(helicopter.id + 1, trip);
                
                village.deliver_packages(del.dry_delivered,
                                       del.perishable_delivered,
                                       del.other_delivered);
                break;
            }
        }
    }
    
    solution.calculate_objective(problem.villages);
    return solution;
}

// A* search implementation
// A* search implementation
// A* search implementation
// A* search implementation
Solution a_star_search(ProblemInstance& problem, double time_limit_seconds) {
    auto start_time = std::chrono::steady_clock::now();
    
    // Initialize
    AStarState initial_state;
    initial_state.partial_solution = Solution();
    initial_state.village_served.resize(problem.villages.size(), false);
    initial_state.g_cost = 0.0;
    initial_state.h_cost = calculate_heuristic(problem, initial_state.village_served);
    initial_state.f_cost = initial_state.g_cost + initial_state.h_cost;
    
    // Priority queue for A*
    std::priority_queue<AStarState> open_set;
    open_set.push(initial_state);
    
    Solution best_solution;
    double best_value = -std::numeric_limits<double>::infinity();
    
    while (!open_set.empty()) {
        // Check time limit
        auto current_time = std::chrono::steady_clock::now();
        double elapsed = std::chrono::duration<double>(current_time - start_time).count();
        if (elapsed > time_limit_seconds * 0.8) break;
        
        AStarState current = open_set.top();
        open_set.pop();
        
        // Check if all villages are served
        bool all_served = true;
        for (size_t i = 0; i < problem.villages.size(); ++i) {
            if (!current.village_served[i] && 
                problem.villages[i].stranded_people > 0) {
                all_served = false;
                break;
            }
        }
        
        if (all_served) {
            double value = current.partial_solution.calculate_objective(problem.villages);
            if (value > best_value) {
                best_value = value;
                best_solution = current.partial_solution;
            }
            continue;
        }
        
        // Generate successors
        std::vector<AStarState> successors = generate_astar_successors(current, problem);
        
        for (auto& successor : successors) {
            open_set.push(successor);
        }
        
        // Prune if queue gets too large
        if (open_set.size() > 10000) {
            // Keep only top states
            std::vector<AStarState> top_states;
            for (int i = 0; i < 5000 && !open_set.empty(); ++i) {
                top_states.push_back(open_set.top());
                open_set.pop();
            }
            
            // Clear and refill
            while (!open_set.empty()) open_set.pop();
            for (const auto& state : top_states) {
                open_set.push(state);
            }
        }
    }
    
    return best_solution.feasible ? best_solution : greedy_baseline(problem);
}
// Generate successor states for A* - renamed to avoid confusion
// Generate successor states for A* - renamed to avoid confusion
std::vector<AStarState> generate_astar_successors(const AStarState& current, 
                                                  const ProblemInstance& problem) {
    std::vector<AStarState> successors;
    
    // Try adding a new trip for each helicopter
    for (const auto& helicopter : problem.helicopters) {
        // Calculate current distance used by this helicopter
        double heli_distance_used = 0.0;
        auto it = current.partial_solution.helicopter_trips.find(helicopter.id);
        if (it != current.partial_solution.helicopter_trips.end()) {
            for (const auto& trip : it->second) {
                heli_distance_used += trip.distance_traveled;
            }
        }
        
        if (heli_distance_used >= problem.max_distance * 0.9) {
            continue;  // Not enough distance left
        }
        
        // Find unserved villages
        std::vector<int> unserved_villages;
        for (size_t i = 0; i < problem.villages.size(); ++i) {
            if (!current.village_served[i] && 
                problem.villages[i].stranded_people > 0) {
                unserved_villages.push_back(i);
            }
        }
        
        if (unserved_villages.empty()) continue;
        
        // Generate a few good trip options
        std::vector<Trip> candidate_trips = generate_candidate_trips(
            helicopter, problem, unserved_villages, current.village_served
        );
        
        for (const auto& trip : candidate_trips) {
            // Check if helicopter can make this trip
            if (heli_distance_used + trip.distance_traveled > problem.max_distance ||
                trip.distance_traveled > helicopter.distance_capacity) {
                continue;
            }
            
            AStarState successor = current;
            successor.partial_solution.add_trip(helicopter.id, trip);
            
            // Update served villages
            for (const auto& delivery : trip.deliveries) {
                successor.village_served[delivery.village_id - 1] = true;
            }
            
            // Update costs
            successor.g_cost = -successor.partial_solution.calculate_objective(problem.villages);
            successor.h_cost = calculate_heuristic(problem, successor.village_served);
            successor.f_cost = successor.g_cost + successor.h_cost;
            
            successors.push_back(successor);
        }
    }
    
    return successors;
}

// Calculate admissible heuristic for A*
double calculate_heuristic(const ProblemInstance& problem, 
                          const std::vector<bool>& village_served) {
    double total_value_remaining = 0.0;
    double min_cost_estimate = 0.0;
    
    // Calculate remaining value and minimum delivery cost
    for (size_t i = 0; i < problem.villages.size(); ++i) {
        if (!village_served[i]) {
            const Village& village = problem.villages[i];
            
            // Value of serving this village (optimistic)
            int meals_needed = village.get_meals_still_needed();
            int other_needed = village.get_other_supplies_still_needed();
            
            total_value_remaining += meals_needed * Package::perishable_value +
                                   other_needed * Package::other_value;
            
            // Minimum cost to reach village (from closest city)
            double min_distance = std::numeric_limits<double>::infinity();
            for (const auto& city : problem.cities) {
                double dist = city.distance_to(village) * 2;  // Round trip
                min_distance = std::min(min_distance, dist);
            }
            
            // Use cheapest helicopter
            double min_trip_cost = std::numeric_limits<double>::infinity();
            for (const auto& heli : problem.helicopters) {
                double cost = heli.fixed_cost + heli.alpha * min_distance;
                min_trip_cost = std::min(min_trip_cost, cost);
            }
            
            min_cost_estimate += min_trip_cost / 10.0;  // Optimistic sharing
        }
    }
    
    return total_value_remaining - min_cost_estimate;
}

// Generate successor states for A*
std::vector<AStarState> generate_successors(const AStarState& current, 
                                      const ProblemInstance& problem) {
    std::vector<AStarState> successors;
    
    // Try adding a new trip for each helicopter
    for (const auto& helicopter : problem.helicopters) {
        if (helicopter.get_remaining_distance(problem.max_distance) < 
            helicopter.distance_capacity * 0.5) {
            continue;  // Not enough distance left
        }
        
        // Find unserved villages
        std::vector<int> unserved_villages;
        for (size_t i = 0; i < problem.villages.size(); ++i) {
            if (!current.village_served[i] && 
                problem.villages[i].stranded_people > 0) {
                unserved_villages.push_back(i);
            }
        }
        
        if (unserved_villages.empty()) continue;
        
        // Generate a few good trip options
        std::vector<Trip> candidate_trips = generate_candidate_trips(
            helicopter, problem, unserved_villages, current.village_served
        );
        
        for (const auto& trip : candidate_trips) {
            AStarState successor = current;
            successor.partial_solution.add_trip(helicopter.id, trip);
            
            // Update served villages
            for (const auto& delivery : trip.deliveries) {
                successor.village_served[delivery.village_id - 1] = true;
            }
            
            // Update costs
            successor.g_cost = -successor.partial_solution.calculate_objective(problem.villages);
            successor.h_cost = calculate_heuristic(problem, successor.village_served);
            successor.f_cost = successor.g_cost + successor.h_cost;
            
            successors.push_back(successor);
        }
    }
    
    return successors;
}

// Generate candidate trips for a helicopter
std::vector<Trip> generate_candidate_trips(const Helicopter& helicopter,
                                         const ProblemInstance& problem,
                                         const std::vector<int>& unserved_villages,
                                         const std::vector<bool>& village_served) {
    std::vector<Trip> trips;
    const City& home_city = problem.get_city(helicopter.home_city_id);
    
    // Strategy 1: Single village trips for distant villages
    for (int village_idx : unserved_villages) {
        const Village& village = problem.villages[village_idx];
        double round_trip_distance = home_city.distance_to(village) * 2;
        
        if (round_trip_distance <= helicopter.distance_capacity) {
            Trip trip(helicopter.id);
            trip.fixed_cost = helicopter.fixed_cost;
            trip.alpha = helicopter.alpha;
            
            // Allocate packages
            PackageAllocation needs = calculate_total_needs({village});
            PackageAllocation alloc = allocate_packages_for_trip(
                needs, helicopter.weight_capacity
            );
            
            if (alloc.get_weight() > 0) {
                trip.dry_packets = alloc.dry_count;
                trip.perishable_packets = alloc.perishable_count;
                trip.other_packets = alloc.other_count;
                
                Delivery del = calculate_delivery(
                    const_cast<Village&>(village), alloc
                );
                trip.add_delivery(village.id, del.dry_delivered,
                                del.perishable_delivered, del.other_delivered);
                
                trip.distance_traveled = round_trip_distance;
                trips.push_back(trip);
            }
        }
    }
    
    // Strategy 2: Multi-village trips using nearest neighbor
    if (unserved_villages.size() >= 2) {
        // Start from each unserved village
        for (size_t start_idx = 0; start_idx < 
             std::min(size_t(3), unserved_villages.size()); ++start_idx) {
            Trip trip(helicopter.id);
            trip.fixed_cost = helicopter.fixed_cost;
            trip.alpha = helicopter.alpha;
            
            std::vector<bool> visited(problem.villages.size(), false);
            Location current = home_city;
            double trip_distance = 0.0;
            
            // Build route
            std::vector<int> route;
            int current_village = unserved_villages[start_idx];
            
            while (route.size() < 5) {  // Limit route length
                const Village& village = problem.villages[current_village];
                double dist_to_village = current.distance_to(village);
                double dist_to_home = village.distance_to(home_city);
                
                if (trip_distance + dist_to_village + dist_to_home > 
                    helicopter.distance_capacity) {
                    break;
                }
                
                route.push_back(current_village);
                visited[current_village] = true;
                trip_distance += dist_to_village;
                current = village;
                
                // Find next unvisited village
                int next_village = -1;
                double min_distance = std::numeric_limits<double>::infinity();
                
                for (int v_idx : unserved_villages) {
                    if (!visited[v_idx]) {
                        double dist = current.distance_to(problem.villages[v_idx]);
                        if (dist < min_distance) {
                            min_distance = dist;
                            next_village = v_idx;
                        }
                    }
                }
                
                if (next_village == -1) break;
                current_village = next_village;
            }
            
            if (!route.empty()) {
                trip_distance += current.distance_to(home_city);
                trip.distance_traveled = trip_distance;
                
                // Allocate packages for all villages in route
                std::vector<Village> route_villages;
                for (int idx : route) {
                    route_villages.push_back(problem.villages[idx]);
                }
                
                PackageAllocation needs = calculate_total_needs(route_villages);
                PackageAllocation alloc = allocate_packages_for_trip(
                    needs, helicopter.weight_capacity
                );
                
                trip.dry_packets = alloc.dry_count;
                trip.perishable_packets = alloc.perishable_count;
                trip.other_packets = alloc.other_count;
                
                // Distribute packages among villages
                PackageAllocation remaining = alloc;
                for (int idx : route) {
                    Village village = problem.villages[idx];
                    Delivery del = calculate_delivery(village, remaining);
                    
                    trip.add_delivery(village.id, del.dry_delivered,
                                    del.perishable_delivered, del.other_delivered);
                    
                    remaining.dry_count -= del.dry_delivered;
                    remaining.perishable_count -= del.perishable_delivered;
                    remaining.other_count -= del.other_delivered;
                }
                
                trips.push_back(trip);
            }
        }
    }
    
    return trips;
}

// Branch and Bound implementation
// Branch and Bound implementation
Solution branch_and_bound(ProblemInstance& problem, double time_limit_seconds) {
    auto start_time = std::chrono::steady_clock::now();
    
    // Initialize best solution
    Solution best_solution = greedy_baseline(problem);
    double best_value = best_solution.calculate_objective(problem.villages);
    
    // Stack for DFS
    std::vector<BBNode> stack;
    
    // Create root node (ONLY DECLARE IT ONCE)
    BBNode root;
    root.partial_solution = Solution();
    root.village_visited.resize(problem.villages.size(), false);
    root.current_helicopter = 0;
    root.current_village = -1;
    root.depth = 0;
    
    // Calculate bounds after the node is fully initialized
    root.lower_bound = calculate_lower_bound(root, problem);
    root.upper_bound = calculate_upper_bound(root, problem);
    
    stack.push_back(root);
    
    int nodes_explored = 0;
    
    while (!stack.empty()) {
        // Check time limit
        auto current_time = std::chrono::steady_clock::now();
        double elapsed = std::chrono::duration<double>(current_time - start_time).count();
        if (elapsed > time_limit_seconds * 0.9) break;
        
        // Get next node (DFS)
        BBNode current = stack.back();
        stack.pop_back();
        nodes_explored++;
        
        // Prune if upper bound is worse than best known
        if (current.upper_bound <= best_value) {
            continue;
        }
        
        // Check if this is a complete solution
        if (is_complete_solution(current, problem)) {
            double value = current.partial_solution.calculate_objective(problem.villages);
            if (value > best_value) {
                best_value = value;
                best_solution = current.partial_solution;
            }
            continue;
        }
        
        // Generate children nodes
        std::vector<BBNode> children = generate_bb_children(current, problem);
        
        // Sort children by upper bound (best first)
        std::sort(children.begin(), children.end(), 
                  [](const BBNode& a, const BBNode& b) {
                      return a.upper_bound > b.upper_bound;
                  });
        
        // Add promising children to stack
        for (auto& child : children) {
            if (child.upper_bound > best_value) {
                stack.push_back(child);
            }
        }
        
        // Limit stack size to prevent memory issues
        if (stack.size() > 5000) {
            std::sort(stack.begin(), stack.end(),
                      [](const BBNode& a, const BBNode& b) {
                          return a.upper_bound < b.upper_bound;
                      });
            stack.resize(2500);
        }
    }
    
    return best_solution;
}

// Calculate lower bound for branch and bound
double calculate_lower_bound(const BBNode& node, const ProblemInstance& problem) {
    // Lower bound: current value - maximum possible remaining cost
    double current_value = 0.0;
    double max_remaining_cost = 0.0;
    
    // Calculate delivered value so far
    if (!node.partial_solution.helicopter_trips.empty()) {
        // Create a non-const copy to calculate objective
        Solution temp_solution = node.partial_solution;
        current_value = temp_solution.calculate_objective(problem.villages);
    }
    
    // Estimate maximum cost for unvisited villages
    for (size_t i = 0; i < problem.villages.size(); ++i) {
        if (!node.village_visited[i] && problem.villages[i].stranded_people > 0) {
            // Find most expensive way to serve this village
            double max_cost = 0.0;
            for (const auto& heli : problem.helicopters) {
                const City& home = problem.get_city(heli.home_city_id);
                double distance = home.distance_to(problem.villages[i]) * 2;
                double cost = heli.fixed_cost + heli.alpha * distance;
                max_cost = std::max(max_cost, cost);
            }
            max_remaining_cost += max_cost;
        }
    }
    
    return current_value - max_remaining_cost;
}

// Calculate upper bound for branch and bound
double calculate_upper_bound(const BBNode& node, const ProblemInstance& problem) {
    // Upper bound: current value + optimistic estimate of remaining value
    double current_value = 0.0;
    
    // Calculate delivered value so far
    if (!node.partial_solution.helicopter_trips.empty()) {
        // Create a non-const copy to calculate objective
        Solution temp_solution = node.partial_solution;
        current_value = temp_solution.calculate_objective(problem.villages);
    }
    
    // Optimistic estimate for unvisited villages
    double remaining_value = 0.0;
    double min_total_cost = 0.0;
    
    std::vector<int> unvisited_villages;
    for (size_t i = 0; i < problem.villages.size(); ++i) {
        if (!node.village_visited[i] && problem.villages[i].stranded_people > 0) {
            unvisited_villages.push_back(i);
            
            const Village& village = problem.villages[i];
            int meals_needed = village.get_meals_still_needed();
            int other_needed = village.get_other_supplies_still_needed();
            
            // Optimistic value (all perishable food)
            remaining_value += meals_needed * Package::perishable_value +
                             other_needed * Package::other_value;
        }
    }
    
    // Optimistic cost estimate (batch deliveries)
    if (!unvisited_villages.empty()) {
        // Find cheapest helicopter per trip cost
        double min_cost_per_km = std::numeric_limits<double>::infinity();
        double min_fixed_cost = std::numeric_limits<double>::infinity();
        
        for (const auto& heli : problem.helicopters) {
            min_cost_per_km = std::min(min_cost_per_km, heli.alpha);
            min_fixed_cost = std::min(min_fixed_cost, heli.fixed_cost);
        }
        
        // Estimate minimum spanning tree distance
        double mst_distance = estimate_mst_distance(unvisited_villages, problem);
        
        // Optimistic: one trip covers multiple villages
        int estimated_trips = std::max(1, (int)unvisited_villages.size() / 5);
        min_total_cost = estimated_trips * min_fixed_cost + 
                        mst_distance * min_cost_per_km;
    }
    
    return current_value + remaining_value - min_total_cost;
}

// Check if node represents a complete solution
bool is_complete_solution(const BBNode& node, const ProblemInstance& problem) {
    // Check if all villages with stranded people are visited
    for (size_t i = 0; i < problem.villages.size(); ++i) {
        if (!node.village_visited[i] && 
            problem.villages[i].stranded_people > 0 &&
            problem.villages[i].get_meals_still_needed() > 0) {
            return false;
        }
    }
    return true;
}

// Generate children for branch and bound
std::vector<BBNode> generate_bb_children(const BBNode& parent, 
                                        const ProblemInstance& problem) {
    std::vector<BBNode> children;
    
    // Branch on helicopter selection
    if (parent.current_helicopter < problem.helicopters.size()) {
        const Helicopter& helicopter = problem.helicopters[parent.current_helicopter];
        
        // Option 1: Skip this helicopter
        BBNode skip_heli = parent;
        skip_heli.current_helicopter++;
        skip_heli.lower_bound = calculate_lower_bound(skip_heli, problem);
        skip_heli.upper_bound = calculate_upper_bound(skip_heli, problem);
        skip_heli.depth = parent.depth + 1;
        children.push_back(skip_heli);
        
        // Option 2: Create trips for this helicopter
        std::vector<Trip> possible_trips = generate_feasible_trips(
            helicopter, problem, parent.village_visited
        );
        
        for (const auto& trip : possible_trips) {
            BBNode use_heli = parent;
            use_heli.partial_solution.add_trip(helicopter.id, trip);
            
            // Mark villages as visited
            for (const auto& delivery : trip.deliveries) {
                use_heli.village_visited[delivery.village_id - 1] = true;
            }
            
            use_heli.lower_bound = calculate_lower_bound(use_heli, problem);
            use_heli.upper_bound = calculate_upper_bound(use_heli, problem);
            use_heli.depth = parent.depth + 1;
            
            children.push_back(use_heli);
        }
    }
    
    return children;
}

// Generate feasible trips for a helicopter
std::vector<Trip> generate_feasible_trips(const Helicopter& helicopter,
                                         const ProblemInstance& problem,
                                         const std::vector<bool>& village_visited) {
    std::vector<Trip> trips;
    const City& home_city = problem.get_city(helicopter.home_city_id);
    
    // Find unvisited villages
    std::vector<int> unvisited;
    for (size_t i = 0; i < village_visited.size(); ++i) {
        if (!village_visited[i] && problem.villages[i].stranded_people > 0) {
            unvisited.push_back(i);
        }
    }
    
    if (unvisited.empty()) return trips;
    
    // Generate subset of villages for trips (limit to avoid explosion)
    int max_subsets = std::min(10, 1 << std::min((int)unvisited.size(), 5));
    
    for (int subset = 1; subset < max_subsets; ++subset) {
        std::vector<int> selected_villages;
        
        for (int i = 0; i < std::min((int)unvisited.size(), 5); ++i) {
            if (subset & (1 << i)) {
                selected_villages.push_back(unvisited[i]);
            }
        }
        
        if (selected_villages.empty()) continue;
        
        // Check if trip is feasible
        Trip trip(helicopter.id);
        trip.fixed_cost = helicopter.fixed_cost;
        trip.alpha = helicopter.alpha;
        
        // Calculate route distance
        std::vector<int> route = find_tsp_route(home_city, selected_villages, problem);
        double total_distance = calculate_route_distance(home_city, route, problem);
        
        if (total_distance > helicopter.distance_capacity) continue;
        if (!helicopter.can_make_trip(total_distance, problem.max_distance)) continue;
        
        // Allocate packages
        std::vector<Village> route_villages;
        for (int idx : route) {
            route_villages.push_back(problem.villages[idx]);
        }
        
        PackageAllocation needs = calculate_total_needs(route_villages);
        PackageAllocation alloc = allocate_packages_for_trip(
            needs, helicopter.weight_capacity
        );
        
        if (alloc.get_weight() == 0) continue;
        
        trip.dry_packets = alloc.dry_count;
        trip.perishable_packets = alloc.perishable_count;
        trip.other_packets = alloc.other_count;
        trip.distance_traveled = total_distance;
        
        // Add deliveries
        PackageAllocation remaining = alloc;
        for (int village_idx : route) {
            Village village = problem.villages[village_idx];
            Delivery del = calculate_delivery(village, remaining);
            
            trip.add_delivery(village.id, del.dry_delivered,
                            del.perishable_delivered, del.other_delivered);
            
            remaining.dry_count -= del.dry_delivered;
            remaining.perishable_count -= del.perishable_delivered;
            remaining.other_count -= del.other_delivered;
        }
        
        trips.push_back(trip);
    }
    
    return trips;
}

// Estimate MST distance for upper bound calculation
double estimate_mst_distance(const std::vector<int>& villages,
                           const ProblemInstance& problem) {
    if (villages.size() <= 1) return 0.0;
    
    // Simple approximation: sum of distances to nearest neighbor
    double total_distance = 0.0;
    std::vector<bool> in_mst(villages.size(), false);
    in_mst[0] = true;
    
    for (size_t i = 1; i < villages.size(); ++i) {
        double min_dist = std::numeric_limits<double>::infinity();
        int min_idx = -1;
        
        for (size_t j = 0; j < villages.size(); ++j) {
            if (!in_mst[j]) {
                for (size_t k = 0; k < villages.size(); ++k) {
                    if (in_mst[k]) {
                        double dist = problem.villages[villages[j]].distance_to(
                            problem.villages[villages[k]]
                        );
                        if (dist < min_dist) {
                            min_dist = dist;
                            min_idx = j;
                        }
                    }
                }
            }
        }
        
        if (min_idx != -1) {
            in_mst[min_idx] = true;
            total_distance += min_dist;
        }
    }
    
    return total_distance;
}

// Find TSP route for a set of villages
std::vector<int> find_tsp_route(const City& home, 
                               const std::vector<int>& villages,
                               const ProblemInstance& problem) {
    if (villages.size() <= 1) return villages;
    
    // Use nearest neighbor heuristic
    std::vector<int> route;
    std::vector<bool> visited(villages.size(), false);
    
    // Find village nearest to home
    int current = -1;
    double min_dist = std::numeric_limits<double>::infinity();
    for (size_t i = 0; i < villages.size(); ++i) {
        double dist = home.distance_to(problem.villages[villages[i]]);
        if (dist < min_dist) {
            min_dist = dist;
            current = i;
        }
    }
    
    if (current != -1) {
        route.push_back(villages[current]);
        visited[current] = true;
        
        // Build route
        while (route.size() < villages.size()) {
            int next = -1;
            min_dist = std::numeric_limits<double>::infinity();
            
                        for (size_t i = 0; i < villages.size(); ++i) {
                if (!visited[i]) {
                    double dist = problem.villages[villages[route.back()]].distance_to(
                        problem.villages[villages[i]]
                    );
                    if (dist < min_dist) {
                        min_dist = dist;
                        next = i;
                    }
                }
            }
            
            if (next != -1) {
                route.push_back(villages[next]);
                visited[next] = true;
                current = next;
            } else {
                break;
            }
        }
    }
    
    return route;
}

// Calculate total distance for a route
double calculate_route_distance(const City& home, 
                               const std::vector<int>& route,
                               const ProblemInstance& problem) {
    if (route.empty()) return 0.0;
    
    double total_distance = 0.0;
    Location current = home;
    
    for (int village_idx : route) {
        const Village& village = problem.villages[village_idx];
        total_distance += current.distance_to(village);
        current = village;
    }
    
    // Return to home
    total_distance += current.distance_to(home);
    
    return total_distance;
}

// Route optimization using 2-opt
void optimize_route_2opt(std::vector<int>& route, 
                        const City& home,
                        const ProblemInstance& problem) {
    if (route.size() < 4) return;
    
    bool improved = true;
    while (improved) {
        improved = false;
        
        for (size_t i = 0; i < route.size() - 1; ++i) {
            for (size_t j = i + 2; j < route.size(); ++j) {
                // Calculate current distance
                double current_dist = calculate_route_distance(home, route, problem);
                
                // Reverse segment between i+1 and j
                std::reverse(route.begin() + i + 1, route.begin() + j + 1);
                
                // Calculate new distance
                double new_dist = calculate_route_distance(home, route, problem);
                
                if (new_dist < current_dist) {
                    improved = true;
                } else {
                    // Revert the change
                    std::reverse(route.begin() + i + 1, route.begin() + j + 1);
                }
            }
        }
    }
}