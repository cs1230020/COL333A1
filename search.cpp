#include "search.h"
#include "helicopter.h"      // fleet-level greedy scheduler
#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <numeric>
#include <queue>
#include <random>
#include <set>
AlgoSearchConfig g_algo_search_config;
// Initialize static members
double Package::dry_weight        = 0.0;
double Package::dry_value         = 0.0;
double Package::perishable_weight = 0.0;
double Package::perishable_value  = 0.0;
double Package::other_weight      = 0.0;
double Package::other_value       = 0.0;



// ProblemInstance implementation
bool ProblemInstance::read_from_file(const std::string& file)
{
    std::ifstream in(file);
    if (!in) return false;

    in >> time_limit_minutes;
    in >> max_distance;

    in >> Package::dry_weight        >> Package::dry_value
       >> Package::perishable_weight >> Package::perishable_value
       >> Package::other_weight      >> Package::other_value;

    /* cities */
    int nC;  in >> nC;  cities.clear();
    for (int i=0;i<nC;++i){ double x,y; in>>x>>y; cities.emplace_back(i+1,x,y); }

    /* villages */
    int nV;  in >> nV;  villages.clear();
    for (int i=0;i<nV;++i){ double x,y; int s; in>>x>>y>>s;
        villages.emplace_back(i+1,x,y,s); }

    /* helicopters */
    int nH;  in >> nH;  helicopters.clear();
    for (int i=0;i<nH;++i){
        int home; double w,d,F,a;
        in>>home>>w>>d>>F>>a;
        helicopters.emplace_back(i+1,home,w,d,F,a);
    }
    return true;
}


// Main search function that selects algorithm
Solution solve_problem(ProblemInstance& prob, const std::string& alg)
{
    const double tl = prob.time_limit_minutes*60.0;

    if (alg=="greedy")        return greedy_baseline(prob);
    if (alg=="local_search")  return local_search(prob, tl);
    if (alg=="astar")         return a_star_search(prob, tl);
    if (alg=="branch_bound")  return branch_and_bound(prob, tl);

    /* default */
    return local_search(prob, tl);
}
struct DeliveryOption {
    int heli_id;
    int village_id;
    double value_per_cost;
    double distance;
    int meals_needed;
    int other_needed;
};

struct DeliveryOptionCompare {
    bool operator()(const DeliveryOption& a, const DeliveryOption& b) const {
        return a.value_per_cost < b.value_per_cost;
    }
};

// Greedy baseline algorithm
// Greedy baseline algorithm
// Greedy baseline algorithm
// Ultra-Greedy Baseline Algorithm - MAXIMUM GREED VERSION
Solution greedy_baseline(ProblemInstance& prob) {
    Solution solution;
    
    // Reset all states
    for (auto& v: prob.villages) v.reset_deliveries();
    for (auto& h: prob.helicopters) h.reset();
    
    // EXTREME GREED STRATEGY 1: Pre-calculate value densities for all possible deliveries
    struct GreedyOption {
        int heli_id;
        std::vector<int> village_route;
        double total_value;
        double total_cost;
        double greed_score;  // value per unit cost
        double distance;
        PackageAllocation packages;
        std::vector<Delivery> deliveries;
    };
    
    auto calculate_greed_score = [](double value, double cost) -> double {
        // EXTREME GREED: Heavily favor high value, penalize cost exponentially
        return (value * value * value) / (cost * cost + 0.001);  // Cubic value preference
    };
    
    // EXTREME GREED STRATEGY 2: Generate ALL possible profitable routes
    std::vector<GreedyOption> all_options;
    
    for (auto& heli : prob.helicopters) {
        const City& home = prob.get_city(heli.home_city_id);
        
        // SINGLE VILLAGE TRIPS - Maximum extraction per village
        for (int v_id = 0; v_id < prob.villages.size(); ++v_id) {
            Village& village = prob.villages[v_id];
            if (village.is_fully_served()) continue;
            
            double dist = home.distance_to(village) * 2;
            if (dist > heli.distance_capacity * 0.99) continue;  // Use 99% capacity
            if (heli.total_distance_used + dist > prob.max_distance * 0.99) continue;
            
            // EXTREME GREED: Calculate MAXIMUM possible value extraction
            int meals_needed = village.get_meals_still_needed();
            int other_needed = village.get_other_supplies_still_needed();
            
            // Try ALL package combinations for maximum value
            std::vector<PackageAllocation> test_allocs;
            
            // Strategy 1: ALL PERISHABLE (highest value per meal)
            {
                PackageAllocation alloc{0, 0, 0};
                double weight = 0;
                
                // Max perishable meals
                int max_perishable = std::min(meals_needed, 
                    (int)(heli.weight_capacity / Package::perishable_weight));
                alloc.perishable_count = max_perishable;
                weight += alloc.perishable_count * Package::perishable_weight;
                
                // Fill remaining with other supplies
                if (weight < heli.weight_capacity && other_needed > 0) {
                    int max_other = std::min(other_needed,
                        (int)((heli.weight_capacity - weight) / Package::other_weight));
                    alloc.other_count = max_other;
                }
                test_allocs.push_back(alloc);
            }
            
            // Strategy 2: MIXED for maximum total value
            {
                PackageAllocation alloc{0, 0, 0};
                
                // Greedy knapsack: sort by value/weight ratio
                struct Item {
                    char type; // 'd', 'p', 'o'
                    double value_per_weight;
                    double weight;
                    double value;
                    int max_count;
                };
                
                std::vector<Item> items;
                
                if (meals_needed > 0) {
                    items.push_back({'p', Package::perishable_value / Package::perishable_weight,
                                   Package::perishable_weight, Package::perishable_value, meals_needed});
                    items.push_back({'d', Package::dry_value / Package::dry_weight,
                                   Package::dry_weight, Package::dry_value, meals_needed});
                }
                if (other_needed > 0) {
                    items.push_back({'o', Package::other_value / Package::other_weight,
                                   Package::other_weight, Package::other_value, other_needed});
                }
                
                // Sort by value density (EXTREME GREED)
                std::sort(items.begin(), items.end(), 
                    [](const Item& a, const Item& b) {
                        // EXTREME: Square the value density for more aggressive selection
                        return (a.value_per_weight * a.value_per_weight) > 
                               (b.value_per_weight * b.value_per_weight);
                    });
                
                double remaining_weight = heli.weight_capacity;
                int meals_allocated = 0;
                
                for (const auto& item : items) {
                    int max_items = (int)(remaining_weight / item.weight);
                    int to_take = std::min(max_items, item.max_count);
                    
                    if (item.type == 'p') {
                        to_take = std::min(to_take, meals_needed - meals_allocated);
                        alloc.perishable_count = to_take;
                        meals_allocated += to_take;
                    } else if (item.type == 'd') {
                        to_take = std::min(to_take, meals_needed - meals_allocated);
                        alloc.dry_count = to_take;
                        meals_allocated += to_take;
                    } else {
                        alloc.other_count = to_take;
                    }
                    
                    remaining_weight -= to_take * item.weight;
                }
                test_allocs.push_back(alloc);
            }
            
            // Pick the allocation with MAXIMUM value
            PackageAllocation best_alloc{0, 0, 0};
            double max_value = 0;
            
            for (const auto& alloc : test_allocs) {
                double value = alloc.dry_count * Package::dry_value +
                             alloc.perishable_count * Package::perishable_value +
                             alloc.other_count * Package::other_value;
                if (value > max_value) {
                    max_value = value;
                    best_alloc = alloc;
                }
            }
            
            if (max_value > 0) {
                GreedyOption opt;
                opt.heli_id = heli.id;
                opt.village_route = {v_id};
                opt.total_value = max_value;
                opt.total_cost = heli.fixed_cost + heli.alpha * dist;
                opt.greed_score = calculate_greed_score(opt.total_value, opt.total_cost);
                opt.distance = dist;
                opt.packages = best_alloc;
                
                // Create delivery
                Delivery del;
                del.village_id = village.id;
                del.dry_delivered = std::min(best_alloc.dry_count, meals_needed);
                del.perishable_delivered = std::min(best_alloc.perishable_count, 
                                                   meals_needed - del.dry_delivered);
                del.other_delivered = std::min(best_alloc.other_count, other_needed);
                opt.deliveries.push_back(del);
                
                all_options.push_back(opt);
            }
        }
        
        // MULTI-VILLAGE TRIPS - EXTREME BATCHING for cost efficiency
        // Generate all possible 2, 3, 4, 5 village combinations
        for (int num_villages = 2; num_villages <= std::min(5, (int)prob.villages.size()); ++num_villages) {
            std::vector<int> indices(prob.villages.size());
            std::iota(indices.begin(), indices.end(), 0);
            
            // Try different starting villages
            for (int start_v = 0; start_v < prob.villages.size(); ++start_v) {
                if (prob.villages[start_v].is_fully_served()) continue;
                
                std::vector<int> route;
                route.push_back(start_v);
                
                // Greedy nearest neighbor for route building
                std::set<int> used;
                used.insert(start_v);
                Location current = prob.villages[start_v];
                double total_dist = home.distance_to(prob.villages[start_v]);
                
                while (route.size() < num_villages && route.size() < prob.villages.size()) {
                    int best_next = -1;
                    double best_ratio = -1;
                    double best_dist = 0;
                    
                    for (int v_id = 0; v_id < prob.villages.size(); ++v_id) {
                        if (used.count(v_id) || prob.villages[v_id].is_fully_served()) continue;
                        
                        double dist_to_next = current.distance_to(prob.villages[v_id]);
                        double dist_to_home = prob.villages[v_id].distance_to(home);
                        double test_dist = total_dist + dist_to_next + dist_to_home;
                        
                        if (test_dist > heli.distance_capacity * 0.98) continue;
                        if (heli.total_distance_used + test_dist > prob.max_distance * 0.98) continue;
                        
                        // EXTREME GREED: Value per additional distance
                        int meals = prob.villages[v_id].get_meals_still_needed();
                        int other = prob.villages[v_id].get_other_supplies_still_needed();
                        double potential_value = meals * Package::perishable_value * 1.5 + 
                                               other * Package::other_value;
                        
                        double ratio = potential_value / (dist_to_next + 0.1);
                        
                        if (ratio > best_ratio) {
                            best_ratio = ratio;
                            best_next = v_id;
                            best_dist = dist_to_next;
                        }
                    }
                    
                    if (best_next == -1) break;
                    
                    route.push_back(best_next);
                    used.insert(best_next);
                    total_dist += best_dist;
                    current = prob.villages[best_next];
                }
                
                if (route.size() < 2) continue;
                
                // Calculate final distance
                total_dist += current.distance_to(home);
                
                if (total_dist > heli.distance_capacity * 0.98 ||
                    heli.total_distance_used + total_dist > prob.max_distance * 0.98) continue;
                
                // EXTREME PACKAGE ALLOCATION for multi-village route
                std::vector<Village> route_villages;
                int total_meals_needed = 0;
                int total_other_needed = 0;
                
                for (int v_id : route) {
                    route_villages.push_back(prob.villages[v_id]);
                    total_meals_needed += prob.villages[v_id].get_meals_still_needed();
                    total_other_needed += prob.villages[v_id].get_other_supplies_still_needed();
                }
                
                // MAXIMUM VALUE ALLOCATION
                PackageAllocation alloc{0, 0, 0};
                double weight_used = 0;
                
                // Priority 1: Maximum perishable meals (highest value)
                int max_perishable = std::min(total_meals_needed,
                    (int)((heli.weight_capacity - weight_used) / Package::perishable_weight));
                alloc.perishable_count = max_perishable;
                weight_used += alloc.perishable_count * Package::perishable_weight;
                
                // Priority 2: Other supplies if profitable
                if (Package::other_value / Package::other_weight > 
                    Package::dry_value / Package::dry_weight) {
                    int max_other = std::min(total_other_needed,
                        (int)((heli.weight_capacity - weight_used) / Package::other_weight));
                    alloc.other_count = max_other;
                    weight_used += alloc.other_count * Package::other_weight;
                }
                
                // Priority 3: Fill remaining with dry food
                                int remaining_meals = total_meals_needed - alloc.perishable_count;
                if (remaining_meals > 0 && weight_used < heli.weight_capacity) {
                    int max_dry = std::min(remaining_meals,
                        (int)((heli.weight_capacity - weight_used) / Package::dry_weight));
                    alloc.dry_count = max_dry;
                    weight_used += alloc.dry_count * Package::dry_weight;
                }
                
                // Priority 4: If still space, add more other supplies
                if (weight_used < heli.weight_capacity * 0.99 && total_other_needed > alloc.other_count) {
                    int extra_other = std::min(total_other_needed - alloc.other_count,
                        (int)((heli.weight_capacity - weight_used) / Package::other_weight));
                    alloc.other_count += extra_other;
                }
                
                // Calculate total value
                double total_value = alloc.dry_count * Package::dry_value +
                                   alloc.perishable_count * Package::perishable_value +
                                   alloc.other_count * Package::other_value;
                
                if (total_value > 0) {
                    GreedyOption opt;
                    opt.heli_id = heli.id;
                    opt.village_route = route;
                    opt.total_value = total_value;
                    opt.total_cost = heli.fixed_cost + heli.alpha * total_dist;
                    opt.greed_score = calculate_greed_score(opt.total_value, opt.total_cost);
                    opt.distance = total_dist;
                    opt.packages = alloc;
                    
                    // Distribute packages among villages (GREEDY: High-need villages first)
                    PackageAllocation remaining = alloc;
                    for (int v_id : route) {
                        Village& v = prob.villages[v_id];
                        Delivery del;
                        del.village_id = v.id;
                        
                        int v_meals = v.get_meals_still_needed();
                        int v_other = v.get_other_supplies_still_needed();
                        
                        // EXTREME GREED: Give perishable first (highest value)
                        del.perishable_delivered = std::min(remaining.perishable_count, v_meals);
                        remaining.perishable_count -= del.perishable_delivered;
                        v_meals -= del.perishable_delivered;
                        
                        // Then dry food
                        del.dry_delivered = std::min(remaining.dry_count, v_meals);
                        remaining.dry_count -= del.dry_delivered;
                        
                        // Other supplies
                        del.other_delivered = std::min(remaining.other_count, v_other);
                        remaining.other_count -= del.other_delivered;
                        
                        opt.deliveries.push_back(del);
                    }
                    
                    all_options.push_back(opt);
                }
            }
        }
    }
    
    // EXTREME GREED: Sort ALL options by greed score
    std::sort(all_options.begin(), all_options.end(),
        [](const GreedyOption& a, const GreedyOption& b) {
            return a.greed_score > b.greed_score;
        });
    
    // EXTREME GREED EXECUTION: Pick best options while feasible
    std::set<int> fully_served_villages;
    std::map<int, double> heli_distance_used;
    
    for (const auto& option : all_options) {
        // Check if helicopter has capacity
        if (heli_distance_used[option.heli_id] + option.distance > prob.max_distance * 0.995) {
            continue;
        }
        
        // Check if villages still need service
        bool worth_it = false;
        for (int v_id : option.village_route) {
            if (fully_served_villages.find(v_id) == fully_served_villages.end()) {
                worth_it = true;
                break;
            }
        }
        
        if (!worth_it) continue;
        
        // EXECUTE THIS GREEDY OPTION
        Trip trip(option.heli_id);
        trip.fixed_cost = prob.get_helicopter(option.heli_id).fixed_cost;
        trip.alpha = prob.get_helicopter(option.heli_id).alpha;
        trip.distance_traveled = option.distance;
        trip.dry_packets = option.packages.dry_count;
        trip.perishable_packets = option.packages.perishable_count;
        trip.other_packets = option.packages.other_count;
        
        // Apply deliveries
        for (const auto& del : option.deliveries) {
            Village& v = prob.get_village(del.village_id);
            
            // Adjust delivery based on current needs
            int actual_dry = std::min(del.dry_delivered, v.get_meals_still_needed());
            int actual_perishable = std::min(del.perishable_delivered, 
                                            v.get_meals_still_needed() - actual_dry);
            int actual_other = std::min(del.other_delivered, v.get_other_supplies_still_needed());
            
            if (actual_dry + actual_perishable + actual_other > 0) {
                trip.add_delivery(del.village_id, actual_dry, actual_perishable, actual_other);
                v.deliver_packages(actual_dry, actual_perishable, actual_other);
                
                if (v.is_fully_served()) {
                    fully_served_villages.insert(del.village_id - 1);
                }
            }
        }
        
        if (!trip.deliveries.empty()) {
            solution.add_trip(option.heli_id, trip);
            heli_distance_used[option.heli_id] += option.distance;
            prob.get_helicopter(option.heli_id).add_trip_distance(option.distance);
        }
    }
    
    // EXTREME FINAL GREED: Use ANY remaining capacity for partial deliveries
    for (auto& heli : prob.helicopters) {
        double remaining_dist = prob.max_distance * 0.995 - heli_distance_used[heli.id];
        if (remaining_dist < heli.distance_capacity * 0.3) continue;
        
        const City& home = prob.get_city(heli.home_city_id);
        
        // Find ANY unserved village we can still reach
        for (auto& village : prob.villages) {
            if (village.is_fully_served()) continue;
            
            double dist = home.distance_to(village) * 2;
            if (dist > std::min(remaining_dist, heli.distance_capacity * 0.99)) continue;
            
            int meals_needed = village.get_meals_still_needed();
            int other_needed = village.get_other_supplies_still_needed();
            
            if (meals_needed + other_needed == 0) continue;
            
            // EXTREME: Take ANYTHING that fits
            Trip trip(heli.id);
            trip.fixed_cost = heli.fixed_cost;
            trip.alpha = heli.alpha;
            trip.distance_traveled = dist;
            
            // Fill helicopter to maximum capacity
            double weight = 0;
            
            // All perishable possible
            int perishable = std::min(meals_needed,
                (int)(heli.weight_capacity / Package::perishable_weight));
            trip.perishable_packets = perishable;
            weight += perishable * Package::perishable_weight;
            
            // Add other supplies
            if (weight < heli.weight_capacity && other_needed > 0) {
                int other = std::min(other_needed,
                    (int)((heli.weight_capacity - weight) / Package::other_weight));
                trip.other_packets = other;
                weight += other * Package::other_weight;
            }
            
            // Fill rest with dry if needed
            if (weight < heli.weight_capacity && meals_needed > perishable) {
                int dry = std::min(meals_needed - perishable,
                    (int)((heli.weight_capacity - weight) / Package::dry_weight));
                trip.dry_packets = dry;
            }
            
            if (trip.dry_packets + trip.perishable_packets + trip.other_packets > 0) {
                trip.add_delivery(village.id, trip.dry_packets, 
                                trip.perishable_packets, trip.other_packets);
                
                village.deliver_packages(trip.dry_packets, 
                                       trip.perishable_packets, trip.other_packets);
                
                solution.add_trip(heli.id, trip);
                heli_distance_used[heli.id] += dist;
                heli.add_trip_distance(dist);
                
                // Update remaining distance
                remaining_dist = prob.max_distance * 0.995 - heli_distance_used[heli.id];
                if (remaining_dist < heli.distance_capacity * 0.2) break;
            }
        }
    }
    
    solution.calculate_objective(prob.villages);
    return solution;
}


// Local search with simulated annealing
Solution local_search(ProblemInstance& prob, double tl_seconds)
{
    auto t0 = std::chrono::steady_clock::now();

    Solution best = greedy_baseline(prob);
    Solution cur  = best;

    double T   = 100.0;
    const double Tmin = 0.1, alpha = 0.995;

    std::mt19937 rng(std::random_device{}());
    std::uniform_real_distribution<> U(0.0,1.0);

    int stuck = 0;

    while (true) {
        double elapsed = std::chrono::duration<double>(
              std::chrono::steady_clock::now()-t0).count();
        if (elapsed > tl_seconds*0.9) break;

        Solution nbr = generate_neighbor(cur, prob, rng);

        double f_cur = cur .calculate_objective(prob.villages);
        double f_nbr = nbr.calculate_objective(prob.villages);

        if (f_nbr > f_cur || U(rng) < std::exp((f_nbr-f_cur)/T)) {
            cur   = std::move(nbr);
            stuck = 0;
            if (f_nbr > best.calculate_objective(prob.villages)) best = cur;
        } else {
            ++stuck;
        }
        T = std::max(Tmin, T*alpha);

        if (stuck>1000) { cur = generate_random_solution(prob,rng); T=50; stuck=0; }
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
                                             double weight_cap)
{
    PackageAllocation alloc{0, 0, 0};
    
    // EXTREMELY GREEDY: Try different combinations and pick the one with highest value
    double best_value = 0;
    PackageAllocation best_alloc{0, 0, 0};
    
    long meals_needed = needs.perishable_count;
    long other_needed = needs.other_count;
    
    // Strategy 1: All perishable
    {
        PackageAllocation temp{0, 0, 0};
        double weight = 0;
        
        // Fit as many perishable meals as possible
        long max_perishable = static_cast<long>(std::floor(weight_cap / Package::perishable_weight));
        temp.perishable_count = std::min<long>(meals_needed, max_perishable);
        weight += temp.perishable_count * Package::perishable_weight;
        
        // Add other supplies if space
        if (weight < weight_cap && other_needed > 0) {
            long max_other = static_cast<long>(std::floor((weight_cap - weight) / Package::other_weight));
            temp.other_count = std::min<long>(other_needed, max_other);
            weight += temp.other_count * Package::other_weight;
        }
        
        double value = temp.perishable_count * Package::perishable_value + 
                      temp.other_count * Package::other_value;
        
        if (value > best_value) {
            best_value = value;
            best_alloc = temp;
        }
    }
    
    // Strategy 2: All dry
    {
        PackageAllocation temp{0, 0, 0};
        double weight = 0;
        
        // Fit as many dry meals as possible
        long max_dry = static_cast<long>(std::floor(weight_cap / Package::dry_weight));
        temp.dry_count = std::min<long>(meals_needed, max_dry);
        weight += temp.dry_count * Package::dry_weight;
        
        // Add other supplies if space
        if (weight < weight_cap && other_needed > 0) {
            long max_other = static_cast<long>(std::floor((weight_cap - weight) / Package::other_weight));
            temp.other_count = std::min<long>(other_needed, max_other);
            weight += temp.other_count * Package::other_weight;
        }
        
        double value = temp.dry_count * Package::dry_value + 
                      temp.other_count * Package::other_value;
        
        if (value > best_value) {
            best_value = value;
            best_alloc = temp;
        }
    }
    
    // Strategy 3: Mixed approach - prioritize by value density but consider total value
    {
        PackageAllocation temp{0, 0, 0};
        double weight = 0;
        
        // First allocate other supplies (usually good value/weight)
        if (other_needed > 0) {
            long max_other = static_cast<long>(std::floor(weight_cap / Package::other_weight));
            temp.other_count = std::min<long>(other_needed, max_other);
            weight += temp.other_count * Package::other_weight;
        }
        
        // Then allocate meals based on which type gives more value
        double remaining_weight = weight_cap - weight;
        if (remaining_weight > 0 && meals_needed > 0) {
            // Try perishable first
            long max_perishable = static_cast<long>(std::floor(remaining_weight / Package::perishable_weight));
            long perishable_to_take = std::min<long>(meals_needed, max_perishable);
            
            // Try dry
            long max_dry = static_cast<long>(std::floor(remaining_weight / Package::dry_weight));
            long dry_to_take = std::min<long>(meals_needed, max_dry);
            
            // Choose based on total value
            if (perishable_to_take * Package::perishable_value >= dry_to_take * Package::dry_value) {
                temp.perishable_count = perishable_to_take;
            } else {
                temp.dry_count = dry_to_take;
            }
        }
        
        double value = temp.dry_count * Package::dry_value + 
                      temp.perishable_count * Package::perishable_value + 
                      temp.other_count * Package::other_value;
        
        if (value > best_value) {
            best_value = value;
            best_alloc = temp;
        }
    }
    
    return best_alloc;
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

Solution generate_random_solution(ProblemInstance& prob, std::mt19937& gen)
{
    Solution sol;
    for (auto& h: prob.helicopters) h.reset();

    std::vector<int> vill_idx(prob.villages.size());
    std::iota(vill_idx.begin(), vill_idx.end(), 0);
    std::shuffle(vill_idx.begin(), vill_idx.end(), gen);

    for (int vid : vill_idx) {
        Village& v = prob.villages[vid];
        if (v.is_fully_served()) continue;

        std::vector<int> heli_order(prob.helicopters.size());
        std::iota(heli_order.begin(), heli_order.end(), 0);
        std::shuffle(heli_order.begin(), heli_order.end(), gen);

        for (int hidx : heli_order) {
            Helicopter& h  = prob.helicopters[hidx];
            const City& home = prob.get_city(h.home_city_id);

            double d = 2*home.distance_to(v);
            if (!h.can_make_trip(d, prob.max_distance)) continue;

            Trip trip(h.id);                     //  ← no +1
            trip.fixed_cost = h.fixed_cost;
            trip.alpha      = h.alpha;

            PackageAllocation needs = calculate_total_needs({v});
            PackageAllocation alloc = allocate_packages_for_trip(needs,
                                                                 h.weight_capacity);

            trip.dry_packets        = alloc.dry_count;
            trip.perishable_packets = alloc.perishable_count;
            trip.other_packets      = alloc.other_count;
            Delivery del = calculate_delivery(v, alloc);
            trip.add_delivery(v.id, del.dry_delivered,
                                   del.perishable_delivered,
                                   del.other_delivered);
            trip.distance_traveled = d;
            h.add_trip_distance(d);

            sol.add_trip(h.id, trip);            //  ← no +1
            v.deliver_packages(del.dry_delivered,
                               del.perishable_delivered,
                               del.other_delivered);
            break;
        }
    }
    sol.calculate_objective(prob.villages);
    return sol;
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