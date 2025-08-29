#include "village.h"
#include <cmath>
#include <algorithm>

// Constructor implementations
Location::Location(int id, double x, double y) : id(id), x(x), y(y) {}

Village::Village(int id, double x, double y, int stranded_people) 
    : Location(id, x, y), stranded_people(stranded_people) {
    // Calculate required supplies (9 meals + 1 other per person)
    total_meals_needed = stranded_people * 9;
    other_supplies_needed = stranded_people * 1;
    
    // Initialize delivered counts
    dry_food_delivered = 0;
    perishable_food_delivered = 0;
    other_supplies_delivered = 0;
}

City::City(int id, double x, double y) : Location(id, x, y) {}

// Distance calculation
double Location::distance_to(const Location& other) const {
    double dx = x - other.x;
    double dy = y - other.y;
    return sqrt(dx * dx + dy * dy);
}

// Village methods
int Village::get_meals_delivered() const {
    return dry_food_delivered + perishable_food_delivered;
}

int Village::get_meals_still_needed() const {
    return std::max(0, total_meals_needed - get_meals_delivered());
}

int Village::get_other_supplies_still_needed() const {
    return std::max(0, other_supplies_needed - other_supplies_delivered);
}

bool Village::is_fully_served() const {
    return get_meals_delivered() >= total_meals_needed && 
           other_supplies_delivered >= other_supplies_needed;
}

double Village::get_satisfaction_ratio() const {
    double meal_ratio = (total_meals_needed > 0) ? 
        static_cast<double>(get_meals_delivered()) / total_meals_needed : 1.0;
    double other_ratio = (other_supplies_needed > 0) ? 
        static_cast<double>(other_supplies_delivered) / other_supplies_needed : 1.0;
    return (meal_ratio + other_ratio) / 2.0;
}

void Village::deliver_packages(int dry, int perishable, int other) {
    dry_food_delivered += dry;
    perishable_food_delivered += perishable;
    other_supplies_delivered += other;
}

void Village::reset_deliveries() {
    dry_food_delivered = 0;
    perishable_food_delivered = 0;
    other_supplies_delivered = 0;
}

// Package methods
double Package::get_total_weight(int dry_count, int perishable_count, int other_count) {
    return dry_count * dry_weight + 
           perishable_count * perishable_weight + 
           other_count * other_weight;
}

double Package::get_total_value(int dry_count, int perishable_count, int other_count) {
    return dry_count * dry_value + 
           perishable_count * perishable_value + 
           other_count * other_value;
}

// Trip methods
Trip::Trip(int helicopter_id) : helicopter_id(helicopter_id), distance_traveled(0.0) {
    dry_packets = 0;
    perishable_packets = 0;
    other_packets = 0;
}

void Trip::add_delivery(int village_id, int dry, int perishable, int other) {
    deliveries.push_back({village_id, dry, perishable, other});
}

double Trip::calculate_trip_cost(double fixed_cost, double alpha) const {
    return fixed_cost + alpha * distance_traveled;
}

double Trip::get_total_weight() const {
    return Package::get_total_weight(dry_packets, perishable_packets, other_packets);
}

double Trip::get_delivered_value() const {
    double value = 0.0;
    for (const auto& delivery : deliveries) {
        value += Package::get_total_value(delivery.dry_delivered, 
                                        delivery.perishable_delivered, 
                                        delivery.other_delivered);
    }
    return value;
}

// Solution methods
Solution::Solution() : total_value(0.0), total_cost(0.0), feasible(true) {}

void Solution::add_trip(int helicopter_id, const Trip& trip) {
    helicopter_trips[helicopter_id].push_back(trip);
}

double Solution::calculate_objective(const std::vector<Village>& villages) {
    total_value = 0.0;
    total_cost = 0.0;
    
    // Reset village deliveries
    for (auto& village : const_cast<std::vector<Village>&>(villages)) {
        village.reset_deliveries();
    }
    
    // Calculate deliveries and costs
    for (const auto& [heli_id, trips] : helicopter_trips) {
        for (const auto& trip : trips) {
            // Add trip cost
            total_cost += trip.calculate_trip_cost(trip.fixed_cost, trip.alpha);
            
            // Process deliveries
            for (const auto& delivery : trip.deliveries) {
                auto& village = const_cast<Village&>(villages[delivery.village_id - 1]);
                
                // Calculate actual value (capped by needs)
                int meals_needed = village.get_meals_still_needed();
                int other_needed = village.get_other_supplies_still_needed();
                
                // Cap deliveries to actual needs
                int effective_dry = std::min(delivery.dry_delivered, meals_needed);
                int effective_perishable = std::min(delivery.perishable_delivered, 
                                                  meals_needed - effective_dry);
                int effective_other = std::min(delivery.other_delivered, other_needed);
                
                // Add value
                total_value += Package::get_total_value(effective_dry, 
                                                      effective_perishable, 
                                                      effective_other);
                
                // Update village state
                village.deliver_packages(delivery.dry_delivered, 
                                       delivery.perishable_delivered, 
                                       delivery.other_delivered);
            }
        }
    }
    
    return total_value - total_cost;
}

void Solution::write_to_file(std::ofstream& outfile) const {
    for (int h = 1; h <= helicopter_trips.size(); ++h) {
        auto it = helicopter_trips.find(h);
        if (it == helicopter_trips.end() || it->second.empty()) {
            outfile << h << " 0\n-1\n";
            continue;
        }
        
        outfile << h << " " << it->second.size() << "\n";
        
        for (const auto& trip : it->second) {
            outfile << trip.dry_packets << " " << trip.perishable_packets << " " 
                   << trip.other_packets << " " << trip.deliveries.size();
            
            for (const auto& delivery : trip.deliveries) {
                outfile << " " << delivery.village_id << " " << delivery.dry_delivered 
                       << " " << delivery.perishable_delivered << " " 
                       << delivery.other_delivered;
            }
            outfile << "\n";
        }
        outfile << "-1\n";
    }
}

// Utility function to find nearest unserved village
int find_nearest_unserved_village(const Location& current_location, 
                                 const std::vector<Village>& villages,
                                 const std::vector<bool>& served) {
    int nearest = -1;
    double min_distance = std::numeric_limits<double>::max();
    
    for (size_t i = 0; i < villages.size(); ++i) {
        if (!served[i] && !villages[i].is_fully_served()) {
            double dist = current_location.distance_to(villages[i]);
            if (dist < min_distance) {
                min_distance = dist;
                nearest = i;
            }
        }
    }
    
    return nearest;
}

// Utility function to check if a village is worth visiting
bool is_village_worth_visiting(const Village& village, double distance_cost, 
                             double fixed_cost, double alpha) {
    if (village.is_fully_served()) return false;
    
    // Estimate potential value
    int meals_needed = village.get_meals_still_needed();
    int other_needed = village.get_other_supplies_still_needed();
    
    // Assume we can deliver with perishable food (higher value)
    double potential_value = meals_needed * Package::perishable_value + 
                           other_needed * Package::other_value;
    
    // Compare with cost
    double trip_cost = fixed_cost + alpha * distance_cost * 2; // round trip
    
    return potential_value > trip_cost * 1.2; // 20% margin
}