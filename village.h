#ifndef VILLAGE_H
#define VILLAGE_H

#include <vector>
#include <string>
#include <map>
#include <fstream>

// Base class for locations (cities and villages)
class Location {
public:
    int id;
    double x, y;  // 2D coordinates
    
    Location(int id, double x, double y);
    virtual ~Location() = default;
    
    // Calculate distance to another location
    double distance_to(const Location& other) const;
};

// Village class - locations that need relief
class Village : public Location {
public:
    int stranded_people;
    int total_meals_needed;      // 9 meals per person
    int other_supplies_needed;   // 1 other supply per person
    
    // Track deliveries
    int dry_food_delivered;
    int perishable_food_delivered;
    int other_supplies_delivered;
    
    Village(int id, double x, double y, int stranded_people);
    
    // Helper methods
    int get_meals_delivered() const;
    int get_meals_still_needed() const;
    int get_other_supplies_still_needed() const;
    bool is_fully_served() const;
    double get_satisfaction_ratio() const;  // 0 to 1
    
    // Update deliveries
    void deliver_packages(int dry, int perishable, int other);
    void reset_deliveries();
};

// City class - locations where helicopters are based
class City : public Location {
public:
    City(int id, double x, double y);
};

// Package information
class Package {
public:
    static double dry_weight;
    static double dry_value;
    static double perishable_weight;
    static double perishable_value;
    static double other_weight;
    static double other_value;
    
    // Helper methods
    static double get_total_weight(int dry_count, int perishable_count, int other_count);
    static double get_total_value(int dry_count, int perishable_count, int other_count);
};

// Helicopter class
class Helicopter {
public:
    int id;
    int home_city_id;
    double weight_capacity;      // wcap
    double distance_capacity;    // dcap per trip
    double fixed_cost;          // F
    double alpha;               // fuel efficiency
    double total_distance_used; // Track total distance across all trips
    
    Helicopter(int id, int home_city, double wcap, double dcap, double F, double alpha);
    
    bool can_make_trip(double trip_distance, double max_total_distance) const;
    void add_trip_distance(double distance);
    double get_remaining_distance(double max_total_distance) const;
    void reset();
};

// Delivery information for a single village in a trip
struct Delivery {
    int village_id;
    int dry_delivered;
    int perishable_delivered;
    int other_delivered;
};

// Trip class - represents one helicopter trip
class Trip {
public:
    int helicopter_id;
    int dry_packets;
    int perishable_packets;
    int other_packets;
    std::vector<Delivery> deliveries;
    double distance_traveled;
    double fixed_cost;
    double alpha;
    
    Trip(int helicopter_id);
    
    void add_delivery(int village_id, int dry, int perishable, int other);
    double calculate_trip_cost(double fixed_cost, double alpha) const;
    double get_total_weight() const;
    double get_delivered_value() const;
};

// Solution class - represents a complete allocation plan
class Solution {
public:
    std::map<int, std::vector<Trip>> helicopter_trips;  // helicopter_id -> trips
    double total_value;
    double total_cost;
    bool feasible;
    
    Solution();
    
    void add_trip(int helicopter_id, const Trip& trip);
    double calculate_objective(const std::vector<Village>& villages);
    void write_to_file(std::ofstream& outfile) const;
    bool is_better_than(const Solution& other) const { 
        return (total_value - total_cost) > (other.total_value - other.total_cost); 
    }
};

// Problem instance - holds all input data
class ProblemInstance {
public:
    double time_limit_minutes;
    double max_distance;  // DMax
    std::vector<City> cities;
    std::vector<Village> villages;
    std::vector<Helicopter> helicopters;
    
    // Read from input file
    bool read_from_file(const std::string& filename);
    
    // Helper methods
    const City& get_city(int id) const { return cities[id - 1]; }
    Village& get_village(int id) { return villages[id - 1]; }
    const Village& get_village(int id) const { return villages[id - 1]; }
    Helicopter& get_helicopter(int id) { return helicopters[id - 1]; }
    const Helicopter& get_helicopter(int id) const { return helicopters[id - 1]; }
};

// Utility functions
int find_nearest_unserved_village(const Location& current_location, 
                                 const std::vector<Village>& villages,
                                 const std::vector<bool>& served);

bool is_village_worth_visiting(const Village& village, double distance_cost, 
                             double fixed_cost, double alpha);

// Route planning utilities
struct Route {
    std::vector<int> village_sequence;
    double total_distance;
    
    void calculate_distance(const std::vector<Village>& villages, const City& home_city);
};

// Greedy allocation structure
struct PackageAllocation {
    int dry_count;
    int perishable_count;
    int other_count;
    
    double get_weight() const {
        return Package::get_total_weight(dry_count, perishable_count, other_count);
    }
    
    double get_value() const {
        return Package::get_total_value(dry_count, perishable_count, other_count);
    }
};

#endif // VILLAGE_H