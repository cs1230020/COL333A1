// format_checker.cpp
#include <iostream>
#include <fstream>
#include <vector>
#include <cmath>
#include <sstream>
#include <algorithm>

struct Location {
    double x, y;
};

double distance(const Location& a, const Location& b) {
    return sqrt(pow(a.x - b.x, 2) + pow(a.y - b.y, 2));
}

int main(int argc, char* argv[]) {
    if (argc != 3) {
        std::cerr << "Usage: ./format_checker <input_file> <output_file>" << std::endl;
        return 1;
    }
    
    // Read input file
    std::ifstream input(argv[1]);
    if (!input.is_open()) {
        std::cerr << "Error opening input file" << std::endl;
        return 1;
    }
    
    double time_limit;
    double max_distance;
    double dry_weight, dry_value, perishable_weight, perishable_value, other_weight, other_value;
    
    input >> time_limit >> max_distance;
    input >> dry_weight >> dry_value >> perishable_weight >> perishable_value >> other_weight >> other_value;
    
    int num_cities;
    input >> num_cities;
    std::vector<Location> cities(num_cities);
    for (int i = 0; i < num_cities; i++) {
        input >> cities[i].x >> cities[i].y;
    }
    
    int num_villages;
    input >> num_villages;
    std::vector<Location> villages(num_villages);
    std::vector<int> stranded(num_villages);
    for (int i = 0; i < num_villages; i++) {
        input >> villages[i].x >> villages[i].y >> stranded[i];
    }
    
    int num_helicopters;
    input >> num_helicopters;
    std::vector<int> home_city(num_helicopters);
    std::vector<double> weight_cap(num_helicopters), distance_cap(num_helicopters);
    std::vector<double> fixed_cost(num_helicopters), alpha(num_helicopters);
    
    for (int i = 0; i < num_helicopters; i++) {
        input >> home_city[i] >> weight_cap[i] >> distance_cap[i] >> fixed_cost[i] >> alpha[i];
        home_city[i]--; // Convert to 0-indexed
    }
    
    input.close();
    
    // Read output file
    std::ifstream output(argv[2]);
    if (!output.is_open()) {
        std::cerr << "Error opening output file" << std::endl;
        return 1;
    }
    
    double total_value = 0;
    double total_cost = 0;
    std::vector<double> heli_distance(num_helicopters, 0);
    std::vector<std::vector<int>> village_delivered(num_villages, std::vector<int>(3, 0)); // dry, perishable, other
    
    std::string line;
    for (int h = 0; h < num_helicopters; h++) {
        int heli_id, num_trips;
        if (!(output >> heli_id >> num_trips)) {
            std::cerr << "Format error: Could not read helicopter info" << std::endl;
            return 1;
        }
        
        if (heli_id != h + 1) {
            std::cerr << "Format error: Expected helicopter " << h + 1 << ", got " << heli_id << std::endl;
            return 1;
        }
        
        for (int t = 0; t < num_trips; t++) {
            int dry_pickup, perishable_pickup, other_pickup, num_deliveries;
            if (!(output >> dry_pickup >> perishable_pickup >> other_pickup >> num_deliveries)) {
                std::cerr << "Format error: Could not read trip info" << std::endl;
                return 1;
            }
            
            // Check weight constraint
            double trip_weight = dry_pickup * dry_weight + perishable_pickup * perishable_weight + other_pickup * other_weight;
            if (trip_weight > weight_cap[h]) {
                std::cerr << "Constraint violation: Trip weight " << trip_weight << " exceeds capacity " << weight_cap[h] << std::endl;
                return 1;
            }
            
            // Track deliveries and calculate distance
            double trip_distance = 0;
            Location current = cities[home_city[h]];
            
            int total_dry_delivered = 0;
            int total_perishable_delivered = 0;
            int total_other_delivered = 0;
            
            for (int d = 0; d < num_deliveries; d++) {
                int village_id, dry_del, perishable_del, other_del;
                if (!(output >> village_id >> dry_del >> perishable_del >> other_del)) {
                    std::cerr << "Format error: Could not read delivery info" << std::endl;
                    return 1;
                }
                
                village_id--; // Convert to 0-indexed
                
                if (village_id < 0 || village_id >= num_villages) {
                    std::cerr << "Format error: Invalid village ID " << village_id + 1 << std::endl;
                    return 1;
                }
                
                // Update distance
                trip_distance += distance(current, villages[village_id]);
                current = villages[village_id];
                
                // Track deliveries
                village_delivered[village_id][0] += dry_del;
                village_delivered[village_id][1] += perishable_del;
                village_delivered[village_id][2] += other_del;
                
                total_dry_delivered += dry_del;
                total_perishable_delivered += perishable_del;
                total_other_delivered += other_del;
            }
            
            // Check that deliveries don't exceed pickups
            if (total_dry_delivered > dry_pickup) {
                std::cerr << "Constraint violation: Delivered more dry food than picked up" << std::endl;
                return 1;
            }
            if (total_perishable_delivered > perishable_pickup) {
                std::cerr << "Constraint violation: Delivered more perishable food than picked up" << std::endl;
                return 1;
            }
            if (total_other_delivered > other_pickup) {
                std::cerr << "Constraint violation: Delivered more other supplies than picked up" << std::endl;
                return 1;
            }
            
            // Return to home
            trip_distance += distance(current, cities[home_city[h]]);
            
            // Check distance constraints
            if (trip_distance > distance_cap[h]) {
                std::cerr << "Constraint violation: Trip distance " << trip_distance << " exceeds capacity " << distance_cap[h] << std::endl;
                return 1;
            }
            
            heli_distance[h] += trip_distance;
            total_cost += fixed_cost[h] + alpha[h] * trip_distance;
        }
        
        // Read -1
        int terminator;
        if (!(output >> terminator) || terminator != -1) {
            std::cerr << "Format error: Expected -1 after helicopter " << h + 1 << std::endl;
            return 1;
        }
    }
    
    // Check total distance constraint
    for (int h = 0; h < num_helicopters; h++) {
        if (heli_distance[h] > max_distance) {
            std::cerr << "Constraint violation: Helicopter " << h + 1 << " total distance " << heli_distance[h] << " exceeds limit " << max_distance << std::endl;
            return 1;
        }
    }
    
    // Calculate value
    for (int v = 0; v < num_villages; v++) {
        int meals_needed = stranded[v] * 9;
        int other_needed = stranded[v] * 1;
        
        // Calculate effective deliveries (capped by needs)
        int effective_meals = std::min(village_delivered[v][0] + village_delivered[v][1], meals_needed);
        int effective_other = std::min(village_delivered[v][2], other_needed);
        
        // Calculate value based on what type of food was delivered
        // Prefer perishable food over dry food
        int perishable_used = std::min(village_delivered[v][1], effective_meals);
        int dry_used = effective_meals - perishable_used;
        
        total_value += dry_used * dry_value;
        total_value += perishable_used * perishable_value;
        total_value += effective_other * other_value;
    }
    
    double objective = total_value - total_cost;
    
    // Print results
    std::cout << "Format check passed!" << std::endl;
    std::cout << "Total value: " << total_value << std::endl;
    std::cout << "Total cost: " << total_cost << std::endl;
    std::cout << "Objective value: " << objective << std::endl;
    std::cout << std::endl;
    
    // Print helicopter statistics
    std::cout << "Helicopter statistics:" << std::endl;
    for (int h = 0; h < num_helicopters; h++) {
        std::cout << "Helicopter " << h + 1 << ": Distance = " << heli_distance[h] 
                  << " / " << max_distance << std::endl;
    }
        std::cout << std::endl;
    
    // Print village statistics
    std::cout << "Village coverage:" << std::endl;
    for (int v = 0; v < num_villages; v++) {
        int meals_needed = stranded[v] * 9;
        int other_needed = stranded[v] * 1;
        
        int meals_delivered = village_delivered[v][0] + village_delivered[v][1];
        int other_delivered = village_delivered[v][2];
        
        double meal_coverage = (meals_needed > 0) ? 
            (double)std::min(meals_delivered, meals_needed) / meals_needed * 100 : 100;
        double other_coverage = (other_needed > 0) ? 
            (double)std::min(other_delivered, other_needed) / other_needed * 100 : 100;
        
        std::cout << "Village " << v + 1 << ": " 
                  << "Meals: " << meals_delivered << "/" << meals_needed 
                  << " (" << meal_coverage << "%), "
                  << "Other: " << other_delivered << "/" << other_needed
                  << " (" << other_coverage << "%)" << std::endl;
    }
    
    output.close();
    return 0;
}