#ifndef VILLAGE_H
#define VILLAGE_H

#include <vector>
#include <string>
#include <map>
#include <fstream>
#include <limits>

/*──────────────────────────────────────────────────────────────────────*/
/*  Location – base class for City and Village                          */
/*──────────────────────────────────────────────────────────────────────*/
class Location {
public:
    int    id;
    double x, y;

    Location(int id, double x, double y);
    virtual ~Location() = default;

    double distance_to(const Location& other) const;
};

/*──────────────────────────────────────────────────────────────────────*/
/*  Village                                                             */
/*──────────────────────────────────────────────────────────────────────*/
class Village : public Location {
public:
    int stranded_people;

    int total_meals_needed;        // 9 meals  per person
    int other_supplies_needed;     // 1 packet per person

    int dry_food_delivered;
    int perishable_food_delivered;
    int other_supplies_delivered;

    Village(int id,double x,double y,int stranded);

    /* queries */
    int    get_meals_delivered()            const;
    int    get_meals_still_needed()         const;
    int    get_other_supplies_still_needed()const;
    bool   is_fully_served()                const;
    double get_satisfaction_ratio()         const;   // 0..1

    /* state mutation */
    void deliver_packages(int dry,int per,int other);
    void reset_deliveries();
};

/*──────────────────────────────────────────────────────────────────────*/
/*  City                                                                */
/*──────────────────────────────────────────────────────────────────────*/
class City : public Location {
public:
    City(int id,double x,double y);
};

/*──────────────────────────────────────────────────────────────────────*/
/*  Package static parameters                                           */
/*──────────────────────────────────────────────────────────────────────*/
class Package {
public:
    static double dry_weight,        dry_value;
    static double perishable_weight, perishable_value;
    static double other_weight,      other_value;

    static double get_total_weight(int d,int p,int o);
    static double get_total_value (int d,int p,int o);
};

/*──────────────────────────────────────────────────────────────────────*/
/*  Helicopter                                                          */
/*──────────────────────────────────────────────────────────────────────*/
class Helicopter {
public:
    int    id;
    int    home_city_id;
    double weight_capacity;
    double distance_capacity;
    double fixed_cost;
    double alpha;

    double total_distance_used;   // cumulative over all trips

    Helicopter(int id,int home,double w,double d,double F,double a);

    bool   can_make_trip(double trip_d,double max_total) const;
    void   add_trip_distance(double d);
    double get_remaining_distance(double max_total) const;
    void   reset();
};

/*──────────────────────────────────────────────────────────────────────*/
/*  Delivery record                                                     */
/*──────────────────────────────────────────────────────────────────────*/
struct Delivery {
    int village_id;
    int dry_delivered;
    int perishable_delivered;
    int other_delivered;
};

/*──────────────────────────────────────────────────────────────────────*/
/*  Trip                                                                */
/*──────────────────────────────────────────────────────────────────────*/
class Trip {
public:
    int helicopter_id;

    int dry_packets;
    int perishable_packets;
    int other_packets;

    std::vector<Delivery> deliveries;
    double distance_traveled;

    /* copied in from helicopter for cost computation */
    double fixed_cost;
    double alpha;

    explicit Trip(int helicopter_id);

    void   add_delivery(int v,int d,int p,int o);
    double calculate_trip_cost(double F,double a) const;
    double get_total_weight() const;
    double get_delivered_value() const;
};

/*──────────────────────────────────────────────────────────────────────*/
/*  Solution                                                            */
/*──────────────────────────────────────────────────────────────────────*/
class Solution {
public:
    std::map<int,std::vector<Trip>> helicopter_trips;

    double total_value;
    double total_cost;
    bool   feasible;

    Solution();

    void   add_trip(int heli_id,const Trip& trip);
    double calculate_objective(const std::vector<Village>& villages);
    void   write_to_file(std::ofstream& out,int total_helicopters) const;
    bool   is_better_than(const Solution& other) const {
        return (total_value-total_cost) > (other.total_value-other.total_cost);
    }
};

/*──────────────────────────────────────────────────────────────────────*/
/*  ProblemInstance                                                     */
/*──────────────────────────────────────────────────────────────────────*/
class ProblemInstance {
public:
    double time_limit_minutes;
    double max_distance;                       // DMax

    std::vector<City>       cities;
    std::vector<Village>    villages;
    std::vector<Helicopter> helicopters;

    bool read_from_file(const std::string& filename);

    /* helpers */
    const City&       get_city(int id)       const { return cities[id-1]; }
    Village&          get_village(int id)          { return villages[id-1]; }
    const Village&    get_village(int id)   const { return villages[id-1]; }
    Helicopter&       get_helicopter(int id)       { return helicopters[id-1]; }
    const Helicopter& get_helicopter(int id)const { return helicopters[id-1]; }
};

/*──────────────────────────────────────────────────────────────────────*/
/*  Misc. helpers                                                       */
/*──────────────────────────────────────────────────────────────────────*/
int find_nearest_unserved_village(const Location& cur,
                                  const std::vector<Village>& villages,
                                  const std::vector<bool>& served);

bool is_village_worth_visiting(const Village& v,double dist_cost,
                               double fixed_cost,double alpha);

/*──────────────────────────────────────────────────────────────────────*/
/*  PackageAllocation – small POD                                       */
/*──────────────────────────────────────────────────────────────────────*/
struct PackageAllocation {
    int dry_count        = 0;
    int perishable_count = 0;
    int other_count      = 0;

    double get_weight() const {
        return Package::get_total_weight(dry_count,perishable_count,other_count);
    }
    double get_value() const {
        return Package::get_total_value(dry_count,perishable_count,other_count);
    }
};

#endif   // VILLAGE_H