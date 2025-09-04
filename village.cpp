#include "village.h"
#include <cmath>
#include <algorithm>
#include <limits>
// Constructor implementations
Location::Location(int id_, double x_, double y_)
: id(id_), x(x_), y(y_) {}

double Location::distance_to(const Location& o) const
{
    return std::hypot(x - o.x, y - o.y);      // std::sqrt(dx²+dy²)
}

City::City(int id, double x, double y) : Location(id,x,y) {}

Village::Village(int id, double x, double y, int stranded)
: Location(id,x,y), stranded_people(stranded),
  total_meals_needed     (9*stranded),
  other_supplies_needed  (  stranded),
  dry_food_delivered     (0),
  perishable_food_delivered(0),
  other_supplies_delivered(0) {}

/* getters -----------------------------------------------------------*/
int Village::get_meals_delivered()      const
{ return dry_food_delivered + perishable_food_delivered; }

int Village::get_meals_still_needed()   const
{ return std::max(0, total_meals_needed    - get_meals_delivered()); }

int Village::get_other_supplies_still_needed() const
{ return std::max(0, other_supplies_needed - other_supplies_delivered); }

bool Village::is_fully_served() const
{
    return get_meals_delivered() >= total_meals_needed &&
           other_supplies_delivered >= other_supplies_needed;
}

double Village::get_satisfaction_ratio() const
{
    double r_meal  = total_meals_needed     ? double(get_meals_delivered()) /
                                            total_meals_needed     : 1.0;
    double r_other = other_supplies_needed ? double(other_supplies_delivered) /
                                            other_supplies_needed : 1.0;
    return 0.5*(r_meal + r_other);
}

void Village::deliver_packages(int dry,int per,int other)
{
    dry_food_delivered         += dry;
    perishable_food_delivered  += per;
    other_supplies_delivered   += other;
}
void Village::reset_deliveries()
{
    dry_food_delivered = perishable_food_delivered = other_supplies_delivered = 0;
}

// Package methods
double Package::get_total_weight(int d,int p,int o)
{
    return d*dry_weight + p*perishable_weight + o*other_weight;
}
double Package::get_total_value (int d,int p,int o)
{
    return d*dry_value + p*perishable_value + o*other_value;
}

// Trip methods
Trip::Trip(int heli_id)
: helicopter_id(heli_id), distance_traveled(0.0),
  dry_packets(0), perishable_packets(0), other_packets(0) {}

void Trip::add_delivery(int v, int d, int p, int o)
{ deliveries.push_back({v,d,p,o}); }

double Trip::calculate_trip_cost(double F,double alpha) const
{ return F + alpha*distance_traveled; }

double Trip::get_total_weight() const
{ return Package::get_total_weight(dry_packets,perishable_packets,other_packets); }

double Trip::get_delivered_value() const
{
    double v=0; for (const auto& d : deliveries)
        v += Package::get_total_value(d.dry_delivered,
                                     d.perishable_delivered,
                                     d.other_delivered);
    return v;
}

// Solution methods
Solution::Solution()
: total_value(0.0), total_cost(0.0), feasible(true) {}

void Solution::add_trip(int heli_id, const Trip& t)
{ helicopter_trips[heli_id].push_back(t); }

// In village.cpp
double Solution::calculate_objective(const std::vector<Village>& villages)
{
    total_value = total_cost = 0.0;

    // Create a copy to work with since we need to modify for calculation
    std::vector<Village> villages_copy = villages;
    for (auto& v: villages_copy) v.reset_deliveries();

    for (const auto& [hid,trips] : helicopter_trips)
        for (const Trip& t : trips)
        {
            total_cost += t.calculate_trip_cost(t.fixed_cost, t.alpha);

            for (const Delivery& d : t.deliveries)
            {
                Village& v = villages_copy[d.village_id-1];
                int meals_need  = v.get_meals_still_needed();
                int other_need  = v.get_other_supplies_still_needed();

                int eff_dry  = std::min(d.dry_delivered , meals_need);
                int eff_per  = std::min(d.perishable_delivered,
                                        meals_need - eff_dry);
                int eff_other= std::min(d.other_delivered, other_need);

                total_value += Package::get_total_value(eff_dry, eff_per, eff_other);

                v.deliver_packages(d.dry_delivered,
                                   d.perishable_delivered,
                                   d.other_delivered);
            }
        }
    return total_value - total_cost;
}


void Solution::write_to_file(std::ofstream& out,
                             int total_helicopters) const
{
    for (int h=1; h<=total_helicopters; ++h)
    {
        auto it = helicopter_trips.find(h);
        if (it == helicopter_trips.end()) {          // no trips
            out << h << " 0\n-1\n";
            continue;
        }
        const auto& trips = it->second;
        out << h << ' ' << trips.size() << '\n';

        for (const Trip& t : trips)
        {
            out << t.dry_packets << ' ' << t.perishable_packets << ' '
                << t.other_packets << ' ' << t.deliveries.size();

            for (const Delivery& d : t.deliveries)
                out << ' ' << d.village_id << ' ' << d.dry_delivered
                    << ' ' << d.perishable_delivered << ' ' << d.other_delivered;
            out << '\n';
        }
        out << "-1\n";
    }
}

// Utility function to find nearest unserved village
int find_nearest_unserved_village(const Location& cur,
                                  const std::vector<Village>& villages,
                                  const std::vector<bool>& served)
{
    int best=-1; double best_d = std::numeric_limits<double>::infinity();
    for (size_t i=0;i<villages.size();++i)
        if (!served[i] && !villages[i].is_fully_served())
        {
            double d = cur.distance_to(villages[i]);
            if (d<best_d){ best_d=d; best=i; }
        }
    return best;
}

bool is_village_worth_visiting(const Village& v,double dist,
                               double F,double alpha)
{
    if (v.is_fully_served()) return false;

    double pot_value = v.get_meals_still_needed()*Package::perishable_value +
                       v.get_other_supplies_still_needed()*Package::other_value;

    double trip_cost = F + alpha*2*dist;        // return trip
    return pot_value > 1.2*trip_cost;
}