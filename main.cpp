// main.cpp
#include "village.h"
#include "search.h"
#include "helicopter.h"
#include <iostream>
#include <fstream>
#include <string>
#include <chrono>

int main(int argc, char* argv[]) {
    if (argc != 3) {
        std::cerr << "Usage: ./main <input_file> <output_file>" << std::endl;
        return 1;
    }
    
    std::string input_filename = argv[1];
    std::string output_filename = argv[2];
    
    std::cout << "Reading input file: " << input_filename << std::endl;
    
    // Read problem instance
    ProblemInstance problem;
    if (!problem.read_from_file(input_filename)) {
        std::cerr << "Error reading input file" << std::endl;
        return 1;
    }
    
    std::cout << "Input read successfully:" << std::endl;
    std::cout << "- Cities: " << problem.cities.size() << std::endl;
    std::cout << "- Villages: " << problem.villages.size() << std::endl;
    std::cout << "- Helicopters: " << problem.helicopters.size() << std::endl;
    std::cout << "- Time limit: " << problem.time_limit_minutes << " minutes" << std::endl;
    std::cout << "- Max distance: " << problem.max_distance << " km" << std::endl;
    
    // Start timer
    auto start_time = std::chrono::steady_clock::now();
    
    // Use greedy algorithm first (it's fastest)
    std::string algorithm = "greedy";
    
    std::cout << "Starting " << algorithm << " algorithm..." << std::endl;
    
    // Solve the problem
    Solution solution = solve_problem(problem, algorithm);
    
    // Check time limit
    auto end_time = std::chrono::steady_clock::now();
    double elapsed = std::chrono::duration<double>(end_time - start_time).count();
    
    std::cout << "Algorithm completed in " << elapsed << " seconds" << std::endl;
    
    if (elapsed > problem.time_limit_minutes * 60) {
        std::cerr << "Warning: Time limit exceeded" << std::endl;
    }
    
    // Calculate objective
    double objective = solution.calculate_objective(problem.villages);
    std::cout << "Objective value: " << objective << std::endl;
    
    // Write output
    std::cout << "Writing output to: " << output_filename << std::endl;
    std::ofstream outfile(output_filename);
    if (!outfile.is_open()) {
        std::cerr << "Error opening output file" << std::endl;
        return 1;
    }
    
    solution.write_to_file(outfile, problem.helicopters.size());
    outfile.close();
    
    std::cout << "Done!" << std::endl;
    
    return 0;
}