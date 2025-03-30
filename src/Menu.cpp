#include "Menu.h"
#include <iostream>
#include <string>
#include <fstream>
#include <limits>
#include <sstream>
#include <vector>
#include <utility>
#include "Data.h"

/**
 * @brief Constructs the Menu object and initializes the internal data structures.
 *
 * @note Time complexity: O(N + M), where N is the number of locations, and M is the number of distances loaded.
 */
Menu::Menu() {
    data = Data();  // Load locations and distances
    routePlanner = RoutePlanner();
    batchMode = BatchMode();
}

/**
 * @brief Starts the GPS application and handles the main menu loop.
 * @return 0 on exit.
 *
 * @note Time complexity: O(U), where U is the number of user interactions in the loop.
 */
int Menu::run() {
    int option = selectTypeOfMenu();
    std::string inputFile = "../input.txt";
    std::string outputFile = "../output.txt";

    while(option != 0){
        switch(option){
            case 1:
                modeChoice();
                break;
            case 2:
                batchMode.processBatchFile(inputFile, outputFile);
                std::cout << "Done! Check your output.txt file!" << std::endl;
                return 0;
            case 3:
                std::cout << "Bye bye!" << std::endl;
                return 0;
            default:
                std::cout << "Invalid option, try again" << std::endl;
        }
        option = selectTypeOfMenu();
    }
    return 0;
}

/**
 * @brief Displays the entry point menu and gets the user’s choice.
 * @return The selected menu option.
 *
 * @note Time complexity: O(1).
 */
int Menu::selectTypeOfMenu() {
    int choice;
    std::cout << "Welcome to our GPS! Please choose your mode:" << std::endl;
    std::cout << "1. Terminal" << std::endl;
    std::cout << "2. Input file" << std::endl;
    std::cout << "3. Exit" << std::endl;

    std::cout << "Enter your choice: ";
    std::cin >> choice;
    std::cin.ignore(std::numeric_limits<std::streamsize>::max(), '\n');

    if (std::cin.fail()) {
        std::cin.clear();
        std::cin.ignore(1000, '\n');
        std::cout << "Invalid choice. Please enter a number (1-3)." << std::endl;
    }
    return choice;
}

/**
 * @brief Prompts the user to select between driving and eco-friendly route modes.
 *
 * @note Time complexity: O(1) for menu logic.
 */
void Menu::modeChoice() {
    int choice;
    std::cout << "1. Driving" << std::endl;
    std::cout << "2. Driving and Walking" << std::endl;
    std::cout << "0. Back" << std::endl;
    std::cout << "Enter your choice: ";
    std::cin >> choice;
    std::cin.ignore(std::numeric_limits<std::streamsize>::max(), '\n');

    if (std::cin.fail()) {
        std::cin.clear();
        std::cin.ignore(1000, '\n');
        std::cout << "Invalid choice. Please enter a number (1-3)." << std::endl;
        modeChoice();
    }

    switch (choice) {
        case 1:
            std::cout << "Mode: driving" << std::endl;
            drivingModeFunctions();
            break;
        case 2:
            std::cout << "Mode: driving-walking" << std::endl;
            execEnvironmentallyFriendlyMode();
            break;
        case 0:
            std::cout << "Going Back ..." << std::endl;
            break;
        default:
            std::cout << "Invalid choice, please try again." << std::endl;
            modeChoice();
    }
}

/**
 * @brief Displays and handles sub-options for driving mode planning.
 *
 * @note Time complexity: O(1) — minimal overhead for input handling.
 */

void Menu::drivingModeFunctions() {
    int choice;
    std::cout << "1. Independent Route Planning" << std::endl;
    std::cout << "2. Restricted Route Planning" << std::endl;
    std::cout << "0. Go Back" << std::endl;
    std::cout << "Enter your choice: ";
    std::cin >> choice;
    std::cin.ignore(std::numeric_limits<std::streamsize>::max(), '\n');

    if (std::cin.fail()) {
        std::cin.clear();
        std::cin.ignore(1000, '\n');
        std::cout << "Invalid choice. Please enter a number (1-3)." << std::endl;
        drivingModeFunctions();
    }

    switch (choice) {
        case 1:
            execDriveMode();
            break;
        case 2:
            execRestrictedMode();
            break;
        case 0:
            break;
        default:
            std::cout << "Invalid choice, please try again." << std::endl;
            drivingModeFunctions();
    }
}

/**
 * @brief Executes independent route planning and displays the best and alternative driving routes.
 *
 * @note Time complexity: O((V + E) * log(V)), due to the two Dijkstra calls in `execIndependentRoutePlanning`.
 */
void Menu::execDriveMode() {
    auto source_dest = getSource_Destination();
    auto pair = routePlanner.execIndependentRoutePlanning(data, source_dest.first, source_dest.second);

    int total = 0;
    for (int i = 0; i < pair.first.size() - 1; i++) {
        int v1 = pair.first[i];
        int v2 = pair.first[i + 1];
        for (auto edge : data.get_locations_by_id()[v1]->getAdj()) {
            if (edge->getDest()->getInfo().getId() == v2) {
                total += edge->getWeight();
                break;
            }
        }
    }

    int total_t = 0;
    for (int i = 0; i < pair.second.size() - 1; i++) {
        int v1 = pair.second[i];
        int v2 = pair.second[i + 1];
        for (auto edge : data.get_locations_by_id()[v1]->getAdj()) {
            if (edge->getDest()->getInfo().getId() == v2) {
                total_t += edge->getWeight();
                break;
            }
        }
    }

    if (pair.first.size() <= 1) {
        std::cout << "none" << std::endl;
        return;
    }

    std::cout << "BestDrivingRoute:";
    for (int i = 0; i < pair.first.size(); i++) {
        std::cout << pair.first[i];
        if (i != pair.first.size() - 1) {
            std::cout << ",";
        }
        else {
            std::cout << "(" << total << ")\n";
        }
    }
    std::cout << "AlternativeDrivingRoute:";
    if (pair.second.size() <= 1) {
        std::cout << "none" << std::endl;
        return;
    }
    for (int i = 0; i < pair.second.size(); i++) {
        std::cout << pair.second[i];
        if (i != pair.second.size() - 1) {
            std::cout << ",";
        }
        else {
            std::cout << "(" << total_t << ")\n";
        }
    }

    std::cout << std::endl;

    data.resetGraph();
}

/**
 * @brief Executes restricted route planning with avoid lists and optional node inclusion.
 *
 * @note Time complexity: O(k * (V + E) * log(V)), where k is the number of Dijkstra calls.
 */
void Menu::execRestrictedMode() {
    auto source_dest = getSource_Destination();

    std::vector<int> avoidNodes;
    std::vector<std::pair<int, int>> avoidEdges;
    int includeNode;

    getAvoidData(avoidNodes, avoidEdges, includeNode);

    auto result = routePlanner.execRestrictedRoutePlanning(data, source_dest.first, source_dest.second, avoidNodes, avoidEdges, includeNode, true);

    if (!result.path.empty()) {
        std::cout << "RestrictedDrivingRoute:";
        for (size_t i = 0; i < result.path.size(); ++i) {
            std::cout << result.path[i];
            if (i != result.path.size() - 1) {
                std::cout << ",";
            }
        }
        std::cout << "(" << result.drive_time << ")\n";
    } else {
        std::cout << "No restricted route found.\n";
    }
    data.resetGraph();
}

/**
 * @brief Executes an approximate solution for environmentally-friendly route planning.
 *
 * This method tries to find the best route with approximations when necessary.
 *
 * @note Time complexity: O(p * (V + E) * log(V)), where p is the number of parking nodes evaluated.
 */
void Menu::execApproximateSolution(Data data, int source, int target,
                                    const std::vector<int>& avoidNodes,
                                    const std::vector<std::pair<int, int>>& avoidEdges,
                                    int maxWalkTime, int errortype) {
    vector<EcoRouteResult> results;
    if (errortype == 0) {
        results.push_back(routePlanner.execEnvironmentallyFriendlyRoutePlanning(data, source, target, avoidNodes, avoidEdges, 1000));

        std::vector<int> updatedAvoidNodes = avoidNodes;
        std::vector<std::pair<int, int>> updatedAvoidEdges = avoidEdges;

        const EcoRouteResult& firstResult = results[0];

        for (size_t i = 2; i < firstResult.path.size() - 1; ++i) {
            updatedAvoidNodes.push_back(firstResult.path[i]);
        }

        results.push_back(routePlanner.execEnvironmentallyFriendlyRoutePlanning(data, source, target, updatedAvoidNodes, avoidEdges, 1000));
    }
    else if (errortype == 1) {
        vector<int> emptyNodes;
        vector<pair<int, int>> emptyEdges;
        results.push_back(routePlanner.execEnvironmentallyFriendlyRoutePlanning(data, source, target, emptyNodes, emptyEdges, maxWalkTime));
        results.push_back(routePlanner.execEnvironmentallyFriendlyRoutePlanning(data, source, target, emptyNodes, emptyEdges, maxWalkTime));
    }

    for (auto result : results){
        if (!result.path.empty()) {

            int parkingNode = result.parkingNode;

            std::cout << "DrivingRoute:";
            for (size_t i = 0; i < result.path.size(); ++i) {
                std::cout << result.path[i];
                if (result.path[i] == parkingNode) {
                    break;
                }
                if (i != result.path.size() - 1) {
                    std::cout << ",";
                }
            }
            std::cout << "(" << result.drive_time << ")\n";

            std::cout << "ParkingNode:" << parkingNode << "\n";


            std::cout << "WalkingRoute:";
            bool first = true;
            for (size_t i = 0; i < result.path.size(); ++i) {
                if (result.path[i] == parkingNode) {

                    for (size_t j = i; j < result.path.size(); ++j) {
                        if (!first) std::cout << ",";
                        std::cout << result.path[j];
                        first = false;
                    }
                    break;
                }
            }
            std::cout << "(" << result.walk_time << ")\n";

            std::cout << "TotalTime:" << result.walk_time+result.drive_time << "\n";
        }
    }
    data.resetGraph();
}

/**
 * @brief Executes the environmentally-friendly mixed-mode planning (driving + walking).
 *
 * This method finds an eco-friendly route considering both driving and walking times,
 * and includes parking options where available.
 *
 * @note Time complexity: O(p * (V + E) * log(V)), where p is the number of parking nodes evaluated.
 */
void Menu::execEnvironmentallyFriendlyMode() {
    auto source_dest = getSource_Destination();

    int maxWalkTime = 0;
    std::cout << "MaxWalkTime:";

    std::cin >> maxWalkTime;
    std::cin.ignore(std::numeric_limits<std::streamsize>::max(), '\n');

    std::vector<int> avoidNodes;
    std::vector<std::pair<int, int>> avoidEdges;
    int includeNode = -1;

    getAvoidData(avoidNodes, avoidEdges, includeNode);

    auto result = routePlanner.execEnvironmentallyFriendlyRoutePlanning(data, source_dest.first, source_dest.second, avoidNodes, avoidEdges, maxWalkTime);

    if (!result.path.empty()) {

        int parkingNode = result.parkingNode;

        std::cout << "DrivingRoute:";
        for (size_t i = 0; i < result.path.size(); ++i) {
            std::cout << result.path[i];
            if (result.path[i] == parkingNode) {
                break;
            }
            if (i != result.path.size() - 1) {
                std::cout << ",";
            }
        }
        std::cout << "(" << result.drive_time << ")\n";

        std::cout << "ParkingNode:" << parkingNode << "\n";


        std::cout << "WalkingRoute:";
        bool first = true;
        for (size_t i = 0; i < result.path.size(); ++i) {
            if (result.path[i] == parkingNode) {

                for (size_t j = i; j < result.path.size(); ++j) {
                    if (!first) std::cout << ",";
                    std::cout << result.path[j];
                    first = false;
                }
                break;
            }
        }
        std::cout << "(" << result.walk_time << ")\n";

        std::cout << "TotalTime:" << result.walk_time+result.drive_time << "\n";

    } else {
        std::cout << "DrivingRoute:\n";
        std::cout << "ParkingNode:\n";
        std::cout << "WalkingRoute:\n";
        std::cout << "TotalTime:\n";
        std::cout << result.error_message.first << std::endl;
        data.resetGraph();
    }
    execApproximateSolution(data, source_dest.first, source_dest.second, avoidNodes, avoidEdges, maxWalkTime, result.error_message.second);
    data.resetGraph();
}

/**
 * @brief Prompts the user to enter source and destination IDs.
 * @return A pair of integers representing source and destination vertex IDs.
 *
 * @note Time complexity: O(1), as it only involves parsing user input.
 */
pair<int,int> Menu::getSource_Destination() {
    int sourceId,destId;

    std::cout << "Source:";

    std::cin >> sourceId;
    std::cin.ignore(std::numeric_limits<std::streamsize>::max(), '\n');

    if (std::cin.fail()) {
        std::cin.clear();  // Clear error flag
        std::cin.ignore(1000, '\n');  // Ignore incorrect input
        std::cout << "Invalid choice. Please enter a number (1-3)." << std::endl;
        getSource_Destination();
    }

    std::cout << "Destination:";

    std::cin >> destId;
    std::cin.ignore(std::numeric_limits<std::streamsize>::max(), '\n');

    if (std::cin.fail()) {
        std::cin.clear();  // Clear error flag
        std::cin.ignore(1000, '\n');  // Ignore incorrect input
        std::cout << "Invalid choice. Please enter a number (1-3)." << std::endl;
        getSource_Destination();
    }
    return {sourceId,destId};
}

/**
 * @brief Prompts the user for avoid-nodes, avoid-segments, and include-node inputs.
 * @param avoidNodes Vector to fill with IDs of nodes to avoid.
 * @param avoidSegments Vector to fill with (from, to) edge pairs to avoid.
 * @param includeNode ID of node to include in the route (or -1 if none).
 *
 * @note Time complexity: O(A + S), where A is the number of avoid nodes and S is the number of avoid segments.
 */
void Menu::getAvoidData(std::vector<int>& avoidNodes,
                        std::vector<std::pair<int, int>>& avoidEdges,
                        int& includeNode) {
    avoidNodes.clear();
    avoidEdges.clear();

    std::string line;

    std::cout << "Enter AvoidNodes:";
    std::getline(std::cin, line);
    if (!line.empty()) {
        std::stringstream ss(line);
        std::string token;
        while (std::getline(ss, token, ',')) {
            if (!token.empty())
                avoidNodes.push_back(std::stoi(token));
        }
    }

    std::cout << "Enter AvoidSegments:";
    std::getline(std::cin, line);
    if (!line.empty()) {
        std::stringstream ss(line);
        std::string segment;
        while (std::getline(ss, segment, ')')) {
            size_t open = segment.find('(');
            if (open != std::string::npos) {
                std::string pairStr = segment.substr(open + 1);  // skip '('
                size_t comma = pairStr.find(',');
                if (comma != std::string::npos) {
                    int a = std::stoi(pairStr.substr(0, comma));
                    int b = std::stoi(pairStr.substr(comma + 1));
                    avoidEdges.emplace_back(a, b);
                }
            }

            if (ss.peek() == ',') ss.ignore();
        }
    }

    if (includeNode != -1) {
        std::cout << "Enter IncludeNode:";
        std::getline(std::cin, line);
        if (!line.empty()) {
            includeNode = std::stoi(line);
        } else {
            includeNode = -1;
        }
    }
}

