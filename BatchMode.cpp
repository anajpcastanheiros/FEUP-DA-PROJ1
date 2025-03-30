#include "BatchMode.h"
#include "RoutePlanner.h"

/**
 * @brief BatchMode constructor
 *
 * Initializes the `Data` and `RoutePlanner` objects used in the batch mode operations.
 *
 * @return None
 */

BatchMode::BatchMode(){
    data = Data(); /**< Initializes the data object (stores the graph and data) */
    routePlanner = RoutePlanner(); /**< Initializes the route planner object (handles route calculations) */
}

/**
 * @brief Processes the batch input file and executes corresponding route planning based on the input.
 *
 * This function opens the input file, reads the parameters, and then based on the mode
 * selected (driving or walking), it calls the corresponding functions (e.g., `BatchDriving`, `BatchDriveWalking`).
 * The result is written to the output file.
 *
 * @param inputFile The path to the input file that defines the parameters for route planning.
 * @param outputFile The path to the output file where the results will be written.
 *
 * @return None
 *
 * @note Time Complexity:
 * - Reading the input file: O(n), where n is the number of lines in the input file.
 * - The overall complexity is determined by the batch mode processing function (e.g., `BatchDriving`, `BatchDriveWalking`).
 */

void BatchMode::processBatchFile(const std::string &inputFile, const std::string &outputFile) {
    std::ifstream input(inputFile);
    std::ofstream output(outputFile);

    if (!input.is_open()) {
        std::cerr << "Error: Could not open input file: " << inputFile << std::endl;
        return;
    }

    if (!output.is_open()) {
        std::cerr << "Error: Could not open output file: " << outputFile << std::endl;
        return;
    }

     // Lambda functions to handle batch file parsing and assigning values to member variables
    std::unordered_map<std::string, std::function<void(const std::string&)>> handlers = {
        {"Mode", [&](const std::string& v) {
            this->Mode = v;
        }},
        {"Source", [&](const std::string& v) {
            this->Source = std::stoi(v);
        }},
        {"Destination", [&](const std::string& v) {
            this->Destination = std::stoi(v);
        }},
        {"MaxWalkTime", [&](const std::string& v) {
            this->MaxWalkTime = std::stoi(v);
        }},
        {"AvoidNodes", [&](const std::string& v) {
            // Function to parse and store AvoidSegments (pairs of nodes)
            std::string s = "";
            for (char e : v) {
                if (e != ',') {
                    s.push_back(e);
                } else {
                    this->AvoidNodes.push_back(std::stoi(s));
                    s = "";
                }
            }
            if (!s.empty()) {
                this->AvoidNodes.push_back(std::stoi(s));
            }
        }},
{"AvoidSegments", [&](const std::string& v) {
    std::string trimmedInput = v;
    trimmedInput.erase(remove(trimmedInput.begin(), trimmedInput.end(), ' '), trimmedInput.end());  // Remove spaces

    if (trimmedInput.empty()) return;

    std::string pairStr = "";
    size_t openPos, commaPos, closePos;

    for (size_t i = 0; i < trimmedInput.size(); ++i) {
        if (trimmedInput[i] == '(') {
            openPos = i;
            pairStr.clear();
        }

        if (trimmedInput[i] == ',' && openPos != std::string::npos) {
            commaPos = i;
            pairStr = trimmedInput.substr(openPos + 1, commaPos - openPos - 1);
            openPos = std::string::npos;
        }

        if (trimmedInput[i] == ')') {
            closePos = i;
            if (!pairStr.empty()) {
                std::string secondNumber = trimmedInput.substr(commaPos + 1, closePos - commaPos - 1);
                try {
                    int a = std::stoi(pairStr);
                    int b = std::stoi(secondNumber);

                    this->AvoidSegments.emplace_back(a, b);
                } catch (const std::invalid_argument& e) {
                    std::cerr << "Error parsing segment: " << e.what() << std::endl;
                }
            }
        }
    }
}},

        {"IncludeNode", [&](const std::string& v) {
            this->IncludeNode = std::stoi(v);
        }},
    };

    std::string line;
    while (std::getline(input, line)) {
        if (line.empty()) continue;
        std::istringstream iss(line);
        std::string key, value;
        if (std::getline(iss, key, ':') && std::getline(iss, value)) {
            auto it = handlers.find(key);
            if (it != handlers.end()) {
                try {
                    it->second(value);
                } catch (const std::exception& e) {
                    std::cerr << "Error parsing '" << key << "': " << e.what() << std::endl;
                }
            } else {
                std::cerr << "Warning: Unknown key '" << key << "' ignored.\n";
            }
        }
    }

    // Depending on the mode, execute appropriate function to handle route planning
    if(this->Mode == "driving") BatchDriving(output);
    else BatchDriveWalking(output);


    input.close();
    output.close();
}
/**
 * @brief Processes the driving route and writes the result to the output file.
 *
 * This function calculates both the best and alternative driving routes and writes the results to the output file.
 * It handles the basic route planning and the restricted mode if nodes or segments need to be avoided.
 *
 * @param output The output file stream where the results are written.
 *
 * @return None
 *
 * @note Time Complexity:
 * - Dijkstra’s algorithm: **O(V log V + E log V)** where V is the number of vertices (locations) and E is the number of edges (paths).
 */

void BatchMode::BatchDriving(std::ofstream &output){
    output << "Source:" << this->Source << std::endl;
    output << "Destination:" << this->Destination << std::endl;

    if(this->AvoidNodes.empty() && this->AvoidSegments.empty() && this->IncludeNode == -1){
        auto pair = routePlanner.execIndependentRoutePlanning(data, this->Source, this->Destination);
        int total = 0;
        for (int i = 0; i < pair.first.size() - 1; i++) {
            int v1 = pair.first[i];
            int v2 = pair.first[i + 1];
            for (auto edge : data.get_locations_by_id()[v1]->getAdj()) {
                if (edge->getDest()->getInfo().getId() == v2) {
                    auto e = edge->getWeight();
                    total += e;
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
            output << "none" << endl;
            return;
        }

        output << "BestDrivingRoute:";
        for (int i = 0; i < pair.first.size(); i++) {
            output << pair.first[i];
            if (i != pair.first.size() - 1) {
                output << ",";
            }
            else {
                output << "(" << total << ")\n";
            }
        }
        output << "AlternativeDrivingRoute:";
        if (pair.second.size() <= 1) {
            output << "none" << endl;
            return;
        }
        for (int i = 0; i < pair.second.size(); i++) {
            output << pair.second[i];
            if (i != pair.second.size() - 1) {
                output << ",";
            }
            else {
                output << "(" << total_t << ")\n";
            }
        }
    }
    else {
        EcoRouteResult result = routePlanner.execRestrictedRoutePlanning(data, this->Source, this->Destination, this->AvoidNodes, this->AvoidSegments, this->IncludeNode, true);
        if (!result.path.empty()) {
            output << "RestrictedDrivingRoute:";
            for (size_t i = 0; i < result.path.size(); ++i) {
                output << result.path[i];
                if (i != result.path.size() - 1) {
                    output << ",";  // Add commas between IDs
                }
            }
            output << "(" << result.drive_time << ")\n";
        } else {
            output << "No restricted route found.\n";
        }
    }
    output << endl;
    data.resetGraph();
}
/**
 * @brief Executes the environmentally friendly route planning, providing an approximate solution.
 *
 * This function calculates routes that avoid specific nodes or segments, considering a maximum walking time.
 * It generates multiple solutions based on different error types and writes the results to the output file.
 *
 * @param errortype The type of error used to adjust the avoidance of nodes and segments.
 * @param output The output file stream where the results are written.
 *
 * @return None
 *
 * @note Time Complexity:
 * - For each route calculation: **O(V log V + E log V)** where V is the number of vertices and E is the number of edges.
 */

void BatchMode::execApproximateSolution(int errortype, std::ofstream &output) {
    vector<EcoRouteResult> results;
    if (errortype == 0) {
        results.push_back(routePlanner.execEnvironmentallyFriendlyRoutePlanning(data, this->Source, this->Destination, this->AvoidNodes, this->AvoidSegments,1000));

        std::vector<int> updatedAvoidNodes = this->AvoidNodes;
        std::vector<std::pair<int, int>> updatedAvoidEdges = this->AvoidSegments;

        const EcoRouteResult& firstResult = results[0];

        for (size_t i = 2; i < firstResult.path.size() - 1; ++i) {
            updatedAvoidNodes.push_back(firstResult.path[i]);
        }

        results.push_back(routePlanner.execEnvironmentallyFriendlyRoutePlanning(data, this->Source, this->Destination, updatedAvoidNodes, this->AvoidSegments, 1000));
    }
    else if (errortype == 1) {
        vector<int> emptyNodes;
        vector<pair<int,int>> emptyEdges;
        results.push_back(routePlanner.execEnvironmentallyFriendlyRoutePlanning(data, this->Source, this->Destination, emptyNodes, emptyEdges, this->MaxWalkTime));
        results.push_back(routePlanner.execEnvironmentallyFriendlyRoutePlanning(data, this->Source, this->Destination, emptyNodes, emptyEdges, this->MaxWalkTime));
    }

    for (auto result : results){
        if (!result.path.empty()) {
            // Extract the parking node (from result.first[2])
            int parkingNode = result.parkingNode;

            // Print Driving Route (from 0 to parkingNode - 1)
            output << "DrivingRoute:";
            for (size_t i = 0; i < result.path.size(); ++i) {
                output << result.path[i];  // Print the current node
                if (result.path[i] == parkingNode) {
                    break;  // Stop after the parking node
                }
                if (i != result.path.size() - 1) {
                    output << ",";  // Add commas between IDs
                }
            }
            output << "(" << result.drive_time << ")\n";  // Print the drive time

            output << "ParkingNode:" << parkingNode << "\n";

            // Print Walking Route (from parkingNode to the end)
            output << "WalkingRoute:";
            bool first = true;
            for (size_t i = 0; i < result.path.size(); ++i) {
                if (result.path[i] == parkingNode) {
                    // Start printing walking route from parking node
                    for (size_t j = i; j < result.path.size(); ++j) {
                        if (!first) output << ",";  // Add commas between IDs
                        output << result.path[j];
                        first = false;
                    }
                    break; // We have printed the walking route, so exit the loop
                }
            }
            output << "(" << result.walk_time << ")\n";  // Print the walk time

            output << "TotalTime:" << result.walk_time+result.drive_time << "\n";
        }

    }
}
/**
 * @brief Handles the batch process for driving and walking routes, calculating the paths and writing them to the output file.
 *
 * This function processes driving and walking routes with constraints (e.g., maximum walk time) and outputs the results.
 *
 * @param output The output file stream where the results are written.
 *
 * @return None
 *
 * @note Time Complexity:
 * - Environmentally friendly route planning with constraints: **O(V log V + E log V)** where V is the number of vertices and E is the number of edges.
 */


void BatchMode::BatchDriveWalking(std::ofstream &output){
    EcoRouteResult result = routePlanner.execEnvironmentallyFriendlyRoutePlanning(data, this->Source, this->Destination, this->AvoidNodes, this->AvoidSegments, this->MaxWalkTime);

    output << "Source:" << this->Source << std::endl;
    output << "Destination:" << this->Destination << std::endl;
    if (!result.path.empty()) {

        int parkingNode = result.parkingNode;


        output << "DrivingRoute:";
        for (size_t i = 0; i < result.path.size(); ++i) {
            output << result.path[i];
            if (result.path[i] == parkingNode) {
                break;
            }
            if (i != result.path.size() - 1) {
                output << ",";
            }
        }
        output << "(" << result.drive_time << ")\n";

        output << "ParkingNode:" << parkingNode << "\n";


        output << "WalkingRoute:";
        bool first = true;
        for (size_t i = 0; i < result.path.size(); ++i) {
            if (result.path[i] == parkingNode) {

                for (size_t j = i; j < result.path.size(); ++j) {
                    if (!first) output << ",";
                    output << result.path[j];
                    first = false;
                }
                break;
            }
        }
        output << "(" << result.walk_time << ")\n";

        output << "TotalTime:" << result.walk_time+result.drive_time << "\n";

    } else {
        output << "DrivingRoute:" << endl;
        output << "ParkingNode:" << endl;
        output << "WalkingRoute:" << endl;
        output << "TotalTime:" << endl;
        output << result.error_message.first << std::endl;
        data.resetGraph();
    }
    execApproximateSolution(result.error_message.second, output);

    data.resetGraph();
}