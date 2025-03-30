//
// Created by anacastanheiros on 3/19/25.
//

#include "BatchMode.h"
#include "RoutePlanner.h"


BatchMode::BatchMode(){
    data = Data();
    routePlanner = RoutePlanner();
}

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

    // este metodo nao depende da ordem do input nem da quantidade de linhas
    // If we dont have [&], the lambda wont be able to access or modify the outer variables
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

    // Check if the string is empty after trimming
    if (trimmedInput.empty()) return;

    std::string pairStr = "";
    size_t openPos, commaPos, closePos;

    // Iterate through the string character by character
    for (size_t i = 0; i < trimmedInput.size(); ++i) {
        // Look for the open parenthesis '('
        if (trimmedInput[i] == '(') {
            openPos = i;
            pairStr.clear();  // Reset the pair string
        }

        // Look for the comma separating the two numbers
        if (trimmedInput[i] == ',' && openPos != std::string::npos) {
            commaPos = i;
            pairStr = trimmedInput.substr(openPos + 1, commaPos - openPos - 1);  // Get first number (before comma)
            openPos = std::string::npos; // Reset open position after extracting the first number
        }

        // Look for the closing parenthesis '()'
        if (trimmedInput[i] == ')') {
            closePos = i;
            if (!pairStr.empty()) {
                std::string secondNumber = trimmedInput.substr(commaPos + 1, closePos - commaPos - 1);  // Get second number (after comma)
                try {
                    // Convert both parts to integers
                    int a = std::stoi(pairStr);
                    int b = std::stoi(secondNumber);

                    // Add the pair to avoidEdges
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

    if(this->Mode == "driving") BatchDriving(output);
    else BatchDriveWalking(output);

    input.close();
    output.close();
}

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

        if (pair.first.size() <= 1) {       //REVER -> empty não funcionava no alternative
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

void BatchMode::BatchDriveWalking(std::ofstream &output){
    EcoRouteResult result = routePlanner.execEnvironmentallyFriendlyRoutePlanning(data, this->Source, this->Destination, this->AvoidNodes, this->AvoidSegments, this->MaxWalkTime);
    // Format and output the result
    output << "Source:" << this->Source << std::endl;
    output << "Destination:" << this->Destination << std::endl;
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

    } else {
        // output << "Source:" << this->Source_dest.first;
        // output << "Destination:" << source_dest.s
        output << "DrivingRoute:" << endl;
        output << "ParkingNode:" << endl;
        output << "WalkingRoute:" << endl;
        output << "TotalTime:" << endl; //<< result.walk_time+result.drive_time << "\n";
        output << result.error_message.first << std::endl;
        data.resetGraph();
    }
    execApproximateSolution(result.error_message.second, output);

    data.resetGraph();
}