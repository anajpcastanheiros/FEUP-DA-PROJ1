#include "Data.h"
/**
 * @class Data
 * @brief Handles the loading of location and distance data into a graph structure.
 *
 * This class is responsible for reading location data and distance data from CSV files and
 * storing them in a graph. The locations are stored as vertices, and the distances between
 * locations are represented as bidirectional edges with driving and walking weights.
 */
Data::Data():graph(Graph<Location>()) {
    loadLocations(LOCATIONS);
    loadDistances(DISTANCES);
}

/**
 * @brief Loads location data from a CSV file and adds locations to the graph.
 *
 * This method reads a CSV file containing location data, parses each location's name, id,
 * code, and parking availability, and adds the corresponding `Location` objects as vertices
 * to the graph.
 *
 * @param filename The name of the CSV file containing the location data.
 */
void Data::loadLocations(const std::string& filename) {
    std::ifstream file(filename);
    if (!file.is_open()) {
        std::cerr << "Failed to open " << filename << "\n";
        return;
    }

    std::string line;
    std::getline(file, line);

    while (std::getline(file, line)) {
        std::stringstream ss(line);
        std::string location, id, code, parkingstr;

        std::getline(ss, location, ',');
        std::getline(ss, id, ',');
        std::getline(ss, code, ',');
        std::getline(ss, parkingstr, ',');

        parkingstr.erase(parkingstr.find_last_not_of(" \r") + 1); //It searches from the end of the string to find the last character that is not a space or carriage return (\r).

        bool parking = (parkingstr == "1");
        const Location &loc = Location(location, code, std::stoi(id), parking);
        graph.addVertex(loc, parking);
        Vertex<Location> * newLoc = graph.findVertex(loc);
        locations_by_id[loc.getId()] = newLoc;
        location_by_code[loc.getCode()] = newLoc;
    }

    file.close();
}

/**
 * @brief Loads distance data from a CSV file and adds bidirectional edges to the graph.
 *
 * This method reads a CSV file containing the distance data between locations, parses the
 * driving and walking distances, and adds the corresponding edges between the location vertices.
 *
 * @param filename The name of the CSV file containing the distance data.
 */
void Data::loadDistances(const std::string& filename) {
    std::ifstream file(filename);
    if (!file.is_open()) {
        std::cerr << "Failed to open " << filename << "\n";
        return;
    }

    std::string line;
    std::getline(file, line); // skip header

    while (std::getline(file, line)) {
        std::stringstream ss(line);
        std::string code1, code2, drivingStr, walkingStr;

        std::getline(ss, code1, ',');
        std::getline(ss, code2, ',');
        std::getline(ss, drivingStr, ',');
        std::getline(ss, walkingStr, ',');

        auto loc1 = location_by_code[code1];
        auto loc2 = location_by_code[code2];

        if (drivingStr == "X") {
            drivingStr = "-1";
        }
        if (!graph.addBidirectionalEdge(loc1->getInfo(), loc2->getInfo(), stoi(drivingStr), stoi(walkingStr))){
            std::cerr << "Failed to add edge\n";
            return;
        }
        if (!graph.addBidirectionalEdge(loc2->getInfo(), loc1->getInfo(), stoi(drivingStr), stoi(walkingStr))) {
            std::cerr << "Failed to add edge\n";
            return;
        }


    }

    file.close();
}
/**
 * @brief Retrieves the graph containing location vertices and their edges.
 *
 * @return The graph representing the locations and their distances.
 */
Graph<Location> Data::get_graph(){
    return graph;
}
/**
 * @brief Retrieves a map of location vertices indexed by their id.
 *
 * @return A map that associates location ids with their corresponding vertex pointers.
 */
unordered_map<int, Vertex<Location>*> Data::get_locations_by_id() {
    return locations_by_id;
}
/**
 * @brief Resets the graph's distances, paths, and visited status.
 *
 * This method resets the distance, path, and visited status for all vertices in the graph,
 * effectively clearing any previous search or pathfinding information.
 */
void Data::resetGraph() {
    for (auto& [id, vertex] : locations_by_id) {
        vertex->setDist(INF);       ///< Reset distance to infinity.
        vertex->setPath(nullptr);   ///< Reset the path.
        vertex->setVisited(false);  ///< Mark as unvisited.
        for (auto e : vertex->getAdj()) {
                e->setSelected(false);
        }
    }
}
