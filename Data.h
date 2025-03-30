#ifndef DATA_H
#define DATA_H
#define LOCATIONS "../Data/Locations.csv"
#define DISTANCES "../Data/Distances.csv"

#include "Graph.h"
#include <string>
#include <unordered_map>
#include <vector>
#include <fstream>
#include <sstream>
#include <iostream>
#include "Location.h"
using namespace std;
/**
 * @class Data
 * @brief Responsible for loading location and distance data, and managing the graph of locations.
 *
 * The `Data` class handles the loading of location and distance data from CSV files, storing the
 * information in a graph. It provides access to the graph and allows for resetting the graph's
 * state for pathfinding or other operations.
 */
class Data {
    public:

        /**
         * @brief Constructs a Data object and initializes the graph by loading locations and distances.
         *
         * This constructor loads the location data and distance data from predefined CSV files
         * (LOCATIONS and DISTANCES), initializing the graph and mapping locations by their id and code.
         */
        Data();

         /**
         * @brief Loads location data from a CSV file and populates the graph with location vertices.
         *
         * This method reads location data from the specified CSV file, creates `Location` objects
         * from the data, and adds them to the graph as vertices.
         *
         * @param filename The name of the CSV file containing the location data.
         */
        void loadLocations(const string& filename);

         /**
         * @brief Loads distance data from a CSV file and adds edges to the graph.
         *
         * This method reads distance data from the specified CSV file and adds bidirectional edges
         * between the locations in the graph. The distances are added as driving and walking weights.
         *
         * @param filename The name of the CSV file containing the distance data.
         */
        void loadDistances(const string& filename);

         /**
         * @brief Retrieves the graph containing location vertices and edges.
         *
         * @return The graph that represents the locations and their distances.
         */
        Graph<Location> get_graph();

        /**
         * @brief Retrieves a map of location vertices indexed by their unique id.
         *
         * @return A map associating location ids with their corresponding vertex pointers.
         */
        unordered_map<int, Vertex<Location>*> get_locations_by_id();

        /**
        * @brief Resets the graph by clearing distances, paths, and visited status for all vertices.
        *
        * This method is used to reset the state of the graph's vertices, preparing it for
        * another round of search or pathfinding operations.
        */
        void resetGraph();
    private:
        Graph<Location> graph; ///< The graph containing the locations and their edges.
        unordered_map<int, Vertex<Location>*> locations_by_id; ///< Maps location ids to their vertex pointers.
        unordered_map<string, Vertex<Location>*> location_by_code; ///< Maps location codes to their vertex pointers.

};

#endif // DATA_H
