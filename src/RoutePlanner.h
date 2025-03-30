#ifndef ROUTEPLANNER_H
#define ROUTEPLANNER_H
#include "Graph.h"
#include "MutablePriorityQueue.h"
#include "Location.h"
#include <vector>
#include <functional>
#include <unordered_map>
#include <limits>
#include <algorithm>
#include "Data.h"

using namespace std;

/**
 * @struct EcoRouteResult
 * @brief A structure that holds the result of the environmentally friendly route planning.
 *
 * This structure contains the error message, drive time, walk time, parking node information,
 * and the path taken from the source to the destination. It is used as a return type for
 * eco-friendly routing algorithms.
 */

struct EcoRouteResult {
    pair<string, int> error_message;
    int drive_time;
    int walk_time;
    int parkingNode;
    std::vector<int> path;

    /**
     * @brief Default constructor for the EcoRouteResult struct.
     * Initializes the error message to an empty string, drive_time and walk_time to 0,
     * and parkingNode to -1.
     */
    EcoRouteResult()
        : error_message("", 2), drive_time(0), walk_time(0), parkingNode(-1) {}
};

/**
 * @class RoutePlanner
 * @brief A class that handles various route planning algorithms.
 *
 * This class contains methods for planning routes between two locations in a graph.
 * It supports independent route planning, restricted route planning with the option to avoid nodes and edges,
 * and environmentally friendly route planning that minimizes driving and walking times.
 */
class RoutePlanner {
public:
    /**
     * @brief Default constructor for the RoutePlanner class.
     * Initializes the route planner object.
     */
    RoutePlanner();

    /**
     * @brief Performs Dijkstra's algorithm to find the shortest path between two nodes.
     *
     * @param g The graph representing the map.
     * @param source The starting node ID.
     * @param target The destination node ID.
     * @param locations A map of node IDs to Vertex pointers representing the locations.
     * @param isDriving A flag indicating whether to consider driving times.
     * @return A vector representing the shortest path as a sequence of node IDs.
     *
     * @note Time complexity: O(E * log V), where E is the number of edges and V is the number of vertices.
     */
    vector<int> dijkstra(Graph<Location> g, int source, int target, std::unordered_map<int,Vertex<Location> *> locations,bool isDriving);
    /**
     * @brief Executes independent route planning, finding the best and second-best routes.
     *
     * @param data The data object containing graph and location information.
     * @param source The starting node ID.
     * @param target The destination node ID.
     * @return A pair of vectors containing the best and second-best routes as sequences of node IDs.
     */
    pair<vector<int>,vector<int>> execIndependentRoutePlanning(Data data,int source, int target);
    /**
     * @brief Executes restricted route planning, considering avoidable nodes and edges.
     *
     * @param data The data object containing graph and location information.
     * @param source The starting node ID.
     * @param target The destination node ID.
     * @param avoidNodes A list of nodes to avoid.
     * @param avoidEdges A list of edges to avoid.
     * @param includeNode A node to include in the route (can be -1 to exclude).
     * @param isDriving A flag indicating whether to consider driving times.
     * @return An EcoRouteResult containing the drive time, walk time, and path.
     *
     * @note Time complexity: O(E * log V), similar to Dijkstra's algorithm, since it may run Dijkstra multiple times.
     */
    EcoRouteResult execRestrictedRoutePlanning(Data data, int source, int target,
                                               const std::vector<int> &avoidNodes,
                                               const std::vector<std::pair<int, int> > &avoidEdges,
                                               int includeNode, bool isDriving);
    /**
     * @brief Executes environmentally friendly route planning, minimizing driving and walking times.
     *
     * @param data The data object containing graph and location information.
     * @param source The starting node ID.
     * @param target The destination node ID.
     * @param avoidNodes A list of nodes to avoid.
     * @param avoidEdges A list of edges to avoid.
     * @param maxWalkTime The maximum allowable walking time.
     * @return An EcoRouteResult containing the drive time, walk time, and path.
     */
    EcoRouteResult execEnvironmentallyFriendlyRoutePlanning(
        Data data, int source, int target, const std::vector<int> &avoidNodes,
        const std::vector<std::pair<int, int> > &avoidEdges, int maxWalkTime);
    /**
     * @brief Finds reachable parking nodes based on the maximum walking time.
     *
     * @param data The data object containing graph and location information.
     * @param g The graph representing the map.
     * @param target The target node ID.
     * @param parkingNodesMap A map of parking nodes.
     * @param maxWalkTime The maximum allowable walking time to a parking node.
     * @return A map of reachable parking nodes.
     */
    unordered_map<int, Vertex<Location>*> findParking(Data data, Graph<Location> g, int vertexID, unordered_map<int, Vertex<Location>*> parkingNodesMap, int maxWalkTime);

};


#endif //ROUTEPLANNER_H