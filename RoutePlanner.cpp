//
// Created by anacastanheiros on 3/25/25.
//


#include "RoutePlanner.h"

#include <climits>

RoutePlanner::RoutePlanner() {
}

// Dijkstra function
std::vector<int> RoutePlanner::dijkstra(Graph<Location> g, int sourceId, int targetId, std::unordered_map<int, Vertex<Location> *> locations, bool isDriving=true) {

    const int inf = std::numeric_limits<int>::max();

    std::unordered_map<int, int> dist;
    std::unordered_map<int, int> prev;

    for (auto v : g.getVertexSet()) {
        dist[v->getInfo().getId()] = inf;
        prev[v->getInfo().getId()] = -1;
        v->setDist(INF);
    }

    Vertex<Location> * src = locations[sourceId];
    if (!src) return {};
    src->setDist(0);

    MutablePriorityQueue<Vertex<Location>> pq;
    pq.insert(src);

    while (!pq.empty()) {
        auto u = pq.extractMin();

        for (auto e : u->getAdj()) {
            if (!e->isSelected()) {
                int w = e->getWeight(isDriving);
                //cout << w << endl;
                if (w == -1) continue; // skip inaccessible edges

                Vertex<Location>* v = e->getDest();
                int alt = u->getDist() + w;

                if (alt < v->getDist() && !v->isVisited()) {
                    v->setDist(alt);
                    prev[v->getInfo().getId()] = u->getInfo().getId();

                    pq.insert(v);
                }
            }
        }
    }

    std::vector<int> path;
    Vertex<Location>* end = locations[targetId];
    if (!end || end->getDist() == inf) return path; // no path found

    for (int at = targetId; at != -1; at = prev[at]) {
        path.push_back(at);
    }

    std::reverse(path.begin(), path.end());
    return path;
}

pair<vector<int>,vector<int>> RoutePlanner::execIndependentRoutePlanning(Data data, int source, int target) {
    Graph<Location> g = data.get_graph();


    for (auto v : g.getVertexSet()) {
        v->setVisited(false);
    }
    auto bestPath = dijkstra(g,source,target,data.get_locations_by_id());

    for (int i = 1; i < bestPath.size() - 1; i++) {
        auto vertex = data.get_locations_by_id()[bestPath[i]];
        if (vertex != nullptr) {
            vertex->setVisited(true);
        }
    }

    auto secondBestPath = dijkstra(g,source,target,data.get_locations_by_id());

    return  {bestPath,secondBestPath};
}

EcoRouteResult RoutePlanner::execRestrictedRoutePlanning(Data data, int source, int target,
                                                         const std::vector<int> &avoidNodes,
                                                         const std::vector<std::pair<int, int> > &
                                                         avoidEdges,
                                                         int includeNode, bool isDriving = true) {
    Graph<Location> g = data.get_graph();

    // Reset all visited flags
    for (auto v : g.getVertexSet()) {
        v->setVisited(false);
    }

    // Apply avoidNodes (if any)
    for (int avoidNode : avoidNodes) {
        auto v = data.get_locations_by_id()[avoidNode];
        if (v) v->setVisited(true);
    }

    // Apply avoidEdges (if any)
    for (auto avoidEdge : avoidEdges) {
        auto src = data.get_locations_by_id()[avoidEdge.first];
        auto dest = data.get_locations_by_id()[avoidEdge.second];
        auto srcVertex = g.findVertex(src->getInfo());
        auto destVertex = g.findVertex(dest->getInfo());

        if (srcVertex && destVertex) {
            for (auto e : srcVertex->getAdj()) {
                if (e->getDest() == destVertex) {
                    e->setSelected(true);
                }
            }
        }
    }

    vector<int> path1;
    vector<int> path2;
    // --- If includeNode is not used (-1), run regular Dijkstra ---
    if (includeNode == -1 || includeNode == source || includeNode == target) {
        path1 = dijkstra(g, source, target, data.get_locations_by_id());
    }

    // --- Otherwise, run in two parts ---
    else {
        path1 = dijkstra(g, source, includeNode, data.get_locations_by_id());
        if (path1.empty()) return {};

        if (isDriving) {
            path2 = dijkstra(g, includeNode, target, data.get_locations_by_id());
        }
        else {
            path2 = dijkstra(g, includeNode, target, data.get_locations_by_id(), false);
        }

        if (path2.empty()) return {};

        path1.pop_back();
        path1.insert(path1.end(), path2.begin(), path2.end());
    }

    //adicionar flag para parar no parkingNode e mudar para walking
    /*
    int total_drive = 0;
    int total_walk = 0;
    vector<int> times_parkingNode(3,0);
    */
    EcoRouteResult result;

    // Find the index of the includeNode in path1 (only if isDriving is false)
    int includeNodeIndex = (isDriving) ? -1 : std::find(path1.begin(), path1.end(), includeNode) - path1.begin();

    for (int i = 0; i < path1.size() - 1; i++) {
        int v1 = path1[i];
        int v2 = path1[i + 1];
        for (auto edge : data.get_locations_by_id()[v1]->getAdj()) {
            if (edge->getDest()->getInfo().getId() == v2) {
                if (isDriving) {
                    // Case 1: Both segments are driving
                    result.drive_time += edge->getWeight();
                } else {
                    // Case 2: First part is driving, second part is walking
                    if (i < includeNodeIndex) {
                        result.drive_time += edge->getWeight();
                    } else {
                        result.walk_time += edge->getWeight(false);
                    }
                }
                break;
            }
        }
    }

    result.path = path1;
    result.parkingNode = includeNode;

    return result;

}

//Salvo aqui caso dê molho

// unordered_map<int, Vertex<Location>*> RoutePlanner::findFirstParking(Data data, Graph<Location> g, int vertexID, unordered_map<int, Vertex<Location>*> parkingNodesMap, bool isDriving) {
//     // Vector to store reachable parking nodes from the source (vertexID)
//     unordered_map<int, Vertex<Location>*> reachableParkingNodes;
//
//     // Step 1: Run Dijkstra to find the first reachable parking nodes from the source
//     auto parkingFromSource = dijkstra(g, vertexID, -1, data.get_locations_by_id(), isDriving);
//
//     for (auto &node : parkingNodesMap) {
//         // Check if the parking node is in the shortest path
//         if (find(parkingFromSource.begin(), parkingFromSource.end(), node.first) != parkingFromSource.end()) {
//             reachableParkingNodes[node.first] = node.second;  // Insert into map (node.first = parking node id, node.second = vertex)
//         }
//     }
//     // Step 2: Now that we have the reachable parking nodes, return the first one(s)
//     return reachableParkingNodes;
// }

unordered_map<int, Vertex<Location>*> RoutePlanner::findParking(Data data, Graph<Location> g, int target, unordered_map<int, Vertex<Location>*> parkingNodesMap, int maxWalkTime) {
    // Map to store reachable parking nodes from the source (target)
    unordered_map<int, Vertex<Location>*> reachableParkingNodes;

    // Step 1: Run Dijkstra to find reachable parking nodes from the target

    for (auto &node : parkingNodesMap){
        auto pathTargetParking = dijkstra(g, target, node.first, data.get_locations_by_id(), false);

        int walk_time = 0;
        
        for(int i = 0; i < pathTargetParking.size() - 1; i++) {         
            int v1 = pathTargetParking[i];
            int v2 = pathTargetParking[i + 1];
            for (auto edge : data.get_locations_by_id()[v1]->getAdj()) {
                if (edge->getDest()->getInfo().getId() == v2) {
                    walk_time += edge->getWeight(false);
                    break;
                }
            }
        }
        if (walk_time <= maxWalkTime){
            reachableParkingNodes[node.first] = node.second;
        }

    }

    return reachableParkingNodes;
}


EcoRouteResult RoutePlanner::execEnvironmentallyFriendlyRoutePlanning(Data data, int source, int target, const std::vector<int> &avoidNodes, const std::vector<std::pair<int, int> > &avoidEdges, int maxWalkTime) {
    // era pair<vector<int>, int>
    Graph<Location> g = data.get_graph();
    // pair<vector<int>, int> p;
    vector<int> v;

    // Reset all visited flags
    for (auto v : g.getVertexSet()) {
        v->setVisited(false);
    }

    //Todos os parking nodes
    std::unordered_map<int, Vertex<Location>*> parkingNodesMap;
    for (auto &location : data.get_locations_by_id()) {
        if (location.second->getParking() && find(avoidNodes.begin(), avoidNodes.end(), location.first) == avoidNodes.end()) {
            parkingNodesMap[location.first] = location.second;
        }
    }


    unordered_map<int, Vertex<Location>*> targetParkingNodes = findParking(data, g, target, parkingNodesMap, maxWalkTime);

    
    //unordered_map<int, Vertex<Location>*> sourceParkingNodes = findFirstParking(data, g, source, parkingNodesMap, true, maxWalkTime);

    // Step 3: Find the intersection of parking nodes from the source and target
    // unordered_map<int, Vertex<Location>*> commonParkingNodes;
    // for (auto &node : sourceParkingNodes) {
    //     // If the node is also in the targetParkingNodes map, add it to commonParkingNodes
    //     if (targetParkingNodes.find(node.first) != targetParkingNodes.end()) {
    //         commonParkingNodes[node.first] = node.second;
    //     }
    // }

    vector<int> bestPath;
    vector<int> bestTime_parkingNode(3,0);   //[0] = drive_time, [1] = walk_time, [2] = parkingNode
    int smallestTravelTime = INT_MAX;
    int biggestWalkTime = -1;

    EcoRouteResult result;

    for (auto &node : targetParkingNodes){
        EcoRouteResult current_route = execRestrictedRoutePlanning(data, source, target, avoidNodes, avoidEdges, node.first, false);

        // < travel time, if =  > bro walk_time

        int totalTravelTime = current_route.drive_time + current_route.walk_time;

        bool updateResult = false;

        if (totalTravelTime < smallestTravelTime) {
            updateResult = true;
        }
        else if (totalTravelTime == smallestTravelTime) {
            if (current_route.walk_time > biggestWalkTime) {
                updateResult = true;
            }
        }

        if (updateResult) {
            result.drive_time = current_route.drive_time;
            result.walk_time = current_route.walk_time;
            result.parkingNode = node.first;
            result.path = current_route.path;
            smallestTravelTime = totalTravelTime;  // Update the smallest travel time
            biggestWalkTime = current_route.walk_time;  // Update the biggest walk time if necessary
        }

    }

    return result;

}