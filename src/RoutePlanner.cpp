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
    if (!end || end->getDist() == inf) return path;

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

    // Find the best route
    auto bestPath = dijkstra(g,source,target,data.get_locations_by_id());

    for (int i = 1; i < bestPath.size() - 1; i++) {
        auto vertex = data.get_locations_by_id()[bestPath[i]];
        if (vertex != nullptr) {
            vertex->setVisited(true);
        }
    }

    // Find the second-best route (can avoid nodes from bestPath)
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
    EcoRouteResult result;

    // If includeNode is not used (-1), run regular Dijkstra
    if (includeNode == -1 || includeNode == source || includeNode == target) {
        path1 = dijkstra(g, source, target, data.get_locations_by_id());
    }

    // Otherwise, run in two parts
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

        if (path1.empty()) {
            result.error_message = {"No valid path found due to blocked nodes or edges.", 1};
        }
    }


    int includeNodeIndex = (isDriving) ? -1 : std::find(path1.begin(), path1.end(), includeNode) - path1.begin();

    for (int i = 0; i < path1.size() - 1; i++) {
        int v1 = path1[i];
        int v2 = path1[i + 1];
        for (auto edge : data.get_locations_by_id()[v1]->getAdj()) {
            if (edge->getDest()->getInfo().getId() == v2) {
                if (isDriving) {
                    //Both segments are driving
                    result.drive_time += edge->getWeight();
                } else {
                    // first part is driving, second part is walking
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

unordered_map<int, Vertex<Location>*> RoutePlanner::findParking(Data data, Graph<Location> g, int target, unordered_map<int, Vertex<Location>*> parkingNodesMap, int maxWalkTime) {
    // Map to store reachable parking nodes from the source (target)
    unordered_map<int, Vertex<Location>*> reachableParkingNodes;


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
    Graph<Location> g = data.get_graph();

    // Reset all visited flags
    for (auto v : g.getVertexSet()) {
        v->setVisited(false);
    }

    std::unordered_map<int, Vertex<Location>*> parkingNodesMap;
    for (auto &location : data.get_locations_by_id()) {
        if (location.second->getParking() && find(avoidNodes.begin(), avoidNodes.end(), location.first) == avoidNodes.end()) {
            parkingNodesMap[location.first] = location.second;
        }
    }

    unordered_map<int, Vertex<Location>*> targetParkingNodes = findParking(data, g, target, parkingNodesMap, maxWalkTime);
    EcoRouteResult result;

    if((data.get_locations_by_id().count(source) > 0 && data.get_locations_by_id()[source]->getParking()) ||
    data.get_locations_by_id().count(target) > 0 && data.get_locations_by_id()[target]->getParking()) {
        result.error_message = {"Impossible Route! The source and the destination nodes cannot be Parking Nodes.", 3};
        return result;
    }

    if (targetParkingNodes.empty()) {
        result.error_message = {"Message:No possible route with max. walking time of " + std::to_string(maxWalkTime) + " minutes.", 0};
    }

    vector<int> bestPath;
    int smallestTravelTime = INT_MAX;
    int biggestWalkTime = -1;


    for (auto &node : targetParkingNodes){
        EcoRouteResult current_route = execRestrictedRoutePlanning(data, source, target, avoidNodes, avoidEdges, node.first, false);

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
            smallestTravelTime = totalTravelTime;
            biggestWalkTime = current_route.walk_time;
        }

    }

    return result;

}