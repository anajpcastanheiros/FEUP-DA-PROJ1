#ifndef BATCHMODE_H
#define BATCHMODE_H
#include <string>
#include <vector>
#include <fstream>
#include <iostream>
#include <sstream>
#include <functional>
#include <climits>
#include <unordered_map>
#include "RoutePlanner.h"

/**
 * @class BatchMode
 *
 * @brief This class handles the batch processing for the route planning project.
 * It reads input from a batch file, processes the route planning according to the specified parameters,
 * and writes the results to an output file. It supports both driving and walking modes, along with restricted
 * and environmentally friendly route planning.
 *
 * The class interacts with other components such as `RoutePlanner` and `Data` to compute the routes based on
 * the input parameters.
 */

class BatchMode {
public:
  /**
     * @brief Constructor for the BatchMode class.
     *
     * Initializes the `Data` and `RoutePlanner` objects to be used for batch processing.
  */
  BatchMode();

  /**
     * @brief Processes the input batch file and writes the results to the output file.
     *
     * This function reads the input file, extracts parameters like `Mode`, `Source`, `Destination`,
     * `AvoidNodes`, and `AvoidSegments`, and calls the corresponding route planning functions (e.g.,
     * `BatchDriving`, `BatchDriveWalking`).
     *
     * @param inputFile The path to the input batch file.
     * @param outputFile The path to the output file where the results will be written.
     *
     * @note Time Complexity:
     * - Reading the input file: **O(n)**, where n is the number of lines in the file.
     * - The overall complexity depends on the function called (e.g., `BatchDriving`, `BatchDriveWalking`).
     */
  void processBatchFile(const std::string& inputFile, const std::string& outputFile);
  /**
     * @brief Executes the driving route planning and writes the result to the output file.
     *
     * Calculates both the best and alternative driving routes. It supports the handling of constraints such
     * as avoiding specific nodes or segments and including a specific node in the route.
     *
     * @param output The output file stream where the results will be written.
     *
     * @note Time Complexity:
     * - For each route calculation: **O(V log V + E log V)** where V is the number of vertices and E is the number of edges.
     */
  void BatchDriving(std::ofstream &output);
  /**
     * @brief Executes the walking and driving route planning for environmentally friendly routes.
     *
     * This function calculates the driving route to a parking node, followed by a walking route to the destination,
     * considering constraints like max walking time. The result is written to the output file.
     *
     * @param output The output file stream where the results will be written.
     *
     * @note Time Complexity:
     * - **O(V log V + E log V)** for Dijkstra's algorithm used to calculate the driving and walking paths.
     */
  void BatchDriveWalking(std::ofstream &output);
  /**
     * @brief Executes the approximate solution for environmentally friendly route planning.
     *
     * Generates one or more route planning results based on different error types and writes the results to the output file.
     *
     * @param errortype Specifies the type of error to adjust the route planning (e.g., nodes to avoid).
     * @param output The output file stream where the results will be written.
     *
     * @note Time Complexity:
     * - **O(V log V + E log V)** for each route planning calculation.
     */
  void execApproximateSolution(int errortype, std::ofstream &output);
  /**
     * @brief Handler for batch file key-value parsing.
     *
     * This unordered map associates each key in the batch file with a corresponding function that processes the value.
     * It allows dynamic assignment of values to class member variables.
     *
     * @return A map that connects keys from the batch file to the corresponding handler functions.
     */
  std::unordered_map<std::string, std::function<void(const std::string&)>> handlers();

  // Class member variables

  std::string Mode; /**< Mode of route planning (e.g., driving, walking) */
  int Source; /**< The source location ID */
  int Destination; /**< The destination location ID */
  int MaxWalkTime = INT_MAX; /**< Maximum time allowed for walking (for environmentally friendly routes) */
  std::vector<int> AvoidNodes; /**< Vector of nodes to avoid */
  std::vector<std::pair<int,int>> AvoidSegments; /**< List of segments (pairs of nodes) to avoid */
  int IncludeNode = -1;  /**< A specific node to include in the route, if any */

  RoutePlanner routePlanner; /**< RoutePlanner object for performing the route calculations */
  Data data;  /**< Data object containing the graph and dataset */
};



#endif //BATCHMODE_H