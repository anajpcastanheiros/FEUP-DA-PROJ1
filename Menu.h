#ifndef MENU_H
#define MENU_H
#include "Data.h"
#include "RoutePlanner.h"
#include "BatchMode.h"

/**
 * @brief Handles the user interface and execution logic of the GPS system.
 *
 * The Menu class provides interactive CLI options, captures user input, and calls route
 * planning functions (independent, restricted, eco-friendly) via the RoutePlanner class.
 */
class Menu {
public:
    /**
     * @brief Constructs the Menu object and initializes the internal data structures.
     *
     * Initializes the Menu, creating instances of Data, RoutePlanner, and BatchMode.
     *
     * @note Time complexity: O(N + M), where N is the number of locations and M is the number of distances.
     */
    Menu();

    /**
     * @brief Starts the GPS application and handles the main menu loop.
     * @return 0 on exit.
     *
     * @note Time complexity: O(U), where U is the number of user interactions in the loop.
     */
    int run();

    /**
     * @brief Displays the entry point menu and gets the user’s choice.
     * @return The selected menu option.
     *
     * @note Time complexity: O(1).
     */
    int selectTypeOfMenu();

    /**
     * @brief Prompts the user to select between driving and eco-friendly route modes.
     *
     * @note Time complexity: O(1), bounded by user input processing.
     */
    void modeChoice();

    /**
     * @brief Displays and handles sub-options for driving mode planning.
     *
     * @note Time complexity: O(1) for menu handling; planning functions themselves may take longer.
     */
    void drivingModeFunctions();

    /**
     * @brief Executes independent route planning and displays the best and alternative driving routes.
     *
     * @note Time complexity: O((V + E) * log(V)) due to the two Dijkstra calls used in `execIndependentRoutePlanning`.
     */
    void execDriveMode();

    /**
     * @brief Executes restricted route planning with avoid lists and optional node inclusion.
     *
     * @note Time complexity: O(k * (V + E) * log(V)), where k is the number of Dijkstra calls (usually 1 or 2).
     */
    void execRestrictedMode();

    /**
     * @brief Executes the environmentally-friendly mixed-mode planning (driving + walking).
     *
     * @note Time complexity: O(p * (V + E) * log(V)), where p is the number of parking nodes evaluated.
     */
    void execEnvironmentallyFriendlyMode();

    /**
     * @brief Executes an approximate solution for environmentally-friendly route planning.
     *
     * This method tries to find the best route with approximations when necessary.
     *
     * @note Time complexity: O(p * (V + E) * log(V)), where p is the number of parking nodes evaluated.
     */
    void execApproximateSolution(Data data, int source, int target, const std::vector<int>& avoidNodes, const std::vector<std::pair<int, int>>& avoidEdges, int maxWalkTime, int errortype);

    /**
     * @brief Prompts the user to enter source and destination IDs.
     * @return A pair of integers representing source and destination vertex IDs.
     *
     * @note Time complexity: O(1) — involves parsing user input.
     */
    std::pair<int, int> getSource_Destination();

    /**
     * @brief Prompts the user for avoid-nodes, avoid-segments, and include-node inputs.
     * @param avoidNodes Vector to fill with IDs of nodes to avoid.
     * @param avoidSegments Vector to fill with (from, to) edge pairs to avoid.
     * @param includeNode ID of node to include in the route (or -1 if none).
     *
     * @note Time complexity: O(A + S), where A is the number of avoid nodes and S is the number of avoid segments.
     */
    void getAvoidData(std::vector<int>& avoidNodes,
                      std::vector<std::pair<int, int>>& avoidSegments,
                      int& includeNode);

    Data data; ///< Holds the graph and location data loaded from CSV.
    RoutePlanner routePlanner; ///< Used to perform the route planning logic.
    BatchMode batchMode; ///< Handles batch file processing.
};

#endif // MENU_H
