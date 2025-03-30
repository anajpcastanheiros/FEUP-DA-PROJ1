// #include "Menu.h"
// #include "Graph.h"
// #include "Data.h"

// int main() {
//     Menu menu;
//     menu.modeChoice();
//     Graph<std::string> graph;
//     Data data(graph);

//     data.loadLocations("Locations.csv");
//     data.loadDistances("Distances.csv");
//     //menu.getUserModeSourceDestination();
//     return 0;
// }

#include "Graph.h"
#include "Data.h"
#include "Menu.h"

int main() {
    Menu menu;
    menu.run();
}
