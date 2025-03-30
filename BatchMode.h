//
// Created by anacastanheiros on 3/19/25.
//

#ifndef BATCHMODE_H
#define BATCHMODE_H
#include <string>
#include <vector>
#include <fstream>
#include <iostream>
#include <sstream>
#include <functional>
#include <unordered_map>
#include "RoutePlanner.h"

class BatchMode {
public:
  BatchMode();
  void processBatchFile(const std::string& inputFile, const std::string& outputFile);
  void BatchDriving(std::ofstream &output);
  void BatchDriveWalking(std::ofstream &output);
  void execApproximateSolution(int errortype, std::ofstream &output);
  std::unordered_map<std::string, std::function<void(const std::string&)>> handlers();
  std::string Mode;
  int Source;
  int Destination;
  int MaxWalkTime = 0;
  std::vector<int> AvoidNodes;
  std::vector<std::pair<int,int>> AvoidSegments;
  int IncludeNode = -1;

  RoutePlanner routePlanner;
  Data data;
};



#endif //BATCHMODE_H