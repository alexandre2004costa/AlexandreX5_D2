
#ifndef PROJETODA1_DATA_H
#define PROJETODA1_DATA_H

#include "DataStructures/Graph.h"

#include <string>
#include <fstream>
#include <sstream>
#include <unordered_map>
using namespace std;

class Data {
public:
    static string resolvePath(const string &fileName);
    static bool loadGraph(Graph<int> *graph, string fileName, bool first_line);
    static void loadNodesInfo(Graph<int> *graph, string fileName);
};


#endif //PROJETODA1_DATA_H
