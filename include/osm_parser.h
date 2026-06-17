#pragma once
#include "graph.h"
#include <string>

/*  Parses a minimal OSM XML file and builds a road graph.
 *
 *  We extract:
 *    <node id="..." lat="..." lon="..."/>
 *    <way ...> <tag k="highway" v="..."/> <nd ref="..."/> </way>
 *
 *  Edge weight = Haversine distance between nodes in metres.
 *
 *  Usage:
 *    OSMParser p;
 *    Graph g = p.parse("map.osm");
 */
class OSMParser {
public:
    struct ParseResult {
        Graph  graph;
        NodeID start{INVALID_NODE}; // first node in file
        NodeID goal{INVALID_NODE};  // last node in file
        size_t way_count{0};
        size_t node_count{0};
    };

    ParseResult parse(const std::string& osm_path);

private:
    static float haversine(float lat1, float lon1,
                           float lat2, float lon2);

    // Highway tags we treat as drivable/walkable roads
    static bool is_routable(const std::string& highway_val);
};
