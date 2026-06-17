#include "osm_parser.h"
#include <fstream>
#include <sstream>
#include <stdexcept>
#include <unordered_map>
#include <cmath>
#include <iostream>
#include <regex>

static const float DEG2RAD = 3.14159265358979f / 180.0f;
static const float EARTH_R  = 6371000.0f; // metres

float OSMParser::haversine(float lat1, float lon1,
                            float lat2, float lon2) {
    float dlat = (lat2 - lat1) * DEG2RAD;
    float dlon = (lon2 - lon1) * DEG2RAD;
    float a = std::sin(dlat/2)*std::sin(dlat/2) +
              std::cos(lat1*DEG2RAD)*std::cos(lat2*DEG2RAD)*
              std::sin(dlon/2)*std::sin(dlon/2);
    return EARTH_R * 2.0f * std::atan2(std::sqrt(a), std::sqrt(1-a));
}

bool OSMParser::is_routable(const std::string& v) {
    static const std::vector<std::string> ok = {
        "motorway","trunk","primary","secondary","tertiary",
        "residential","living_street","unclassified","road",
        "footway","path","pedestrian","cycleway","service"
    };
    for (auto& s : ok) if (v == s) return true;
    return false;
}

OSMParser::ParseResult OSMParser::parse(const std::string& path) {
    std::ifstream f(path);
    if (!f) throw std::runtime_error("Cannot open OSM file: " + path);

    ParseResult res;
    Graph& g = res.graph;

    // osm_id → internal NodeID
    std::unordered_map<long long, NodeID> id_map;
    // osm_id → lat/lon
    std::unordered_map<long long, std::pair<float,float>> coords;

    std::string line;
    bool in_way = false;
    bool way_routable = false;
    std::vector<long long> way_nodes;

    // Simple line-by-line parser (no full XML lib dependency)
    auto attr = [](const std::string& l, const std::string& key) -> std::string {
        auto pos = l.find(key + "=\"");
        if (pos == std::string::npos) return "";
        pos += key.size() + 2;
        auto end = l.find('"', pos);
        return end == std::string::npos ? "" : l.substr(pos, end - pos);
    };

    while (std::getline(f, line)) {
        // Trim
        size_t s = line.find_first_not_of(" \t");
        if (s != std::string::npos) line = line.substr(s);

        if (line.rfind("<node", 0) == 0) {
            std::string sid = attr(line, "id");
            std::string slat = attr(line, "lat");
            std::string slon = attr(line, "lon");
            if (sid.empty() || slat.empty() || slon.empty()) continue;
            long long osm_id = std::stoll(sid);
            float lat = std::stof(slat);
            float lon = std::stof(slon);
            coords[osm_id] = {lat, lon};
        }
        else if (line.rfind("<way", 0) == 0) {
            in_way = true;
            way_routable = false;
            way_nodes.clear();
        }
        else if (in_way && line.rfind("<nd", 0) == 0) {
            std::string ref = attr(line, "ref");
            if (!ref.empty()) way_nodes.push_back(std::stoll(ref));
        }
        else if (in_way && line.rfind("<tag", 0) == 0) {
            std::string k = attr(line, "k");
            std::string v = attr(line, "v");
            if (k == "highway" && is_routable(v)) way_routable = true;
        }
        else if (in_way && line.rfind("</way>", 0) == 0) {
            in_way = false;
            if (!way_routable) continue;
            res.way_count++;

            for (long long osm_id : way_nodes) {
                if (!coords.count(osm_id)) continue;
                if (!id_map.count(osm_id)) {
                    auto [lat, lon] = coords[osm_id];
                    NodeID nid = g.add_node({lon, lat}); // x=lon, y=lat
                    id_map[osm_id] = nid;
                    res.node_count++;
                }
            }
            for (size_t i = 1; i < way_nodes.size(); i++) {
                long long a = way_nodes[i-1], b = way_nodes[i];
                if (!id_map.count(a) || !id_map.count(b)) continue;
                NodeID ua = id_map[a], ub = id_map[b];
                auto [la,loa] = coords[a];
                auto [lb,lob] = coords[b];
                float d = haversine(la, loa, lb, lob);
                g.add_undirected_edge(ua, ub, d);
            }
        }
    }

    // start = first node, goal = last node
    if (!id_map.empty()) {
        res.start = id_map.begin()->second;
        long long max_id = id_map.begin()->first;
    for (auto& kv : id_map) if (kv.first > max_id) max_id = kv.first;
    res.goal = id_map[max_id];
    }

    std::cout << "[osm] Parsed " << res.node_count << " nodes, "
              << res.way_count << " ways.\n";
    return res;
}
