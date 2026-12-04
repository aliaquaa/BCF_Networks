#ifndef FERRY_MOBILITY_H
#define FERRY_MOBILITY_H

#include "ns3/mobility-module.h"
#include "ns3/network-module.h"
#include "ns3/waypoint-mobility-model.h"

#include <string>

/**
 * Load GPS waypoints from a CSV file into a WaypointMobilityModel.
 * Expected columns: time,x,y,z,segment (one header row is skipped).
 */
void LoadFerryWaypoints(ns3::Ptr<ns3::WaypointMobilityModel> mobility,
                        const std::string& filename);

/**
 * Log the current simulation time and position of a node.
 */
void PrintFerryPosition(ns3::Ptr<ns3::Node> node);

/**
 * Load the backhaul throughput traces from a CSV file and schedule
 * data-rate updates on the router and server devices.
 **/
void LoadBackhaulTrace(const std::string& filename,
                       ns3::Ptr<ns3::PointToPointNetDevice> routerDevice,
                       ns3::Ptr<ns3::PointToPointNetDevice> serverDevice,
                       ns3::Ptr<ns3::PointToPointChannel> channel);


#endif // FERRY_MOBILITY_H