/*
 * SPDX-License-Identifier: GPL-2.0-only
 */

#include "ns3/applications-module.h"
#include "ns3/core-module.h"
#include "ns3/internet-module.h"
#include "ns3/network-module.h"
#include "ns3/point-to-point-module.h"
#include "ns3/mobility-module.h"
#include "ns3/waypoint-mobility-model.h"
#include "ns3/flow-monitor-module.h"   // FlowMonitor (throughput/delay/jitter/loss)
#include "ns3/wifi-module.h"           // WifiHelper, WifiMacHelper, YansWifi*, Ssid
#include "mobility_methods.h"    
#include "ns3/geographic-positions.h"
#include <fstream>
#include <sstream>
#include <string>

using namespace ns3;

NS_LOG_COMPONENT_DEFINE("TestSimulator");

int
main(int argc, char* argv[])
{
    std::string CSV_FILE_PATH = "scratch/ferry/van_to_vic.csv";
    int n = 1; // amount of user devices
    std::string TRACE_CSV_FILE_PATH = "scratch/ferry/backhaul_trace_BCFIOS.csv" // path to the trace csv lives in processing folder on the repo

    Time::SetResolution(Time::NS);


    CommandLine cmd(__FILE__);
    cmd.Parse(argc, argv);

    LogComponentEnable("UdpEchoClientApplication", LOG_LEVEL_INFO);
    LogComponentEnable("UdpEchoServerApplication", LOG_LEVEL_INFO);

    NodeContainer ferry;
    ferry.Create(1); // Create ferry node

    // Install mobility on the ferry node.
    MobilityHelper mobility;
    mobility.SetMobilityModel(
        "ns3::WaypointMobilityModel");

    mobility.Install(ferry.Get(0));

    // Retrieve the installed model.
    Ptr<WaypointMobilityModel> fM =
        ferry.Get(0)->GetObject<WaypointMobilityModel>();

    // Load actual GPS coordinates.
    LoadFerryWaypoints(
        fM,
        CSV_FILE_PATH);

        // Check the ferry position at different simulation times.
    Simulator::Schedule(
        Seconds(0),
        &PrintFerryPosition,
        ferry.Get(0));

    Simulator::Schedule(
        Seconds(60),
        &PrintFerryPosition,
        ferry.Get(0));

    Simulator::Schedule(
        Seconds(300),
        &PrintFerryPosition,
        ferry.Get(0));

    Simulator::Schedule(
        Seconds(600),
        &PrintFerryPosition,
        ferry.Get(0));

    NodeContainer staNode, apNode, serverNode, groundStationNode;
    staNode.Create(n); // container of (multiple) user nodes
    apNode.Create(1); // represents on-board access point (AP)
    serverNode.Create(1); // represents a satellite
    groundStationNode.Create(1); // represents a Starlink/LEO ground station

    // fixed spots on the boat, relative to the boat's center.
    // list allocator hands them out in install order: router first, then user
    Ptr<ListPositionAllocator> onFerry = CreateObject<ListPositionAllocator>();
    onFerry->Add(Vector(0, 0, 3));   // router/dish up on the cabin roof (vibes, do we even want this)
    onFerry->Add(Vector(4, 0, 1));   // user 4 m away on deck (this is also vibes)

    GroupMobilityHelper ferryMobility;
    ferryMobility.SetReferenceMobilityModel(fM);
    ferryMobility.SetMemberPositionAllocator(onFerry);
    ferryMobility.SetMemberMobilityModel("ns3::ConstantPositionMobilityModel"); // no moving around on deck

    ferryMobility.Install(apNode);    // first allocator entry
    ferryMobility.Install(staNode);   // second entry
    // serverNode: insert satellite mobility here?

    // groundStation mobility: constant position in Seattle
    // lat, lon in degrees, altitude in metres, returns ECEF x,y,z in metres
    Vector seattle = GeographicPositions::GeographicToCartesianCoordinates(
        47.6062, -122.3321, 50.0, GeographicPositions::WGS84);

    MobilityHelper gsMobility;
    gsMobility.SetMobilityModel("ns3::ConstantPositionMobilityModel");
    gsMobility.Install(groundStationNode);                       
    groundStationNode.Get(0)->GetObject<MobilityModel>()->SetPosition(seattle);

    // Check the ferry position at different simulation times.
    Simulator::Schedule(
        Seconds(0),
        &PrintFerryPosition,
        apNode.Get(0));

    Simulator::Schedule(
        Seconds(60),
        &PrintFerryPosition,
        apNode.Get(0));

    Simulator::Schedule(
        Seconds(300),
        &PrintFerryPosition,
        apNode.Get(0));

    Simulator::Schedule(
        Seconds(600),
        &PrintFerryPosition,
        apNode.Get(0));

    // segment 1: wifi (user device <-> router)
    WifiHelper wifi;
    wifi.SetStandard(WIFI_STANDARD_80211ac);
    YansWifiChannelHelper chan = YansWifiChannelHelper::Default();
    YansWifiPhyHelper phy;
    phy.SetChannel(chan.Create());
    Ssid ssid("home");
    WifiMacHelper mac;
    mac.SetType("ns3::StaWifiMac", "Ssid", SsidValue(ssid));
    NetDeviceContainer staDev = wifi.Install(phy, mac, staNode);
    mac.SetType("ns3::ApWifiMac", "Ssid", SsidValue(ssid));
    NetDeviceContainer apWifiDev = wifi.Install(phy, mac, apNode);

    // segment 2: "satellite" (router <-> server)
    // this is a vibes-based satellite (for now)
    // this should be the main bottleneck between all the links
    PointToPointHelper sat;
    sat.SetDeviceAttribute("DataRate", StringValue("100Mbps"));
    sat.SetChannelAttribute("Delay", StringValue("100ms")); //latency between router and satellite
    NetDeviceContainer satDevs = sat.Install(apNode.Get(0), serverNode.Get(0)); //since apNode and serverNode are containers of 1 node, index into the container and grab the nodes, then connect them with a channel

    // pointers reference the existing devices in satDevs
    // backhaul links constrain the network based on the measured throughput traces and update with simulation time
    Ptr<PointToPointNetDevice> apBackhaulDevice = DynamicCast<PointToPointNetDevice>(satDevs.Get(0)); // the backhaul interface attached to the onboard AP
    Ptr<PointToPointNetDevice> serverDevice = DynamicCast<PointToPointNetDevice>(satDevs.Get(1)); // the backhaul interface attached to the remote server

    // load measured backhaul throughput traces and schedule DataRate updates on the backhaul devices throughout the simulation
    LoadBackhaulTrace(
    TRACE_CSV_FILE_PATH,
    apBackhaulDevice,
    serverDevice
    );

    // segment 3: groundnode to satellite link
    PointToPointHelper gn;
    gn.SetDeviceAttribute("DataRate", StringValue("100Mbps"));
    gn.SetChannelAttribute("Delay", StringValue("10ms")); //latency between satellite and groundnode
    NetDeviceContainer gnDevs = gn.Install(serverNode.Get(0), groundStationNode.Get(0)); //since apNode and serverNode are containers of 1 node, index into the container and grab the nodes, then connect them with a channel

    // stack + three subnets, one per link
    InternetStackHelper stack;
    stack.Install(staNode); stack.Install(apNode); stack.Install(serverNode); stack.Install(groundStationNode);

    Ipv4AddressHelper addr;
    
    addr.SetBase("10.1.1.0", "255.255.255.0"); // subnet for the user devices and router; room for 256 addresses
    Ipv4InterfaceContainer staIf = addr.Assign(staDev); // assign to user devices
    addr.Assign(apWifiDev); // assign next free address in same subnet to router (-1 address)

    addr.SetBase("10.1.2.0", "255.255.255.0"); // start a new subnet
    Ipv4InterfaceContainer srvIf = addr.Assign(satDevs); // assign to router and satellite

    addr.SetBase("10.1.3.0", "255.255.255.0"); // third subnet for the satellite <-> ground link
    Ipv4InterfaceContainer gnIf = addr.Assign(gnDevs); // index 0 = satellite side, index 1 = ground side

    Ipv4GlobalRoutingHelper::PopulateRoutingTables();   // lets the AP forward between subnets

    // ---------- server ----------
    // echo server listens on udp port 9 and sends back whatever it receives
    UdpEchoServerHelper echoServer(9);

    // install on the "internet" node (the far side of the satellite link)
    ApplicationContainer serverApps = echoServer.Install(groundStationNode.Get(0));
    serverApps.Start(Seconds(1));
    serverApps.Stop(Seconds(20));

    // ---------- client ----------
    // target = ground's ip on the 10.1.3.x subnet (index 1 = ground end of the p2p link,
    // index 0 would be the satellite's side), port 9 to match the server
    UdpEchoClientHelper echoClient(gnIf.GetAddress(1), 9);
    echoClient.SetAttribute("MaxPackets", UintegerValue(10));   // total packets to send
    echoClient.SetAttribute("Interval", TimeValue(Seconds(1))); // gap between packets
    echoClient.SetAttribute("PacketSize", UintegerValue(1024)); // payload bytes per packet

    // install on the wifi station
    ApplicationContainer clientApps = echoClient.Install(staNode);
    clientApps.Start(Seconds(3));    // wait for wifi association, any earlier packets get dropped
    clientApps.Stop(Seconds(900));

    Simulator::Stop(Seconds(800));
    Simulator::Run();
    Simulator::Destroy();


    return 0;
}
