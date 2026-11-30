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
#include "ns3/wifi-module.h"
#include "mobility_methods.h"    
#include "ns3/geographic-positions.h"
#include "ns3/leo-orbit-node-helper.h"
#include <fstream>
#include <sstream>
#include <string>

using namespace ns3;

NS_LOG_COMPONENT_DEFINE("BCFerriesSim");

void TrackServingSat(NodeContainer sats, Ptr<MobilityModel> ferry, Ptr<MobilityModel> relay)
{
    Vector f = ferry->GetPosition();
    double best = 1e18;
    Vector bestPos;
    uint32_t bestIdx = 0;
    for (uint32_t i = 0; i < sats.GetN(); ++i)
    {
        Vector s = sats.Get(i)->GetObject<MobilityModel>()->GetPosition();
        double d = CalculateDistance(f, s);
        if (d < best) { best = d; bestPos = s; bestIdx = i; }
    }
    relay->SetPosition(bestPos); // this is where we update the position of the satellites
    // ECEF (metres) -> lat/lon (deg) + altitude (m)
    Vector geo = GeographicPositions::CartesianToGeographicCoordinates(
        bestPos, GeographicPositions::WGS84);
    
    // print satellite location
    NS_LOG_UNCOND("t=" << Simulator::Now().GetSeconds() << " s"
                  << " | sat #" << bestIdx
                  << " | ecef(m) " << bestPos.x << ", " << bestPos.y << ", " << bestPos.z
                  << " | lat/lon " << geo.x << ", " << geo.y
                  << " | alt " << geo.z / 1000.0 << " km"
                  << " | dist to ferry " << best / 1000.0 << " km");

    Simulator::Schedule(Seconds(1), &TrackServingSat, sats, ferry, relay);
}

void
ServerConnectionEstablished(Ptr<const ThreeGppHttpServer>, Ptr<Socket>)
{
    NS_LOG_INFO("Client has established a connection to the server.");
}

void
MainObjectGenerated(uint32_t size)
{
    NS_LOG_INFO("Server generated a main object of " << size << " bytes.");
}

void
EmbeddedObjectGenerated(uint32_t size)
{
    NS_LOG_INFO("Server generated an embedded object of " << size << " bytes.");
}

void
ServerTx(Ptr<const Packet> packet)
{
    NS_LOG_INFO("Server sent a packet of " << packet->GetSize() << " bytes.");
}

void
ClientRx(Ptr<const Packet> packet, const Address& address)
{
    NS_LOG_INFO("Client received a packet of " << packet->GetSize() << " bytes from " << address);
}

void
ClientMainObjectReceived(Ptr<const ThreeGppHttpClient>, Ptr<const Packet> packet)
{
    Ptr<Packet> p = packet->Copy();
    ThreeGppHttpHeader header;
    p->RemoveHeader(header);
    if (header.GetContentLength() == p->GetSize() &&
        header.GetContentType() == ThreeGppHttpHeader::MAIN_OBJECT)
    {
        NS_LOG_INFO("Client has successfully received a main object of " << p->GetSize()
                                                                         << " bytes.");
    }
    else
    {
        NS_LOG_INFO("Client failed to parse a main object. ");
    }
}

void
ClientEmbeddedObjectReceived(Ptr<const ThreeGppHttpClient>, Ptr<const Packet> packet)
{
    Ptr<Packet> p = packet->Copy();
    ThreeGppHttpHeader header;
    p->RemoveHeader(header);
    if (header.GetContentLength() == p->GetSize() &&
        header.GetContentType() == ThreeGppHttpHeader::EMBEDDED_OBJECT)
    {
        NS_LOG_INFO("Client has successfully received an embedded object of " << p->GetSize()
                                                                              << " bytes.");
    }
    else
    {
        NS_LOG_INFO("Client failed to parse an embedded object. ");
    }
}

void
ClientPageReceived(Ptr<const ThreeGppHttpClient> client,
                   const Time& time,
                   uint32_t numObjects,
                   uint32_t numBytes)
{
    NS_LOG_INFO("Client " << client << " has received a page that took " << time.As(Time::MS)
                          << " ms to load with " << numObjects << " objects and " << numBytes
                          << " bytes.");
}

void StratifyNodes(const double* fractions, int nGroups,
                   const NodeContainer& all, NodeContainer* out)
{
    uint32_t start = 0;
    double sum = 0;
    for (int g = 0; g < nGroups; ++g)
    {
        sum += fractions[g];
        uint32_t end = sum * all.GetN() + 0.5;
        for (uint32_t i = start; i < end; ++i)
        {
            out[g].Add(all.Get(i));
        }
        start = end;
    }
}

int
main(int argc, char* argv[])
{
    std::string CSV_FILE_PATH = "scratch/ferry/van_to_vic.csv";
    int n = 10; // amount of user devices
    std::string TRACE_CSV_FILE_PATH = "scratch/ferry/backhaul_trace_BCFIOS.csv"; // path to the trace csv lives in processing folder on the repo
    double streamingRatio = 0.5; // percent of users that are streaming video content
    double browsingRatio = 0.4; // percent of users that are performing browsing/"light" network usage
    double notUsingRatio = 0.1; // percent of users with devices that are not using the Internet at any given time
    double internetUserTypePercentages[3] = { streamingRatio, browsingRatio, notUsingRatio };
    
    Time::SetResolution(Time::NS);

    CommandLine cmd(__FILE__);
    cmd.Parse(argc, argv);

    LogComponentEnable("UdpEchoClientApplication", LOG_LEVEL_INFO);
    LogComponentEnable("UdpEchoServerApplication", LOG_LEVEL_INFO);
    LogComponentEnable("BCFerriesSim", (LogLevel)(LOG_PREFIX_FUNC | LOG_PREFIX_NODE | LOG_PREFIX_TIME | LOG_LEVEL_ALL));
    LogComponentEnable("TgaxVideoTraffic", (LogLevel)(LOG_PREFIX_FUNC | LOG_PREFIX_NODE | LOG_PREFIX_TIME | LOG_LEVEL_INFO));
    LogComponentEnable("PacketSink", (LogLevel)(LOG_PREFIX_FUNC | LOG_PREFIX_NODE | LOG_PREFIX_TIME | LOG_LEVEL_INFO));
    LogComponentEnable("ThreeGppHttpClient", (LogLevel)(LOG_PREFIX_FUNC | LOG_PREFIX_NODE | LOG_PREFIX_TIME | LOG_LEVEL_ALL));
    LogComponentEnable("ThreeGppHttpServer", (LogLevel)(LOG_PREFIX_FUNC | LOG_PREFIX_NODE | LOG_PREFIX_TIME | LOG_LEVEL_ALL));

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

    
    LeoOrbitNodeHelper orbit(Seconds(0)); // container of LEO nodes with LEO positions
    NodeContainer sats = orbit.CreateNodesAndInstallMobility(LeoOrbitalShell(550, 53, 72, 22)); // Create satellite nodes and install orbital mobility
    // latitude in km (550), inclination in degrees (53), number of orbital planes (72), satellites per plane (22)

    NodeContainer staNode, apNode, serverNode, groundStationNode;
    staNode.Create(n); // container of (multiple) user nodes

    NodeContainer groups[3]; 
    StratifyNodes(internetUserTypePercentages, 3, staNode, groups);

    apNode.Create(1); // represents on-board access point (AP)
    serverNode.Create(1); // represents a satellite
    groundStationNode.Create(1); // represents a Starlink/LEO ground station
    
    // fixed spots on the boat, relative to the boat's center.
    // list allocator hands them out in install order: router first, then user
    Ptr<ListPositionAllocator> onFerry = CreateObject<ListPositionAllocator>();
    onFerry->Add(Vector(0, 0, 3));   // router/dish up on the cabin roof (vibes, do we even want this) (realistically there would be multiple routers, on different floors of the ferry?)
    onFerry->Add(Vector(4, 0, 1));   // user 4 m away on deck (this is also vibes)

    GroupMobilityHelper ferryMobility;
    ferryMobility.SetReferenceMobilityModel(fM);
    ferryMobility.SetMemberPositionAllocator(onFerry);
    ferryMobility.SetMemberMobilityModel("ns3::ConstantPositionMobilityModel"); // no moving around on deck

    ferryMobility.Install(apNode);    // first allocator entry
    ferryMobility.Install(staNode);   // second entry

    // satellite mobility:
    MobilityHelper mh;
    mh.SetMobilityModel("ns3::ConstantPositionMobilityModel"); // constant, but we update the constant position as we go
    mh.Install(serverNode);
    Ptr<MobilityModel> relay = serverNode.Get(0)->GetObject<MobilityModel>();

    Simulator::ScheduleNow(&TrackServingSat, sats, fM, relay); // how the position of the satellite is updated 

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
    

    // Network usage assumptions:
    // # of people on board ferry: QoNW capacity: 1,332, Spirits capacity: 2,100, so range of 1 (theoretical) - 2,100 with a rough rough avg of 1,715 [citation]
    // (vehicle capacity utilization 2025 FY T-SB: 81.7%) [citation]
    // % consistent Internet users: >90% of people
    // Of users, split of usage type/level: more than 50% of plane passengers (all passengers!) use the provided wi-fi service to stream video [citation 2022] ; let's say this includes short-form video
    // let's say that 40% of passengers will be doing light browsing (email/internet)

    // Video streaming simulation set-up:

    // Configure video application with BV3 (6 Mbps) profile
    ApplicationHelper sourceHelper(TgaxVideoTraffic::GetTypeId());
    sourceHelper.SetAttribute("Protocol", TypeIdValue(UdpSocketFactory::GetTypeId()));
    sourceHelper.SetAttribute("Remote", AddressValue(InetSocketAddress(Ipv4Address("10.0.0.2"), 5000)));
    sourceHelper.SetAttribute("TrafficModelClassIdentifier", StringValue("BV3"));

    // source: server part of video
    auto sourceApps = sourceHelper.Install(groundStationNode.Get(0));
    sourceApps.Start(Seconds(1.0));
    sourceApps.Stop(Seconds(900));

    // receiver: client part of video
    PacketSinkHelper sinkHelper("ns3::UdpSocketFactory", InetSocketAddress(gnIf.GetAddress(1), 5000));
    auto sinkApps = sinkHelper.Install(groups[1]); // group of users delegated to watching videos
    sinkApps.Start(Seconds(3.0));
    sinkApps.Stop(Seconds(900));

    // HTTP: web browsing traffic simulation:
    // note: both server and client need to share the same address

    // Create HTTP server helper
    ThreeGppHttpServerHelper serverHelper(gnIf.GetAddress(1)); // recall that index 1 represents the ground side

    // Install HTTP server
    ApplicationContainer serverApps = serverHelper.Install(groundStationNode.Get(0));
    Ptr<ThreeGppHttpServer> httpServer = serverApps.Get(0)->GetObject<ThreeGppHttpServer>();

    // Example of connecting to the trace sources
    httpServer->TraceConnectWithoutContext("ConnectionEstablished",
                                           MakeCallback(&ServerConnectionEstablished));
    httpServer->TraceConnectWithoutContext("MainObject", MakeCallback(&MainObjectGenerated));
    httpServer->TraceConnectWithoutContext("EmbeddedObject",
                                           MakeCallback(&EmbeddedObjectGenerated));
    httpServer->TraceConnectWithoutContext("Tx", MakeCallback(&ServerTx));

    // Setup HTTP variables for the server
    PointerValue varPtr;
    httpServer->GetAttribute("Variables", varPtr);
    Ptr<ThreeGppHttpVariables> httpVariables = varPtr.Get<ThreeGppHttpVariables>();
    httpVariables->SetMainObjectSizeMean(102400);  // 100kB
    httpVariables->SetMainObjectSizeStdDev(40960); // 40kB

    // Create HTTP client helper
    ThreeGppHttpClientHelper clientHelper(gnIf.GetAddress(1));

    // Install HTTP client
    ApplicationContainer clientApps = clientHelper.Install(groups[0]); //group of users delegated to web browsing
    Ptr<ThreeGppHttpClient> httpClient = clientApps.Get(0)->GetObject<ThreeGppHttpClient>();

    // Example of connecting to the trace sources
    httpClient->TraceConnectWithoutContext("RxMainObject", MakeCallback(&ClientMainObjectReceived));
    httpClient->TraceConnectWithoutContext("RxEmbeddedObject",
                                           MakeCallback(&ClientEmbeddedObjectReceived));
    httpClient->TraceConnectWithoutContext("Rx", MakeCallback(&ClientRx));
    httpClient->TraceConnectWithoutContext("RxPage", MakeCallback(&ClientPageReceived));

    // Stop browsing after given amount of seconds
    clientApps.Start(Seconds(3));    // wait for wifi association, any earlier packets get dropped
    clientApps.Stop(Seconds(800));

    Simulator::Stop(Seconds(800));

    Simulator::Run();
    Simulator::Destroy();


    return 0;
}