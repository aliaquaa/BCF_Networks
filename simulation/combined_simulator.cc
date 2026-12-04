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
#include "http_traffic_logging.h"   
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

    // sat log info to csv - not currently being used for plots, but could be mapped?
    satelliteLog << Simulator::Now().GetSeconds() << "," // log satellite positions into csv
        << bestIdx << ","
        << bestPos.x << ","
        << bestPos.y << ","
        << bestPos.z << ","
        << geo.x << ","
        << geo.y << ","
        << geo.z / 1000.0 << ","
        << best / 1000.0 << "\n";

    Simulator::Schedule(Seconds(1), &TrackServingSat, sats, ferry, relay);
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

// define csv output for logs
void create_csv_logs(){
    satelliteLog.open("scratch/ferry/serving_satellite.csv");
    embeddedObjectGeneratedLog.open("scratch/ferry/http_embedded_objects_generated.csv");
    serverTxLog.open("scratch/ferry/http_server_tx.csv");
    clientRxLog.open("scratch/ferry/http_client_rx.csv");
    mainObjectRxLog.open("scratch/ferry/http_main_object_rx.csv");
    embeddedObjectRxLog.open("scratch/ferry/http_embedded_object_rx.csv");
    pageReceivedLog.open("scratch/ferry/http_page_received.csv");

    satelliteLog << "time_s,satellite_index,"
                << "ecef_x_m,ecef_y_m,ecef_z_m,"
                << "latitude,longitude,altitude_km,"
                << "distance_to_ferry_km\n";

    embeddedObjectGeneratedLog << "time_s,size_bytes\n";

    serverTxLog << "time_s,packet_size_bytes\n";

    clientRxLog << "time_s,packet_size_bytes,source_address\n";

    mainObjectRxLog << "time_s,size_bytes\n";

    embeddedObjectRxLog << "time_s,size_bytes\n";

    pageReceivedLog << "simulation_time_s,page_load_ms,num_objects,num_bytes\n";
}

int
main(int argc, char* argv[])
{
    create_csv_logs();
    std::string CSV_FILE_PATH = "scratch/ferry/van_to_vic.csv";
    int n = 500; // amount of user devices
    int simulation_time = 800; // in seconds
    constexpr uint32_t nAps = 10; // number of on-board access points;
    std::string TRACE_CSV_FILE_PATH = "scratch/ferry/backhaul_trace_BCFIOS.csv"; // path to the trace csv lives in processing folder on the repo
    double streamingRatio = 0.0; // percent of users that are streaming video content
    double browsingRatio = 0.9; // percent of users that are performing browsing/"light" network usage
    double notUsingRatio = 0.1; // percent of users with devices that are not using the Internet at any given time
    double internetUserTypePercentages[3] = { streamingRatio, browsingRatio, notUsingRatio };
    
    Time::SetResolution(Time::NS);

    CommandLine cmd(__FILE__);
    cmd.Parse(argc, argv);

    LogComponentEnable("UdpEchoClientApplication", LOG_LEVEL_INFO);
    LogComponentEnable("UdpEchoServerApplication", LOG_LEVEL_INFO);
    LogComponentEnable("BCFerriesSim", (LogLevel)(LOG_PREFIX_FUNC | LOG_PREFIX_NODE | LOG_PREFIX_TIME | LOG_LEVEL_ALL));

    // per-packet / per-event logging
    // LogComponentEnable("TgaxVideoTraffic", (LogLevel)(LOG_PREFIX_FUNC | LOG_PREFIX_NODE | LOG_PREFIX_TIME | LOG_LEVEL_INFO));
    // LogComponentEnable("PacketSink", (LogLevel)(LOG_PREFIX_FUNC | LOG_PREFIX_NODE | LOG_PREFIX_TIME | LOG_LEVEL_INFO));
    // LogComponentEnable("ThreeGppHttpClient", (LogLevel)(LOG_PREFIX_FUNC | LOG_PREFIX_NODE | LOG_PREFIX_TIME | LOG_LEVEL_ALL));
    // LogComponentEnable("ThreeGppHttpServer", (LogLevel)(LOG_PREFIX_FUNC | LOG_PREFIX_NODE | LOG_PREFIX_TIME | LOG_LEVEL_ALL));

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

    // hand users to APs round-robin (user i -> AP i % nAps)
    NodeContainer apUsers[nAps];
    for (int i = 0; i < n; ++i) {
        apUsers[i % nAps].Add(staNode.Get(i));
    }

    NodeContainer groups[3]; 
    StratifyNodes(internetUserTypePercentages, 3, staNode, groups);

    apNode.Create(nAps); // now one AP per slice of users
    NodeContainer coreNode; // core router: connects to every AP, and to satellite
    coreNode.Create(1);
    serverNode.Create(1); // represents a satellite
    groundStationNode.Create(1); // represents a Starlink/LEO ground station
    
    // fixed spots on the boat, relative to the boat's center.
    // list allocator hands them out in install order: router first, then user
    Ptr<ListPositionAllocator> onFerry = CreateObject<ListPositionAllocator>();
    onFerry->Add(Vector(0, 0, 3));   // one router (mostly for example)
    onFerry->Add(Vector(4, 0, 1));   // user 4 m away on deck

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

    // each AP gets its own channel + SSID
    NetDeviceContainer staDev[nAps], apWifiDev[nAps];   //one container per AP
    for (uint32_t a = 0; a < nAps; ++a)
    {
        YansWifiChannelHelper chan = YansWifiChannelHelper::Default();   //own channel for this AP
        YansWifiPhyHelper phy;
        phy.SetChannel(chan.Create());
        Ssid ssid("ferry-ap" + std::to_string(a));       // own SSID for this AP
        WifiMacHelper mac;
        mac.SetType("ns3::StaWifiMac", "Ssid", SsidValue(ssid));
        staDev[a] = wifi.Install(phy, mac, apUsers[a]);  //only this AP's users
        mac.SetType("ns3::ApWifiMac", "Ssid", SsidValue(ssid));
        apWifiDev[a] = wifi.Install(phy, mac, apNode.Get(a));
    }

    // segment 2: "satellite" (router <-> server)
    // this is a vibes-based satellite (for now)
    // this should be the main bottleneck between all the links
    PointToPointHelper sat;
    sat.SetDeviceAttribute("DataRate", StringValue("100Mbps")); // this is temporary and is overwritten later
    sat.SetChannelAttribute("Delay", StringValue("40ms")); // latency between router and satellite; 40ms is rough average from starlink ping data
    NetDeviceContainer satDevs = sat.Install(coreNode.Get(0), serverNode.Get(0)); // the satellite link starts at core router

    // pointers reference the existing devices in satDevs
    // backhaul links constrain the network based on the measured throughput traces and update with simulation time
    Ptr<PointToPointNetDevice> apBackhaulDevice = DynamicCast<PointToPointNetDevice>(satDevs.Get(0)); // the backhaul interface attached to the onboard AP
    Ptr<PointToPointNetDevice> serverDevice = DynamicCast<PointToPointNetDevice>(satDevs.Get(1)); // the backhaul interface attached to the remote server

    Ptr<PointToPointChannel> backhaulChannel = DynamicCast<PointToPointChannel>(apBackhaulDevice->GetChannel()); // channel whos latency will be changed over time

    // load measured backhaul throughput traces and schedule DataRate updates on the backhaul devices throughout the simulation
    LoadBackhaulTrace(
    TRACE_CSV_FILE_PATH,
    apBackhaulDevice,
    serverDevice,
    backhaulChannel
    );

    // segment 3: groundnode to satellite link
    PointToPointHelper gn;
    gn.SetDeviceAttribute("DataRate", StringValue("100Mbps"));
    gn.SetChannelAttribute("Delay", StringValue("10ms")); //latency between satellite and groundnode
    NetDeviceContainer gnDevs = gn.Install(serverNode.Get(0), groundStationNode.Get(0)); //since apNode and serverNode are containers of 1 node, index into the container and grab the nodes, then connect them with a channel

    // each AP to the core router over LAN
    PointToPointHelper lan;                                      
    lan.SetDeviceAttribute("DataRate", StringValue("10Gbps"));    
    lan.SetChannelAttribute("Delay", StringValue("50us"));      
    NetDeviceContainer lanDev[nAps];                          

    for (uint32_t a = 0; a < nAps; ++a) { 
        lanDev[a] = lan.Install(apNode.Get(a), coreNode.Get(0)); 
    }

    // stack + three subnets, one per link
    InternetStackHelper stack;
    stack.Install(staNode); stack.Install(apNode); stack.Install(serverNode); stack.Install(groundStationNode);
    stack.Install(coreNode);

    Ipv4AddressHelper addr;
    
    // one /24 per AP for its users + the AP (10.10.1.0, 10.10.2.0, ...) and one /24 per AP<->core link (10.20.1.0, ...)
    for (uint32_t a = 0; a < nAps; ++a)
    {
        std::ostringstream wifiNet, lanNet;
        wifiNet << "10.10." << a + 1 << ".0";
        lanNet << "10.20." << a + 1 << ".0";
        addr.SetBase(wifiNet.str().c_str(), "255.255.255.0");
        addr.Assign(staDev[a]);                                                       // this AP's users
        addr.Assign(apWifiDev[a]);                                                    // the AP
        addr.SetBase(lanNet.str().c_str(), "255.255.255.0");                          
        addr.Assign(lanDev[a]);                                                       // AP <-> core link
    }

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

    // sources:
    for (uint32_t i = 0; i < groups[0].GetN(); ++i)
    {
        Ipv4Address userIp = groups[0].Get(i)->GetObject<Ipv4>()->GetAddress(1, 0).GetLocal(); // interface 1 = wifi
        ApplicationHelper sourceHelper(TgaxVideoTraffic::GetTypeId());
        sourceHelper.SetAttribute("Protocol", TypeIdValue(UdpSocketFactory::GetTypeId()));
        sourceHelper.SetAttribute("Remote", AddressValue(InetSocketAddress(userIp, 5000)));

        sourceHelper.SetAttribute("TrafficModelClassIdentifier", StringValue("Custom"));
        sourceHelper.SetAttribute("CustomVideoBitRate", DataRateValue(DataRate("500Kbps")));
        sourceHelper.SetAttribute("CustomFrameSizeScale", DoubleValue(3475.0 * 0.5)); 

        auto sourceApps = sourceHelper.Install(groundStationNode.Get(0));
        sourceApps.Start(Seconds(5.0 + 30.0 * i / groups[0].GetN()));   // staggered starts
        sourceApps.Stop(Seconds(simulation_time));
    }

    // receivers: bound to "any address" on the user itself
    
    PacketSinkHelper sinkHelper("ns3::UdpSocketFactory", InetSocketAddress(Ipv4Address::GetAny(), 5000));
    auto sinkApps = sinkHelper.Install(groups[0]);
    sinkApps.Start(Seconds(15.0));
    sinkApps.Stop(Seconds(simulation_time));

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
    ApplicationContainer clientApps = clientHelper.Install(groups[1]); //group of users delegated to web browsing
    for (uint32_t i = 0; i < clientApps.GetN(); ++i)
    {
        Ptr<ThreeGppHttpClient> c = clientApps.Get(i)->GetObject<ThreeGppHttpClient>();
        c->TraceConnectWithoutContext("RxMainObject", MakeCallback(&ClientMainObjectReceived));
        c->TraceConnectWithoutContext("RxEmbeddedObject", MakeCallback(&ClientEmbeddedObjectReceived));
        c->TraceConnectWithoutContext("Rx", MakeCallback(&ClientRx));
        c->TraceConnectWithoutContext("RxPage", MakeCallback(&ClientPageReceived));
    }

    for (uint32_t i = 0; i < clientApps.GetN(); ++i)
    {
        PointerValue v;
        clientApps.Get(i)->GetObject<ThreeGppHttpClient>()->GetAttribute("Variables", v);
        v.Get<ThreeGppHttpVariables>()->SetReadingTimeMean(Seconds(30));  
    }

    clientApps.Start(Seconds(10));
    clientApps.Stop(Seconds(simulation_time));

    Simulator::Stop(Seconds(simulation_time));

    Simulator::Run();
    satelliteLog.close();
    embeddedObjectGeneratedLog.close();
    serverTxLog.close();
    clientRxLog.close();
    mainObjectRxLog.close();
    embeddedObjectRxLog.close();
    pageReceivedLog.close();
    Simulator::Destroy();


    return 0;
}