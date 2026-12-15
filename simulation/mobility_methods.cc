#include "ns3/applications-module.h"
#include "ns3/core-module.h"
#include "ns3/internet-module.h"
#include "ns3/network-module.h"
#include "ns3/point-to-point-module.h"
#include "ns3/mobility-module.h"
#include "ns3/waypoint-mobility-model.h"
#include "ns3/mobility-module.h"
#include <fstream>
#include <sstream>
#include <string>

using namespace ns3;

void
LoadFerryWaypoints(
    Ptr<WaypointMobilityModel> mobility,
    const std::string& filename)
{
    std::ifstream file(filename);

    if (!file.is_open())
    {
        NS_FATAL_ERROR("Could not open GPS file: " << filename);
    }

    std::string line;

    // Skip the CSV header.
    std::getline(file, line);

    while (std::getline(file, line))
    {
        std::stringstream ss(line);

        double time;
        double x;
        double y;
        double z;
        int segment;

        char comma;

        // Read CSV columns.
        if (!(ss >> time >> comma
                 >> x >> comma
                 >> y >> comma
                 >> z >> comma
                 >> segment))
        {
            continue;
        }

        // Add the GPS position as an ns-3 waypoint.
        mobility->AddWaypoint(
            Waypoint(
                Seconds(time),
                Vector(x, y, z)
            )
        );
    }

    file.close();
}


void
PrintFerryPosition(Ptr<Node> node)
{
    Ptr<MobilityModel> model =
        node->GetObject<MobilityModel>();

    Vector position = model->GetPosition();

    NS_LOG_UNCOND(
        "Time: " << Simulator::Now().GetSeconds()
        << " s | Position: "
        << position.x << ", "
        << position.y << ", "
        << position.z
    );
}

// the CSV is expected to contain time, direction and throughput columns
// each measurement is scheduled as an ns-3 simulation event so that the link DataRate changes at the corresponding simulation time
// NOTE: the first trace doesn't begin until time 1248 in the track
void LoadBackhaulTrace(
    const std::string& filename,
    Ptr<PointToPointNetDevice> routerDevice,
    Ptr<PointToPointNetDevice> serverDevice,
    Ptr<PointToPointChannel> channel)
{
    std::ifstream file(filename);

    if (!file.is_open())
    {
        std::cerr << "Could not open backhaul trace: "
                  << filename << std::endl;
        return;
    }

    std::string line;

    // Skip CSV header
    std::getline(file, line);

    while (std::getline(file, line))
    {
        std::stringstream ss(line);

        std::string timeStr;
        std::string direction;
        std::string throughputStr;
        std::string latencyStr;

        // Read CSV columns
        std::getline(ss, timeStr, ',');
        std::getline(ss, direction, ',');
        std::getline(ss, throughputStr, ',');
        std::getline(ss, latencyStr, ',');

        // Time is required for scheduling
        if (timeStr.empty())
        {
            continue;
        }

        double timeSeconds = std::stod(timeStr);

        // ----------------------------------
        // LATENCY UPDATE
        // Independent of throughput
        // ----------------------------------

        if (!latencyStr.empty())
        {
            double latencyMs = std::stod(latencyStr);

            Time delay = MilliSeconds(latencyMs);

            Simulator::Schedule(
                Seconds(timeSeconds),
                [channel, delay]()
                {
                    channel->SetAttribute(
                        "Delay",
                        TimeValue(delay)
                    );

                    std::cout << "[Latency Update] "
                              << Simulator::Now().GetSeconds()
                              << " s | Delay = "
                              << delay.GetMilliSeconds()
                              << " ms"
                              << std::endl;
                });
        }

        // ----------------------------------
        // THROUGHPUT UPDATE
        // Independent of latency
        // ----------------------------------

        if (!throughputStr.empty() && !direction.empty())
        {
            double throughputMbps = std::stod(throughputStr);

            // Convert Mbps to bits per second
            uint64_t rateBps =
                static_cast<uint64_t>(throughputMbps * 1e6);

            DataRate rate(rateBps);

            if (direction == "upload")
            {
                // Ferry access point -> Internet server
                Simulator::Schedule(
                    Seconds(timeSeconds),
                    [routerDevice, rate]()
                    {
                        routerDevice->SetDataRate(rate);

                        std::cout
                            << "[Ferry AP DataRate Update] "
                            << Simulator::Now().GetSeconds()
                            << " s | UPLOAD"
                            << " | DataRate = "
                            << rate.GetBitRate() / 1e6
                            << " Mbps"
                            << std::endl;
                    });
            }
            else if (direction == "download")
            {
                // Internet server -> ferry access point
                Simulator::Schedule(
                    Seconds(timeSeconds),
                    [serverDevice, rate]()
                    {
                        serverDevice->SetDataRate(rate);

                        std::cout
                            << "[Server DataRate Update] "
                            << Simulator::Now().GetSeconds()
                            << " s | DOWNLOAD"
                            << " | DataRate = "
                            << rate.GetBitRate() / 1e6
                            << " Mbps"
                            << std::endl;
                    });
            }
        }
    }

    file.close();

    std::cout << "Loaded backhaul trace: "
              << filename << std::endl;
}