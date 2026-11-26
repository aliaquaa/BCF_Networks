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