#include "ns3/applications-module.h"
#include "ns3/core-module.h"
#include <fstream>
#include <sstream>

using namespace ns3;

NS_LOG_COMPONENT_DEFINE("HttpTrafficLogging");

// CSV output files for simulation event logging
std::ofstream satelliteLog;
std::ofstream mainObjectGeneratedLog;
std::ofstream embeddedObjectGeneratedLog;
std::ofstream serverTxLog;
std::ofstream clientRxLog;
std::ofstream mainObjectRxLog;
std::ofstream embeddedObjectRxLog;
std::ofstream pageReceivedLog;

void
ServerConnectionEstablished(Ptr<const ThreeGppHttpServer>, Ptr<Socket>)
{
    NS_LOG_INFO("Client has established a connection to the server.");
}

void
MainObjectGenerated(uint32_t size)
{
    NS_LOG_INFO("Server generated a m object of " << size << " bytes.");
}

void
EmbeddedObjectGenerated(uint32_t size)
{
    NS_LOG_INFO("Server generated an embedded object of " << size << " bytes.");
    embeddedObjectGeneratedLog << Simulator::Now().GetSeconds()
                    << "," << size << "\n";
}

void
ServerTx(Ptr<const Packet> packet)
{
    NS_LOG_INFO("Server sent a packet of " << packet->GetSize() << " bytes.");
    serverTxLog << Simulator::Now().GetSeconds()
        << "," << packet->GetSize() << "\n";
}

void
ClientRx(Ptr<const Packet> packet, const Address& address)
{
    NS_LOG_INFO("Client received a packet of " << packet->GetSize() << " bytes from " << address);
    std::ostringstream addressString;
    addressString << address;

    clientRxLog << Simulator::Now().GetSeconds()
                << "," << packet->GetSize()
                << "," << addressString.str() << "\n";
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
        NS_LOG_INFO("Client has successfully received a m object of " << p->GetSize()
                                                                         << " bytes.");
        mainObjectRxLog << Simulator::Now().GetSeconds()
            << "," << packet->GetSize() << "\n";
    }
    else
    {
        NS_LOG_INFO("Client failed to parse a m object. ");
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
       embeddedObjectRxLog << Simulator::Now().GetSeconds()
                << "," << p->GetSize() << "\n";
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
    pageReceivedLog << Simulator::Now().GetSeconds()
            << "," << time.GetMilliSeconds()
            << "," << numObjects
            << "," << numBytes << "\n";
}
