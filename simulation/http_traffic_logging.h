#ifndef HTTP_LOGGING_H
#define HTTP_LOGGING_H

#include "ns3/applications-module.h"
#include "ns3/core-module.h"

void ServerConnectionEstablished(ns3::Ptr<const ns3::ThreeGppHttpServer>, ns3::Ptr<ns3::Socket>);

void MainObjectGenerated(uint32_t size);

void EmbeddedObjectGenerated(uint32_t size);

void ServerTx(ns3::Ptr<const ns3::Packet> packet);

void ClientRx(ns3::Ptr<const ns3::Packet> packet, const ns3::Address& address);

void ClientMainObjectReceived(ns3::Ptr<const ns3::ThreeGppHttpClient>, ns3::Ptr<const ns3::Packet> packet);

void ClientEmbeddedObjectReceived(ns3::Ptr<const ns3::ThreeGppHttpClient>, ns3::Ptr<const ns3::Packet> packet);

void ClientPageReceived(ns3::Ptr<const ns3::ThreeGppHttpClient> client,
                   const ns3::Time& time,
                   uint32_t numObjects,
                   uint32_t numBytes);

extern std::ofstream embeddedObjectRxLog;
extern std::ofstream pageReceivedLog;
extern std::ofstream embeddedObjectGeneratedLog;
extern std::ofstream clientRxLog;
extern std::ofstream satelliteLog;
extern std::ofstream mainObjectGeneratedLog;
extern std::ofstream mainObjectRxLog;
extern std::ofstream serverTxLog;

#endif // HTTP_LOGGING_H