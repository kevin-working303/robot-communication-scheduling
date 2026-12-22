// SPDX-License-Identifier: GPL-2.0-only
// Step-driven ns-3.43 testbed. One process per episode keeps queues, ARP and
// association state alive. Control runs over stdin/stdout, never a real NIC.
#include "ns3/core-module.h"
#include "ns3/flow-id-tag.h"
#include <map>
#include <set>
#include "ns3/internet-module.h"
#include "ns3/mobility-module.h"
#include "ns3/wifi-module.h"
#include <algorithm>
#include <array>
#include <cstring>
#include <iostream>
#include <vector>
using namespace ns3;

namespace {

// The engine accepts release times, never task priorities or policy weights.
// Local simulation wire format. A key remains valid across decision windows.
struct WireHeader {
    uint32_t id, part, origin, peer, mode;
};
struct Command {
    unsigned id, src, dst, peer, tos, first, count, bytes, offsetUs, spacingUs, mode;
};
struct Receipt { uint32_t id, part, dst; int64_t ns; };
std::vector<Receipt> receipts;
std::vector<Ptr<Socket>> sockets, listeners;
std::vector<Ipv4Address> addresses;
std::vector<uint32_t> bundle;
std::set<std::pair<unsigned,unsigned>> active;
uint32_t robotsN, transmitted, directTx, payloadBytes, bundles;
uint32_t currentStep;
double txTime=0, ccaTime=0;
Time origin;
double apActive=0;
Time startTime, endTime;
constexpr uint16_t port=9000;

void State(Time t, Time dt, WifiPhyState mode) {
    double len=std::max(0.,(std::min(endTime,t+dt)-std::max(t,startTime)).GetSeconds());
    if(mode==WifiPhyState::TX) txTime+=len;
    if(mode==WifiPhyState::CCA_BUSY) ccaTime+=len;
    if (mode==WifiPhyState::TX || mode==WifiPhyState::RX) {
        auto overlap=std::min(endTime,t+dt)-std::max(t,startTime);
        if (overlap.IsStrictlyPositive()) apActive+=overlap.GetSeconds();
    }
}

void Receive(unsigned i, Ptr<Socket> s) {
    while(auto p=s->Recv()) {
        WireHeader h{};
        if(p->GetSize()<sizeof(h)) continue;
        p->CopyData(reinterpret_cast<uint8_t*>(&h),sizeof(h));
        if(i==h.origin) continue;
        FlowIdTag tag;
        const bool peer=p->PeekPacketTag(tag) && tag.GetFlowId()==0x524c0002u;
        NS_ABORT_MSG_IF(bool(h.peer)!=peer,"V5 path mismatch");
        int64_t ns=(Simulator::Now()-origin).GetNanoSeconds();
        if(h.mode==1) {
            // Only a successfully received uplink can join this snapshot.
            if(i==robotsN && h.part==currentStep) bundle.push_back(h.id);
        } else if(h.mode==2) {
            NS_ABORT_MSG_IF(h.part>robotsN || h.part*4+sizeof(h)>p->GetSize(),"Bad snapshot");
            std::vector<uint32_t> fields(h.part);
            p->RemoveAtStart(sizeof(h));
            p->CopyData(reinterpret_cast<uint8_t*>(fields.data()),4*h.part);
            for(auto key:fields) receipts.push_back({key,0,i,ns});
        } else {
            receipts.push_back({h.id,h.part,i,ns});
        }
    }
}
void Send(Command c, unsigned part) {
    auto data=Create<Packet>();
    if(c.mode==2) {
        if(bundle.empty()) return;
        NS_ABORT_MSG_IF(bundle.size()>robotsN,"Duplicate snapshot uploads");
        part=bundle.size();
        c.bytes=sizeof(WireHeader)+32*part;
        data=Create<Packet>(reinterpret_cast<uint8_t*>(bundle.data()),4*part);
        ++bundles;
    }
    WireHeader h{c.id,c.mode==1?currentStep:part,c.src,c.peer,c.mode};
    auto p=Create<Packet>(reinterpret_cast<uint8_t*>(&h),sizeof(h));
    p->AddAtEnd(data);
    p->AddAtEnd(Create<Packet>(c.bytes-p->GetSize()));
    if(c.peer) {p->AddPacketTag(FlowIdTag(0x524c0001u)); ++directTx;}
    sockets.at(c.src)->SetIpTos(c.tos);
    auto target=c.dst==robotsN+1 ? Ipv4Address("10.1.0.255") : addresses.at(c.dst);
    sockets.at(c.src)->SendTo(p,0,InetSocketAddress(target,port));
    ++transmitted;
    payloadBytes+=c.bytes;
}
void Ignore(Ptr<Socket> s) { while(s->Recv()){} }
void Load(unsigned src, Ipv4Address dst) {
    sockets.at(src)->SetIpTos(0);
    sockets.at(src)->SendTo(Create<Packet>(1200),0,InetSocketAddress(dst,9003));
}
void ConfigureRadio(NodeContainer nodes, NetDeviceContainer devs, const char* subnet) {
    Ipv4AddressHelper ip;
    ip.SetBase(subnet,"255.255.255.0");
    auto iface=ip.Assign(devs);
    for (uint32_t i=0;i<nodes.GetN();i++) {
        auto sock=Socket::CreateSocket(nodes.Get(i),UdpSocketFactory::GetTypeId());
        auto addr=iface.GetAddress(i);
        NS_ABORT_MSG_IF(sock->Bind(InetSocketAddress(Ipv4Address::GetAny(),port))!=0,"bind");
        sock->SetRecvCallback(MakeBoundCallback(&Receive,i));
        sock->SetAllowBroadcast(true);
        auto sink=Socket::CreateSocket(nodes.Get(i),UdpSocketFactory::GetTypeId());
        NS_ABORT_MSG_IF(sink->Bind(InetSocketAddress(Ipv4Address::GetAny(),9003))!=0,"load bind");
        sink->SetRecvCallback(MakeCallback(&Ignore));
        listeners.push_back(sink);
        sockets.push_back(sock);
        addresses.push_back(addr);
    }
}
void Place(NodeContainer robots, const std::vector<Vector>& pos) {
    for (uint32_t i=0;i<robots.GetN();i++)
        robots.Get(i)->GetObject<MobilityModel>()->SetPosition(pos[i]);
}

} // namespace

int main() {
    uint32_t n,seed,tickUs,width,setupUs,knownPeers;
    double bgMbps,otherMbps;
    if(!(std::cin>>n>>seed>>tickUs>>width>>bgMbps>>otherMbps>>setupUs>>knownPeers)
        ||n<3||n>32||tickUs<10000||setupUs>=tickUs||(width!=20&&width!=40)) return 2;
    robotsN=n;
    RngSeedManager::SetSeed(12345);
    RngSeedManager::SetRun(seed);
    // Expire obsolete data before a queue can fill several decision windows.
    Config::SetDefault("ns3::WifiMacQueue::MaxDelay",TimeValue(MilliSeconds(75)));
    NodeContainer robots, ap;
    robots.Create(n); ap.Create(1);
    NodeContainer infra(robots,ap);
    MobilityHelper mob;
    mob.SetMobilityModel("ns3::ConstantPositionMobilityModel");
    mob.Install(infra);
    std::vector<Vector> pos(n);
    for (auto& p:pos) std::cin>>p.x>>p.y;
    Place(robots,pos);

    WifiHelper wifi;
    wifi.SetStandard(WIFI_STANDARD_80211ax);
    wifi.SetRemoteStationManager("ns3::ConstantRateWifiManager",
        "DataMode",StringValue("HeMcs3"),"ControlMode",StringValue("OfdmRate24Mbps"));
    WifiMacHelper mac;
    YansWifiPhyHelper phy;
    phy.SetChannel(YansWifiChannelHelper::Default().Create());
    phy.Set("ChannelSettings",StringValue(width==20?"{36, 20, BAND_5GHZ, 0}":"{38, 40, BAND_5GHZ, 0}"));
    Ssid ssid("robot-ap");
    mac.SetType("ns3::StaWifiMac","Ssid",SsidValue(ssid),"ActiveProbing",BooleanValue(false));
    NetDeviceContainer stas=wifi.Install(phy,mac,robots);
    mac.SetType("ns3::ApWifiMac","Ssid",SsidValue(ssid),"EnableBeaconJitter",BooleanValue(false));
    auto apDev=wifi.Install(phy,mac,ap);
    auto apPhy=DynamicCast<WifiNetDevice>(apDev.Get(0))->GetPhy();
    apPhy->GetState()->TraceConnectWithoutContext("State",MakeCallback(&State));
    auto lan=stas;
    lan.Add(apDev);

    // One BSS, one interface, one PHY. Preload homogeneous peer capabilities.
    for(unsigned i=0;i<n;i++) {
        auto dev=DynamicCast<WifiNetDevice>(stas.Get(i));
        NS_ABORT_MSG_IF(dev->GetNPhys()!=1 || dev->GetPhy()->GetChannel()!=apPhy->GetChannel() ||
            robots.Get(i)->GetNDevices()!=1,"Single radio invariant");
        auto m=dev->GetRemoteStationManager();
        for(unsigned j=0;j<n;j++) if(i!=j) {
            auto peer=DynamicCast<WifiNetDevice>(stas.Get(j))->GetMac();
            auto address=peer->GetAddress();
            m->AddAllSupportedModes(address);
            m->AddAllSupportedMcs(address);
            m->AddStationHtCapabilities(address,peer->GetHtCapabilities(0));
            m->AddStationVhtCapabilities(address,peer->GetVhtCapabilities(0));
            m->AddStationHeCapabilities(address,peer->GetHeCapabilities(0));
            m->SetQosSupport(address,true);
        }
    }
    InternetStackHelper stack;
    stack.Install(infra);
    ConfigureRadio(infra,lan,"10.1.0.0");
    if(otherMbps>0) {
        // External co-channel transmitter, not a robot or second robot interface.
        NodeContainer other; other.Create(1); mob.Install(other);
        other.Get(0)->GetObject<MobilityModel>()->SetPosition(Vector(6,0,0));
        mac.SetType("ns3::ApWifiMac","Ssid",SsidValue(Ssid("external")),"BeaconGeneration",BooleanValue(false));
        auto ext=wifi.Install(phy,mac,other);
        stack.Install(other);
        ConfigureRadio(other,ext,"10.9.0.0");
    }
    Simulator::Stop(Seconds(1.0));
    Simulator::Run();
    // Allow initial association to settle before starting any user traffic.
    for(unsigned attempt=0;attempt<6;attempt++) {
        unsigned ready=0;
        for(unsigned i=0;i<n;i++)
            ready+=DynamicCast<StaWifiMac>(DynamicCast<WifiNetDevice>(stas.Get(i))->GetMac())->IsAssociated();
        if(ready==n) break;
        Simulator::Stop(MilliSeconds(250)); Simulator::Run();
    }
    if(knownPeers) {
        // Model a fleet with a provisioned neighbor directory. Retain an
        // optional cold start for experiments that include ARP loss.
        for(unsigned i=0;i<=n;i++) {
            auto ip=infra.Get(i)->GetObject<Ipv4L3Protocol>();
            auto cache=ip->GetInterface(ip->GetInterfaceForDevice(lan.Get(i)))->GetArpCache();
            for(unsigned j=0;j<=n;j++) if(i!=j) {
                auto entry=cache->Lookup(addresses.at(j));
                if (!entry) entry=cache->Add(addresses.at(j));
                entry->SetMacAddress(lan.Get(j)->GetAddress());
                entry->MarkPermanent();
            }
        }
    }

    origin=Simulator::Now();
    const double period=tickUs/1e6;
    unsigned step,m;
    while(std::cin>>step>>m) {
        currentStep=step;
        if(m>200000) return 3;
        for(auto& p:pos) if(!(std::cin>>p.x>>p.y)) return 4;
        Place(robots,pos);
        receipts.clear(); bundle.clear();
        transmitted=directTx=payloadBytes=bundles=0;
        apActive=txTime=ccaTime=0;
        for(unsigned b=0;b<2;b++) {
            unsigned packets=std::round((b?otherMbps:bgMbps)*1e6*period/9600);
            for(unsigned j=0;j<packets;j++)
                Simulator::Schedule(Seconds(period*(j+.5)/packets),Load,n+b,
                    b?Ipv4Address("10.9.0.255"):addresses.at(j%n));
        }
        std::set<std::pair<unsigned,unsigned>> next;
        std::map<std::pair<unsigned,unsigned>,unsigned> ready;
        unsigned setups=0;
        for(unsigned l=0;l<m;l++) {
            Command c;
            if(!(std::cin>>c.id>>c.src>>c.dst>>c.peer>>c.tos>>c.first>>c.count
                       >>c.bytes>>c.offsetUs>>c.spacingUs>>c.mode)) return 5;
            if(c.src>n||c.dst>n+1||c.src==c.dst||c.peer>1||c.bytes<sizeof(WireHeader)||
               c.bytes>1400||c.mode>2||!c.count||c.count>10000||c.tos>255||
               (c.peer&&(c.src==n||c.dst==n))||(c.mode==1&&c.dst!=n)||
               (c.mode==2&&(c.src!=n||c.dst!=n+1))) return 6;
            auto key=std::make_pair(std::min(c.src,c.dst),std::max(c.src,c.dst));
            unsigned gate=0;
            // Peer unicast setup. Broadcast has no per-recipient handshake.
            if(c.peer&&c.dst<n) {
                if(next.insert(key).second && !active.count(key)) {
                    ready[key]=c.offsetUs+setupUs;
                    ++setups;
                }
                gate=ready[key];
            }
            for(unsigned j=0;j<c.count;j++) {
                uint64_t at=std::max<uint64_t>(gate,c.offsetUs+uint64_t(j)*c.spacingUs);
                if(at>=tickUs) return 7;
                Simulator::Schedule(MicroSeconds(at),Send,c,c.first+j);
            }
        }
        active=std::move(next);
        startTime=Simulator::Now();
        endTime=startTime+MicroSeconds(tickUs);
        Simulator::Stop(MicroSeconds(tickUs));
        Simulator::Run();
        std::cout<<step<<" "<<txTime/period<<" "<<apActive/period<<" "<<ccaTime/period
                 <<" "<<transmitted<<" "<<directTx<<" "<<payloadBytes<<" "<<bundles<<" "<<setups;
        for(unsigned i=0;i<n;i++)
            std::cout<<" "<<DynamicCast<StaWifiMac>(DynamicCast<WifiNetDevice>(stas.Get(i))->GetMac())->IsAssociated();
        std::cout<<" "<<receipts.size();
        for(auto r:receipts) std::cout<<" "<<r.id<<" "<<r.part<<" "<<r.dst<<" "<<r.ns;
        std::cout<<std::endl;
    }
    Simulator::Destroy();
    return 0;
}
