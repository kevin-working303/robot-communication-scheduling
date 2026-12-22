"""Enable simulated peer forwarding in the private ns-3.43 build only."""
import sys
from pathlib import Path
root=Path(sys.argv[1]).resolve()
if root.name!="scenario-c-src" or not (root/".robotlink-private").exists():
    raise SystemExit("This adapter only applies to the private scenario C copy")
path=root/"src/wifi/model/sta-wifi-mac.cc"
s=path.read_text()
if "// RobotLink Scenario C" in s:
    sys.exit(0)
marker = "    hdr.SetDsTo();"
start = s.index("StaWifiMac::Enqueue(Ptr<WifiMpdu>")
index = s.index(marker,start)+len(marker)
s=s[:index]+"""
    // RobotLink Scenario C: pre-established peer forwarding on the associated PHY.
    FlowIdTag routing;
    if (mpdu->GetPacket()->PeekPacketTag(routing) && routing.GetFlowId()==0x524c0001u)
    {
        hdr.SetAddr1(to);
        hdr.SetAddr2(GetAddress());
        hdr.SetAddr3(GetBssid(linkId));
        hdr.SetDsNotTo();
        hdr.SetDsNotFrom();
    }
"""+s[index:]
start=s.index("StaWifiMac::Receive(Ptr<const WifiMpdu>")
index=s.index("        if (!(hdr->IsFromDs() && !hdr->IsToDs()))",start)
s=s[:index]+"""
        if (!hdr->IsFromDs() && !hdr->IsToDs() && hdr->HasData() &&
            hdr->GetAddr3()==GetBssid(0))
        {
            FlowIdTag tag;
            auto peerPacket=packet->Copy();
            if (peerPacket->RemovePacketTag(tag) && tag.GetFlowId()==0x524c0001u)
            {
                peerPacket->AddPacketTag(FlowIdTag(0x524c0002u));
                ForwardUp(peerPacket,hdr->GetAddr2(),hdr->GetAddr1());
            }
            return;
        }
"""+s[index:]
path.write_text('#include "ns3/flow-id-tag.h"\n'+s)
