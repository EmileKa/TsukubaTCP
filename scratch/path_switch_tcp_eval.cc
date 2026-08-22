#include "ns3/applications-module.h"
#include "ns3/core-module.h"
#include "ns3/flow-monitor-helper.h"
#include "ns3/ipv4-flow-classifier.h"
#include "ns3/internet-module.h"
#include "ns3/network-module.h"
#include "ns3/point-to-point-module.h"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <fstream>
#include <limits>
#include <sstream>
#include <string>
#include <vector>

using namespace ns3;

namespace
{

struct DelaySegment
{
  double tStartS = 0.0;
  double tEndS = 0.0;
  bool connected = false;
  std::vector<double> coeffsMs;
};

class DelayFunction : public Object
{
public:
  static TypeId GetTypeId()
  {
    static TypeId tid = TypeId("DelayFunction").SetParent<Object>().SetGroupName("Network").AddConstructor<DelayFunction>();
    return tid;
  }

  bool LoadFromCsv(const std::string& csvPath, uint32_t srcNoradId)
  {
    std::ifstream in(csvPath);
    if (!in.is_open())
    {
      NS_LOG_UNCOND("Failed to open CSV: " << csvPath);
      return false;
    }

    std::string line;
    if (!std::getline(in, line))
    {
      NS_LOG_UNCOND("Empty CSV: " << csvPath);
      return false;
    }

    auto header = SplitCsv(line);
    int idxSrc = FindHeader(header, "src_norad_id");
    int idxTStart = FindHeader(header, "t_start_s");
    int idxTEnd = FindHeader(header, "t_end_s");
    int idxConnected = FindHeader(header, "connected");
    int idxDegree = FindHeader(header, "degree");
    if (idxSrc < 0 || idxTStart < 0 || idxTEnd < 0 || idxConnected < 0 || idxDegree < 0)
    {
      NS_LOG_UNCOND("CSV header missing required columns.");
      return false;
    }

    int maxCoeffIndex = -1;
    for (size_t i = 0; i < header.size(); ++i)
    {
      const std::string& h = header[i];
      if (h.size() >= 5 && h[0] == 'a' && h.find("_ms") != std::string::npos)
      {
        std::string n = h.substr(1, h.find("_ms") - 1);
        if (!n.empty() && std::all_of(n.begin(), n.end(), ::isdigit))
        {
          maxCoeffIndex = std::max(maxCoeffIndex, std::stoi(n));
        }
      }
    }

    while (std::getline(in, line))
    {
      if (line.empty())
      {
        continue;
      }
      auto cols = SplitCsv(line);
      if (idxSrc >= static_cast<int>(cols.size()))
      {
        continue;
      }
      if (SafeToUint(cols[idxSrc], 0) != srcNoradId)
      {
        continue;
      }

      DelaySegment seg;
      seg.tStartS = SafeToDouble(Get(cols, idxTStart), 0.0);
      seg.tEndS = SafeToDouble(Get(cols, idxTEnd), seg.tStartS);
      seg.connected = ToLower(Get(cols, idxConnected)) == "true";

      int degree = static_cast<int>(SafeToDouble(Get(cols, idxDegree), 0.0));
      int upperCoeff = std::max(degree, maxCoeffIndex);
      seg.coeffsMs.resize(static_cast<size_t>(upperCoeff + 1), 0.0);

      for (int i = 0; i <= upperCoeff; ++i)
      {
        std::ostringstream key;
        key << "a" << i << "_ms";
        int idx = FindHeader(header, key.str());
        if (idx < 0)
        {
          continue;
        }
        std::string value = Get(cols, idx);
        if (value.empty())
        {
          continue;
        }
        seg.coeffsMs[static_cast<size_t>(i)] = SafeToDouble(value, 0.0);
      }

      m_segments.push_back(seg);
    }

    std::sort(m_segments.begin(), m_segments.end(), [](const DelaySegment& a, const DelaySegment& b) {
      return a.tStartS < b.tStartS;
    });

    if (m_segments.empty())
    {
      NS_LOG_UNCOND("No segments found for src_norad_id=" << srcNoradId);
      return false;
    }
    return true;
  }

  bool IsConnected(double tS) const
  {
    const DelaySegment* seg = FindSegment(tS);
    return seg != nullptr && seg->connected;
  }

  Time EvaluateDelay(double tS) const
  {
    const DelaySegment* seg = FindSegment(tS);
    if (seg == nullptr || !seg->connected)
    {
      return MilliSeconds(0);
    }
    double dt = std::max(0.0, tS - seg->tStartS);
    double delayMs = 0.0;
    double power = 1.0;
    for (double c : seg->coeffsMs)
    {
      delayMs += c * power;
      power *= dt;
    }
    delayMs = std::max(0.0, delayMs);
    return Seconds(delayMs / 1000.0);
  }

private:
  static std::string ToLower(std::string s)
  {
    std::transform(s.begin(), s.end(), s.begin(), [](unsigned char c) { return std::tolower(c); });
    return s;
  }

  static std::string Trim(const std::string& s)
  {
    size_t begin = 0;
    while (begin < s.size() && std::isspace(static_cast<unsigned char>(s[begin])))
    {
      ++begin;
    }
    size_t end = s.size();
    while (end > begin && std::isspace(static_cast<unsigned char>(s[end - 1])))
    {
      --end;
    }
    return s.substr(begin, end - begin);
  }

  static std::vector<std::string> SplitCsv(const std::string& line)
  {
    std::vector<std::string> out;
    std::string cell;
    bool inQuote = false;
    for (size_t i = 0; i < line.size(); ++i)
    {
      char c = line[i];
      if (c == '"')
      {
        if (inQuote && i + 1 < line.size() && line[i + 1] == '"')
        {
          cell.push_back('"');
          ++i;
        }
        else
        {
          inQuote = !inQuote;
        }
      }
      else if (c == ',' && !inQuote)
      {
        out.push_back(Trim(cell));
        cell.clear();
      }
      else
      {
        cell.push_back(c);
      }
    }
    out.push_back(Trim(cell));
    return out;
  }

  static int FindHeader(const std::vector<std::string>& h, const std::string& key)
  {
    for (size_t i = 0; i < h.size(); ++i)
    {
      if (h[i] == key)
      {
        return static_cast<int>(i);
      }
    }
    return -1;
  }

  static std::string Get(const std::vector<std::string>& cols, int idx)
  {
    if (idx < 0 || idx >= static_cast<int>(cols.size()))
    {
      return "";
    }
    return cols[static_cast<size_t>(idx)];
  }

  static double SafeToDouble(const std::string& s, double fallback)
  {
    if (s.empty())
    {
      return fallback;
    }
    try
    {
      return std::stod(s);
    }
    catch (...)
    {
      return fallback;
    }
  }

  static uint32_t SafeToUint(const std::string& s, uint32_t fallback)
  {
    if (s.empty())
    {
      return fallback;
    }
    try
    {
      return static_cast<uint32_t>(std::stoul(s));
    }
    catch (...)
    {
      return fallback;
    }
  }

  const DelaySegment* FindSegment(double tS) const
  {
    for (const auto& seg : m_segments)
    {
      if (tS + 1e-9 >= seg.tStartS && tS < seg.tEndS + 1e-9)
      {
        return &seg;
      }
    }
    return nullptr;
  }

  std::vector<DelaySegment> m_segments;
};

class PathStateErrorModel : public ErrorModel
{
public:
  static TypeId GetTypeId()
  {
    static TypeId tid =
      TypeId("PathStateErrorModel").SetParent<ErrorModel>().SetGroupName("Network").AddConstructor<PathStateErrorModel>();
    return tid;
  }

  void SetDelayFunction(Ptr<DelayFunction> func)
  {
    m_func = func;
  }

private:
  bool DoCorrupt(Ptr<Packet>) override
  {
    if (m_func == nullptr)
    {
      return false;
    }
    double tS = Simulator::Now().GetSeconds();
    return !m_func->IsConnected(tS);
  }

  void DoReset() override
  {
  }

  Ptr<DelayFunction> m_func;
};

class DelayController : public Object
{
public:
  static TypeId GetTypeId()
  {
    static TypeId tid = TypeId("DelayController").SetParent<Object>().SetGroupName("Network").AddConstructor<DelayController>();
    return tid;
  }

  void Configure(Ptr<PointToPointChannel> ch, Ptr<DelayFunction> fn, Time interval)
  {
    m_channel = ch;
    m_fn = fn;
    m_interval = interval;
  }

  void Start()
  {
    if (m_channel == nullptr || m_fn == nullptr)
    {
      return;
    }
    Update();
  }

private:
  void Update()
  {
    double tS = Simulator::Now().GetSeconds();
    Time d = m_fn->EvaluateDelay(tS);
    m_channel->SetAttribute("Delay", TimeValue(d));
    Simulator::Schedule(m_interval, &DelayController::Update, this);
  }

  Ptr<PointToPointChannel> m_channel;
  Ptr<DelayFunction> m_fn;
  Time m_interval = MilliSeconds(1);
};

} // namespace

int main(int argc, char* argv[])
{
  std::string delayCsv = "delay_functions.csv";
  uint32_t srcNoradId = 99801;
  std::string bottleneckRate = "100Mbps";
  std::string tcpType = "ns3::TcpCubic";
  double simDurationS = 120.0;
  double appStartS = 1.0;
  double appStopS = 110.0;
  double delayUpdateMs = 1.0;
  uint16_t port = 5000;
  std::string outPrefix = "tcp_eval";

  CommandLine cmd(__FILE__);
  cmd.AddValue("delayCsv", "Path to delay_functions.csv", delayCsv);
  cmd.AddValue("srcNoradId", "Source satellite NORAD ID to evaluate", srcNoradId);
  cmd.AddValue("rate", "P2P data rate", bottleneckRate);
  cmd.AddValue("tcpType", "TCP socket type", tcpType);
  cmd.AddValue("simDurationS", "Simulation duration in seconds", simDurationS);
  cmd.AddValue("appStartS", "Sender app start time", appStartS);
  cmd.AddValue("appStopS", "Sender app stop time", appStopS);
  cmd.AddValue("delayUpdateMs", "Delay update interval in ms", delayUpdateMs);
  cmd.AddValue("port", "Sink port", port);
  cmd.AddValue("outPrefix", "Output prefix", outPrefix);
  cmd.Parse(argc, argv);

  Ptr<DelayFunction> fn = CreateObject<DelayFunction>();
  if (!fn->LoadFromCsv(delayCsv, srcNoradId))
  {
    NS_LOG_UNCOND("Failed to load delay function.");
    return 1;
  }

  Config::SetDefault(
    "ns3::TcpSocket::SndBufSize",
    UintegerValue(16 * 1024 * 1024));

  Config::SetDefault(
    "ns3::TcpSocket::RcvBufSize",
    UintegerValue(16 * 1024 * 1024));

  Config::SetDefault(
    "ns3::TcpL4Protocol::SocketType",
    TypeIdValue(TypeId::LookupByName(tcpType)));

  NodeContainer nodes;
  nodes.Create(2);

  PointToPointHelper p2p;
  p2p.SetDeviceAttribute("DataRate", StringValue(bottleneckRate));
  p2p.SetDeviceAttribute("Mtu", UintegerValue(1500));
  p2p.SetChannelAttribute("Delay", TimeValue(MilliSeconds(1)));

    p2p.SetQueue(  //Buffer handmade for the static test
    "ns3::DropTailQueue",
    "MaxSize",
    StringValue("1320000B")
  );

  NetDeviceContainer devices = p2p.Install(nodes);



  InternetStackHelper stack;
  stack.Install(nodes);

  Ipv4AddressHelper addr;
  addr.SetBase("10.0.0.0", "255.255.255.0");
  Ipv4InterfaceContainer ifs = addr.Assign(devices);

  Ptr<PathStateErrorModel> errRx0 = CreateObject<PathStateErrorModel>();
  Ptr<PathStateErrorModel> errRx1 = CreateObject<PathStateErrorModel>();
  errRx0->SetDelayFunction(fn);
  errRx1->SetDelayFunction(fn);
  devices.Get(0)->SetAttribute("ReceiveErrorModel", PointerValue(errRx0));
  devices.Get(1)->SetAttribute("ReceiveErrorModel", PointerValue(errRx1));

  Ptr<PointToPointNetDevice> dev0 = DynamicCast<PointToPointNetDevice>(devices.Get(0));
  Ptr<PointToPointChannel> ch = DynamicCast<PointToPointChannel>(dev0->GetChannel());

  Ptr<DelayController> controller = CreateObject<DelayController>();
  controller->Configure(ch, fn, MilliSeconds(delayUpdateMs));
  controller->Start();

  PacketSinkHelper sink("ns3::TcpSocketFactory", InetSocketAddress(Ipv4Address::GetAny(), port));
  ApplicationContainer sinkApp = sink.Install(nodes.Get(1));
  sinkApp.Start(Seconds(0.0));
  sinkApp.Stop(Seconds(simDurationS));

  BulkSendHelper bulk("ns3::TcpSocketFactory", InetSocketAddress(ifs.GetAddress(1), port));
  bulk.SetAttribute("MaxBytes", UintegerValue(0));
  ApplicationContainer srcApp = bulk.Install(nodes.Get(0));
  srcApp.Start(Seconds(appStartS));
  srcApp.Stop(Seconds(appStopS));

  FlowMonitorHelper fmHelper;
  Ptr<FlowMonitor> monitor = fmHelper.InstallAll();

  // AsciiTraceHelper ascii;
  // p2p.EnableAsciiAll(ascii.CreateFileStream(outPrefix + "_p2p.tr"));
  // p2p.EnablePcapAll(outPrefix, true);

  Simulator::Stop(Seconds(simDurationS));
  Simulator::Run();

  monitor->CheckForLostPackets();
  Ptr<Ipv4FlowClassifier> classifier = DynamicCast<Ipv4FlowClassifier>(fmHelper.GetClassifier());
  auto stats = monitor->GetFlowStats();

  std::ofstream out(outPrefix + "_summary.txt", std::ios::out | std::ios::trunc);
  out << "Flow summary\n";
  for (const auto& kv : stats)
  {
    auto fiveTuple = classifier->FindFlow(kv.first);
    const auto& st = kv.second;
    double duration = std::max(1e-9, st.timeLastRxPacket.GetSeconds() - st.timeFirstTxPacket.GetSeconds());
    double throughputMbps = (st.rxBytes * 8.0) / duration / 1e6;
    out << "FlowId=" << kv.first << " "
        << fiveTuple.sourceAddress << ":" << fiveTuple.sourcePort << " -> "
        << fiveTuple.destinationAddress << ":" << fiveTuple.destinationPort << "\n";
    out << "  TxPackets=" << st.txPackets << " RxPackets=" << st.rxPackets << " LostPackets=" << st.lostPackets << "\n";
    out << "  TxBytes=" << st.txBytes << " RxBytes=" << st.rxBytes << "\n";
    out << "  ThroughputMbps=" << throughputMbps << "\n";
    out << "  MeanDelayMs=" << (st.rxPackets ? (st.delaySum.GetMilliSeconds() / st.rxPackets) : 0.0) << "\n";
    out << "  MeanJitterMs=" << (st.rxPackets ? (st.jitterSum.GetMilliSeconds() / st.rxPackets) : 0.0) << "\n";
  }
  out.close();

  monitor->SerializeToXmlFile(outPrefix + "_flowmon.xml", true, true);
  Simulator::Destroy();
  return 0;
}
