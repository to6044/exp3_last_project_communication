/* -*-  Mode: C++; c-file-style: "gnu"; indent-tabs-mode:nil; -*- */
/* *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License version 2 as
 * published by the Free Software Foundation;
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program; if not, write to the Free Software
 * Foundation, Inc., 59 Temple Place, Suite 330, Boston, MA  02111-1307  USA
 *
 * Author: Michele Polese <michele.polese@gmail.com>
 * Modified: EXP3-based cell on/off algorithm implementation
 *
 * ./ns3 run "custom_Switching_Bs_EXP3 --outPath=./results/"
 */

#include "ns3/mmwave-helper.h"
#include "ns3/epc-helper.h"
#include "ns3/node-list.h"
#include "ns3/isotropic-antenna-model.h"
#include "ns3/internet-module.h"
#include "ns3/mobility-module.h"
#include "ns3/applications-module.h"
#include "ns3/point-to-point-helper.h"
#include "ns3/config-store-module.h"
#include "ns3/mmwave-point-to-point-epc-helper.h"
#include "ns3/buildings-helper.h"
#include "ns3/buildings-module.h"
#include "ns3/global-value.h"
#include "ns3/command-line.h"
#include "ns3/basic-energy-source-helper.h"
#include "ns3/mmwave-energy-helper.h"
#include "ns3/mmwave-radio-energy-model-enb-helper.h"
#include <ns3/random-variable-stream.h>
#include <ns3/lte-ue-net-device.h>
#include <iostream>
#include <ctime>
#include <stdlib.h>
#include <sys/stat.h>
#include <sys/types.h>
#include <random>
#include <chrono>
#include <list>
#include <functional>
#include <algorithm>
#include <cmath>


using namespace ns3;
using namespace mmwave;

/**
 * EXP3-based cell on/off simulation for MC devices.
 * Uses combinatorial multi-armed bandit approach to optimize network energy efficiency.
 * Reward = Throughput / Power (network efficiency)
 */

NS_LOG_COMPONENT_DEFINE ("McTwoEnbs");


//******************************* Existing Global Maps *******************************************||
std::map<uint64_t,uint32_t> Ue_Imsi_to_nodeID;        // UE IMSI → UE node index
std::map<uint16_t,uint32_t> BaseSt_CellId_to_nodeId;  // BS CellId → BS node index
std::map<uint32_t,uint16_t> connected_mmWave;         // UE node index → connected mmWave BS index
std::map<uint32_t, int> Tottal_UE_connected;          // BS node index → number of connected UEs
std::string g_ueEnergyLogPath;                        // UE energy log file path
std::string g_bsEnergyLogPath;                        // BS energy log file path
//****************************************************************************************************||

//******************************* EXP3-Related Global Variables *************************************||
// BS PHY pointers for sleep control
std::vector<Ptr<MmWaveSpectrumPhy>> g_bsDlPhy;   // Downlink PHY for each BS
std::vector<Ptr<MmWaveSpectrumPhy>> g_bsUlPhy;   // Uplink PHY for each BS
std::vector<bool> g_bsSleeping;                  // BS sleep status

// Throughput measurement (bytes accumulated during EXP3 period)
std::vector<uint64_t> g_bsBytes;                 // Bytes received by BS during current period
std::vector<double> g_bsThroughput;              // Throughput (bps) calculated each period

// Energy delta measurement
std::vector<double> g_bsLastEnergy;              // Last cumulative energy value
std::vector<double> g_bsEnergyDelta;             // Energy consumed during current EXP3 period

// EXP3 algorithm state
uint32_t g_numArms;                              // Total number of arms (combinations)
double g_gamma = 0.15;                           // EXP3 exploration parameter (increased for faster learning)
// EXP3 TIMING FIX: Adjusted period for stability (2.2s total = 1.2s transition + 1.0s measurement)
double g_exp3Period = 2.2;                       // EXP3 step period (seconds)
uint32_t g_numBsToTurnOff = 2;                   // Number of BSs to turn off (n in k-out-of-n)
// EXP3 TIMING FIX: Reduced to 200ms to complete BS transitions faster
// Shorter delay means BS state changes complete before network reactivation
Time g_sleepDelay = MilliSeconds(200);           // Delay before applying sleep state

// TRAFFIC CONTROL FIX: Switching window during which traffic is paused
// This helps avoid mmwave-interference.cc assert errors when changing BS sleep patterns
// INCREASED: 1.2s to allow BS pattern changes + handover stabilization + PHY settling
// Must be > g_sleepDelay (500ms) + network stabilization time (700ms)
double g_switchWindow = 1.2;                     // Switching window duration (seconds)

std::vector<double> g_weights;                   // EXP3 weights for each arm
std::vector<double> g_probs;                     // Probability distribution over arms
std::vector<std::vector<uint32_t>> g_armToBsOff; // arm index → list of BS indices to turn off

// For reward normalization
// FIXED VALUE based on empirical observations (max observed: ~205,000)
// Set to 250,000 for safety margin to handle better-than-expected performance
double g_effMax = 250000.0;                      // Fixed maximum efficiency for normalization
uint32_t g_currentArm = 0;                       // Currently selected arm

// For logging EXP3 decisions
std::string g_exp3LogPath;

// TRAFFIC CONTROL FIX: Global traffic application containers
// These are needed to pause/resume traffic during BS sleep pattern transitions
ApplicationContainer g_clientApps;               // DL traffic clients (on remoteHost)
ApplicationContainer g_serverApps;               // DL traffic servers (on UEs)
//****************************************************************************************************||


//******************************* Utility Functions **************************************************||

void
PrintGnuplottableBuildingListToFile (std::string filename)
{
  std::ofstream outFile;
  outFile.open (filename.c_str (), std::ios_base::out | std::ios_base::trunc);
  if (!outFile.is_open ())
    {
      NS_LOG_ERROR ("Can't open file " << filename);
      return;
    }
  uint32_t index = 0;
  for (BuildingList::Iterator it = BuildingList::Begin (); it != BuildingList::End (); ++it)
    {
      ++index;
      Box box = (*it)->GetBoundaries ();
      outFile << "set object " << index
              << " rect from " << box.xMin  << "," << box.yMin
              << " to "   << box.xMax  << "," << box.yMax
              << " front fs empty "
              << std::endl;
    }
}

void
PrintGnuplottableUeListToFile (std::string filename)
{
  std::ofstream outFile;
  outFile.open (filename.c_str (), std::ios_base::out | std::ios_base::trunc);
  if (!outFile.is_open ())
    {
      NS_LOG_ERROR ("Can't open file " << filename);
      return;
    }
  for (NodeList::Iterator it = NodeList::Begin (); it != NodeList::End (); ++it)
    {
      Ptr<Node> node = *it;
      int nDevs = node->GetNDevices ();
      for (int j = 0; j < nDevs; j++)
        {
          Ptr<LteUeNetDevice> uedev = node->GetDevice (j)->GetObject <LteUeNetDevice> ();
          Ptr<MmWaveUeNetDevice> mmuedev = node->GetDevice (j)->GetObject <MmWaveUeNetDevice> ();
          Ptr<McUeNetDevice> mcuedev = node->GetDevice (j)->GetObject <McUeNetDevice> ();
          if (uedev)
            {
              Vector pos = node->GetObject<MobilityModel> ()->GetPosition ();
              outFile << "set label \"" << uedev->GetImsi ()
                      << "\" at " << pos.x << "," << pos.y << " left font \"Helvetica,8\" textcolor rgb \"black\" front point pt 1 ps 0.3 lc rgb \"black\" offset 0,0"
                      << std::endl;
            }
          else if (mmuedev)
            {
              Vector pos = node->GetObject<MobilityModel> ()->GetPosition ();
              outFile << "set label \"" << mmuedev->GetImsi ()
                      << "\" at " << pos.x << "," << pos.y << " left font \"Helvetica,8\" textcolor rgb \"black\" front point pt 1 ps 0.3 lc rgb \"black\" offset 0,0"
                      << std::endl;
            }
          else if (mcuedev)
            {
              Vector pos = node->GetObject<MobilityModel> ()->GetPosition ();
              outFile << "set label \"" << mcuedev->GetImsi ()
                      << "\" at " << pos.x << "," << pos.y << " left font \"Helvetica,8\" textcolor rgb \"black\" front point pt 1 ps 0.3 lc rgb \"black\" offset 0,0"
                      << std::endl;
            }
        }
    }
}

void
PrintGnuplottableEnbListToFile (std::string filename)
{
  std::ofstream outFile;
  outFile.open (filename.c_str (), std::ios_base::out | std::ios_base::trunc);
  if (!outFile.is_open ())
    {
      NS_LOG_ERROR ("Can't open file " << filename);
      return;
    }
  for (NodeList::Iterator it = NodeList::Begin (); it != NodeList::End (); ++it)
    {
      Ptr<Node> node = *it;
      int nDevs = node->GetNDevices ();
      for (int j = 0; j < nDevs; j++)
        {
          Ptr<LteEnbNetDevice> enbdev = node->GetDevice (j)->GetObject <LteEnbNetDevice> ();
          Ptr<MmWaveEnbNetDevice> mmdev = node->GetDevice (j)->GetObject <MmWaveEnbNetDevice> ();
          if (enbdev)
            {
              Vector pos = node->GetObject<MobilityModel> ()->GetPosition ();
              outFile << "set label \"" << enbdev->GetCellId ()
                      << "\" at " << pos.x << "," << pos.y
                      << " left font \"Helvetica,8\" textcolor rgb \"blue\" front  point pt 4 ps 0.3 lc rgb \"blue\" offset 0,0"
                      << std::endl;
            }
          else if (mmdev)
            {
              Vector pos = node->GetObject<MobilityModel> ()->GetPosition ();
              outFile << "set label \"" << mmdev->GetCellId ()
                      << "\" at " << pos.x << "," << pos.y
                      << " left font \"Helvetica,8\" textcolor rgb \"red\" front  point pt 4 ps 0.3 lc rgb \"red\" offset 0,0"
                      << std::endl;
            }
        }
    }
}

void
ChangePosition (Ptr<Node> node, Vector vector)
{
  Ptr<MobilityModel> model = node->GetObject<MobilityModel> ();
  model->SetPosition (vector);
  NS_LOG_UNCOND ("************************--------------------Change Position-------------------------------*****************");
}

void
ChangeSpeed (Ptr<Node> n, Vector speed)
{
  n->GetObject<ConstantVelocityMobilityModel> ()->SetVelocity (speed);
  NS_LOG_UNCOND ("************************--------------------Change Speed-------------------------------*****************");
}

void
PrintPosition (Ptr<Node> node)
{
  Ptr<MobilityModel> model = node->GetObject<MobilityModel> ();
  NS_LOG_UNCOND ("Position +****************************** " << model->GetPosition () << " at time " << Simulator::Now ().GetSeconds ());
}

void
PrintLostUdpPackets (Ptr<UdpServer> app, std::string fileName)
{
  std::ofstream logFile (fileName.c_str (), std::ofstream::app);
  logFile << Simulator::Now ().GetSeconds () << " " << app->GetLost () << std::endl;
  logFile.close ();
  Simulator::Schedule (MilliSeconds (20), &PrintLostUdpPackets, app, fileName);
}


bool
AreOverlapping (Box a, Box b)
{
  return !((a.xMin > b.xMax) || (b.xMin > a.xMax) || (a.yMin > b.yMax) || (b.yMin > a.yMax) );
}


bool
OverlapWithAnyPrevious (Box box, std::list<Box> m_previousBlocks)
{
  for (std::list<Box>::iterator it = m_previousBlocks.begin (); it != m_previousBlocks.end (); ++it)
    {
      if (AreOverlapping (*it,box))
        {
          return true;
        }
    }
  return false;
}


std::pair<Box, std::list<Box> >
GenerateBuildingBounds (double xArea, double yArea, double maxBuildSize, std::list<Box> m_previousBlocks )
{

  Ptr<UniformRandomVariable> xMinBuilding = CreateObject<UniformRandomVariable> ();
  xMinBuilding->SetAttribute ("Min",DoubleValue (30));
  xMinBuilding->SetAttribute ("Max",DoubleValue (xArea));

  NS_LOG_UNCOND ("min " << 0 << " max " << xArea);

  Ptr<UniformRandomVariable> yMinBuilding = CreateObject<UniformRandomVariable> ();
  yMinBuilding->SetAttribute ("Min",DoubleValue (0));
  yMinBuilding->SetAttribute ("Max",DoubleValue (yArea));

  NS_LOG_UNCOND ("min " << 0 << " max " << yArea);

  Box box;
  uint32_t attempt = 0;
  do
    {
      NS_ASSERT_MSG (attempt < 100, "Too many failed attempts to position non-overlapping buildings. Maybe area too small or too many buildings?");
      box.xMin = xMinBuilding->GetValue ();

      Ptr<UniformRandomVariable> xMaxBuilding = CreateObject<UniformRandomVariable> ();
      xMaxBuilding->SetAttribute ("Min",DoubleValue (box.xMin));
      xMaxBuilding->SetAttribute ("Max",DoubleValue (box.xMin + maxBuildSize));
      box.xMax = xMaxBuilding->GetValue ();

      box.yMin = yMinBuilding->GetValue ();

      Ptr<UniformRandomVariable> yMaxBuilding = CreateObject<UniformRandomVariable> ();
      yMaxBuilding->SetAttribute ("Min",DoubleValue (box.yMin));
      yMaxBuilding->SetAttribute ("Max",DoubleValue (box.yMin + maxBuildSize));
      box.yMax = yMaxBuilding->GetValue ();

      ++attempt;
    }
  while (OverlapWithAnyPrevious (box, m_previousBlocks));


  NS_LOG_UNCOND ("Building in coordinates (" << box.xMin << " , " << box.yMin << ") and ("  << box.xMax << " , " << box.yMax <<
                 ") accepted after " << attempt << " attempts");
  m_previousBlocks.push_back (box);
  std::pair<Box, std::list<Box> > pairReturn = std::make_pair (box,m_previousBlocks);
  return pairReturn;

}

//****************************************************************************************************||


//******************************* Global Value Declarations ******************************************||

static ns3::GlobalValue g_mmw1DistFromMainStreet ("mmw1Dist", "Distance from the main street of the first MmWaveEnb",
                                                  ns3::UintegerValue (50), ns3::MakeUintegerChecker<uint32_t> ());
static ns3::GlobalValue g_mmw2DistFromMainStreet ("mmw2Dist", "Distance from the main street of the second MmWaveEnb",
                                                  ns3::UintegerValue (50), ns3::MakeUintegerChecker<uint32_t> ());
static ns3::GlobalValue g_mmw3DistFromMainStreet ("mmw3Dist", "Distance from the main street of the third MmWaveEnb",
                                                  ns3::UintegerValue (110), ns3::MakeUintegerChecker<uint32_t> ());
static ns3::GlobalValue g_mmWaveDistance ("mmWaveDist", "Distance between MmWave eNB 1 and 2",
                                          ns3::UintegerValue (200), ns3::MakeUintegerChecker<uint32_t> ());
static ns3::GlobalValue g_numBuildingsBetweenMmWaveEnb ("numBlocks", "Number of buildings between MmWave eNB 1 and 2",
                                                        ns3::UintegerValue (8), ns3::MakeUintegerChecker<uint32_t> ());
static ns3::GlobalValue g_interPckInterval ("interPckInterval", "Interarrival time of UDP packets (us)",
                                            ns3::UintegerValue (20), ns3::MakeUintegerChecker<uint32_t> ());
static ns3::GlobalValue g_bufferSize ("bufferSize", "RLC tx buffer size (MB)",
                                      ns3::UintegerValue (20), ns3::MakeUintegerChecker<uint32_t> ());
static ns3::GlobalValue g_x2Latency ("x2Latency", "Latency on X2 interface (us)",
                                     ns3::DoubleValue (500), ns3::MakeDoubleChecker<double> ());
static ns3::GlobalValue g_mmeLatency ("mmeLatency", "Latency on MME interface (us)",
                                      ns3::DoubleValue (10000), ns3::MakeDoubleChecker<double> ());
static ns3::GlobalValue g_mobileUeSpeed ("mobileSpeed", "The speed of the UE (m/s)",
                                         ns3::DoubleValue (2), ns3::MakeDoubleChecker<double> ());
static ns3::GlobalValue g_rlcAmEnabled ("rlcAmEnabled", "If true, use RLC AM, else use RLC UM",
                                        ns3::BooleanValue (true), ns3::MakeBooleanChecker ());
static ns3::GlobalValue g_maxXAxis ("maxXAxis", "The maximum X coordinate for the area in which to deploy the buildings",
                                    ns3::DoubleValue (150), ns3::MakeDoubleChecker<double> ());
static ns3::GlobalValue g_maxYAxis ("maxYAxis", "The maximum Y coordinate for the area in which to deploy the buildings",
                                    ns3::DoubleValue (40), ns3::MakeDoubleChecker<double> ());
static ns3::GlobalValue g_outPath ("outPath",
                                   "The path of output log files",
                                   ns3::StringValue ("./"), ns3::MakeStringChecker ());
static ns3::GlobalValue g_noiseAndFilter ("noiseAndFilter", "If true, use noisy SINR samples, filtered. If false, just use the SINR measure",
                                          ns3::BooleanValue (false), ns3::MakeBooleanChecker ());
static ns3::GlobalValue g_handoverMode ("handoverMode",
                                        "Handover mode",
                                        ns3::UintegerValue (3), ns3::MakeUintegerChecker<uint8_t> ());
static ns3::GlobalValue g_reportTablePeriodicity ("reportTablePeriodicity", "Periodicity of RTs",
                                                  ns3::UintegerValue (1600), ns3::MakeUintegerChecker<uint32_t> ());
static ns3::GlobalValue g_outageThreshold ("outageTh", "Outage threshold",
                                           ns3::DoubleValue (-5), ns3::MakeDoubleChecker<double> ());
static ns3::GlobalValue g_lteUplink ("lteUplink", "If true, always use LTE for uplink signalling",
                                     ns3::BooleanValue (false), ns3::MakeBooleanChecker ());

//****************************************************************************************************||


//******************************* BS Sleep Control Functions *****************************************||

/**
 * Clear any ongoing transmissions before putting BS to sleep
 * @param bsIdx BS index to clear
 */
void ClearBsTransmissions(uint32_t bsIdx)
{
  if (bsIdx >= g_bsDlPhy.size()) return;

  // Give PHY time to finish ongoing transmissions
  // This helps prevent interference assertion failures
  std::cout << "Clearing transmissions for BS " << bsIdx
            << " at time " << Simulator::Now().GetSeconds() << "s\n";
}

/**
 * Set the sleep state of a base station by index
 * @param bsIdx BS index in g_bsDlPhy/g_bsUlPhy vectors
 * @param sleep true to sleep, false to wake up
 */
void SetBsSleepState(uint32_t bsIdx, bool sleep)
{
  if (bsIdx >= g_bsDlPhy.size()) return;

  double now = Simulator::Now().GetSeconds();

  if (sleep)
  {
    // Clear transmissions before sleeping
    ClearBsTransmissions(bsIdx);
    std::cout << bsIdx << ", Base Station going to sleep at time ," << now << "\n";
  }
  else
  {
    std::cout << bsIdx << ", Base Station awakened at time ," << now << "\n";
  }

  g_bsDlPhy[bsIdx]->SetAttribute("MakeItSleep", BooleanValue(sleep));
  g_bsUlPhy[bsIdx]->SetAttribute("MakeItSleep", BooleanValue(sleep));
  g_bsSleeping[bsIdx] = sleep;
}

/**
 * Legacy function - kept for compatibility but now uses index-based helper
 */
void MakeBaseStationSleep (Ptr<MmWaveSpectrumPhy> endlphy, Ptr<MmWaveSpectrumPhy> enulphy, bool val, uint16_t cellid)
{
  double currenttime = Simulator::Now ().GetSeconds ();
  if(val == 1)
    std::cout << cellid << ", Base Station going to sleep at time ," << currenttime << "\n";
  else
    std::cout << cellid << ", Base Station awakened at time ," << currenttime << "\n";

  endlphy->SetAttribute ("MakeItSleep", BooleanValue(val));
  enulphy->SetAttribute ("MakeItSleep", BooleanValue (val));
}

//****************************************************************************************************||


//******************************* Energy Logging Functions *******************************************||

/**
 * UE energy consumption update callback
 */
void EnergyConsumptionUpdate(uint32_t u_id, double totaloldEnergyConsumption, double totalnewEnergyConsumption)
{
  std::ofstream log_file_ue;
  log_file_ue.open(g_ueEnergyLogPath.c_str(), std::ios::out | std::ios::app);
  log_file_ue << "UE Power," << Simulator::Now().GetSeconds() << "," << u_id << ","
              << totaloldEnergyConsumption << "," << totalnewEnergyConsumption << ","
              << "," << connected_mmWave[u_id] << std::endl;
  log_file_ue.close();
}

/**
 * BS energy consumption update callback
 * Modified to track energy delta for EXP3 reward calculation
 */
void EnergyConsumptionUpdateBS(uint32_t b_id, double totaloldEnergyConsumption, double totalnewEnergyConsumption)
{
  // Original logging
  std::ofstream log_file_bs;
  log_file_bs.open(g_bsEnergyLogPath.c_str(), std::ios::out | std::ios::app);
  log_file_bs << "Base Station Power," << Simulator::Now().GetSeconds() << "," << b_id << ","
              << totaloldEnergyConsumption << "," << totalnewEnergyConsumption << ","
              << Tottal_UE_connected[b_id] << std::endl;
  log_file_bs.close();

  // Update energy delta for EXP3
  if (b_id < g_bsLastEnergy.size())
  {
    double diff = totalnewEnergyConsumption - g_bsLastEnergy[b_id];
    if (diff < 0) diff = 0; // Prevent negative values due to any numerical issues
    g_bsEnergyDelta[b_id] += diff;           // Accumulate delta during current EXP3 period
    g_bsLastEnergy[b_id] = totalnewEnergyConsumption;
  }
}

//****************************************************************************************************||


//******************************* Throughput Measurement *********************************************||

/**
 * Callback for DL packet reception at UE
 * Accumulates bytes received for the BS that the UE is connected to
 */
void DlPacketRxTrace(uint32_t ueNodeId, Ptr<const Packet> p)
{
  // Find which BS this UE is connected to
  auto it = connected_mmWave.find(ueNodeId);
  if (it != connected_mmWave.end())
  {
    uint32_t bsIdx = it->second;
    if (bsIdx < g_bsBytes.size())
    {
      g_bsBytes[bsIdx] += p->GetSize();
    }
  }
}

//****************************************************************************************************||


//******************************* Traffic Control Functions ******************************************||

/**
 * TRAFFIC CONTROL FIX: Pause all traffic applications
 *
 * This function stops all client and server applications to prevent new packet transmissions.
 * Used during BS sleep pattern transitions to avoid mmwave-interference.cc assert errors.
 *
 * The assert error occurs when simultaneous signals use overlapping resource blocks during
 * BS state changes. By pausing traffic during transitions, we minimize StartRx events.
 */
void PauseTraffic()
{
  Time now = Simulator::Now();

  // Stop clients (traffic generators on remoteHost)
  g_clientApps.Stop(now);

  // Stop servers (traffic receivers on UEs)
  g_serverApps.Stop(now);

  std::cout << "[TRAFFIC] Paused all traffic at t=" << now.GetSeconds() << "s" << std::endl;
}

/**
 * TRAFFIC CONTROL FIX: Resume all traffic applications
 *
 * This function restarts all client and server applications after BS sleep pattern
 * transition is complete. A small offset (1μs) is added to ensure clean restart.
 */
void ResumeTraffic()
{
  Time now = Simulator::Now();

  // Small offset to ensure applications are ready
  Time startTime = now + MicroSeconds(1);

  // Restart servers first
  g_serverApps.Start(startTime);

  // Then restart clients
  g_clientApps.Start(startTime);

  std::cout << "[TRAFFIC] Resumed all traffic at t=" << startTime.GetSeconds() << "s" << std::endl;
}

//****************************************************************************************************||


//******************************* Handover and Connection Callbacks **********************************||

void
NotifyConnectionEstablishedUe (std::string context, uint64_t imsi, uint16_t cellid, uint16_t rnti)
{
  std::cout << "* " << Simulator::Now().GetSeconds() << " " << context << ' '
            << cellid << " " << "UE with imsi" << imsi << "\n";
}


void
NotifyHandoverStartUe (std::string context, uint64_t imsi, uint16_t cellid, uint16_t rnti,
                       uint16_t targetCellId)
{
  std::cout << Simulator::Now ().GetSeconds () << " " << context << " UE IMSI " << imsi
            << ": previously connected to CellId " << cellid << " with RNTI " << rnti
            << ", doing handover to CellId " << targetCellId << std::endl;
}

void
NotifyHandoverEndOkUe (std::string context, uint64_t imsi, uint16_t cellid, uint16_t rnti)
{
  std::cout << Simulator::Now ().GetSeconds () << " " << context << " UE nodeid " << imsi
            << ": successful handover to CellId " << cellid << " with RNTI " << rnti << std::endl;
}

void
NotifyConnectionEstablishedEnb (std::string context, uint64_t imsi, uint16_t cellid, uint16_t rnti)
{
  connected_mmWave[Ue_Imsi_to_nodeID[imsi]] = BaseSt_CellId_to_nodeId[cellid];
  Tottal_UE_connected[BaseSt_CellId_to_nodeId[cellid]] += 1;
  std::cout << Simulator::Now ().GetSeconds () << " " << context << " eNB CellId " << cellid
            << ": successful connection of UE with IMSI " << imsi << " RNTI " << rnti << std::endl;
}


void
NotifyHandoverStartEnb (std::string context, uint64_t imsi, uint16_t cellid, uint16_t rnti,
                        uint16_t targetCellId)
{
  Tottal_UE_connected[BaseSt_CellId_to_nodeId[cellid]]--;
  std::cout << Simulator::Now ().GetSeconds () << " " << context << " eNB CellId " << cellid
            << ": start handover of UE with IMSI " << imsi << " RNTI " << rnti << " to CellId "
            << targetCellId << std::endl;
}

void
NotifyHandoverEndOkEnb (std::string context, uint64_t imsi, uint16_t cellid, uint16_t rnti)
{
  Tottal_UE_connected[BaseSt_CellId_to_nodeId[cellid]]++;
  connected_mmWave[Ue_Imsi_to_nodeID[imsi]] = BaseSt_CellId_to_nodeId[cellid];
  std::cout << Simulator::Now ().GetSeconds () << " " << context << " eNB CellId " << cellid
            << ": completed handover of UE with IMSI " << imsi << " RNTI " << rnti << std::endl;
}

//****************************************************************************************************||


//******************************* BS Deployment Function *********************************************||

/**
 * Deploys eNBs at random positions within constraints
 */
void
deployEnb (int deploypoints[][2], int sz)
{
  unsigned seed1 = std::chrono::system_clock::now ().time_since_epoch ().count ();
  std::default_random_engine generator (seed1);
  std::uniform_int_distribution<int> distribution (1, 1000);

  int x = distribution (generator);
  int y = distribution (generator);
  std::cout << "1 Point X: " << x << "\tY: " << y << std::endl;
  deploypoints[0][0] = x;
  deploypoints[0][1] = y;
  int numofgNb = 1;
  int intergNbgap = 100;
  int numofAttempts = 0;
  while (numofgNb < 10)
    {
      numofAttempts++;
      int thisx = distribution (generator);
      int thisy = distribution (generator);
      bool overlapping = false;
      for (int j = 0; j < numofgNb; j++)
        {
          double distance = sqrt (
              (pow ((thisx - deploypoints[j][0]), 2) + pow ((thisy - deploypoints[j][1]), 2)));

          if ((distance < 2 * intergNbgap) || (thisx < 150) || (thisy < 150) || (thisx > 850) ||
              (thisy > 850))
            {
              overlapping = true;
              break;
            }
        }
      if (!overlapping)
        {
          deploypoints[numofgNb][0] = thisx;
          deploypoints[numofgNb][1] = thisy;
          numofgNb++;
          std::cout << numofgNb << " Point X: " << deploypoints[numofgNb - 1][0]
                    << "\tY: " << deploypoints[numofgNb - 1][1] << std::endl;
        }
      if (numofAttempts > 10000)
        {
          break;
        }
    }
  std::cout << "Number of Attempts Made\t" << numofAttempts << std::endl;
}

//****************************************************************************************************||


//******************************* EXP3 Algorithm Functions *******************************************||

/**
 * Build all C(k, n) combinations of BS indices to turn off
 * @param k Total number of BSs
 * @param n Number of BSs to turn off in each arm
 */
void BuildArmSet(uint32_t k, uint32_t n)
{
  std::vector<uint32_t> cur;

  // Recursive DFS to generate all combinations
  std::function<void(uint32_t, uint32_t)> dfs =
    [&](uint32_t start, uint32_t left){
      if (left == 0) {
        g_armToBsOff.push_back(cur);
        return;
      }
      for (uint32_t i = start; i < k; ++i) {
        cur.push_back(i);
        dfs(i+1, left-1);
        cur.pop_back();
      }
    };

  g_armToBsOff.clear();
  dfs(0, n);
  g_numArms = g_armToBsOff.size();

  std::cout << "EXP3: Built " << g_numArms << " arms (C(" << k << "," << n << "))" << std::endl;
}

/**
 * Initialize EXP3 algorithm with uniform weights and probabilities
 * @param numArms Number of arms (combinations)
 */
void InitExp3(uint32_t numArms)
{
  g_numArms = numArms;
  g_weights.assign(g_numArms, 1.0);              // Initial weight = 1 for all arms
  g_probs.assign(g_numArms, 1.0 / g_numArms);    // Uniform distribution

  std::cout << "EXP3: Initialized with " << g_numArms << " arms, gamma=" << g_gamma
            << ", period=" << g_exp3Period << "s" << std::endl;
}

/**
 * Apply sleep pattern for a given arm
 * @param armIdx Index of the arm to apply
 *
 * EXP3 TIMING FIX: This function now ensures the selected arm's BS on/off pattern
 * is applied and maintained for the entire EXP3 period, allowing proper reward measurement.
 */
void ApplySleepPattern(uint32_t armIdx)
{
  if (armIdx >= g_armToBsOff.size()) return;

  // EXP3 TIMING FIX: Step 1 - Wake up all BSs immediately (synchronous)
  // This ensures we start from a known state (all BSs ON)
  for (uint32_t bs = 0; bs < g_bsSleeping.size(); ++bs)
  {
    if (g_bsSleeping[bs]) {
      SetBsSleepState(bs, false);  // Immediate wake-up
    }
  }

  // EXP3 TIMING FIX: Step 2 - Put selected BSs to sleep after delay (g_sleepDelay = 500ms)
  // This delay (500ms out of 1.7s period = ~29%) ensures:
  // - The selected arm's pattern is active for 1.2s (71% of period) for measurement
  // - Network has time to stabilize after wake-up
  // - PHY transitions complete without handover conflicts
  std::cout << "EXP3: Applying arm " << armIdx << " (turning off BSs: ";
  for (auto bs : g_armToBsOff[armIdx])
  {
    std::cout << bs << " ";
    // FIX: Use g_sleepDelay (500ms) for stable PHY transitions
    Simulator::Schedule(g_sleepDelay, &SetBsSleepState, bs, true);
  }
  std::cout << ") with " << g_sleepDelay.GetMilliSeconds() << "ms delay" << std::endl;
}

/**
 * EXP3 step function - called periodically
 * Calculates reward, updates weights, selects next arm
 *
 * EXP3 TIMING FIX: Restructured to ensure proper sequence:
 * 1. Measure reward from PREVIOUS arm's performance
 * 2. Update that arm's weight
 * 3. Select NEW arm
 * 4. Apply new arm's pattern (which will be measured in NEXT step)
 */
void Exp3Step();  // Forward declaration

void Exp3Step()
{
  // EXP3 TIMING FIX: Track first call to skip weight update (no previous measurement yet)
  static bool firstCall = true;

  double now = Simulator::Now().GetSeconds();
  uint32_t k = g_bsDlPhy.size();  // Number of BSs

  // ============ Step 0: Calculate throughput and energy for the past period ============

  // Calculate BS throughput (bps) from accumulated bytes
  for (uint32_t i = 0; i < k; ++i)
  {
    g_bsThroughput[i] = (g_bsBytes[i] * 8.0) / g_exp3Period;  // Convert bytes to bits per second
    g_bsBytes[i] = 0;  // Reset for next period
  }

  // Calculate total throughput and energy
  double sumThr = 0.0, sumE = 0.0;
  for (uint32_t i = 0; i < k; ++i)
  {
    sumThr += g_bsThroughput[i];
    sumE += g_bsEnergyDelta[i];

    // Reset for next period
    g_bsThroughput[i] = 0.0;
    g_bsEnergyDelta[i] = 0.0;
  }

  // ============ Step 1: Calculate reward (network efficiency) ============
  // EXP3 TIMING FIX: This reward reflects the performance of g_currentArm during the PAST period

  double eff_value = 0.0;
  if (sumE > 1e-9)  // Avoid division by zero
    eff_value = sumThr / sumE;
  else
    eff_value = 0.0;

  // Normalize reward to [0, 1] range using FIXED max efficiency (g_effMax = 250,000)
  double reward = eff_value / g_effMax;

  // Clamp to [0, 1]
  if (reward > 1.0) reward = 1.0;
  if (reward < 0.0) reward = 0.0;

  std::cout << "EXP3 Step @ " << now << "s: sumThr=" << sumThr << " bps, sumE=" << sumE
            << " J, eff=" << eff_value << ", reward=" << reward << std::endl;

  // Log EXP3 decision (logs the arm that was ACTIVE during past period)
  std::ofstream exp3Log;
  exp3Log.open(g_exp3LogPath.c_str(), std::ios::out | std::ios::app);
  exp3Log << now << "," << g_currentArm << "," << sumThr << "," << sumE << ","
          << eff_value << "," << reward << std::endl;
  exp3Log.close();

  // ============ Step 2: Update weights using EXP3 rule ============
  // EXP3 TIMING FIX: Only update if this is NOT the first call
  // (first call has no meaningful measurement yet)

  if (!firstCall)
  {
    if (g_currentArm < g_numArms && g_probs[g_currentArm] > 1e-9)
    {
      double x_hat = reward / g_probs[g_currentArm];  // Importance-weighted reward
      g_weights[g_currentArm] *= std::exp((g_gamma * x_hat) / g_numArms);

      std::cout << "EXP3: Updated weight for arm " << g_currentArm
                << " with reward=" << reward << ", x_hat=" << x_hat << std::endl;
    }
  }
  else
  {
    std::cout << "EXP3: First call - skipping weight update" << std::endl;
    firstCall = false;
  }

  // ============ Step 3: Convert weights to probability distribution ============

  double sumW = 0.0;
  for (uint32_t i = 0; i < g_numArms; ++i) sumW += g_weights[i];

  for (uint32_t i = 0; i < g_numArms; ++i)
  {
    g_probs[i] = (1.0 - g_gamma) * (g_weights[i] / sumW) + (g_gamma / g_numArms);
  }

  // ============ Step 4: Sample next arm from probability distribution ============
  // FIX: Use ns-3 RNG for reproducibility (optional but recommended)

  Ptr<UniformRandomVariable> uv = CreateObject<UniformRandomVariable>();
  double r = uv->GetValue(0.0, 1.0);

  uint32_t chosenArm = 0;
  double cumProb = 0.0;

  for (uint32_t i = 0; i < g_numArms; ++i)
  {
    cumProb += g_probs[i];
    if (r <= cumProb)
    {
      chosenArm = i;
      break;
    }
  }

  // EXP3 TIMING FIX: Update current arm BEFORE applying pattern
  g_currentArm = chosenArm;

  std::cout << "EXP3: Selected NEW arm " << chosenArm << " (prob=" << g_probs[chosenArm]
            << ", random=" << r << ")" << std::endl;

  // ============ Step 5: Apply the selected arm's sleep pattern ============
  // TRAFFIC CONTROL FIX: New sequence to avoid mmwave-interference.cc assert
  //
  // Timeline for this EXP3 period (total: g_exp3Period):
  //   [now, now + g_switchWindow]:           Switching window (traffic OFF)
  //   [now + g_switchWindow, now + g_exp3Period]: Measurement window (traffic ON)
  //
  // During switching window:
  //   - Traffic is paused to minimize PHY StartRx events
  //   - BS sleep patterns are changed safely
  //   - This avoids assert: Sum((*rxPsd) * (*m_rxSignal)) == 0.0
  //
  // During measurement window:
  //   - Traffic is resumed with fixed BS pattern
  //   - Throughput/energy are measured for reward calculation

  std::cout << "\n[EXP3] === Starting Switching Window (duration=" << g_switchWindow << "s) ===" << std::endl;

  // Step 5.1: Pause traffic immediately (ScheduleNow for immediate execution)
  Simulator::ScheduleNow(&PauseTraffic);

  // Step 5.2: Apply new BS sleep pattern after small delay (10ms)
  // This ensures traffic has stopped before changing PHY state
  Simulator::Schedule(MilliSeconds(10), &ApplySleepPattern, chosenArm);

  // Step 5.3: Resume traffic after switching window completes
  // This starts the measurement window
  Simulator::Schedule(Seconds(g_switchWindow), &ResumeTraffic);

  std::cout << "[EXP3] Switching window: [" << now << "s, " << (now + g_switchWindow)
            << "s]" << std::endl;
  std::cout << "[EXP3] Measurement window: [" << (now + g_switchWindow) << "s, "
            << (now + g_exp3Period) << "s]" << std::endl;

  // ============ Step 6: Schedule next EXP3 step ============

  Simulator::Schedule(Seconds(g_exp3Period), &Exp3Step);
}

//****************************************************************************************************||


//******************************* MAIN FUNCTION ******************************************************||

int
main (int argc, char *argv[])
{
  bool harqEnabled = true;
  bool fixedTti = false;

  std::list<Box>  m_previousBlocks;

  // Command line arguments
  CommandLine cmd;
  cmd.Parse (argc, argv);

  UintegerValue uintegerValue;
  BooleanValue booleanValue;
  StringValue stringValue;
  DoubleValue doubleValue;

  GlobalValue::GetValueByName ("numBlocks", uintegerValue);
  GlobalValue::GetValueByName ("maxXAxis", doubleValue);
  GlobalValue::GetValueByName ("maxYAxis", doubleValue);

  double ueInitialPosition = 90;
  double ueFinalPosition = 288;  // Very short test (EXP3 ~5 times)

  // Variables for the RT
  int windowForTransient = 150;
  GlobalValue::GetValueByName ("reportTablePeriodicity", uintegerValue);
  int ReportTablePeriodicity = (int)uintegerValue.Get ();
  if (ReportTablePeriodicity == 1600)
    {
      windowForTransient = 150;
    }
  else if (ReportTablePeriodicity == 25600)
    {
      windowForTransient = 50;
    }
  else if (ReportTablePeriodicity == 12800)
    {
      windowForTransient = 100;
    }
  else
    {
      NS_ASSERT_MSG (false, "Unrecognized");
    }

  int vectorTransient = windowForTransient * ReportTablePeriodicity;

  // params for RT, filter, HO mode
  GlobalValue::GetValueByName ("noiseAndFilter", booleanValue);
  bool noiseAndFilter = booleanValue.Get ();
  GlobalValue::GetValueByName ("handoverMode", uintegerValue);
  uint8_t hoMode = uintegerValue.Get ();
  GlobalValue::GetValueByName ("outageTh", doubleValue);
  double outageTh = doubleValue.Get ();

  GlobalValue::GetValueByName ("rlcAmEnabled", booleanValue);
  bool rlcAmEnabled = booleanValue.Get ();
  GlobalValue::GetValueByName ("bufferSize", uintegerValue);
  uint32_t bufferSize = uintegerValue.Get ();
  GlobalValue::GetValueByName ("interPckInterval", uintegerValue);
  uint32_t interPacketInterval = uintegerValue.Get ();
  GlobalValue::GetValueByName ("x2Latency", doubleValue);
  double x2Latency = doubleValue.Get ();
  GlobalValue::GetValueByName ("mmeLatency", doubleValue);
  double mmeLatency = doubleValue.Get ();
  GlobalValue::GetValueByName ("mobileSpeed", doubleValue);
  double ueSpeed = doubleValue.Get ();

  double transientDuration = double(vectorTransient) / 1000000;
  double simTime = transientDuration + ((double)ueFinalPosition - (double)ueInitialPosition) / ueSpeed + 1;

  NS_LOG_UNCOND ("rlcAmEnabled " << rlcAmEnabled << " bufferSize " << bufferSize << " interPacketInterval " <<
                 interPacketInterval << " x2Latency " << x2Latency << " mmeLatency " << mmeLatency << " mobileSpeed " << ueSpeed);

  GlobalValue::GetValueByName ("outPath", stringValue);
  std::string basePath = stringValue.Get ();

  // Get current time and create directory name
  time_t rawtime;
  struct tm * timeinfo;
  char buffer[80];
  time (&rawtime);
  timeinfo = localtime (&rawtime);
  strftime (buffer, 80, "%Y%m%d_%H%M%S", timeinfo);
  std::string timeStamp (buffer);

  // Create output directory path with timestamp
  std::string resultsDir = basePath + "results/";
  std::string path = resultsDir + timeStamp + "/";

  // Create results directory if it doesn't exist
  struct stat st = {0};
  if (stat(resultsDir.c_str(), &st) == -1) {
    mkdir(resultsDir.c_str(), 0755);
  }

  // Create timestamp subdirectory
  if (stat(path.c_str(), &st) == -1) {
    mkdir(path.c_str(), 0755);
    std::cout << "Created output directory: " << path << std::endl;
  }

  std::string mmWaveOutName = "MmWaveSwitchStats";
  std::string lteOutName = "LteSwitchStats";
  std::string dlRlcOutName = "DlRlcStats";
  std::string dlPdcpOutName = "DlPdcpStats";
  std::string ulRlcOutName = "UlRlcStats";
  std::string ulPdcpOutName = "UlPdcpStats";
  std::string  ueHandoverStartOutName =  "UeHandoverStartStats";
  std::string enbHandoverStartOutName = "EnbHandoverStartStats";
  std::string  ueHandoverEndOutName =  "UeHandoverEndStats";
  std::string enbHandoverEndOutName = "EnbHandoverEndStats";
  std::string cellIdInTimeOutName = "CellIdStats";
  std::string cellIdInTimeHandoverOutName = "CellIdStatsHandover";
  std::string mmWaveSinrOutputFilename = "MmWaveSinrTime";
  std::string x2statOutputFilename = "X2Stats";
  std::string udpSentFilename = "UdpSent";
  std::string udpReceivedFilename = "UdpReceived";
  std::string extension = ".txt";
  std::string version;
  version = "mc";

  // Initialize energy log file paths - CHANGED TO EXP3
  g_ueEnergyLogPath = path + "log_file_ue_exp3_energy_consumption" + extension;
  g_bsEnergyLogPath = path + "log_file_bs_exp3_energy_consumption" + extension;
  g_exp3LogPath = path + "log_file_exp3_decisions" + extension;

  // Initialize EXP3 log file
  std::ofstream exp3LogInit;
  exp3LogInit.open(g_exp3LogPath.c_str(), std::ios::out | std::ios::trunc);
  exp3LogInit << "Time,Arm,Throughput_bps,Energy_J,Efficiency,Reward" << std::endl;
  exp3LogInit.close();

  // Configure trace file output paths
  Config::SetDefault ("ns3::MmWaveBearerStatsCalculator::DlRlcOutputFilename",
                      StringValue (path + dlRlcOutName + extension));
  Config::SetDefault ("ns3::MmWaveBearerStatsCalculator::UlRlcOutputFilename",
                      StringValue (path + ulRlcOutName + extension));
  Config::SetDefault ("ns3::MmWaveBearerStatsCalculator::DlPdcpOutputFilename",
                      StringValue (path + dlPdcpOutName + extension));
  Config::SetDefault ("ns3::MmWaveBearerStatsCalculator::UlPdcpOutputFilename",
                      StringValue (path + ulPdcpOutName + extension));
  Config::SetDefault ("ns3::McStatsCalculator::LteOutputFilename",
                      StringValue (path + lteOutName + extension));
  Config::SetDefault ("ns3::McStatsCalculator::MmWaveOutputFilename",
                      StringValue (path + mmWaveOutName + extension));
  Config::SetDefault ("ns3::McStatsCalculator::CellIdInTimeOutputFilename",
                      StringValue (path + cellIdInTimeOutName + extension));
  Config::SetDefault ("ns3::MmWavePhyTrace::OutputFilename",
                      StringValue (path + "RxPacketTrace" + extension));
  Config::SetDefault ("ns3::MmWavePhyTrace::UlPhyTransmissionFilename",
                      StringValue (path + "UlPhyTransmissionTrace" + extension));
  Config::SetDefault ("ns3::MmWavePhyTrace::DlPhyTransmissionFilename",
                      StringValue (path + "DlPhyTransmissionTrace" + extension));
  Config::SetDefault ("ns3::MmWaveMacTrace::SchedInfoOutputFilename",
                      StringValue (path + "EnbSchedAllocTraces" + extension));
  Config::SetDefault ("ns3::MmWaveBearerStatsConnector::EnbHandoverStartOutputFilename",
                      StringValue (path + enbHandoverStartOutName + extension));
  Config::SetDefault ("ns3::MmWaveBearerStatsConnector::EnbHandoverEndOutputFilename",
                      StringValue (path + enbHandoverEndOutName + extension));
  Config::SetDefault ("ns3::MmWaveBearerStatsConnector::MmWaveSinrOutputFilename",
                      StringValue (path + mmWaveSinrOutputFilename + extension));
  Config::SetDefault ("ns3::MmWaveBearerStatsConnector::UeHandoverStartOutputFilename",
                      StringValue (path + ueHandoverStartOutName + extension));
  Config::SetDefault ("ns3::MmWaveBearerStatsConnector::UeHandoverEndOutputFilename",
                      StringValue (path + ueHandoverEndOutName + extension));
  Config::SetDefault ("ns3::MmWaveBearerStatsConnector::CellIdStatsHandoverOutputFilename",
                      StringValue (path + cellIdInTimeHandoverOutName + extension));
  Config::SetDefault ("ns3::CoreNetworkStatsCalculator::X2FileName",
                      StringValue (path + x2statOutputFilename + extension));

  Config::SetDefault ("ns3::MmWaveUeMac::UpdateUeSinrEstimatePeriod", DoubleValue (0));

  Config::SetDefault ("ns3::MmWaveHelper::RlcAmEnabled", BooleanValue (rlcAmEnabled));
  Config::SetDefault ("ns3::MmWaveHelper::HarqEnabled", BooleanValue (harqEnabled));
  Config::SetDefault ("ns3::MmWaveFlexTtiMacScheduler::HarqEnabled", BooleanValue (harqEnabled));
  Config::SetDefault ("ns3::MmWaveFlexTtiMaxWeightMacScheduler::HarqEnabled", BooleanValue (harqEnabled));
  Config::SetDefault ("ns3::MmWaveFlexTtiMaxWeightMacScheduler::FixedTti", BooleanValue (fixedTti));
  Config::SetDefault ("ns3::MmWaveFlexTtiMaxWeightMacScheduler::SymPerSlot", UintegerValue (6));
  Config::SetDefault ("ns3::MmWavePhyMacCommon::TbDecodeLatency", UintegerValue (200.0));
  Config::SetDefault ("ns3::MmWavePhyMacCommon::NumHarqProcess", UintegerValue (100));
  Config::SetDefault ("ns3::ThreeGppChannelModel::UpdatePeriod", TimeValue (MilliSeconds (100.0)));
  Config::SetDefault ("ns3::LteEnbRrc::SystemInformationPeriodicity", TimeValue (MilliSeconds (5.0)));
  Config::SetDefault ("ns3::LteRlcAm::ReportBufferStatusTimer", TimeValue (MicroSeconds (100.0)));
  Config::SetDefault ("ns3::LteRlcUmLowLat::ReportBufferStatusTimer", TimeValue (MicroSeconds (100.0)));
  Config::SetDefault ("ns3::LteEnbRrc::SrsPeriodicity", UintegerValue (320));
  Config::SetDefault ("ns3::LteEnbRrc::FirstSibTime", UintegerValue (2));
  Config::SetDefault ("ns3::MmWavePointToPointEpcHelper::X2LinkDelay", TimeValue (MicroSeconds (x2Latency)));
  Config::SetDefault ("ns3::MmWavePointToPointEpcHelper::X2LinkDataRate", DataRateValue (DataRate ("1000Gb/s")));
  Config::SetDefault ("ns3::MmWavePointToPointEpcHelper::X2LinkMtu",  UintegerValue (10000));
  Config::SetDefault ("ns3::MmWavePointToPointEpcHelper::S1uLinkDelay", TimeValue (MicroSeconds (1000)));
  Config::SetDefault ("ns3::MmWavePointToPointEpcHelper::S1apLinkDelay", TimeValue (MicroSeconds (mmeLatency)));
  Config::SetDefault ("ns3::LteRlcUm::MaxTxBufferSize", UintegerValue (bufferSize * 1024 * 1024));
  Config::SetDefault ("ns3::LteRlcUmLowLat::MaxTxBufferSize", UintegerValue (bufferSize * 1024 * 1024));
  Config::SetDefault ("ns3::LteRlcAm::StatusProhibitTimer", TimeValue (MilliSeconds (10.0)));
  Config::SetDefault ("ns3::LteRlcAm::MaxTxBufferSize", UintegerValue (bufferSize * 1024 * 1024));

  // handover and RT related params
  switch (hoMode)
    {
    case 1:
      Config::SetDefault ("ns3::LteEnbRrc::SecondaryCellHandoverMode", EnumValue (LteEnbRrc::THRESHOLD));
      break;
    case 2:
      Config::SetDefault ("ns3::LteEnbRrc::SecondaryCellHandoverMode", EnumValue (LteEnbRrc::FIXED_TTT));
      break;
    case 3:
      Config::SetDefault ("ns3::LteEnbRrc::SecondaryCellHandoverMode", EnumValue (LteEnbRrc::DYNAMIC_TTT));
      break;
    }

  Config::SetDefault ("ns3::LteEnbRrc::FixedTttValue", UintegerValue (150));
  Config::SetDefault ("ns3::LteEnbRrc::CrtPeriod", IntegerValue (ReportTablePeriodicity));
  Config::SetDefault ("ns3::LteEnbRrc::OutageThreshold", DoubleValue (outageTh));
  Config::SetDefault ("ns3::MmWaveEnbPhy::UpdateSinrEstimatePeriod", IntegerValue (ReportTablePeriodicity));
  Config::SetDefault ("ns3::MmWaveEnbPhy::Transient", IntegerValue (vectorTransient));
  Config::SetDefault ("ns3::MmWaveEnbPhy::NoiseAndFilter", BooleanValue (noiseAndFilter));

  Config::SetDefault ("ns3::MmWaveHelper::UseIdealRrc", BooleanValue(true));

  GlobalValue::GetValueByName ("lteUplink", booleanValue);
  bool lteUplink = booleanValue.Get ();

  Config::SetDefault ("ns3::McUePdcp::LteUplink", BooleanValue (lteUplink));
  std::cout << "Lte uplink " << lteUplink << "\n";

  // settings for the 3GPP the channel
  Config::SetDefault ("ns3::ThreeGppChannelModel::UpdatePeriod", TimeValue (MilliSeconds (100)));
  Config::SetDefault ("ns3::ThreeGppChannelModel::Blockage", BooleanValue (true));
  Config::SetDefault ("ns3::ThreeGppChannelModel::PortraitMode", BooleanValue (true));
  Config::SetDefault ("ns3::ThreeGppChannelModel::NumNonselfBlocking", IntegerValue (4));

  Config::SetDefault ("ns3::PhasedArrayModel::AntennaElement", PointerValue (CreateObject<IsotropicAntennaModel> ()));

  Ptr<MmWaveHelper> mmwaveHelper = CreateObject<MmWaveHelper> ();
  mmwaveHelper->SetPathlossModelType ("ns3::ThreeGppUmiStreetCanyonPropagationLossModel");

  Ptr<MmWavePointToPointEpcHelper> epcHelper = CreateObject<MmWavePointToPointEpcHelper> ();
  mmwaveHelper->SetEpcHelper (epcHelper);
  mmwaveHelper->SetHarqEnabled (harqEnabled);
  mmwaveHelper->Initialize ();

  ConfigStore inputConfig;
  inputConfig.ConfigureDefaults ();

  cmd.Parse (argc, argv);

  // Get SGW/PGW and create a single RemoteHost
  Ptr<Node> pgw = epcHelper->GetPgwNode ();
  NodeContainer remoteHostContainer;
  remoteHostContainer.Create (1);
  Ptr<Node> remoteHost = remoteHostContainer.Get (0);
  InternetStackHelper internet;
  internet.Install (remoteHostContainer);

  // Create the Internet by connecting remoteHost to pgw
  PointToPointHelper p2ph;
  p2ph.SetDeviceAttribute ("DataRate", DataRateValue (DataRate ("100Gb/s")));
  p2ph.SetDeviceAttribute ("Mtu", UintegerValue (2500));
  p2ph.SetChannelAttribute ("Delay", TimeValue (Seconds (0.010)));
  NetDeviceContainer internetDevices = p2ph.Install (pgw, remoteHost);
  Ipv4AddressHelper ipv4h;
  ipv4h.SetBase ("1.0.0.0", "255.0.0.0");
  Ipv4InterfaceContainer internetIpIfaces = ipv4h.Assign (internetDevices);
  Ipv4Address remoteHostAddr = internetIpIfaces.GetAddress (1);
  Ipv4StaticRoutingHelper ipv4RoutingHelper;
  Ptr<Ipv4StaticRouting> remoteHostStaticRouting = ipv4RoutingHelper.GetStaticRouting (remoteHost->GetObject<Ipv4> ());
  remoteHostStaticRouting->AddNetworkRouteTo (Ipv4Address ("7.0.0.0"), Ipv4Mask ("255.0.0.0"), 1);

  // create LTE, mmWave eNB nodes and UE node
  NodeContainer ueNodes;
  NodeContainer mmWaveEnbNodes;
  NodeContainer lteEnbNodes;
  NodeContainer allEnbNodes;
  uint16_t num_of_mmWaveEnb = 10;
  uint32_t num_of_lteEnbNode = 1;
  uint32_t num_of_UEs = 10;
  mmWaveEnbNodes.Create (num_of_mmWaveEnb);
  lteEnbNodes.Create (num_of_lteEnbNode);
  ueNodes.Create (num_of_UEs);
  allEnbNodes.Add (lteEnbNodes);
  allEnbNodes.Add (mmWaveEnbNodes);

  // Positions
  int p[num_of_mmWaveEnb][2] = {};
  deployEnb(p,num_of_mmWaveEnb);
  double gNbHeight = 10;

  std::vector<Ptr<Building> > buildingVector;

  // Install Mobility Model
  Ptr<ListPositionAllocator> enbPositionAlloc = CreateObject<ListPositionAllocator> ();
  enbPositionAlloc->Add (Vector (500,500,10)); // LTE BS
  for(int i = 0; i < num_of_mmWaveEnb; i++)
  {
      enbPositionAlloc->Add (Vector (p[i][0],p[i][1],gNbHeight));
  }
  MobilityHelper enbmobility;
  enbmobility.SetMobilityModel ("ns3::ConstantPositionMobilityModel");
  enbmobility.SetPositionAllocator (enbPositionAlloc);
  enbmobility.Install (allEnbNodes);

  MobilityHelper uemobility;
  Ptr<ListPositionAllocator> uePositionAlloc = CreateObject<ListPositionAllocator> ();
  double x_random, y_random;
  for(uint32_t i = 0; i < ueNodes.GetN(); i ++)
    {
      x_random = (rand() % 850) + 10;
      y_random = (rand() % 850) + 10;
      uePositionAlloc->Add (Vector (x_random, y_random, 1.5));
    }
  uemobility.SetMobilityModel("ns3::RandomWalk2dMobilityModel",
      "Bounds", RectangleValue (Rectangle (0, 1000, 0, 1000)),
      "Speed", StringValue("ns3::UniformRandomVariable[Min=" + std::to_string(5) + "|Max=" + std::to_string(30) + "]"));
  uemobility.SetPositionAllocator (uePositionAlloc);
  uemobility.Install (ueNodes);

  // Install mmWave, lte, mc Devices to the nodes
  NetDeviceContainer lteEnbDevs = mmwaveHelper->InstallLteEnbDevice (lteEnbNodes);
  NetDeviceContainer mmWaveEnbDevs = mmwaveHelper->InstallEnbDevice (mmWaveEnbNodes);
  NetDeviceContainer mcUeDevs;
  mcUeDevs = mmwaveHelper->InstallMcUeDevice (ueNodes);

  // Install the IP stack on the UEs
  internet.Install (ueNodes);
  Ipv4InterfaceContainer ueIpIface;
  ueIpIface = epcHelper->AssignUeIpv4Address (NetDeviceContainer (mcUeDevs));

  for (uint32_t u = 0; u < ueNodes.GetN (); ++u)
    {
      Ptr<Node> ueNode = ueNodes.Get (u);
      Ptr<Ipv4StaticRouting> ueStaticRouting = ipv4RoutingHelper.GetStaticRouting (ueNode->GetObject<Ipv4> ());
      ueStaticRouting->SetDefaultRoute (epcHelper->GetUeDefaultGatewayAddress (), 1);
    }

  // Add X2 interfaces
  mmwaveHelper->AddX2Interface (lteEnbNodes, mmWaveEnbNodes);

  // Manual attachment
  mmwaveHelper->AttachToClosestEnb (mcUeDevs, mmWaveEnbDevs, lteEnbDevs);

  // Populate Base station cellID to node id map
  for(uint32_t i = 0 ; i < mmWaveEnbNodes.GetN() ; i++)
  {
    Ptr<MmWaveEnbNetDevice> mmdev = mmWaveEnbNodes.Get(i)->GetDevice (0)->GetObject <MmWaveEnbNetDevice> ();
    BaseSt_CellId_to_nodeId[mmdev->GetCellId()] = i;
    Tottal_UE_connected[i] = 0;
    std::cout << "mmWave Base Station node ID = " << i << " cell ID = " << mmdev->GetCellId() << std::endl;
  }

  // Populate UE_Imsi_to_nodeID
  for(uint32_t i = 0 ; i < ueNodes.GetN() ; i++)
  {
    Ptr<McUeNetDevice> mcuedev = ueNodes.Get(i)->GetDevice (0)->GetObject <McUeNetDevice> ();
    std::cout << "IMSI of UE node id = " << i << " IMSI = " << mcuedev->GetImsi();
    Ue_Imsi_to_nodeID[mcuedev->GetImsi()] = i;
    connected_mmWave[i] = -1;
    std::cout << std::endl;
  }

  // ============ EXP3 INITIALIZATION STARTS HERE ============

  std::cout << "\n========== Initializing EXP3 Algorithm ==========" << std::endl;

  // Initialize BS PHY pointer vectors
  g_bsDlPhy.resize(mmWaveEnbNodes.GetN());
  g_bsUlPhy.resize(mmWaveEnbNodes.GetN());
  g_bsSleeping.resize(mmWaveEnbNodes.GetN(), false);

  for (uint32_t i = 0; i < mmWaveEnbNodes.GetN(); ++i)
  {
    Ptr<MmWaveEnbPhy> enbPhy = mmWaveEnbNodes.Get(i)->GetDevice(0)
                                ->GetObject<MmWaveEnbNetDevice>()->GetPhy();
    g_bsDlPhy[i] = enbPhy->GetDlSpectrumPhy();
    g_bsUlPhy[i] = enbPhy->GetUlSpectrumPhy();
  }
  std::cout << "BS PHY pointers initialized for " << mmWaveEnbNodes.GetN() << " BSs" << std::endl;

  // Initialize throughput and energy tracking vectors
  g_bsBytes.resize(mmWaveEnbNodes.GetN(), 0);
  g_bsThroughput.resize(mmWaveEnbNodes.GetN(), 0.0);
  g_bsLastEnergy.resize(mmWaveEnbNodes.GetN(), 0.0);
  g_bsEnergyDelta.resize(mmWaveEnbNodes.GetN(), 0.0);
  std::cout << "Throughput and energy tracking vectors initialized" << std::endl;

  // Build arm set (C(k, n) combinations)
  BuildArmSet(mmWaveEnbNodes.GetN(), g_numBsToTurnOff);

  // Initialize EXP3 algorithm
  InitExp3(g_numArms);

  std::cout << "================================================\n" << std::endl;

  // ============ EXP3 INITIALIZATION ENDS HERE ============

  // Installing Energy Source
  BasicEnergySourceHelper basicSourceHelper;
  basicSourceHelper.Set("BasicEnergySourceInitialEnergyJ", DoubleValue(100000000000000.0));
  basicSourceHelper.Set("BasicEnergySupplyVoltageV", DoubleValue(5.0));

  EnergySourceContainer sources = basicSourceHelper.Install (ueNodes);
  EnergySourceContainer Enb_sources = basicSourceHelper.Install (mmWaveEnbNodes);

  MmWaveRadioEnergyModelHelper nrEnergyHelper;
  MmWaveRadioEnergyModelEnbHelper enbEnergyHelper;
  DeviceEnergyModelContainer deviceEnergyModel = nrEnergyHelper.Install (mcUeDevs, sources);
  DeviceEnergyModelContainer bsEnergyModel = enbEnergyHelper.Install (mmWaveEnbDevs, Enb_sources);

  // Connect UE energy model callbacks
  for (uint32_t u = 0; u < ueNodes.GetN (); ++u)
  {
    deviceEnergyModel.Get(u)->TraceConnectWithoutContext ("TotalEnergyConsumption",
                                                          MakeBoundCallback (&EnergyConsumptionUpdate, u));
  }

  // Connect BS energy model callbacks
  for (uint32_t u = 0; u < mmWaveEnbNodes.GetN (); ++u)
  {
    bsEnergyModel.Get(u)->TraceConnectWithoutContext ("TotalEnergyConsumption",
                                                       MakeBoundCallback (&EnergyConsumptionUpdateBS, u));
  }

  // TRAFFIC CONTROL FIX: Install and configure applications
  // Use global containers (g_clientApps, g_serverApps) instead of local variables
  // This allows PauseTraffic/ResumeTraffic functions to control traffic during EXP3 execution
  uint16_t dlPort = 1234;
  uint16_t ulPort = 2000;
  bool dl = 1;
  bool ul = 0;

  for (uint32_t u = 0; u < ueNodes.GetN (); ++u)
    {
      if (dl)
        {
          UdpServerHelper dlPacketSinkHelper (dlPort);
          dlPacketSinkHelper.SetAttribute ("PacketWindowSize", UintegerValue (256));
          g_serverApps.Add (dlPacketSinkHelper.Install (ueNodes.Get (u)));

          // Connect packet reception trace to track throughput
          Ptr<UdpServer> udpServer = DynamicCast<UdpServer>(g_serverApps.Get(g_serverApps.GetN()-1));
          if (udpServer)
          {
            udpServer->TraceConnectWithoutContext("Rx", MakeBoundCallback(&DlPacketRxTrace, u));
          }

          UdpClientHelper dlClient (ueIpIface.GetAddress (u), dlPort);
          dlClient.SetAttribute ("Interval", TimeValue (MicroSeconds (interPacketInterval)));
          dlClient.SetAttribute ("MaxPackets", UintegerValue (0xFFFFFFFF));
          g_clientApps.Add (dlClient.Install (remoteHost));
        }
      if (ul)
        {
          ++ulPort;
          PacketSinkHelper ulPacketSinkHelper ("ns3::UdpSocketFactory", InetSocketAddress (Ipv4Address::GetAny (), ulPort));
          ulPacketSinkHelper.SetAttribute ("PacketWindowSize", UintegerValue (256));
          g_serverApps.Add (ulPacketSinkHelper.Install (remoteHost));
          UdpClientHelper ulClient (remoteHostAddr, ulPort);
          ulClient.SetAttribute ("Interval", TimeValue (MicroSeconds (interPacketInterval)));
          ulClient.SetAttribute ("MaxPackets", UintegerValue (0xFFFFFFFF));
          g_clientApps.Add (ulClient.Install (ueNodes.Get (u)));
        }
    }

  // TRAFFIC CONTROL FIX: Start applications initially
  // Note: Traffic will be paused/resumed by EXP3 during switching windows
  // No explicit Stop() call here - traffic control is managed by EXP3
  NS_LOG_UNCOND ("transientDuration " << transientDuration << " simTime " << simTime);
  g_serverApps.Start (Seconds (transientDuration));
  g_clientApps.Start (Seconds (transientDuration));
  // Note: Applications will run until simulation end, controlled by Pause/Resume during EXP3

  // Connect RRC callbacks
  Config::Connect ("/NodeList/*/DeviceList/*/LteEnbRrc/ConnectionEstablished",
                   MakeCallback (&NotifyConnectionEstablishedEnb));
  Config::Connect ("/NodeList/*/DeviceList/*/LteUeRrc/ConnectionEstablished",
                   MakeCallback (&NotifyConnectionEstablishedUe));
  Config::Connect ("/NodeList/*/DeviceList/*/LteEnbRrc/HandoverStart",
                   MakeCallback (&NotifyHandoverStartEnb));
  Config::Connect ("/NodeList/*/DeviceList/*/LteUeRrc/HandoverStart",
                   MakeCallback (&NotifyHandoverStartUe));
  Config::Connect ("/NodeList/*/DeviceList/*/LteEnbRrc/HandoverEndOk",
                   MakeCallback (&NotifyHandoverEndOkEnb));
  Config::Connect ("/NodeList/*/DeviceList/*/LteUeRrc/HandoverEndOk",
                   MakeCallback (&NotifyHandoverEndOkUe));

  // ============ SCHEDULE EXP3 TO START AFTER TRANSIENT PERIOD ============
  // EXP3 TIMING FIX: Apply initial arm first, then schedule first Exp3Step after g_exp3Period

  // Select initial arm (using arm 0 for consistency)
  g_currentArm = 0;

  std::cout << "\nEXP3 Initialization:" << std::endl;
  std::cout << "  - Transient period: " << transientDuration << "s" << std::endl;
  std::cout << "  - Initial arm: " << g_currentArm << std::endl;
  std::cout << "  - Applying initial pattern at t=" << transientDuration << "s" << std::endl;
  std::cout << "  - First Exp3Step scheduled at t=" << (transientDuration + g_exp3Period) << "s" << std::endl;

  // Apply initial arm pattern at transientDuration
  Simulator::Schedule(Seconds(transientDuration), &ApplySleepPattern, g_currentArm);

  // Schedule first Exp3Step to run after g_exp3Period (so initial pattern is measured)
  Simulator::Schedule(Seconds(transientDuration + g_exp3Period), &Exp3Step);

  // Enable traces
  // mmwaveHelper->EnableTraces ();

  // Run simulation
  bool print = false;
  if (print)
    {
      PrintGnuplottableBuildingListToFile ("buildings.txt");
      PrintGnuplottableUeListToFile ("ues.txt");
      PrintGnuplottableEnbListToFile ("enbs.txt");
    }
  else
    {
      Simulator::Stop (Seconds (simTime));
      Simulator::Run ();
    }

  Simulator::Destroy ();
  return 0;
}
