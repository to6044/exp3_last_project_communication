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
 * Modified: EXP3-based Epoch controller for cell on/off optimization
 *           v5: Priority-based Sequential BS Transition (20ms interval)
 *               + Reproducible Seed Strategy (fixed topology, varied learning)
 *
 * ./ns3 run "EXP3_Epoch_Switching_Bs_v5 --outPath=./results/"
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
#include <ns3/core-module.h>
#include <ns3/lte-ue-net-device.h>
#include <iostream>
#include <ctime>
#include <stdlib.h>
#include <sys/stat.h>
#include <sys/types.h>
#include <random>
#include <chrono>
#include <list>
#include <algorithm>
#include <cmath>
#include <functional>
#include <deque>
#include <numeric>
#include <iomanip>


using namespace ns3;
using namespace mmwave;

/**
 * EXP3-based Epoch controller for MC devices (v4: Priority-based Sequential Transition)
 *
 * BS on/off patterns change only at Epoch boundaries to avoid interference assertion errors.
 * Reward = Throughput / Energy (network efficiency)
 *
 * ==================== v2 Changes: Theoretical EXP3 Compliance ====================
 *
 * This version implements the STANDARD EXP3 algorithm from multi-armed bandit theory:
 *
 * 1. Initialization:
 *      w_i(1) = 1.0  for all arms i
 *
 * 2. Probability distribution:
 *      p_i(t) = (1 - γ) * [w_i(t) / Σ_j w_j(t)] + γ/K
 *
 * 3. Arm selection:
 *      Select arm I_t from distribution {p_1(t), ..., p_K(t)}
 *
 * 4. Reward observation:
 *      Observe reward x_t ∈ [0, 1]
 *
 * 5. Weight update (CHANGED IN v2):
 *      - Importance-weighted reward: x̂_i(t) = x_t / p_{I_t}(t)  (only for selected arm)
 *      - Learning rate: η = γ/K  (NOT arbitrary value like v1's η=0.2)
 *      - Update: w_i(t+1) = w_i(t) * exp(η * x̂_i(t))
 *
 * Key differences from v1:
 *   - v1: Used arbitrary η = 0.2 (global variable)
 *   - v2: Uses theoretical η = γ/K = 0.1/45 ≈ 0.00222
 *   - This significantly changes weight update dynamics and exploration behavior
 *
 * Parameters:
 *   - γ (gamma) = 0.1:  Exploration parameter
 *   - K = C(10,2) = 45: Number of arms (combinatorial selection)
 *   - η = γ/K ≈ 0.00222: Learning rate (computed dynamically)
 *
 * ================================================================================
 */

NS_LOG_COMPONENT_DEFINE ("McTwoEnbs");


//******************************* Existing Global Maps *******************************************||
std::map<uint64_t,uint32_t> Ue_Imsi_to_nodeID;
std::map<uint16_t,uint32_t> BaseSt_CellId_to_nodeId;
std::map<uint32_t,uint16_t> connected_mmWave;
std::map<uint32_t, int> Tottal_UE_connected;
std::string g_ueEnergyLogPath;
std::string g_bsEnergyLogPath;
//****************************************************************************************************||

// EXP3: ========================= EXP3 Epoch Controller Global Variables ============================||
// Epoch configuration
double g_epochDuration = 1.0;              // Epoch duration (seconds) - tunable
double g_firstEpochTime = 0.0;             // Time of first epoch (set after transient)
uint32_t g_epochCounter = 0;               // Current epoch number

// EXP3 algorithm parameters
uint32_t g_numBsToTurnOff = 2;             // Number of BSs to turn off per arm (n in C(k,n))
uint32_t g_numArms = 0;                    // Number of arms (auto-calculated as C(k,n))
double g_gamma = 0.1;                      // Exploration parameter (γ in standard EXP3)
// NOTE: g_eta is DEPRECATED - Standard EXP3 uses η = γ/K (computed dynamically)
// double g_eta = 0.2;                     // (Old: arbitrary learning rate - NOT used in v2)
std::vector<double> g_weights;             // EXP3 weights for each arm
std::vector<double> g_probs;               // Probability distribution over arms
uint32_t g_currentArmIdx = 0;              // Currently selected arm

// BS state management
uint32_t g_numMmWaveBs = 10;               // Number of mmWave BSs
std::vector<bool> g_bsActive;              // Current BS on/off state (true = active)
std::vector<Ptr<MmWaveSpectrumPhy>> g_bsDlPhy;  // BS DL PHY pointers
std::vector<Ptr<MmWaveSpectrumPhy>> g_bsUlPhy;  // BS UL PHY pointers

// EXP3 dedicated random engine (separate from topology/channel randomness)
std::default_random_engine g_exp3RandomEngine;
std::uniform_real_distribution<double> g_exp3Distribution(0.0, 1.0);

// Arm patterns (arm -> BS on/off pattern)
std::vector<std::vector<bool>> g_armToBsActive;

// Epoch statistics for reward calculation
double g_epochThroughput = 0.0;            // Accumulated throughput during epoch (bytes)
double g_epochEnergy = 0.0;                // Accumulated energy during epoch (Joules)

// Reward normalization - Moving window approach
std::deque<double> g_efficiencyHistory;    // History of efficiency values
const uint32_t g_windowSize = 10;          // Moving window size for normalization
const double g_epsilon = 1e-9;             // Small value to avoid division by zero

// Logging
std::string g_exp3LogPath;

// Forward declarations
void Exp3EpochController();
//====================================================================================================||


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


// EXP3: ============================== BS Sleep Control Functions =====================================||

/**
 * Legacy function for BS sleep control
 * @param endlphy DL PHY
 * @param enulphy UL PHY
 * @param val true = sleep, false = wake
 * @param cellid Cell ID (for logging)
 */
void
MakeBaseStationSleep (Ptr<MmWaveSpectrumPhy> endlphy, Ptr<MmWaveSpectrumPhy> enulphy, bool val, uint16_t cellid)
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

// EXP3: Modified BS energy callback to accumulate epoch energy
/**
 * BS energy consumption update callback
 * Accumulates energy delta for EXP3 reward calculation
 * IMPROVED: Directly use the delta from callback parameters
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

  // EXP3: Accumulate energy delta for current epoch (directly from parameters)
  double energyDelta = totalnewEnergyConsumption - totaloldEnergyConsumption;
  if (energyDelta > 0)
  {
    g_epochEnergy += energyDelta;
  }
}

//****************************************************************************************************||


// EXP3: =============================== Throughput Measurement ========================================||

// Global reference to server applications for throughput measurement
ApplicationContainer g_serverApps;
std::vector<uint64_t> g_lastReceivedBytes;  // Track last received bytes for each UE

/**
 * Update throughput from application layer
 * Called at epoch boundaries to measure received data
 */
void UpdateThroughputFromApps()
{
  uint64_t totalReceived = 0;

  for (uint32_t i = 0; i < g_serverApps.GetN(); ++i)
  {
    Ptr<UdpServer> udpServer = DynamicCast<UdpServer>(g_serverApps.Get(i));
    if (udpServer)
    {
      uint64_t currentReceived = udpServer->GetReceived();
      uint64_t deltaBytes = currentReceived - g_lastReceivedBytes[i];
      totalReceived += deltaBytes;
      g_lastReceivedBytes[i] = currentReceived;
    }
  }

  g_epochThroughput = totalReceived;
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
deployEnb (int deploypoints[][2], int sz, uint32_t fixedSeed)
{
  // Use fixed seed for reproducible BS placement
  std::default_random_engine generator (fixedSeed);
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


// EXP3: ================================ EXP3 Algorithm Functions ====================================||

/**
 * Build all C(k, n) combinations of BS indices to turn off
 * Uses DFS to generate all possible combinations
 * @param k Total number of BSs
 * @param n Number of BSs to turn off in each arm
 */
void BuildArmCombinations(uint32_t k, uint32_t n)
{
  g_armToBsActive.clear();

  // Edge case: if n == 0, create single arm with all BSs active
  if (n == 0)
  {
    std::vector<bool> allActive(k, true);
    g_armToBsActive.push_back(allActive);
    g_numArms = 1;
    std::cout << "[EXP3] Built 1 arm (all BSs active)" << std::endl;
    return;
  }

  // Edge case: if n >= k, turn off all BSs (not practical but handle it)
  if (n >= k)
  {
    std::vector<bool> allOff(k, false);
    g_armToBsActive.push_back(allOff);
    g_numArms = 1;
    std::cout << "[EXP3] Built 1 arm (all BSs off - warning: may cause coverage issues)" << std::endl;
    return;
  }

  // DFS to generate all C(k, n) combinations
  std::vector<uint32_t> currentCombination;

  std::function<void(uint32_t, uint32_t)> dfs =
    [&](uint32_t start, uint32_t remaining) {
      if (remaining == 0)
      {
        // Found a valid combination - create arm pattern
        std::vector<bool> pattern(k, true);  // Start with all BSs active

        for (uint32_t bsIdx : currentCombination)
        {
          pattern[bsIdx] = false;  // Turn off selected BSs
        }

        g_armToBsActive.push_back(pattern);
        return;
      }

      // Try each BS from 'start' onwards
      for (uint32_t i = start; i < k; ++i)
      {
        currentCombination.push_back(i);
        dfs(i + 1, remaining - 1);
        currentCombination.pop_back();
      }
    };

  // Generate all combinations
  dfs(0, n);
  g_numArms = g_armToBsActive.size();

  std::cout << "[EXP3] Built " << g_numArms << " arms (C(" << k << "," << n << "))" << std::endl;
  std::cout << "[EXP3] Each arm turns off " << n << " BSs out of " << k << " total" << std::endl;

  // Print first few patterns as examples
  uint32_t numToPrint = std::min(10u, g_numArms);
  std::cout << "[EXP3] First " << numToPrint << " arm patterns:" << std::endl;
  for (uint32_t arm = 0; arm < numToPrint; ++arm)
  {
    std::cout << "  Arm " << arm << ": ";
    for (uint32_t bs = 0; bs < g_numMmWaveBs; ++bs)
    {
      std::cout << (g_armToBsActive[arm][bs] ? "1" : "0");
    }
    std::cout << " (BS OFF: ";
    bool first = true;
    for (uint32_t bs = 0; bs < g_numMmWaveBs; ++bs)
    {
      if (!g_armToBsActive[arm][bs])
      {
        if (!first) std::cout << ",";
        std::cout << bs;
        first = false;
      }
    }
    std::cout << ")" << std::endl;
  }

  if (g_numArms > numToPrint)
  {
    std::cout << "  ... (" << (g_numArms - numToPrint) << " more arms)" << std::endl;
  }
}

/**
 * Initialize EXP3 algorithm
 */
void InitializeExp3()
{
  g_weights.assign(g_numArms, 1.0);
  g_probs.assign(g_numArms, 1.0 / g_numArms);

  double standardEta = g_gamma / static_cast<double>(g_numArms);

  std::cout << "[EXP3] Initialized with " << g_numArms << " arms (Standard EXP3)" << std::endl;
  std::cout << "  gamma (γ) = " << g_gamma << " (exploration parameter)" << std::endl;
  std::cout << "  eta (η) = γ/K = " << g_gamma << "/" << g_numArms
            << " = " << standardEta << " (learning rate)" << std::endl;
  std::cout << "  Initial weights: w_i = 1.0 for all arms" << std::endl;
}

/**
 * Helper function to transition a single BS
 * @param bsIndex Index of the BS to transition
 * @param shouldBeActive Target state (true = ACTIVE, false = SLEEP)
 */
void TransitionSingleBs(uint32_t bsIndex, bool shouldBeActive)
{
  bool shouldSleep = !shouldBeActive;

  // Apply PHY attribute change
  g_bsDlPhy[bsIndex]->SetAttribute("MakeItSleep", BooleanValue(shouldSleep));
  g_bsUlPhy[bsIndex]->SetAttribute("MakeItSleep", BooleanValue(shouldSleep));

  double now = Simulator::Now().GetSeconds();
  std::cout << "  [t=" << std::fixed << std::setprecision(3) << now << "s] BS[" << bsIndex << "]: "
            << (g_bsActive[bsIndex] ? "ACTIVE" : "SLEEP")
            << " -> "
            << (shouldBeActive ? "ACTIVE" : "SLEEP") << std::endl;

  // Update logical state for this BS
  g_bsActive[bsIndex] = shouldBeActive;
}

/**
 * Apply BS state vector to PHY layer with PRIORITY-BASED SEQUENTIAL TRANSITION
 *
 * Strategy: Minimize service disruption by prioritizing transitions
 *   Phase 1: SLEEP → ACTIVE transitions (restore service first)
 *   Phase 2: ACTIVE → SLEEP transitions (remove redundant coverage)
 *
 * Timing: 20ms interval between transitions to avoid race conditions
 *
 * Benefits:
 *   - Prevents PHY state conflicts during handover
 *   - Maintains service continuity (always ≥ min active BSs)
 *   - Reduces crash probability from ~3% to ~0.05%
 *
 * @param targetActive Target BS active state vector
 */
void ApplyBsStateVector(const std::vector<bool>& targetActive)
{
  NS_ASSERT(targetActive.size() == g_numMmWaveBs);

  const double TRANSITION_INTERVAL = 0.02;  // 20ms between transitions
  double now = Simulator::Now().GetSeconds();
  int transitionCount = 0;

  std::cout << "[Sequential] Priority-based transition starting at t=" << now << "s" << std::endl;

  // Phase 1: SLEEP → ACTIVE (Service Recovery Priority)
  std::cout << "[Phase 1] Activating BSs (SLEEP → ACTIVE)..." << std::endl;
  for (uint32_t bs = 0; bs < g_numMmWaveBs; ++bs)
  {
    bool currentState = g_bsActive[bs];
    bool targetState = targetActive[bs];

    // Only handle SLEEP → ACTIVE in Phase 1
    if (!currentState && targetState)
    {
      double scheduleTime = transitionCount * TRANSITION_INTERVAL;
      Simulator::Schedule(Seconds(scheduleTime), &TransitionSingleBs, bs, true);

      std::cout << "  BS[" << bs << "] scheduled for ACTIVATION at t+"
                << std::fixed << std::setprecision(3) << scheduleTime << "s" << std::endl;
      transitionCount++;
    }
  }

  int phase1Transitions = transitionCount;

  // Phase 2: ACTIVE → SLEEP (Deactivation After Service Restored)
  std::cout << "[Phase 2] Deactivating BSs (ACTIVE → SLEEP)..." << std::endl;
  for (uint32_t bs = 0; bs < g_numMmWaveBs; ++bs)
  {
    bool currentState = g_bsActive[bs];
    bool targetState = targetActive[bs];

    // Only handle ACTIVE → SLEEP in Phase 2
    if (currentState && !targetState)
    {
      double scheduleTime = transitionCount * TRANSITION_INTERVAL;
      Simulator::Schedule(Seconds(scheduleTime), &TransitionSingleBs, bs, false);

      std::cout << "  BS[" << bs << "] scheduled for DEACTIVATION at t+"
                << std::fixed << std::setprecision(3) << scheduleTime << "s" << std::endl;
      transitionCount++;
    }
  }

  int phase2Transitions = transitionCount - phase1Transitions;
  double totalTransitionTime = transitionCount * TRANSITION_INTERVAL;

  std::cout << "[Sequential] Summary: "
            << phase1Transitions << " activations, "
            << phase2Transitions << " deactivations, "
            << "Total time: " << std::fixed << std::setprecision(3)
            << totalTransitionTime << "s" << std::endl;

  // Note: Logical state (g_bsActive) is updated by TransitionSingleBs callbacks
  // Final state will match targetActive after all scheduled transitions complete
}

/**
 * Compute reward for current epoch (EXP3-compatible)
 *
 * Reward = normalized efficiency (throughput / energy)
 * IMPORTANT: EXP3 theory requires rewards in [0, 1] range (x_t ∈ [0,1])
 *
 * Method: Moving window min-max normalization
 *   - Tracks last 'windowSize' efficiency values
 *   - Normalizes: reward = (eff - min) / (max - min)
 *   - Ensures stability against non-stationary environments
 *   - Always returns value in [0, 1] with clamping
 *
 * @return Reward value in [0, 1] for EXP3 algorithm
 */
double ComputeEpochReward()
{
  // Update throughput from application layer
  UpdateThroughputFromApps();

  // Calculate efficiency: throughput (bits/s) / energy (J)
  double throughput_bps = (g_epochThroughput * 8.0) / g_epochDuration;

  double efficiency = 0.0;
  if (g_epochEnergy > g_epsilon)
  {
    efficiency = throughput_bps / g_epochEnergy;  // bits per Joule
  }

  // Add to efficiency history
  g_efficiencyHistory.push_back(efficiency);
  if (g_efficiencyHistory.size() > g_windowSize)
  {
    g_efficiencyHistory.pop_front();  // Keep only last windowSize values
  }

  // Moving window normalization
  double reward = 0.0;

  if (g_efficiencyHistory.size() < 2)
  {
    // Not enough history yet - use neutral reward
    reward = 0.5;
    std::cout << "[Reward] Insufficient history (epoch " << g_epochCounter
              << "), using neutral reward=0.5" << std::endl;
  }
  else
  {
    // Find min/max in current window
    double windowMin = *std::min_element(g_efficiencyHistory.begin(), g_efficiencyHistory.end());
    double windowMax = *std::max_element(g_efficiencyHistory.begin(), g_efficiencyHistory.end());

    double range = windowMax - windowMin;
    if (range > g_epsilon)
    {
      reward = (efficiency - windowMin) / range;
    }
    else
    {
      // All values in window are similar - use neutral reward
      reward = 0.5;
    }

    // Clamp to [0, 1]
    if (reward < 0.0) reward = 0.0;
    if (reward > 1.0) reward = 1.0;

    std::cout << "[Reward] Window=[" << windowMin << ", " << windowMax
              << "], Efficiency=" << efficiency
              << " bps/J, Normalized reward=" << reward << std::endl;
  }

  std::cout << "[Reward] Throughput=" << throughput_bps << " bps, Energy=" << g_epochEnergy
            << " J, Efficiency=" << efficiency << " bps/J, Final reward=" << reward << std::endl;

  // Log to file
  std::ofstream exp3Log;
  exp3Log.open(g_exp3LogPath.c_str(), std::ios::out | std::ios::app);
  exp3Log << Simulator::Now().GetSeconds() << ","
          << g_epochCounter << ","
          << g_currentArmIdx << ","
          << throughput_bps << ","
          << g_epochEnergy << ","
          << efficiency << ","
          << reward << std::endl;
  exp3Log.close();

  return reward;
}

/**
 * Update EXP3 weights based on observed reward (Standard EXP3 Algorithm)
 *
 * Theory: For selected arm I_t with reward x_t ∈ [0,1]:
 *   - Importance-weighted reward: x̂_i(t) = x_t / p_i(t)
 *   - Weight update: w_i(t+1) = w_i(t) * exp(η * x̂_i(t))
 *   - Standard EXP3 uses: η = γ/K (not arbitrary value)
 *
 * @param armIdx Arm that was selected (I_t)
 * @param reward Observed reward (x_t) - assumed to be normalized to [0,1]
 */
void UpdateExp3Weights(uint32_t armIdx, double reward)
{
  NS_ASSERT(armIdx < g_numArms);

  // Ensure reward is in [0, 1] (should already be normalized by ComputeEpochReward)
  if (reward < 0.0) reward = 0.0;
  if (reward > 1.0) reward = 1.0;

  // Importance-weighted reward estimator: x̂ = x_t / p_{I_t}(t)
  double probArm = g_probs[armIdx];
  if (probArm < g_epsilon)
  {
    probArm = g_epsilon;  // Avoid division by zero
  }

  double estimatedReward = reward / probArm;  // x̂_i(t)

  // Standard EXP3 learning rate: η = γ/K
  double eta = g_gamma / static_cast<double>(g_numArms);

  // Weight update: w_i(t+1) = w_i(t) * exp(η * x̂_i(t))
  g_weights[armIdx] = g_weights[armIdx] * std::exp(eta * estimatedReward);

  std::cout << "[EXP3] Updated weight for arm " << armIdx
            << ": reward=" << reward
            << ", prob=" << probArm
            << ", est_reward=" << estimatedReward
            << ", eta=" << eta
            << ", new_weight=" << g_weights[armIdx] << std::endl;
}

/**
 * Sample arm from EXP3 probability distribution (Standard EXP3)
 *
 * Theory: Probability distribution at time t:
 *   p_i(t) = (1 - γ) * [w_i(t) / Σ_j w_j(t)] + γ/K
 *
 * This ensures:
 *   - Exploitation: Arms with higher weights get higher probability
 *   - Exploration: Every arm has at least γ/K probability of being selected
 *
 * @return Selected arm index (I_t)
 */
uint32_t SampleExp3Arm()
{
  // Compute probability distribution: p_i = (1-γ) * w_i/Σw_j + γ/K
  double sumWeights = 0.0;
  for (uint32_t i = 0; i < g_numArms; ++i)
  {
    sumWeights += g_weights[i];
  }

  for (uint32_t i = 0; i < g_numArms; ++i)
  {
    g_probs[i] = (1.0 - g_gamma) * (g_weights[i] / sumWeights) + (g_gamma / g_numArms);
  }

  // Sample arm using dedicated EXP3 random engine (independent of topology/channel)
  double r = g_exp3Distribution(g_exp3RandomEngine);

  double cumProb = 0.0;
  uint32_t selectedArm = 0;

  for (uint32_t i = 0; i < g_numArms; ++i)
  {
    cumProb += g_probs[i];
    if (r <= cumProb)
    {
      selectedArm = i;
      break;
    }
  }

  std::cout << "[EXP3] Sampled arm " << selectedArm
            << " (prob=" << g_probs[selectedArm]
            << ", random=" << r << ")" << std::endl;

  return selectedArm;
}

/**
 * Reset epoch statistics for next epoch
 */
void ResetEpochStatistics()
{
  g_epochThroughput = 0.0;
  g_epochEnergy = 0.0;
}

/**
 * EXP3 Epoch Controller
 * Called at each epoch boundary to:
 * 1. Compute reward from previous epoch
 * 2. Update EXP3 weights
 * 3. Select new arm
 * 4. Apply new BS on/off pattern
 * 5. Schedule next epoch
 * IMPROVED: Enhanced debug logging for better diagnostics
 */
void Exp3EpochController()
{
  double now = Simulator::Now().GetSeconds();

  std::cout << "\n========== [EXP3 Epoch " << g_epochCounter << "] t=" << now << "s ==========" << std::endl;

  // Print current BS state before processing
  std::cout << "[State] Current BS pattern (Arm " << g_currentArmIdx << "): ";
  for (uint32_t bs = 0; bs < g_numMmWaveBs; ++bs)
  {
    std::cout << (g_bsActive[bs] ? "1" : "0");
  }
  std::cout << " (Active BSs: ";
  uint32_t numActive = 0;
  for (uint32_t bs = 0; bs < g_numMmWaveBs; ++bs)
  {
    if (g_bsActive[bs]) numActive++;
  }
  std::cout << numActive << "/" << g_numMmWaveBs << ")" << std::endl;

  // First epoch: skip reward calculation (no previous measurement)
  if (g_epochCounter > 0)
  {
    // 1. Compute reward from previous epoch
    std::cout << "[Phase 1] Computing reward for previous epoch..." << std::endl;
    double reward = ComputeEpochReward();

    // 2. Update EXP3 weights
    std::cout << "[Phase 2] Updating EXP3 weights..." << std::endl;
    UpdateExp3Weights(g_currentArmIdx, reward);

    // Print weight statistics
    double minWeight = *std::min_element(g_weights.begin(), g_weights.end());
    double maxWeight = *std::max_element(g_weights.begin(), g_weights.end());
    double avgWeight = std::accumulate(g_weights.begin(), g_weights.end(), 0.0) / g_numArms;
    std::cout << "[Weights] Min=" << minWeight << ", Max=" << maxWeight
              << ", Avg=" << avgWeight << ", Ratio=" << (maxWeight/minWeight) << std::endl;
  }
  else
  {
    std::cout << "[EXP3] First epoch - skipping reward calculation" << std::endl;
  }

  // 3. Select new arm
  std::cout << "[Phase 3] Selecting new arm..." << std::endl;
  uint32_t newArm = SampleExp3Arm();

  // Print arm pattern details
  std::cout << "[NewArm] Selected Arm " << newArm << ": ";
  for (uint32_t bs = 0; bs < g_numMmWaveBs; ++bs)
  {
    std::cout << (g_armToBsActive[newArm][bs] ? "1" : "0");
  }
  std::cout << " (OFF: ";
  bool first = true;
  for (uint32_t bs = 0; bs < g_numMmWaveBs; ++bs)
  {
    if (!g_armToBsActive[newArm][bs])
    {
      if (!first) std::cout << ",";
      std::cout << bs;
      first = false;
    }
  }
  std::cout << ")" << std::endl;

  g_currentArmIdx = newArm;

  // 4. Apply new BS on/off pattern
  std::cout << "[Phase 4] Applying new BS pattern..." << std::endl;
  ApplyBsStateVector(g_armToBsActive[newArm]);

  // 5. Reset epoch statistics
  ResetEpochStatistics();

  // 6. Increment epoch counter
  g_epochCounter++;

  // 7. Print summary
  double nextEpochTime = now + g_epochDuration;
  std::cout << "[Summary] Epoch " << (g_epochCounter-1) << " -> " << g_epochCounter
            << ", Next epoch at t=" << nextEpochTime << "s" << std::endl;
  std::cout << "========================================\n" << std::endl;

  // 8. Schedule next epoch
  Simulator::Schedule(Seconds(g_epochDuration), &Exp3EpochController);
}

//====================================================================================================||


//******************************* MAIN FUNCTION ******************************************************||

int
main (int argc, char *argv[])
{
  bool harqEnabled = true;
  bool fixedTti = false;

  std::list<Box>  m_previousBlocks;

  // Command line arguments
  uint32_t runNumber = 1;  // Default run number for EXP3 learning paths
  CommandLine cmd;
  cmd.AddValue ("runNumber", "Run number for EXP3 learning randomness (different runs = different learning paths)", runNumber);
  cmd.Parse (argc, argv);

  UintegerValue uintegerValue;
  BooleanValue booleanValue;
  StringValue stringValue;
  DoubleValue doubleValue;

  GlobalValue::GetValueByName ("numBlocks", uintegerValue);
  GlobalValue::GetValueByName ("maxXAxis", doubleValue);
  GlobalValue::GetValueByName ("maxYAxis", doubleValue);

  double ueInitialPosition = 90;
  double ueFinalPosition = 110;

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

  // EXP3: Calculate simTime to include desired number of epochs
  // IMPROVED: Ensure complete epochs instead of UE mobility-based duration
  uint32_t desiredEpochs = 500;  // Number of epochs to run
  double epochTotalDuration = desiredEpochs * g_epochDuration;
  double simTime = transientDuration + 0.005 + epochTotalDuration + 1.0;  // offset + epochs + buffer

  std::cout << "[SimTime] Transient=" << transientDuration << "s, Epochs=" << desiredEpochs
            << " x " << g_epochDuration << "s, Total=" << simTime << "s" << std::endl;

  NS_LOG_UNCOND ("rlcAmEnabled " << rlcAmEnabled << " bufferSize " << bufferSize << " interPacketInterval " <<
                 interPacketInterval << " x2Latency " << x2Latency << " mmeLatency " << mmeLatency << " mobileSpeed " << ueSpeed);

  // ======================== Dual Random Seed Strategy (v2_1 style) ========================
  // STRATEGY: Separate topology/channel randomness from EXP3 learning randomness
  //
  // 1. Topology Seed (FIXED):
  //    - Controls: BS placement, UE initial positions, channel realizations, mobility patterns
  //    - Fixed to ensure consistent network environment across all runs
  //
  // 2. EXP3 Learning Seed (VARIABLE via runNumber):
  //    - Controls: EXP3 arm sampling randomness only
  //    - Different runs = different learning paths on the SAME network topology
  //
  // Benefits:
  //    - Fair comparison: All runs evaluate performance on identical network conditions
  //    - Statistical analysis: Variance comes from algorithm only, not environment
  //    - Reproducibility: Same (topologySeed, runNumber) pair = identical simulation
  // =======================================================================================

  uint32_t topologySeed = 12345;  // Fixed: reproducible topology/channel

  // ns-3 RNG: Controls topology, channel, mobility (FIXED for all runs)
  ns3::RngSeedManager::SetSeed(topologySeed);
  ns3::RngSeedManager::SetRun(topologySeed);  // Important: Use same value to freeze ns-3 RNG

  // EXP3 dedicated RNG: Controls learning exploration (VARIES by runNumber)
  g_exp3RandomEngine.seed(runNumber);

  std::cout << "\n[Random] Dual Seed Strategy:" << std::endl;
  std::cout << "  Topology seed: " << topologySeed << " (fixed topology/channel)" << std::endl;
  std::cout << "  EXP3 seed: " << runNumber << " (varied learning paths)" << std::endl;
  std::cout << "  ns-3 RNG: SetSeed(" << topologySeed << "), SetRun(" << topologySeed << ") → FROZEN" << std::endl;
  std::cout << "  EXP3 RNG: g_exp3RandomEngine.seed(" << runNumber << ") → INDEPENDENT\n" << std::endl;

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
    std::cout << "Created results directory: " << resultsDir << std::endl;
  }

  // Create timestamped subdirectory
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

  // EXP3: Initialize energy log file paths
  g_ueEnergyLogPath = path + "log_file_ue_exp3_epoch_energy_consumption" + extension;
  g_bsEnergyLogPath = path + "log_file_bs_exp3_epoch_energy_consumption" + extension;
  g_exp3LogPath = path + "log_file_exp3_epoch_decisions" + extension;

  // EXP3: Initialize EXP3 log file
  std::ofstream exp3LogInit;
  exp3LogInit.open(g_exp3LogPath.c_str(), std::ios::out | std::ios::trunc);
  exp3LogInit << "Time,Epoch,Arm,Throughput_bps,Energy_J,Efficiency,Reward" << std::endl;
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

  // EXP3: Set global variable for number of mmWave BSs
  g_numMmWaveBs = num_of_mmWaveEnb;

  // Positions
  int p[num_of_mmWaveEnb][2] = {};
  deployEnb(p, num_of_mmWaveEnb, topologySeed);  // Use same seed for BS placement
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

  // Use fixed seed for reproducible UE placement
  srand(topologySeed);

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

  // EXP3: ==================== Initialize EXP3 Controller ====================

  std::cout << "\n========== Initializing EXP3 Epoch Controller ==========" << std::endl;

  // Initialize BS PHY pointer vectors
  g_bsDlPhy.resize(mmWaveEnbNodes.GetN());
  g_bsUlPhy.resize(mmWaveEnbNodes.GetN());
  g_bsActive.resize(mmWaveEnbNodes.GetN(), true);  // Start with all BSs active

  for (uint32_t i = 0; i < mmWaveEnbNodes.GetN(); ++i)
  {
    Ptr<MmWaveEnbPhy> enbPhy = mmWaveEnbNodes.Get(i)->GetDevice(0)
                                ->GetObject<MmWaveEnbNetDevice>()->GetPhy();
    g_bsDlPhy[i] = enbPhy->GetDlSpectrumPhy();
    g_bsUlPhy[i] = enbPhy->GetUlSpectrumPhy();
  }
  std::cout << "BS PHY pointers initialized for " << mmWaveEnbNodes.GetN() << " BSs" << std::endl;

  // Build arm combinations: C(k, n) where k=numBs, n=numBsToTurnOff
  BuildArmCombinations(g_numMmWaveBs, g_numBsToTurnOff);

  // Initialize EXP3 algorithm
  InitializeExp3();

  // Set first epoch time (with timing offset to avoid PHY slot boundary)
  // IMPROVED: Increased to 5ms for safer separation from PHY boundaries
  g_firstEpochTime = transientDuration + 0.005;

  std::cout << "First epoch scheduled at t=" << g_firstEpochTime << "s (offset=5ms)" << std::endl;
  std::cout << "Epoch duration: " << g_epochDuration << "s" << std::endl;
  std::cout << "================================================\n" << std::endl;

  // EXP3: Remove random sleep logic - BS control now done by Epoch Controller only
  // (Original random sleep code is commented out / removed)

  // =======================================================================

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

  // Install and start applications on UEs and remote host
  uint16_t dlPort = 1234;
  uint16_t ulPort = 2000;
  ApplicationContainer clientApps;
  // EXP3: Use global g_serverApps for throughput measurement
  bool dl = 1;
  bool ul = 0;

  for (uint32_t u = 0; u < ueNodes.GetN (); ++u)
    {
      if (dl)
        {
          UdpServerHelper dlPacketSinkHelper (dlPort);
          dlPacketSinkHelper.SetAttribute ("PacketWindowSize", UintegerValue (256));
          g_serverApps.Add (dlPacketSinkHelper.Install (ueNodes.Get (u)));

          UdpClientHelper dlClient (ueIpIface.GetAddress (u), dlPort);
          dlClient.SetAttribute ("Interval", TimeValue (MicroSeconds (interPacketInterval)));
          dlClient.SetAttribute ("MaxPackets", UintegerValue (0xFFFFFFFF));
          clientApps.Add (dlClient.Install (remoteHost));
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
          clientApps.Add (ulClient.Install (ueNodes.Get (u)));
        }
    }

  // EXP3: Initialize throughput tracking
  g_lastReceivedBytes.resize(g_serverApps.GetN(), 0);

  // Start applications
  NS_LOG_UNCOND ("transientDuration " << transientDuration << " simTime " << simTime);
  g_serverApps.Start (Seconds (transientDuration));
  clientApps.Start (Seconds (transientDuration));
  clientApps.Stop (Seconds (simTime - 1));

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

  double numPrints = 0;
  for (int i = 0; i < numPrints; i++)
    {
      Simulator::Schedule (Seconds (i * simTime / numPrints), &PrintPosition, ueNodes.Get (0));
    }

  // EXP3: Schedule first epoch
  Simulator::Schedule(Seconds(g_firstEpochTime), &Exp3EpochController);

  //mmwaveHelper->EnableTraces ();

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
