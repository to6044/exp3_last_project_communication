# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## Project Overview

This is an ns-3 module for simulating 5G mmWave cellular networks. The repository contains a complete ns-3 installation (version 3.x) with the mmWave module integrated. It supports simulation of millimeter-wave frequencies (0.5-100 GHz) with features like 3GPP NR frame structures, dual connectivity with LTE, carrier aggregation, and custom PHY/MAC schedulers.

## Build System

The project uses CMake with a custom `ns3` Python wrapper script for building:

### Configure and Build
```bash
# Basic configuration
./ns3 configure --disable-python --enable-examples

# Build entire project
./ns3 build

# Build specific module
./ns3 build mmwave

# Clean build
./ns3 clean
```

### Common Configuration Options
- `--enable-examples` / `--disable-examples` - Control example compilation
- `--enable-tests` / `--disable-tests` - Control test compilation
- `--enable-logs` / `--disable-logs` - Enable NS_LOG statements
- `-d {debug,default,release,optimized}` - Set build type
- `-j N` - Parallel build with N jobs

### Running Simulations
```bash
# Run an example
./ns3 run mmwave-simple-epc

# Run with arguments
./ns3 run "mmwave-simple-epc --arg1=value"

# Run custom scratch simulation
./ns3 run custom_Switching_Bs
```

## Code Architecture

### Directory Structure

- **src/mmwave/** - Core mmWave module implementation
  - `model/` - PHY, MAC, RRC, and protocol implementations
  - `helper/` - Helper classes for configuring simulations
  - `examples/` - Example simulation scripts
  - `test/` - Unit and system tests

- **scratch/** - User simulation scripts (not tracked in main repo)
  - Custom simulations go here (e.g., `custom_Switching_Bs.cc`)

- **src/** - All ns-3 modules (antenna, lte, internet, mobility, etc.)
  - Each subdirectory is a separate ns-3 module

- **examples/** - Generic ns-3 examples organized by topic

### Key mmWave Module Components

**PHY Layer:**
- `MmWaveSpectrumPhy` - Handles signal transmission/reception through SpectrumChannel
- `MmWaveEnbPhy` / `MmWaveUePhy` - Base station and UE physical layers
- `MmWaveBeamformingModel` - Base class for beamforming (DFT, SVD implementations)
- `MmWaveErrorModel` - PHY abstraction with EESM and MI-based error models

**MAC Layer:**
- `MmWaveMac` - Base MAC class
- `MmWaveEnbMac` / `MmWaveUeMac` - eNodeB and UE MAC implementations
- Scheduler implementations: FlexTTI-PF, FlexTTI-MaxWeight, FlexTTI-MaxRate

**Device Classes:**
- `MmWaveEnbNetDevice` - mmWave base station device
- `MmWaveUeNetDevice` - mmWave UE device
- `McUeNetDevice` - Multi-connectivity UE (LTE + mmWave dual connectivity)

**Helpers:**
- `MmWaveHelper` - Main helper for setting up mmWave simulations
- `MmWavePointToPointEpcHelper` - EPC/core network helper
- `MmWaveEnergyHelper` - Energy consumption modeling

### Channel Models

The module supports multiple channel models configured via the SpectrumChannel:
- 3GPP TR 38.901 spatial channel model (0.5-100 GHz)
- Ray tracing integration
- Measured trace support
- Custom propagation loss models in `MmWavePropagationLossModel`

### Typical Simulation Flow

1. Create helper objects (`MmWaveHelper`, `EpcHelper`)
2. Configure PHY/MAC parameters via Config::SetDefault
3. Install devices on nodes (eNBs and UEs)
4. Configure mobility models
5. Setup applications (UDP/TCP flows)
6. Enable traces for statistics collection
7. Run simulation with `Simulator::Run()`

## Testing

```bash
# Configure with tests enabled
./ns3 configure --enable-tests

# Run all tests
./test.py

# Run specific module tests
./ns3 run mmwave-test

# Run with specific test suite
./test.py --suite=mmwave
```

## Working with Custom Simulations

Custom simulation scripts should be placed in `scratch/` directory. The build system automatically discovers and builds them. Files in scratch/ generate executables with the same base name.

Example: `scratch/my-simulation.cc` creates executable `my-simulation` which can be run via `./ns3 run my-simulation`.

## Output Files and Traces

Simulations typically generate trace files in the working directory:
- `*Stats.txt` - Statistics files (PDCP, RLC, handover, etc.)
- `*Trace.txt` - Detailed trace files (PHY transmission, packet traces)
- Custom log files (e.g., energy consumption logs)

These files are configured via helper trace enablement methods like:
- `mmwaveHelper->EnableTraces()`
- `mmwaveHelper->EnablePdcpTraces()`
- `mmwaveHelper->EnableRlcTraces()`

## Important Configuration Patterns

Error model configuration requires setting matching attributes:
```cpp
Config::SetDefault("ns3::MmWaveSpectrumPhy::ErrorModelType",
                   TypeIdValue(MmWaveEesmIrT1::GetTypeId()));
Config::SetDefault("ns3::MmWaveAmc::ErrorModelType",
                   TypeIdValue(MmWaveEesmIrT1::GetTypeId()));
```

## Documentation

- Module documentation: `src/mmwave/doc/mmwave-doc.md`
- Main paper reference: "End-to-End Simulation of 5G mmWave Networks" (IEEE ComST 2018)
- ns-3 documentation: https://www.nsnam.org/documentation/

## Related Repositories

- MilliCar (V2X): https://github.com/signetlabdei/millicar
- mmWave Energy: https://github.com/arghasen10/mmwave-energy
- mmWave IAB: https://github.com/signetlabdei/ns3-mmwave-iab
