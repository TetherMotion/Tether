Tether Documentation
====================

Welcome to the Tether library documentation. Tether is a modular C++ library for EtherCAT motion control.

.. toctree::
   :maxdepth: 2
   :caption: API Reference

   api/library_root

.. toctree::
   :maxdepth: 2
   :caption: EtherCAT & HAL

   EtherCATStack
   CiAProfiles
   BeckhoffTerminals
   Axia80Sensor
   PlatformRT
   SlaveEmulation
   EXTRACT_ESI
   HAL_PORTING_GUIDE
   PDOModes
   PDOAddressSpace
   CustomPDOEntries
   MultiDriveInitialization
   CyclicRealtimeTransport
   ReducingCyclicJitter
   EtherCATEncapsulation
   EtherCATBPFFiltering
   FSoE
   FSoECrcResync
   IOProtocol
   IOProtocolWireFormat
   IOProtocolMessageCatalog
   IOProtocolClient
   IOProtocolServer
   IOProtocolStreaming
   IOProtocolFunctions
   IOProtocolSchemaAuthoring
   IOProtocolTransports
   IOProtocolMachineProfile
   IOProtocolMachineControl
   IOProtocolServoTest
   ServoMagician
   CyclicLatencyDiagnosis
   AppProfileTrust
   CommandSafetyMatrix
   WebInterfaceContract
   WebInterfaceDeployment
   WebInterfaceOperatorGuide
   CrossCompiling
   ModelIdentification
   DevTools

.. toctree::
   :maxdepth: 2
   :caption: Control

   control/ControllerGuide
   control/AutotuningGuide
   control/HInfinityControl
   control/H2MuControl
   control/OvenThermalControl
   control/ServoAxisLQI
   control/ThermocoupleConversion

.. toctree::
   :maxdepth: 2
   :caption: Motion

   LiveTune
   SnapSpaceVelocityProfiler
   KINEMATIC_MODELS
   CommonInterfaces
   motion/Architecture
   motion/GeometryFoundations
   motion/BlendingAlgorithm
   motion/MotionChain
   motion/VelocityProfilerSelection
   motion/CertificationPath
   motion/ToppraDerivation
   motion/AnalyticalTOPPRA
   motion/AlgorithmComparison
   motion/ParetoTimeEnergyOptimal
   motion/WeightedSwitchingStructure
   motion/ImplementationGuide

.. toctree::
   :maxdepth: 2
   :caption: Mesh

   mesh/README
   mesh/ExactPredicates
   mesh/DelaunayMesh
   mesh/Interpolation
   mesh/RefinementValidation
   mesh/OctreeGrid
   mesh/DimensionReduction

.. toctree::
   :maxdepth: 2
   :caption: Fieldbus & Industrial Protocols

   Modbus
   Automation

.. toctree::
   :maxdepth: 2
   :caption: G-Code

   gcode/GCodeInterpreterGuide
   GCodeExport
   GCodeAnalysis

.. toctree::
   :maxdepth: 2
   :caption: Klipper

   KlipperArchitecture
   KlipperProtocol
   KlipperTerminology
   KlipperGcodeCommands
   KlipperPrinterObjects
   KlipperMoonrakerApi
   KlipperParityMatrix
   TerminalUI

.. toctree::
   :maxdepth: 2
   :caption: Extrusion

   extrusion/PressureAdvance
   extrusion/NonNewtonianPressureAdvance
   extrusion/AnalyticalExtrusionCompensation
   extrusion/RheologyModels
   extrusion/DeconvolutionControllers
   extrusion/LPVDeconvolution
   extrusion/FlowAdaptiveTemperatureControl

.. toctree::
   :maxdepth: 2
   :caption: Simulation

   Simulation
   simulation/aerospace_systems
   simulation/biological_systems
   simulation/chaotic_systems
   simulation/chemical_systems
   simulation/delay_systems
   simulation/electrical_systems
   simulation/fluid_systems
   simulation/mechanical_systems
   simulation/optical_systems
   simulation/rotational_systems
   simulation/system_identification_benchmarks
   simulation/thermal_systems

Overview
--------

The Tether library provides components for:

- Hardware abstraction layer (HAL)
- Control algorithms (PID, motion profiles)
- G-code parsing and trajectory generation
- EtherCAT master and slave implementations
- Motion planning and feedback tuning
- Simulation systems

Indices and tables
==================

* :ref:`genindex`
* :ref:`modindex`
* :ref:`search`
