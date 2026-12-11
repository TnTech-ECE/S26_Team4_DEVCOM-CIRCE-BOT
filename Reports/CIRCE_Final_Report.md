# Cable Installation Robot for Contested Environments (CIRCE)

## Final Report

**Team 4:** Gerardo Ramirez, Daniel Davis, Brady Harkleroad, Summer Morris, Nick Romsdal, Sharif Zahra

ECE 4971 — Capstone Design II  
Department of Electrical and Computer Engineering, Tennessee Technological University  
Supporter: U.S. Army Combat Capabilities Development Command (DEVCOM)  
Faculty Advisors: Dr. Rizvi, Dr. Van Neste, Dr. Storm  
December 11, 2026

## Abstract

Modern military operations increasingly rely on secure communication networks. However, in contested environments where radio frequency and electromagnetic interference are present, wireless communication systems are often unreliable or compromised. To address this, the Cable Installation Robot for Contested Environments (CIRCE) operates as a semi-autonomous robotic system to deploy physical ethernet cables in high-risk zones. Unlike existing aerial or manual solutions, CIRCE utilizes a ground-based platform to navigate GPS-denied environments utilizing on-board sensors and algorithmic path planning. The purpose of this paper is to establish an outline of CIRCE's system architecture and reliability to operate as intended.

This final report brings the team's Project Proposal, Conceptual Design, Detailed Design, and Experimental Analysis together into one record of the project as built. The final CirceBot is a Rover Zero 3 platform carrying a Raspberry Pi 5 running ROS 2 Jazzy on Ubuntu 24.04, a Teensy 4.0 running bare-metal firmware for the cable spool, battery management, ultrasonic, and GPS interfaces, an RPLiDAR A1 and Intel RealSense D456 for perception, and a two-battery power system with an E-STOP on the motor circuit. Telemetry and commands travel over the deployed Cat5e cable through a WebSocket link in DEVCOM's `.proto` format. Testing showed the hardwired link averaging 5.21 ms latency with 0% packet loss at about 20 Hz over a 20-minute run, both battery circuits far exceeding the 20-minute runtime requirement, the drivetrain completing every commanded waypoint mission indoors, and the fully loaded robot driving about 98 m in a full-load test and traversing Tennessee terrain outdoors. Navigation accuracy was evaluated only in simulation and needs further controller tuning and real-world testing. Section 1 summarizes the final system, the results against the success criteria, and every revision made since the original deliverables; the report closes with lessons learned and future work.

**Index Terms** — Sensor Fusion, SLAM, GPS Denied Autonomous Systems



# 1. Final System Summary and Revision Record

This report compiles the four deliverables produced over ECE 4961 and ECE 4971: the Project Proposal (Section 2), the Conceptual Design (Section 3), the Detailed Design (Section 4), and the Experimental Analysis (Section 5). Each section is presented as its authors wrote it, with formatting unified for one document. The Detailed Design was written before fabrication, so it records the plan at that time; during the build the team switched several items to what could actually be built and bought. Those earlier statements are kept as written because they show the design reasoning at each stage. This section states the final configuration and records every revision, so the earlier sections can be read against it. Where an earlier section and this section disagree, this section describes the final state.

## 1.1 Final System Configuration

| Element | Final configuration |
|--------------|------------------------------------------------------------|
| Platform / drivetrain | Rover Robotics 4WD Rover Zero 3 (borrowed from the ME department; excluded from the EE net budget). Two brushless motors driven by the Dual FSESC 4.20 controller, commanded directly by the Raspberry Pi 5 through the `roverrobotics_driver` ROS 2 package over USB. |
| High-level computer | Raspberry Pi 5 (8 GB), Ubuntu 24.04 LTS, ROS 2 Jazzy (26 nodes, about 145 topics), CycloneDDS middleware (`rmw_cyclonedds_cpp`), sequential `circe_bringup` launch (drivers → sensors → MCU → autonomy → WebSocket) with udev symlinks for each USB device. |
| Low-level controller | Teensy 4.0 running bare-metal C++ (PlatformIO). Handles the cable spool steppers, two JK BMS boards over UART, ultrasonic sensors, the GPS module, a heartbeat, and USB serial to the Pi. 74HCT245, 74LVC245N, and AM26C32 interface ICs connect the Teensy's 3.3 V logic to the stepper drivers. |
| Perception and navigation | RPLiDAR A1, Intel RealSense D456 (depth and IMU), wheel odometry, `robot_localization` EKF, `slam_toolbox`, and Nav2 with the MPPI controller. A Gazebo simulation of the rover is used for navigation testing. |
| Communication | Deployed Cat5e cable carrying a WebSocket/TCP link between the Pi and the CirceSoft ground scripts on the C2 laptop, using DEVCOM's `CirceSoft2CirceBot.proto` and `CirceBot2CirceSoft.proto` files. |
| Power | Two 14.8 V 4S LiPo batteries, each with its own BMS: one for the sensitive electronics circuit and one for the motor controller and spool circuit. Buck converters for the electronics rails, ISO654x isolators on the BMS UART lines, and an E-STOP relay that cuts the motor controller circuit only. |
| Cable payload | 100 m of Cat5e cable on the ME team's spool and laying mechanism, driven by two NEMA 17 stepper motors through TB6600 drivers. The Teensy sets the spool speed from the rover's forward speed (`/odometry/filtered`) to keep tension off the cable. |
| Cost | Final EE spend $1,025.94, $44.06 under the $1,070 ceiling. The ME spool mechanism ($603) came from the ME budget; the full robot, including the borrowed Rover Zero 3, is about $5,629. |

## 1.2 Results Against the Success Criteria

| Subsystem | Key result (Section 5) | Status |
|--------------|------------------------------------------------|----------------|
| Power | Electronics circuit drew 0.62 ± 0.07 A (about 9.7 h runtime); motor circuit drew 1.28 ± 0.03 A (about 4 h). Both BMS boards reported charge, voltage, current, and temperature to ROS. | Met |
| Hardwired communication | One 20-minute run over 100 m of Cat5e: 5.21 ms average latency (limit 20 ms), 0% packet loss (limit 1%), 19.998 Hz average rate (minimum 10 Hz). Bidirectional `.proto` exchange verified with simulated and live ROS data. | Met |
| Operating system | Bringup succeeded in 9 of 10 runs (35.5–41.6 s); the one failure was a stale LiDAR byte. All sensor and Teensy streams arrived at their configured rates except the LiDAR (6.35 Hz against a 10 Hz design line, limited by the A1) and the Nav2 costmaps. Zero QoS incompatibilities across 6 runs. | Met, except LiDAR rate |
| Navigation | Tested in Gazebo only; elliptical error probable about 0.57 m. Down-range error 2.8 ± 2.4 m, cross-range error 12 ± 8.9 m; the simulated rover under-rotated on turns. Real-world multi-waypoint missions were not run because of time and integration issues. | Not yet met |
| Drivetrain | Motor control and odometry verified. Single, square, and five-point random waypoint missions all completed (100%) indoors on tile with no payload; odometry loss detected in 1.04 s with no automatic restart. Full-load test on November 29 with every subsystem mounted: about 98 m over 7 runs (wheel odometry), motors peaked at 43 °C. The fully loaded robot also traversed Tennessee terrain outdoors, but no usable data was recorded from that run. | Met functionally; outdoor performance not quantified |
| Cable spool control | The Teensy drove the ME spool steppers from `/odometry/filtered`, matching payout to the rover's forward speed. | Demonstrated |
| Full cable-laying mission | A complete 100 m deployment with the ME spool was not part of the Experimental Analysis. | Open (see Section 7) |
| Budget | Final EE spend $1,025.94 against the $1,070 ceiling. | Met |

## 1.3 Design Revisions Since the Original Deliverables

| Item | As originally documented | Final state | Reason / where recorded |
|-------------|-------------------------|-------------------------|-------------------------|
| Cable length | 100 yards in the Detailed Design, the working figure at the time (DEVCOM CIRCE Spec Rev 3 listed 200 yards) | 100 m | Clarified with DEVCOM in an early Spring 2026 meeting; matches the ANSI/TIA-568 100 m channel limit |
| Microcontroller | Teensy 4.1 (Sections 3 and 4) | Teensy 4.0 | Hardware ordered on the October 2026 order forms; firmware targets `teensy40` |
| Microcontroller OS | Zephyr RTOS (Section 3) | Bare-metal C++ cooperative loop | Drivetrain control was removed from the Teensy, leaving four bounded tasks (Section 4.D) |
| Drivetrain command path | Teensy PWM to the drive motors (Section 3) | Pi 5 commands the Dual FSESC directly through `roverrobotics_driver` | Uses the platform's existing controller; recorded in Section 4.D |
| Drive motors | Four 24 V DC motors, 80 W each (Section 3.V.E) | Two brushless motors, 115 W each, with the Dual FSESC 4.20 | Corrected in the drivetrain detailed design (Section 4.E) |
| BMS interface | I2C polling (Section 4.D) | UART to two JK BMS boards | The selected JK BMS boards communicate over UART (Section 5.A) |
| BMS-to-Teensy ground isolation | Direct connection between the BMS boards and the Teensy; no isolation planned (Section 4.A) | Two ISO654x galvanic signal isolators on the BMS UART lines, powered by an added buck converter that steps the BMS UART supply (VGPS) down to 3.3 V | A major power subsystem redesign. Once the power subsystem was fully installed, power cycled through the UART cables and created an accidental shared ground between the BMS boards and the Teensy. The isolators pass the UART signals without a direct electrical connection between the grounds and keep the BMS from acting as a shunt when the circuit is off (Section 5.A) |
| Battery arrangement | One battery for primary systems and one for the spool (Section 3); two batteries in parallel (Section 4.A) | Two batteries with separate BMS boards: electronics circuit and motor controller circuit | Keeps telemetry alive when the motors are stopped (Section 5.A) |
| E-STOP scope | Cut power to motors and high-current loads | Cuts the motor controller circuit only; electronics stay powered | DEVCOM request (Section 5.A) |
| E-STOP relay supply | Not specified | Adjustable buck converter set to the relay's 7.5 V threshold; electronics circuit must boot before the motor circuit | Found from the relay datasheet during integration (Section 5.A) |
| Spool control | ADC strain-gauge tension loop on the Teensy (Section 3) | Two NEMA 17 steppers on TB6600 drivers; the Teensy sets step rate from the rover's forward speed (`/odometry/filtered`) | Stepper gives open-loop position control without an encoder (Section 4.D) |
| Teensy-to-driver interface | Direct GPIO (Section 4.D) | 74HCT245, 74LVC245N, and AM26C32 interface ICs between the Teensy and the stepper drivers | The Teensy 4.0 uses 3.3 V logic and is not 5 V tolerant |
| Power components | Parts priced in Capstone I (Section 4.A BOM) | Re-sourced parts, with a spare of each | Many Capstone I parts were no longer sold by Capstone II; power spending rose from about $366 to $550 |
| MPPI controller settings | Rover Zero 3 defaults | Reduced sample batch size | Lowered Raspberry Pi CPU load |
| SBC references | "Raspberry Pi 4" in parts of the navigation design | Raspberry Pi 5 throughout | Carry-over text from the prior cycle's design |
| DDS implementation | eProsima Fast DDS (ROS 2 default) | CycloneDDS | Configured in the final bringup (Section 5.D setup) |
| Path following | A\* waypoints from CirceSoft with Nav2 corrections | Nav2 with the MPPI controller | Final Nav2 configuration; MPPI critic tuning is ongoing (Section 5.B) |
| Operator interface | Prior-cycle CirceSoft HMI | Prior HMI not reused; team-built WebSocket gateway on the Pi and a new CirceSoft operator terminal on the laptop | The inherited CirceSoft was built around a simulation rather than a physical robot, so CirceSoft was redesigned from scratch around CirceBot without reusing the previous team's code. DEVCOM confirmed its `.proto` files are the authority for the wire format |
| Ultrasonic sensors | Three (Section 4.A) or four (Section 3 budget) | Two ultrasonic streams reported to the Pi | Final wiring reported in Section 5.D |
| Drivetrain test environment | Robot runs ROS 2 Jazzy / Ubuntu 24.04 | Drivetrain experiments ran on a development laptop with ROS 2 Humble / Ubuntu 22.04 (WSL2) | Noted so the Section 5.E setup is not mistaken for the robot's configuration |

## 1.4 Revisions in Response to Feedback

Dr. Storm's review of the Conceptual Design asked the team to (1) use weighted trade tables consistently across subsystems, (2) trace each design decision to a shall statement, (3) discuss integration risks, (4) give each standard a measurable metric, and (5) justify each person's assignment by skill. The Conceptual Design in Section 3 carries the weighted coordinate-system, power supply, power converter, and Ethernet cable trade tables, the requirements traceability and risk mitigation paragraphs in Section 3.IV, and numeric limits for ANSI/TIA-568.2-D (25 lbf pulling tension, four-diameter bend radius). The detailed designs in Section 4 attach measurable targets to their specifications, including the 10 Hz, 20 ms, and 1% communication limits and the 20-minute runtime sizing. The other changes listed in Section 1.3 came from DEVCOM meetings and from integration and testing.


# 2. Project Proposal

*Originally submitted February 23, 2026 (ECE 4961). The proposal abstract appears at the front of this report.*

## I. Introduction

Modern military operations rely heavily on network-centric warfare, but this dependency creates
a vulnerability: adversaries can jam up radio frequencies to deny wireless communications in
contested environments. When wireless systems fail, hardwired ethernet cables offer a reliable
alternative that cannot be jammed remotely. The problem is that deploying these cables currently
requires soldiers to physically lay them through hostile environments, putting personnel directly
in harm's way. The Cable Installation Robot for Contested Environments (CIRCE) eliminates this
risk by autonomously deploying communication cables in dangerous zones, allowing units to
establish secure connections without exposing anyone to enemy fire.

This proposal outlines the design and development of CIRCE to meet requirements specified by
the U.S. Army Combat Capabilities Development Command (DEVCOM). The robot must navigate
autonomously through contested terrain, even when GPS is jammed, all while deploying ethernet
cable that meets TIA/EIA-568 installation standards. It shall communicate back to C2 through
the cable it lays and run for at least 20 minutes on the power supply. Making this work requires
bringing together several complex systems: autonomous navigation that doesn't rely on GPS,
sensors that detect obstacles in real time, and efficient power management to keep everything
running in the field.

## II. Formulating the Problem

The establishment of reliable communication networks is a cornerstone of modern military
operations. In conventional scenarios, wireless radio frequency (RF) communications provide
flexibility and speed for effective coordination. However, adversaries are actively developing
capabilities to intercept and jam these signals, creating a "silent battlefield" where command
and control (C2) capabilities are degraded, and units lose the ability to coordinate operations,
share intelligence, or maintain situational awareness [1]. To combat this degradation in
frequency-contested environments, hardwired ethernet cable becomes the necessary alternative to
establish jam-resistant communication that cannot be interfered with by adversaries. However,
establishing these hardwired connections currently requires personnel to manually lay
communication lines through contested zones, exposing military personnel to enemy fire,
improvised explosive devices (IEDs), and unnecessary combat danger. Based on the needs of the
U.S. Army Combat Capabilities Development Command (DEVCOM), the Cable Installation Robot for
Contested Environments (CIRCE) system addresses this critical capability gap by autonomously
deploying communication cables in hostile environments, eliminating personnel risk while
restoring reliable C2 communications.

The U.S. Army requires unmanned systems capable of entering high-risk zones to remove personnel
exposure during communication infrastructure deployment. The CIRCE system must operate
independently to keep military personnel out of danger while traversing contested areas and
deploying hardwired communication cables. The system must navigate to designated waypoints in
GPS-denied environments where satellite navigation is unavailable due to jamming or physical
obstructions. Because the robot operates in high-risk zones where human intervention is
dangerous, it will encounter physical challenges including rough terrain, uneven hills, and
obstacles that require robust mobility systems to maintain traction and reach designated
locations. The soil's ability to provide traction is limited for small, unmanned ground vehicles
(UGVs), and wheel slip can minimize mobility, causing the robot to become immobilized in
certain terrain conditions.

The CIRCE system must deploy physical communication lines while traversing complex environments
where cables are susceptible to catching on natural or man-made objects. The system requires a
spool mechanism capable of deploying communication lines at controlled speeds synchronized with
the robot's forward velocity and slack conditions to minimize cable entanglement. If cable
deploys too rapidly, it creates excessive tension and slack that the robot must overcome by
increasing acceleration, resulting in higher battery consumption and potential cable damage.
Conversely, insufficient deployment speed causes the robot to drag cable, increasing pulling
tension beyond acceptable limits, and risking cable jacket damage or conductor breaks. The cable
management system must maintain proper tension—typically 25 pounds maximum for Cat5e/Cat6
ethernet—while adhering to minimum bend radius specifications of 4-8 times cable diameter to
ensure signal integrity [2].

While other robotic solutions exist, they lack critical factors necessary to complete this
mission. Unmanned aerial vehicles (UAVs) and drones commonly deployed in similar situations
face fundamental payload limitations when carrying the substantial weight of communication
cables designed to withstand rough environmental conditions. The physical weight of cables
restricts how far and how long UAVs can travel before battery depletion forces mission
termination [3]. Additionally, when UAVs begin unwinding cable during flight, the aerodynamic
forces and shifting center of gravity caused by the trailing cable can destabilize the aircraft,
making it difficult to control and potentially causing crashes [4]. Ground-based commercial
robots, while offering superior payload capacity, are not purpose-built for cable deployment and
lack integrated cable management subsystems, requiring extensive modification that essentially
duplicates the engineering effort CIRCE demands.

Both UGVs and UAVs offer distinct advantages and disadvantages in their operational approaches,
but the critical requirement is designing and implementing a robust robotic system capable of
overcoming the unique challenges of autonomous cable deployment in contested environments. The
challenge necessitates a dedicated engineering team to achieve complex integration of an
autonomous ground-based navigation system operating in GPS-denied conditions with the dynamic
physical demands of deploying a communication tether while maintaining cable installation
standards, all within the constraints of limited onboard power and hostile operational
conditions. This multi-disciplinary integration requirement—spanning electrical engineering,
mechanical engineering, computer science, and systems engineering—justifies the capstone project
scope and demonstrates the technical complexity that existing commercial solutions cannot
adequately address.

## III. Background

Several technical and operational factors were considered in the development of CirceBot. A
closely related system is the cable deployment system for unmanned ground vehicles (UGVs)
developed by Michigan Technological University [5]. In their system, a UGV departs from a fixed
power source and traverses terrain while deploying an electrical cable to establish connections
between nodes within an autonomous mobile microgrid. The platform integrates navigation and
environmental awareness technologies, including inertial measurement units (IMUs), global
positioning systems (GPS), Light Detection and Ranging (LiDAR), and vision-based sensing to
survey the environment and ensure accurate cable placement between grid nodes [5].

A key subsystem in this design is the Adjustable Cable Management Mechanism (ACMM), which
prevents cable twisting, snagging, shunting, or entanglement during deployment [5]. This
mechanism enables controlled payout and mitigates mechanical failure due to environmental
obstacles.

The integration of cable management hardware with autonomous navigation demonstrates the
feasibility of mobile infrastructure deployment using ground robotics. CirceBot adopts similar
foundational principles in mapping, navigation, and cable deployment. However, CIRCE is intended
to operate in more unpredictable environments [5]. While the system described in [5] supports
microgrid infrastructure, CirceBot is designed for deployment in GPS-denied and RF-jammed
environments, where traditional wireless communication may be unreliable or unavailable. In such
environments, establishing a physical communication backbone becomes critical.

The primary objective of CirceBot is to autonomously route and deploy Ethernet cable across
irregular, hazardous terrain to establish a secure communication link between forward units and
a base location. To accomplish this, CirceBot will integrate multi-sensor navigation, including
LiDAR, infrared sensors, depth cameras, and additional environmental perception systems to
continuously monitor terrain conditions and adjust its trajectory accordingly. These
sensors will enable real-time obstacle detection, hazard avoidance, and adaptive path planning
in unpredictable operational environments.

Unlike conventional autonomous systems that rely heavily on GPS, CirceBot must operate
effectively in GPS-denied conditions. Therefore, sensor fusion techniques combining LiDAR,
inertial measurements, odometry, and vision-based localization will be implemented to provide
reliable positioning and mapping [10]. The onboard processing architecture will include an
embedded computing platform capable of handling perception, mapping, and path planning
algorithms. A single-board computer may be used for high-level data processing and
communication between subsystems, while a dedicated microcontroller will manage low-level motor
control and real-time sensor interfacing.

A critical design consideration is the onboard cable management system. The deployment mechanism
must regulate cable tension to prevent tangling, excessive drag, or mechanical failure during
traversal [5]. The system must also support controlled retraction if route adjustments are
required. This functionality draws conceptual inspiration from the ACMM described in [5], while
adapting it to Ethernet deployment.

In contrast to many autonomous systems that rely primarily on wireless communications and GPS
navigation, CirceBot will utilize the physical Ethernet cable it deploys as its primary data
communication medium. This architecture increases resistance to RF interference and electronic
jamming while enabling high-bandwidth and low-latency connectivity. The successful
implementation of CirceBot requires the integration of robotics, embedded systems, mechanical
design, sensor fusion, and resilient communications engineering to develop a reliable autonomous
cable-deployment platform suitable for operation in unpredictable and hostile environments.

## IV. Specifications

CirceBot shall be designed to receive and execute commands while transmitting telemetry data in
the format supplied in the CirceSoft2CirceBot.proto spec from CirceSoft. CirceSoft shall accept
planned paths in the specified format and follow those paths to its objective.

CirceBot shall dispense cable according to installation guidelines, including proper curve
radiuses, strain relief, and tension tolerances.

CirceBot shall be equipped with an independent power source capable of at least 20 minutes of
operation in Tennessee environments.

CirceBot shall transmit real-time data, including current position, current velocity, meters of
cable left, heading, battery life percentage, and error codes if any occur.

CirceBot shall receive Next Position waypoints and navigate to the next waypoint.

CirceBot shall carry up to 100 meters (approximately 10 lbs) of Ethernet cable and report error
codes via self-diagnosis.

CirceBot shall be rechargeable, send and receive commands at a minimum frequency of 10 Hz, and
communicate with CirceSoft using the WebSocket protocol.

CirceBot shall have a switch to simulate GPS-denied environments and will communicate using the
deployed Ethernet cable.

CirceBot shall stop once the specified destination is reached and allow for easy reloading and
quick replacement of Ethernet cable reels within 2 minutes, without the use of external tools.

CirceBot shall use minor obstacle avoidance to avoid collisions.

## V. Constraints

The material cost of CirceBot shall remain within the established budget, and any remaining or
unused funds shall be retained by or returned to Tennessee Tech University.

The construction and operation of CirceBot shall comply, as applicable, with OSHA, ANSI/RIA,
and ISO robotics safety standards [6].

The manufacturing, testing, and eventual deployment of CirceBot shall not adversely affect the
general public on the Tennessee Tech University campus or within the surrounding Cookeville, TN
area.

The design and construction of CirceBot shall also adhere to any additional standards or
requirements provided by the client or the university, if applicable.

## VI. Survey of Existing Resources

In recent years, autonomous robots have been developed that can navigate complex terrain using
various sensors. One example of this is the GE Autonomous Robot ATVer developed by General
Electric's (GE) Research Lab team. The robot can navigate unstructured environments, such as
forests, using GE's Humble AI technology. Humble AI uses algorithms to assess risks when
traversing uncertain areas [7]. Although this robot is an excellent option for navigating
rugged environments, the robot would not meet the specifications and constraints set for this
project. Another example of autonomous robots that can traverse difficult territories is the
CLAWbot developed by the Adaptive Robotics and Technology Lab. The CLAWbot uses wheels and
claw-like components to traverse both smooth land and potential barriers. While the CLAWbot can
easily travel across obstacles, the robot has a fixed axis which would make navigation more
difficult [8].

Clearpath Robotics has designed a few autonomous robots of varying sizes that are suitable for
rugged environments. One example is the Warthog, which can navigate tough environments such as
soft soils, vegetation, mud, steep grades, and small amounts of water. The robot can run
unmanned and can use sensors, such as LiDAR, for obstacle detection. The Warthog includes easy
accommodation of accessories including sensors, lights, and robotic arms to suit a wide range of
needs. The robot also includes a Robot Operating System already installed for easy setup. This
robot can hold up to 600 pounds and can travel at 11 miles per hour. The battery has a nominal
runtime of 2.5 hours, which is sufficient for most applications. Although the Warthog would be
a great option for navigation, its heavy price tag makes this option unfeasible. While the other
models developed by the company are less expensive, they are designed for smaller applications
and would not work effectively in rugged territory [9].

UAVs are an excellent option for navigation in GPS denied environments. UAVs such as drones have
exceptional flexibility and maneuverability, which makes navigating complex environments much
easier. Drones collect data on the environment and its position using sensors such as LiDAR,
cameras, and IMUs. The data collected is then processed using advanced algorithms, including
SLAM, to map the drone's position and the environment. The drone can then use that data to make
decisions based on what the optimal path would be and update the path as more data is collected
and processed [10]. One example of a UAV that can navigate GPS denied environments was made by
Andrew Bernas. Bernas used VSLAM on a NVIDIA Jetson Orin Nano to navigate areas without the
use of GPS. The drone uses visual-inertial sensing and onboard mapping to accomplish this [11].
While drones are accurate, independent, faster, cheaper, and less likely to take damage, the
drones have many disadvantages that ultimately would not fit the constraints and specifications
for this project. Drones need complex algorithms, sensor limitations, powerful computing systems,
government regulatory barriers, issues with integration, and would not be able to hold heavy
equipment. These issues and disadvantages ultimately make drones unideal for this project [10].

Reviewing other environments autonomous systems can operate in, autonomous underwater vehicles
(AUVs) pose transferrable aspects despite maneuvering via unique propulsion system compared to
terrestrial systems. One such robot has been deployed by Japanese researchers to aide in
deploying fiber optic cable. Despite the remote operated vehicle (ROV) having sub systems
pertaining to buoyancy control, one such sub system most applicable to the terrestrial
environment is the cable installation sub system. The AUV cable sub system utilizes a sheave and
bobbin system, each independently driven by motors, to guide the cable while reducing the risk
of cable entanglement during deployment. This combination may open avenues for further research
for cable feeding feedback when measuring cable tautness and varying cable dispensing speed [12].

## VII. Measures of Success

Measures of success of the CIRCE system will be based on whether CirceBot has the capability to
communicate with CirceSoft, complete its intended mission without external intervention, and lay
cable efficiently as outlined in the specification sheet. The CirceBot shall successfully
navigate to specified waypoints provided by CirceSoft while operating in both normal and
GPS-denied modes. Success will be measured by the robot reaching all waypoints within the
expected path tolerance and without requiring manual correction. The CirceBot shall deploy up to
100 meters of Ethernet cable while maintaining proper installation practices, including
acceptable bend radius, strain relief, and tension control. The installed cable will be inspected
after deployment to verify that it meets the guidelines and remains fully functional. The system
shall operate for a minimum of 20 minutes on its independent power source while carrying the
required approximated 10 lbs. of cable load. Success will be measured by continuous operation
without power failure during the test period. The system shall transmit and receive commands at
a minimum rate of 10 Hz using the deployed Ethernet cable and WebSocket protocol. Success will
be measured by verifying consistent telemetry updates and command acknowledgment throughout
operation. The CirceBot shall operate without physical assistance during mission execution,
including obstacle avoidance, path following, cable deployment, and stopping at the final
destination. Overall success will be determined by the system's ability to restore a
communication link between the simulated C2 location and the asset while meeting the defined
specifications.

## VIII. Resources

Each team member must utilize a diverse range of engineering skills to properly and successfully
design, build, and implement each segment of this project. The team must also stay within the
boundaries set before them, either by the buyer, supervisor, etc. Each team member must
contribute to the tasks set before them, utilizing their unique expertise in the concentration,
ensuring each aspect of the project is addressed effectively.

A wide range of sources are required to ensure successful completion of this project. Each team
member holds valuable skills that are necessary in the design and implementation of the robot.
Such skills include 3D design, programming, soldering, troubleshooting, power systems, and
hardwiring. Design software tools such as AutoCAD, SolidWorks, and KiCad are imperative for creating
schematics and the layout for the components. Expertise in programming languages such as C++ and
Python are vital for the development of the software used to control and automate the robot, as
well as the integration between the hardware and software subsystems. Knowledge in power systems
is requisite in ensuring the optimization of power supply and preventing potential issues related
to power connections. Skills in troubleshooting, hardwiring, and soldering are essential for
ensuring proper connections and preventing or fixing issues that may arise. As the need for more
skills necessary in the completion of this project arises, the team will continue to learn new
skills and expand upon their current skills.

This project will require the use of various materials to ensure the proper design of the robot.
Such materials include sensors, microcontrollers, a robot base, an ethernet cord, and a power
supply. Sensors are required to guarantee that the robot can autonomously navigate complex
environments. Microcontrollers are necessary to ensure precise control of the robot and accurate
measurements from the sensors. A robot base is vital for the navigation and movement of the
robot. A strong and lengthy ethernet cable is necessary to ensure proper connection and stable
communication while navigating harsh environments. A reliable power supply is essential in
ensuring the robot can accomplish the tasks it has been given.

Proper documentation and trustworthy sources of information are necessary in ensuring the proper
design and completion of this project. GitHub will house important documents regarding the design
and testing of the robot. Effective communication via Teams and email among team members is
crucial to ensure the fulfilment of the requirements for this project. Advisement from faculty
such as Dr. Storm, Dr. Van Neste, Dr. Rizvi, and Mr. O'Conner is key to guaranteeing the
success of this project, as well as assuring the design follows the specification and constraints
set by DEVCOM.

## IX. Budget

The development of the CIRCE system requires a maximum budget of $1,070. The team will rely on
a combination of commercial off-shelf electronics and custom manufacturing. The chassis and
cable management mechanism will be 3D printed using highly durable filament. The hardware
architecture will utilize a microcomputer, like a Raspberry Pi 5, to process LiDAR and camera
data, and microcontrollers, such as an STM32, to control motors and process telemetry
information. The robot will utilize high-torque DC motors to traverse its environment and a
stepper motor to help unwind the communication cable. Power will be supplied by high-capacity
batteries capable of sustaining at least 20 minutes of continuous operation. Additionally, the
budget will account for software development tools, including licenses and simulation software,
and a contingency fund to account for part replacement, design changes, or unforeseen expenses.

![Table 1: Development Expenses](/Reports/Proposal_images/budget.png)

## X. Personnel

**Supervisor/Advisor:** Dr. Rizvi will serve as the primary supervisor for the CirceBot project,
bringing experience in control theory, autonomous systems, and robotics.

**Gerardo Ramirez:** Experience in system integration and project coordination, with proficiency
in embedded programming (C/C++), Python, and hardware-software interface design.

**Brady Harkleroad:** Strong areas are in troubleshooting and wiring and is also familiar with
power and programming.

**Summer Morris:** Proficient in 3D design software tools such as AutoCAD and SolidWorks,
programming languages including C/C++, Python, and MATLAB, and soldering.

**Nick Romsdal:** Proficient in SOLIDWORKS, additive manufacturing, soldering, microcontrollers,
and hardware troubleshooting, with additional experience in programming languages including C,
Python, and MATLAB.

**Sharif Zahra:** Knowledgeable in C/C++ for microcontrollers and integrating systems. Also
knowledgeable in power and control systems.

**Daniel Davis:** Proficient in embedded programming using C/C++ and microcontroller
development, with experience in MATLAB and soldering.

Alongside the EE Capstone team personnel, there will be a Mechanical Engineering team working
on developing the spooling mechanism for controlled cable deployment, and will take on chassis
design only if the project scope requires it. To mitigate
unforeseen issues in integrating the two sub-assemblies, the EE team will have a subgroup
serving as liaisons between the ME and EE teams to answer any concerns.

## XI. Stakeholders

The following individuals and groups have a vested interest in the successful design,
development, and deployment of the CIRCE system:

**DEVCOM (Client):** As the primary client, DEVCOM defines the operational requirements and
specifications that CirceBot must meet. They evaluate the final system against mission needs
and determine whether the solution is suitable for real-world military application.

**Dr. Rizvi (Project Supervisor):** An Assistant Professor in the Department of Electrical 
and Computer Engineering at Tennessee Technological University. Prior to joining Tennessee 
Tech, Dr. Rizvi served as a Postdoctoral Fellow at the National Institute of Standards and 
Technology (NIST) and earned his Ph.D. in Electrical Engineering from the University of 
Virginia in 2020. His primary background is in control theory, with research interests 
spanning artificial intelligence, optimization, and their application in autonomous systems 
including autonomous vehicles, energy systems, and robotic platforms. Dr. Rizvi brings 
direct industry experience in designing control systems for robotic platforms and 
high-performance electric drives, making him uniquely positioned to supervise CirceBot's 
autonomous navigation, motor control, and system integration efforts. He is an IEEE Senior 
Member and serves on the editorial boards of several flagship controls publications.

**Dr. Van Neste (Faculty Advisor):** An Associate Professor in the Electrical and Computer 
Engineering Department at Tennessee Technological University and co-founder and scientific 
advisor of Terra Watts Inc. Dr. Van Neste's research specializes in wireless power transfer 
with a strong emphasis on long-range subsurface energy transmission using conduction currents, 
single-wire energy transfer, novel energy harvesting techniques, and advanced inverter designs. 
His work has been funded by the National Science Foundation, NASA, the U.S. Army Engineer 
Research and Development Center, and the Tennessee Valley Authority. Dr. Van Neste provides 
faculty advisement with particular relevance to CirceBot's power and communication subsystems, 
offering expertise in energy transmission and system design to support the robot's field 
operation requirements.

**Dr. Storm (Faculty Advisor):** An electrical engineer with a strong background in power 
electronics, high-frequency inverter design, and wireless power transfer. Dr. Storm earned 
his Ph.D. in Engineering with a concentration in Electrical and Computer Engineering from 
Tennessee Technological University, where his research focused on high-frequency wideband 
power inverters and a novel wireless power transfer approach through soil known as JPT. A 
recipient of the National Science Foundation Graduate Research Fellowship, Dr. Storm provides 
faculty advisement with particular relevance to CirceBot's power system design, offering 
expertise in power efficiency, reliability, and energy system optimization to ensure the 
robot meets its field operation requirements.

**Owen O'Conner (Embedded Systems Advisor):** Ph.D. student and Graduate Research Assistant 
at Tennessee Technological University specializing in high-performance computing (HPC) and 
low-level hardware design and optimization. His research focuses on increasing power efficiency 
in large-scale embedded data processing, targeting HPC-level performance within mobile power 
budgets. Owen provides technical advisement on microcontroller architecture, firmware design, 
and hardware-software integration, making him a key resource for ensuring CirceBot's embedded 
systems meet the performance and power constraints of field deployment.

**Mechanical Engineering Team (ME Team):** Responsible for the mechanical design and 
fabrication aspects of the CIRCE system. While the ME team will be primarily focused on 
developing the spooling mechanism for controlled cable deployment, chassis design and 
development remains within their domain should the project scope require it. The ME team 
works in close coordination with the EE team through designated liaisons to ensure proper 
integration of mechanical and electrical subsystems.

## XII. Timeline

As mentioned in Section I, the project's scope for the EE Capstone team involves developing an
autonomous rover for US Army DEVCOM. As such, there are several internal and external milestones
the team must meet as they are listed below. To accomplish and meet these deadlines, the team
plans to set realistic stretch deadlines to ensure goals are met ahead of schedule.

![Proposed Gantt Chart](/Reports/Proposal_images/gantt_chart.png)

- **Conceptual Design** (Internal milestone): March 25th, 2026
- **Detailed Design** (Internal milestone): April 24th, 2026
- **Design Presentation** (Internal milestone): April 29th, 2026

Maintaining a clear, coordinated timeline across electrical and mechanical subsystems is critical
to the project's success. To support this, the EE team will work closely with the mechanical
engineering team to minimize integration issues and ensure both subsystems remain on schedule for
integration and testing.

## XIII. Specific Implications

Implementing the CIRCE system provides several significant benefits that directly address the
challenges encountered in tactically contested environments:

### Restoration of Reliable Communications

By deploying a dedicated hardwired Ethernet link, the system maintains a continuous connection
between the stationary asset and centralized Command and Control (C2) even when RF
communications are disrupted by jamming or interference. This uninterrupted data link is crucial
for ensuring the proper functioning of mission-critical operations.

### Enhanced Safety for Personnel

Rather than exposing personnel to high-risk scenarios—such as manually laying cables through
contested areas—the autonomous CirceBot performs cable installation. This approach minimizes
human exposure to enemy threats and hazardous conditions, thereby enhancing overall operational
safety and reducing the risk of injury. Furthermore, the autonomous project attribute reduces
human personnel taken away from reestablishing control over the contested environment.

### Precision and Efficiency in Cable Deployment

The integrated CirceSoft application leverages real-time telemetry and field imagery to compute
an optimal cable route that adheres to best installation practices. By considering factors such
as proper curve radii, strain relief, tension tolerance, and potential environmental hazards, the
system minimizes installation errors and delays, ensuring that the cable is deployed accurately
and maintains its operational integrity.

### Operational Adaptability

Equipped with advanced navigation algorithms that function in GPS-denied environments, the
CirceBot can reliably operate across a range of terrains and conditions. This versatility allows
the system to be effectively deployed in various tactical scenarios, increasing its overall
utility.

### Cost Efficiency and Reduced Risk

Automating the cable installation process decreases the reliance on manual labor in high-risk
settings, which not only cuts labor costs but also minimizes the financial and operational risks
associated with personnel injury or mission failure. With each soldier costing on average
$50,000–$100,000 to train and maintain, these savings contribute to improved operational
readiness and reduced long-term expenditures [13].

Overall, CIRCE provides a reliable and practical way to restore communication. By improving
operational control, reducing risk to personnel, accelerating deployment, and lowering long-term
costs, the project supports the mission needs while offering a safer option to cable installation.

## XIV. Broader Implications

The implementation of CIRCE carries implications that extend far beyond its immediate military
application in contested environments, affecting global security dynamics, economic
considerations, environmental sustainability, societal technological advancement, and the ethical
responsibilities of engineers developing autonomous systems.

### Global and Economic

From a global perspective, CIRCE represents a shift toward autonomous systems that reduce human
exposure in high-risk military operations. As near peer adversaries develop increasingly
sophisticated electronic warfare capabilities, nations that can maintain communications in
contested environments gain significant strategic advantages. The proliferation of autonomous
cable deployment technology may influence international military doctrine, potentially reshaping
how forces establish and maintain command networks in hostile territory. This technological
capability could affect the balance of power in regions where communication infrastructure
determines operational success.

Economically, CIRCE offers substantial cost benefits beyond the initial development investment.
The United States military spends approximately $50,000 to $100,000 per soldier for training,
equipment, and annual maintenance, not accounting for medical costs, benefits, or the
incalculable human cost of casualties [13]. Deploying CIRCE instead of personnel for cable
installation missions reduces these recurring costs while eliminating casualty-related expenses
including medical treatment, disability compensation, and survivor benefits. Over the system's
operational lifetime, even accounting for maintenance, repairs, and eventual replacement, the
economic advantage of autonomous deployment becomes clear. Furthermore, reducing personnel
exposure to combat operations decreases the psychological toll on service members and their
families, reducing long-term costs associated with post-traumatic stress treatment and veteran
healthcare.

The development of CIRCE also stimulates economic activity in the robotics and autonomous
systems sectors. Manufacturing these systems creates jobs in engineering, production, quality
assurance, and technical support. As military procurement drives technological advancement,
commercial applications emerge, expanding the market for autonomous cable deployment beyond
defense applications. This may create potential opportunities for private sector growth in
telecommunications infrastructure, disaster response, and industrial automation markets.

### Environmental

CIRCE's environmental impact requires consideration across its lifecycle, from manufacturing
through operation to eventual disposal. The system's design should prioritize environmentally
responsible material selection, utilizing recyclable components where feasible and avoiding
hazardous materials in battery systems and electronic assemblies. During operation, CIRCE's
electric propulsion system produces zero direct emissions, contrasting favorably with
diesel-powered alternatives or vehicle-based cable deployment methods. The autonomous system's
optimized path planning reduces unnecessary terrain traversal, minimizing soil compaction and
vegetation disturbance compared to manual deployment where personnel may take indirect routes or
make multiple passes to correct installation errors.

Cable deployment itself presents environmental considerations. Ethernet cables contain copper
conductors and plastic insulation materials that, if damaged or abandoned, persist in the
environment. CIRCE's adherence to proper installation guidelines—maintaining appropriate bend
radii, tension, and strain relief—increases cable longevity and reduces the likelihood of
premature failure and environmental contamination. The system's precision reduces cable waste by
optimizing deployment routes and minimizing excess cable use. However, the engineering team must
consider end-of-life cable recovery and recycling procedures, particularly for military
applications where cables may be deployed in contested areas and subsequently abandoned.

The manufacturing process for CIRCE components, particularly battery systems and electronic
assemblies, carries environmental costs including resource extraction, energy consumption, and
potential pollution. The team bears responsibility for specifying components from manufacturers
with responsible environmental practices and designing for eventual disassembly and component
recovery. Battery disposal requires particular attention, as lithium-ion and other advanced
battery chemistries contain materials requiring specialized recycling processes to prevent
environmental contamination.

### Societal

Beyond military applications, CIRCE's technology addresses communication challenges in numerous
civilian contexts where RF communication is unreliable or impossible. Mining operations
frequently require communication infrastructure in GPS-denied, RF-contested underground
environments where manual cable installation exposes workers to collapse hazards, toxic
atmospheres, and equipment dangers. CIRCE-derived systems could establish communication networks
in active mines, abandoned mine rescue scenarios, or exploratory tunneling operations, enhancing
worker safety and operational efficiency.

Urban infrastructure maintenance presents similar opportunities. Subway tunnels, underground
utility corridors, and sewer systems require periodic communication network installation for
inspection, maintenance, and emergency response operations. Autonomous cable deployment reduces
worker exposure to confined spaces, toxic gases, electrical hazards, and structural collapse
risks. Natural cave exploration and rescue operations, where communication with surface teams
proves critical, could benefit from rapid autonomous cable deployment when time-sensitive
situations prevent safe manual installation.

Disaster response scenarios offer perhaps the most immediate civilian application. Following
earthquakes, hurricanes, or other catastrophic events, communication infrastructure often suffers
extensive damage precisely when coordination between rescue teams, medical facilities, and
command centers becomes most critical. CIRCE-adapted systems could rapidly establish hardwired
communication networks through unstable debris fields, collapsed structures, or contaminated
areas where personnel exposure must be minimized, enabling more effective disaster response while
protecting rescue workers.

The societal acceptance of autonomous systems performing tasks traditionally requiring human
judgment raises important questions. Public perception of military robotics remains mixed, with
concerns about autonomous weapons and the ethics of removing humans from combat decision making.
CIRCE's exclusive focus on communication infrastructure rather than combat operations may help
demonstrate the positive potential of military autonomous systems, potentially influencing public
discourse and policy regarding robotic systems in defense applications. Successfully deploying
CIRCE could establish precedents for autonomous system reliability, safety standards, and
human-machine collaboration that benefit broader autonomous technology development.

### Ethical Responsibilities

The engineering team developing CIRCE bears profound ethical responsibilities, as the system's
successful operation directly impacts personnel safety in combat environments. Lives may depend
on CIRCE's ability to reliably establish communication links under hostile conditions.
Mission-critical communications enable commanders to direct forces, medical personnel to
coordinate casualty evacuation, and isolated units to request support. Failure to establish
these communications could result in preventable casualties, mission failure, or strategic
disadvantages. This reality imposes an ethical obligation to pursue engineering excellence with
unwavering commitment to reliability, thorough testing, and honest assessment of system
capabilities and limitations.

Engineers developing autonomous systems that replace human workers in dangerous environments
have a fundamental duty to ensure these systems genuinely reduce risk rather than merely
redistributing it. CIRCE must not create new hazards. For example, an unpredictable autonomous
rover that endangers nearby personnel or civilians presents an unacceptable tradeoff. The team
must rigorously evaluate failure modes, implement appropriate safety mechanisms including
emergency stop capabilities, and establish clear protocols for human oversight and intervention
when system behavior deviates from expected parameters.

Transparency in communicating system capabilities and limitations represents another critical
ethical responsibility. Military decision makers relying on CIRCE must understand its operational
envelope—the conditions under which it can reliably perform versus scenarios where alternative
approaches remain necessary. Overstating capabilities to secure funding or approval could lead
commanders to deploy the system inappropriately, potentially causing mission failure or
casualties. The engineering team must resist pressures to minimize acknowledged limitations and
instead provide honest, comprehensive assessments of system readiness and appropriate use cases.

The development of CIRCE also requires consideration of dual-use implications and potential
misuse. While designed exclusively for communication infrastructure, the autonomous navigation
and path planning technologies developed for CIRCE could potentially be adapted for other
purposes. The team should maintain awareness of how their technical innovations might be applied
beyond the intended scope and engage appropriately with export control regulations and technology
transfer policies. This responsibility extends to documentation practices, ensuring technical
specifications receive appropriate handling while enabling legitimate collaboration and peer
review.

Finally, engineers bear responsibility to the broader community of autonomous systems developers.
Lessons learned from CIRCE's development—successful approaches, unexpected challenges, failure
modes, and design decisions—will contribute valuable knowledge to the field. Sharing these
insights through appropriate channels, whether academic publications, industry conferences, or
technical reports, advances the state of autonomous systems engineering and helps other teams
avoid repeating mistakes or reinventing solutions. This commitment to collective advancement
represents both an ethical obligation and a practical contribution to technological progress that
ultimately benefits society.

The team's approach to CIRCE development will be guided by these ethical considerations,
prioritizing safety, reliability, honesty, and responsible innovation throughout the design,
implementation, testing, and deployment processes.

## References — Section 2

[1] U.S. Army, "Armor in a Space-Contested Environment: Reclaiming the Maneuver Advantage,"
https://www.army.mil/article/289382/armor_in_a_space_contested_environment_reclaiming_the_maneuver_advantage

[2] Belden Inc., "Mohawk Category 6 F/UTP CMP Cable Mechanical Specifications," St. Louis, MO,
USA. https://www.belden.com/products/cable/ethernet-cable/category-6-cable/mohawk-cat-6-f-utp-cmp

[3] DroneLife, "Tethered and Unstoppable: How Fiber Optic Drones Are Rewriting the Rules of
Battlefield Control," https://dronelife.com/2025/07/21/tethered-and-unstoppable-how-fiber-optic-drones-are-rewriting-the-rules-of-battlefield-control/

[4] U.S. Army, "Fiber Optic Drones Posing a Significant C-UAS Challenge,"
https://www.army.mil/article/287737/fiber_optic_drones_posing_a_significant_c_uas_challenge

[5] J. E. Naglak et al., "Cable Deployment System for Unmanned Ground Vehicle (UGV) Mobile
Microgrids," *HardwareX*, vol. 10, p. e00205, Oct. 2021.
https://pmc.ncbi.nlm.nih.gov/articles/PMC9123369/

[6] Control Engineering Staff, "Industrial Robot Safety Considerations, Standards and Best
Practices to Consider," Nov. 2024.
http://www.controleng.com/industrial-robot-safety-consideration-standards-and-best-practices-to-consider

[7] T. Kenyon, "GE Autonomous Robot 'ATVer' Crosses Terrain in US Army Demo," Aug. 2021.
Accessed: Feb. 21, 2026. https://technologymagazine.com/ai-and-machine-learning/ge-autonomous-robot-atver-crosses-terrain-us-army-demo

[8] J. Nichols, "Rugged Terrain No Match For 'CLAWbot'," Nov. 2024. Accessed: Feb. 21, 2026.
https://stories.tamu.edu/news/2024/11/11/rugged-terrain-no-match-for-clawbot/

[9] Clearpath Robotics, "Warthog Unmanned Ground Vehicle Robot."
https://clearpathrobotics.com/warthog-unmanned-ground-vehicle-robot/

[10] Y. Chang, Y. Cheng, U. Manzoor, and J. Murray, "A Review of UAV Autonomous Navigation in
GPS-Denied Environments," *Robotics and Autonomous Systems*, vol. 170, Dec. 2023.
DOI: 10.1016/j.robot.2023.104533

[11] A. Bernas, "GPS-Denied Drone With NVIDIA Jetson Orin Nano," Jun. 2025. Accessed: Feb. 21,
2026. https://www.hackster.io/bandofpv/gps-denied-drone-with-nvidia-jetson-orin-nano-9f3417

[12] J.-K. Choi, S. Nishida, T. Yokobiki, and K. Kawaguchi, "Automated Cable-Laying System for
Thin Optical-Fiber Submarine Cable Installation," *IEEE Journal of Oceanic Engineering*, vol.
40, no. 4, pp. 981–992, Oct. 2015. DOI: 10.1109/JOE.2014.2363785

[13] Army University Press, "The Ethics of Robots in War?" Accessed: Feb. 12, 2026.
http://www.armyupress.army.mil/Journals/NCO-Journal/Archives/2024/February/The-Ethics-of-Robots-in-War/


# 3. Conceptual Design

*Originally submitted March 31, 2026 (ECE 4961).*

## I. Introduction

In modern military and defense operations, maintaining reliable communication is essential for effective command and control. In contested environments, however, radio frequency (RF) communications may be disrupted or rendered unreliable, creating the need for alternative methods to establish secure and continuous connectivity.

The Cable Installation Robot for Contested Environments (CIRCE) is a semi-autonomous robotic system engineered to deploy Ethernet cables and restore communication links while reducing risk to personnel. CIRCE is composed of three primary components: CirceBot, the robotic platform responsible for physical cable deployment; CirceSoft, the path-planning software that governs navigation and movement; and a hardline communication interface, which enables telemetry transmission and system control independent of RF signals.

Engineered for operation in GPS-denied environments, CIRCE enables accurate cable placement while maintaining secure, uninterrupted communication. The system autonomously navigates to designated waypoints, deploys up to 100 meters of Ethernet cable, and sustains real-time telemetry with CirceSoft. Through the integration of advanced navigation methods, semi-autonomous control, and a reliable cable management system, CIRCE improves operational efficiency and delivers a resilient communication solution in contested environments.

## II. Restating the Fully Formulated Problem

The establishment of reliable communication networks is a cornerstone of modern military operations. In conventional scenarios, wireless radio frequency (RF) communications provide flexibility and speed for effective coordination. However, adversaries are actively developing capabilities to intercept and jam these signals, creating a "silent battlefield" where command and control (C2) capabilities are degraded, and units lose the ability to coordinate operations, share intelligence, or maintain situational awareness [1]. To combat this degradation in frequency-contested environments, hardwired ethernet cable becomes the necessary alternative to establish jam-resistant communication that cannot be interfered with by adversaries. However, establishing these hardwired connections currently requires personnel to manually lay communication lines through contested zones, exposing military personnel to enemy fire, improvised explosive devices (IEDs), and unnecessary combat danger. Based on the needs of the U.S. Army Combat Capabilities Development Command (DEVCOM), the Cable Installation Robot for Contested Environments (CIRCE) system addresses this critical capability gap by autonomously deploying communication cables in hostile environments, eliminating personnel risk while restoring reliable C2 communications.

The U.S. Army requires unmanned systems capable of entering high-risk zones to remove personnel exposure during communication infrastructure deployment. The CIRCE system must operate independently to keep military personnel out of danger while traversing contested areas and deploying hardwired communication cables. The system must navigate to designated waypoints in GPS-denied environments where satellite navigation is unavailable due to jamming or physical obstructions. Because the robot operates in high-risk zones where human intervention is dangerous, it will encounter physical challenges including rough terrain, uneven hills, and obstacles that require robust mobility systems to maintain traction and reach designated locations. The soil's ability to provide traction is limited for small, unmanned ground vehicles (UGVs), and wheel slip can minimize mobility, causing the robot to become immobilized in certain terrain conditions.

The CIRCE system must deploy physical communication lines while traversing complex environments where cables are susceptible to catching on natural or man-made objects. The system requires a spool mechanism capable of deploying communication lines at controlled speeds synchronized with the robot's forward velocity and slack conditions to minimize cable entanglement. If cable deploys too rapidly, it creates excessive tension and slack that the robot must overcome by increasing acceleration, resulting in higher battery consumption and potential cable damage. Conversely, insufficient deployment speed causes the robot to drag cable, increasing pulling tension beyond acceptable limits, and risking cable jacket damage or conductor breaks. The cable management system must maintain proper tension — typically 25 pounds maximum for Cat5e ethernet — while adhering to minimum bend radius specifications of 4–8 times cable diameter to ensure signal integrity [2].

To operate in an RF-contested environment, the robot must utilize the ethernet cable it is deploying as its primary, jam-proof data communication. Telemetry data — including real-time Earth-Centered, Earth-Fixed (ECEF) coordinates, velocity, remaining cable length, heading direction, battery charge status, and hardware error codes — must stream continuously back to the CirceSoft command node via a WebSocket protocol at a standard minimum frequency of 10 Hz. The communication bridge relies on a protocol buffer (`.proto`) specification, specifically the `CirceSoft2CirceBot.proto` and `CirceBot2CirceSoft.proto` definitions, to ensure low-latency C2 and telemetry packets. To achieve full autonomy, the system requires the integration of the mechanical spooling design, real-time sensor fusion for GPS-denied mapping (SLAM), and an operating system architecture capable of executing commands while simultaneously handling high-bandwidth network communications.

The deployment of an autonomous robotic system requires adherence to safety, performance, and engineering standards. The system shall adhere to the following standards:

- **ANSI/TIA-568.2-D:** Ensures proper cable integrity from external factors such as tension and bend radius.
  1. *Maximum Pulling Tension:* Limits pulling tension for unshielded twisted pairs (UTP) copper cables to a maximum of 25 pounds-force (~110 Newtons). [2]
  2. *Minimum Bend Radius:* Limits the cable from being bent beyond a radius of four times its outer diameter. [2]
- **IEEE 1872.2-2021:** Provides a framework to specify the design patterns and system architecture of autonomous robotics. [3]
- **IEEE 1012-2016:** Establishes the minimum requirements and life cycle processes for verifying and validating safety-critical software, hardware, and system interfaces. [4]
- **National Electrical Safety Code (NESC):** Sets the guidelines for the practical safeguarding of workers and the public during the installation, operation, and maintenance of communication lines and electric supply equipment. [5]
- **ANSI/RIA R15.08:** A risk-based safety standard for industrial mobile robots including AMRs and AGVs, requiring quantitative validation of safety through calculations, testing, and performance criteria.

## III. Comparative Analysis of Potential Solutions

### A. Obstacle Detection

#### LiDAR (Light Detection and Ranging)
LiDAR systems were considered for their 360-degree horizontal field of view (FOV), high sampling speed, and ability to detect obstacles at longer distances [6]. Though computationally heavy, LiDAR's high angular resolution and low sampling duration make it an excellent sensor type for dynamic environments where visibility and obstacle position can vary. One issue that became apparent when researching LiDAR systems was the relatively narrow vertical FOV found on 2D LiDARs. For this issue, 3D LiDAR systems were briefly considered before determining the price tag and complexity far outweighed the benefits for the scope of this project. Regarding 2D LiDAR, many sensor products have a measurable distance range of approximately 0.6–12 meters (2–39 feet) [6], allowing CirceBot to detect and navigate around large obstacles safely.

#### Stereo Vision (Camera)
To pick up where LiDAR fails at distances less than 1 meter from the robot, stereo vision cameras were considered. Taking advantage of their large FOV, cameras allow detecting obstacles below the viewing plane of the LiDAR that may threaten the robot's mobility. Reliability and accuracy degrade significantly under low light conditions such as operating at night or in shaded areas. This limitation may be addressed by incorporating a light source on the robot to illuminate the region of interest viewed by the camera. Other factors to consider include excessively high processing time for successive images, performance increases when the environment is known, and high power consumption when processing photos. Despite these concerns, stereo vision's ability to detect obstacles at short range make it a candidate for including in the obstacle avoidance package for CirceBot.

#### IR Sensors
For short-range and low-power-consumption sensing, infrared (IR) sensors were considered. IR sensors emit and receive IR light as a low-cost short-range obstacle detection method in varying lighting conditions. However, IR sensing is heavily dependent on the reflectivity of the object in front of the sensor, with lighter colored objects being more visible to IR than darker objects. Coupled with their smaller detecting range, IR sensors will more than likely not be implemented into the final prototype.

#### Ultrasonic Sensors
Ultrasonic sensors have also been considered as another option for a short-range, low-cost sensor. As opposed to light-based sensors, ultrasonic sensors can operate in low visibility environments regardless of the target's physical appearance or composition. However, high winds, temperature, and environmental noise can all impact accuracy. As these noise sources may be manageable through digital signal processing, ultrasonic sensors will be heavily considered for short-range, rapid obstacle detection.

### B. Localization Method

When working under GPS-denied constraints, the robot must rely on dead reckoning navigation starting at C2 to guide itself to the next waypoint, confined to approximately within a 100-meter radius of C2 as outlined by the customer specifications.

#### Local Level Navigation (LLN) Frame
At a local scale in determining waypoints, a Local Level Navigation (LLN) navigational solution fixes the origin of the coordinate system to the center of mass of CirceBot. With the origin moving with CirceBot, CirceBot can adapt to obstacles that may obstruct its intended path while still reaching the designated waypoint. Should CirceBot be operated closer to the North and/or South poles, the LLN system may become unstable due to polar singularity.

#### Local Tangent Plane (LTP)
Unlike the LLN, a Local Tangent Plane (LTP) affixes the origin to a location on Earth chosen by the navigational solution. For CirceBot, this would be where CirceBot is powered on at C2. Beyond the origin location, LTP orients the z-axis as up and down relative to Earth's surface. LTP also allows the x-axis and y-axis to be aligned with either topographical directions or environmental features such as roads and buildings.

#### Earth Centered Earth Fixed (ECEF) Frame
Often applicable for long range GPS-enabled navigation, an Earth Centered Earth Fixed (ECEF) reference frame can be applied to UGVs, albeit with generally smaller values on all three axes. ECEF uses reference points fixed relative to the origin located at the Earth's center of mass, remaining accurate at a global scale regardless of latitude. However, because the coordinate system's typical scale encompasses the entire Earth, path planning over the scale CirceBot operates in may prove ECEF too complicated for general use. Coordinates in ECEF may become inaccurate due to rounding errors when running calculations. Furthermore, the z-axis for ECEF is parallel to the Earth's spin axis, which follows a circle approximately 15 meters in radius at the north pole. Thus, this system may only be considered as an intermediary coordinate system before being transformed into a local navigational solution to be processed by CirceBot.

#### Earth Centered Inertial (ECI) Frame
As the name implies, the Earth Centered Inertial (ECI) frame does not accelerate or rotate from the perspective of the universe. From this, the Earth's rotation about its spin axis is nonnegligible and coordinates can change over time despite not physically moving relative to Earth. Similarly to ECEF, ECI uses the same z-axis, making it susceptible to polar motion.

#### Trade Table — Coordinate System

| Coordinate System | | Determining Waypoints (0.30) | Minimal Error Propagation (0.45) | Sensor Integration (0.25) | Total (5.0) |
|-----------------|--------------------|--------------------|--------------------|--------------------|-----------|
| GPS Enabled | Earth Centered Inertial (ECI) | 2 → 0.60 | 3 → 1.35 | 1 → 0.25 | 2.20 / 5 |
| GPS Enabled | Earth Centered Earth Fixed (ECEF) | 4 → 1.20 | 3 → 1.35 | 3 → 0.75 | 3.30 / 5 |
| GPS Denied | Local Level Navigation (LLN) | 4 → 1.20 | 4 → 1.80 | 2 → 0.50 | 3.50 / 5 |
| GPS Denied | Local Tangent Plane (LTP) | 3 → 0.90 | 2 → 0.90 | 3 → 0.75 | 2.55 / 5 |

The criteria used in the table above reflect important factors weighted based on their perceived impact on project completion and performance. As one of the requirements for this project is to follow successive waypoints, maintaining low error propagation is crucial to ensure CirceBot reaches its intended destination, hence its higher weight at 0.45. The Determining Waypoints category is set at a lower weight than error propagation, as mathematical transformations can be applied to convert values between coordinate systems. Based on the results, Local Level Navigation (LLN) scored highest among GPS-denied options and is selected as the primary coordinate system for CirceBot's navigation. To comply with the customer's requirement of simulating GPS-denied operation, a GPS module necessary to use ECEF will be toggleable, allowing ECEF to serve as an intermediary coordinate system when GPS simulation mode is active.

### C. Power Supply

#### Lithium-Ion Battery
Lithium-ion batteries were considered due to their high energy density relative to their size and weight, which is critical for a mobile robotic platform [7]. The batteries deliver strong power with efficient support for both continuous and peak currents without significant voltage sag, and exhibit relatively low self-discharge rates and high cycle life. A downside is their cost, and they require a carefully designed power distribution system to function safely and efficiently. **Score: 4/5.**

#### Nickel-Metal Hydride (NiMH) Battery
NiMH batteries offer improved thermal stability and lower risk of thermal runaway compared to lithium-ion batteries [8]. They are widely available and cost-effective, especially for prototypes. However, they tend to have lower overall efficiency, higher self-discharge rates, lower energy density, and are heavier. **Score: 3/5.**

#### Lead-Acid Battery
Lead-acid batteries are known for their high reliability and well-established technology, as well as their capability to supply large bursts of current [9]. However, their low energy density means they are heavy and bulky, and their shorter cycle life leads to reduced capacity over time. **Score: 2/5.**

#### Trade Table — Power Supply

| Battery Type | Energy Density (0.25) | Weight & Size (0.20) | Power Delivery (0.20) | Safety (0.15) | Cost (0.10) | Integration (0.10) | Total Score |
|--------------|--------------------|--------------------|--------------------|-------------|-----------|------------------|-----------|
| Lithium-ion | 5 → 1.25 | 5 → 1.00 | 5 → 1.00 | 3 → 0.45 | 2 → 0.20 | 3 → 0.30 | 4.20 / 5 |
| NiMH | 3 → 0.75 | 3 → 0.60 | 3 → 0.60 | 4 → 0.60 | 4 → 0.40 | 4 → 0.40 | 3.35 / 5 |
| Lead-Acid | 2 → 0.50 | 1 → 0.20 | 4 → 0.80 | 4 → 0.60 | 5 → 0.50 | 5 → 0.50 | 3.10 / 5 |

### D. Power Conversion

#### Buck Converter (Non-Isolated)
A standard non-isolated buck converter was considered due to its efficiency, simplicity, and compact implementation [10]. Standard buck converters are well suited for communication systems, microcontrollers, and sensors. However, they do not provide electrical isolation, meaning noise and voltage surges from high-power subsystems can affect sensitive electronics. **Score: 4/5.**

#### Isolated Buck Converter
Isolated buck converters separate power differences between the input source and the load output via a transformer-based topology, protecting low-voltage electronics from electrical noise and ground loop interference [11]. They are ideally used in electrically noisy environments, but are more expensive and tend to have lower efficiency. **Score: 3/5.**

#### Synchronous Buck Converter
Synchronous buck converters replace the diode with a controlled MOSFET, greatly improving efficiency at higher current levels by reducing conduction losses [12]. They are best used for battery-powered systems where power efficiency is crucial but require more complex circuitry and careful design. **Score: 5/5.**

#### Trade Table — Power Converters

| Converter Type | Efficiency (0.25) | Complexity (0.20) | Cost (0.15) | Noise Isolation (0.15) | Integration (0.10) | Thermal Performance (0.15) | Total Score |
|-----------------|-----------------|-----------------|-----------|--------------------|------------------|--------------------|-----------|
| Synchronous Buck | 5 → 1.25 | 3 → 0.60 | 3 → 0.45 | 2 → 0.30 | 4 → 0.40 | 5 → 0.75 | 3.75 / 5 |
| Non-Isolated Buck | 4 → 1.00 | 5 → 1.00 | 5 → 0.75 | 1 → 0.15 | 5 → 0.50 | 4 → 0.60 | 4.00 / 5 |
| Isolated Buck | 3 → 0.75 | 2 → 0.40 | 2 → 0.30 | 5 → 0.75 | 3 → 0.30 | 3 → 0.45 | 2.95 / 5 |

### E. Ethernet Cable Types

#### CAT5e
CAT5e is one of the more popular ethernet cable types, capable of supporting 1 Gbps with a maximum frequency of 100 MHz. CAT5e cable tends to be flexible enough for several different applications and is typically on the cheaper side and easy to procure [13]. CAT5e would be ideal for this project, as the specifications are well within the project scope.

#### CAT6
CAT6 ethernet cables can support 10 Gbps and frequencies up to 250 MHz, though speeds tend to drop at longer cable lengths. CAT6 tends to be stiffer and less flexible than other ethernet cable types due to the internal shielding, and tends to be more expensive [13]. Although the specifications of CAT6 are within scope, the minimal flexibility and higher cost make this ethernet type less ideal.

#### Trade Table — Ethernet Cable Types

| Type | Flexibility (0.25) | Speed (0.15) | Cost (0.35) | Durability (0.25) | Total (1.0) |
|--------|------------------|------------|-----------|-----------------|-----------|
| CAT5e | 4 → 1.00 | 3 → 0.45 | 5 → 1.75 | 3 → 0.75 | 3.95 / 5 |
| CAT6 | 3 → 0.75 | 4 → 0.60 | 2 → 0.70 | 4 → 1.00 | 3.05 / 5 |

### F. Drivetrain Platform

Three alternative platforms were evaluated alongside the Rover Robotics 4WD Rover Zero 3 to determine the most suitable drivetrain for the CIRCE system.

The Rover Pro and Scout 2.0 platforms are designed for more extreme environments, offering higher durability and better terrain handling. However, both systems introduce significantly higher cost and complexity than required for CIRCE. These platforms are better suited for long-term deployment or harsh weather conditions, which are not the primary focus of this project.

The Leo Rover provides a smaller and more flexible research platform, with strong software support and ease of development. However, its limited payload capacity of 5 kg and reduced terrain capability make it unsuitable for carrying and deploying Ethernet cable in contested environments.

The Rover Zero 3 provides a balance between performance, cost, and simplicity. It offers sufficient payload capacity and terrain capability while maintaining a lower cost and easier integration with existing systems. It meets all requirements for the CIRCE system without adding unnecessary complexity.

| Attributes | Rover Zero 3 | Rover Pro | Leo Rover | Scout 2.0 |
|--------------------|------------|------------|------------|------------|
| Cost | ~$4,000 | ~$9,200 | ~$5,200 | ~$14,000 |
| Payload Capacity | 50 kg | High | 5 kg | High |
| Terrain Capability | Good | Excellent | Good | Excellent |
| Drive Type | 4WD | 4WD | 4WD | 4WD |
| Complexity | Moderate | Moderate | Low | High |
| Durability | Moderate | High | Moderate | Very High |
| Suitability for CIRCE | Strong | Overkill | Not suitable | Overkill |

### G. Operating System

Designing the operating system subsystem requires analysis to ensure the selected software, hardware, and communication protocols can successfully meet the specifications of the CIRCE platform. The analysis focuses on three critical architectures: the selection of the Single Board Computer (SBC) and microcontroller unit (MCU), and the selection of the Robot Operating System 2 (ROS 2) distribution for the SBC.

#### ROS Middleware

For CIRCE to operate autonomously in contested environments, the system requires an operating system capable of executing sensor fusion, spatial mapping, and path planning, alongside a middleware framework that governs inter-process communication and robotic autonomy. The middleware framework required to drive the autonomous behavior of CIRCE is Robot Operating System 2 (ROS 2). ROS 2 is a tool used to simplify the development of robotics. It provides standardized communication mechanisms, data transport, and node lifecycle management. The implementation of ROS is based on the kernel version of the SBC. Selecting the appropriate ROS 2 version is constrained by the hardware requirements of the SBC and the official target platforms defined by the ROS Enhancement Proposal 2000 (REP-2000) [16]. Different Linux kernels and ROS versions are to be evaluated for three system criteria:

1. **Reliable Publisher/Subscriber Communication:** The middleware must reliably publish and subscribe nodes to topics, ensuring message delivery between sensor, planning, and control nodes that compose CIRCE's autonomy stack.
2. **Autonomy Stack Package Support:** The middleware must reliably support the core autonomy stack required by CIRCE, including sensor fusion, robot localization, 2D mapping, path planning, and coordinate frame management.
3. **Language Standards and Native Kernel Compatibility:** The middleware must support modern versions of C++ and Python, and the OS kernel version of the SBC must natively support the corresponding version of the middleware without the use of docker containerization or virtualization.

There are two distributions of ROS 2, Humble and Jazzy. Both ROS 2 distributions are built on a publisher/subscriber messaging method, where nodes communicate by publishing messages to other nodes and subscribing nodes to topics to receive messages of interest. For CIRCE, this method governs all nodes' data flow: LiDAR drivers publish point clouds, IMU drivers publish inertial measurements, the localization node publishes pose estimates, the SLAM node publishes occupancy grids, and the navigation stack publishes velocity commands. Therefore, it must reliably handle the registration, discovery, and delivery of topic messages between concurrent nodes without loss or delivery failure.

ROS 2 Humble and Jazzy use Data Distribution Service (DDS) for publisher/subscriber communication [32, 33]. Both distributions implement the ROS Middleware (RMW) abstraction layer, which sits between the ROS 2 client libraries and the actual DDS vendor implementation. The default RMW implementation in both distributions is eProsima Fast DDS [33]. The differences are in how the ROS 2 layer interacts with DDS. Humble introduced Content-Filtered Topics, a DDS feature that lets subscribers specify a filter expression so they only receive messages whose content matches the predicate — a DDS optimization where filtering happens at the publisher or in the middleware before serialization [32]. In Jazzy, the executor's interaction with DDS has improved, efficiently polling for new data or events without throttling the CPU [33]. For CIRCE to operate as intended, nearly all of its publishers/subscribers feed from multiple topics.

CIRCE's software stack requires C++ for low-level control algorithms and Python for higher-level planning and integration. Both Humble and Jazzy require a minimum of C++17 as the C++ language standard [32, 33]. For Python, Humble requires Python 3.10 (default on Ubuntu 22.04 LTS), while Jazzy requires a minimum of Python 3.8 but is built and distributed for Python 3.12 (default on Ubuntu 24.04 LTS) [32, 33]. The Linux kernel version shipped with the SBC's operating system must natively support ROS 2 distribution's APT packages, eliminating the need for docker containerization, which would introduce latency overhead, real-time scheduling issues, and system complexity that could cause issues with CIRCE's autonomy.

Additionally, both Humble and Jazzy offer the full package to drive the CIRCE system fully autonomously. These packages are as follows:

1. **robot_localization:** A non-linear state estimation package that fuses data from multiple sensors using an Extended Kalman Filter (EKF) or Unscented Kalman Filter (UKF). [35]
2. **slam_toolbox:** A 2D Simultaneous Localization and Mapping library that builds an occupancy grid map of the environment. [34]
3. **nav2:** Provides path planning, obstacle avoidance, behavior trees, and waypoint following. [36]
4. **tf2:** The coordinate frame transform library, providing time-stamped spatial relationships between all reference frames in the robot — sensor frames, body frames, odometric frames, and map frames.

| Feature | ROS 2 Humble Hawksbill | ROS 2 Jazzy Jalisco |
|--------------------|--------------------|--------------------|
| Release Date & Status | May 2022 (Stable LTS) | May 2024 (Latest LTS) |
| End of Life (Support Lifecycle) | May 2027 | May 2029 |
| Target Operating System (REP-2000) | Ubuntu 22.04 LTS (Jammy Jellyfish) | Ubuntu 24.04 LTS (Noble Numbat) |
| Ubuntu Kernel | Linux 5.15 LTS | Linux 6.8 |
| Language Standards Compliance | Python 3.10, C++17 | Python 3.12, C++20 |

Both Humble and Jazzy satisfy all three criteria. However, Jazzy is preferred on the first and third criteria where its architectural improvements directly serve CIRCE's long-term operational requirements. Jazzy provides the full DDS publisher/subscriber architecture from Humble and improves executor efficiency. Data race conditions in executors that were present in prior releases have been resolved in Jazzy, improving multithreaded reliability [33]. For CIRCE's high node count, these executor improvements reduce scheduling overhead and provide more deterministic message delivery. Additionally, Jazzy's pairing with Ubuntu 24.04 LTS with Python 3.12 and the Linux 6.8 kernel provides improved real-time scheduling and broader modern SBC hardware support.

#### Single Board Computer (SBC): Raspberry Pi 5 vs. NVIDIA Jetson Nano

Selecting the primary SBC dictates the capabilities of the high-level operating system and the system's ability to process complex environmental data. For the CIRCE platform to meet its specifications, the SBC must actively manage data streams from LiDAR and Intel RealSense Depth Camera with IMU, and simultaneously manage the Robot Operating System (ROS) distribution. To determine the optimal hardware, the Raspberry Pi 5 and NVIDIA Jetson Nano are evaluated for three system criteria:

1. **Computational Power:** The SBC must process CPU-bound ROS 2 packages — rplidar, realsense, slam_toolbox, nav2, and robot_localization (sensor fusion) — to make fast decisions for navigation and obstacle detection.
2. **Software Architecture:** The SBC must support bare-metal execution of a modern OS such as Linux Ubuntu 24.04 LTS to ensure compatibility with the ROS 2 packages.
3. **Peripheral Integration:** The board must include high-bandwidth I/O interfaces such as USB 3.0/2.0 to reliably receive depth and point cloud data from the RealSense camera and LiDAR readings without causing CPU bottlenecks.

The Raspberry Pi 5 utilizes a quad-core ARM Cortex-A76 processor operating at 2.4 GHz with 8 GB of RAM. This high clock speed and memory provide single-thread and multi-thread processing power, which is required to compute complex ROS 2 algorithms such as SLAM and Nav2 since they are heavily CPU-bound. It is also equipped with a 12-core VideoCore VII GPU operating at 800 MHz, but the task required to operate the CIRCE platform is CPU-intensive. The Pi 5 natively supports modern Linux distributions like Ubuntu 24.04 LTS, allowing bare-metal installation of ROS 2 packages. It also features dual USB 3.0 ports sufficient for RealSense camera and LiDAR data streaming.

The NVIDIA Jetson Nano kit focuses primarily on AI and deep learning workloads, utilizing a 128-core NVIDIA Maxwell GPU capable of 472 GFLOPS of native AI performance. However, its central processor is an older quad-core ARM Cortex-A57 operating at 1.43 GHz with 4 GB of RAM. The Jetson Nano does not support newer Ubuntu versions such as the required Ubuntu 24.04 LTS to run ROS 2. To operate ROS 2 on the Nano kit, docker containerization is required. The Jetson Nano offers better GPU performance than the Pi 5, but the Linux version required to run the ROS 2 packages is not supported unless a docker is implemented.

Since ROS 2 middleware involves passing messages between nodes using DDS, managing node lifecycle, allocating memory, and handling the network stack, the core navigational capabilities of the CIRCE system rely entirely on CPU performance. The Nano's CPU is slower than the Pi 5's, which could cause a bottleneck. Not only is it slower, but the Nano has half as much RAM as the Pi 5. When processing SLAM and navigation, more memory is required for the CPU to render its environmental map and perform path planning simultaneously. The Pi 5's 8 GB of LPDDR4X RAM provides the necessary headroom. Overall, the Raspberry Pi 5 supplies the necessary raw CPU performance to run ROS 2 packages while simultaneously communicating with peripherals.

| Feature | Raspberry Pi 5 | NVIDIA Jetson Nano Dev Kit |
|---------------|--------------------|--------------------|
| Processor (CPU) | Quad-core ARM Cortex-A76 @ 2.4 GHz | Quad-core ARM Cortex-A57 @ 1.43 GHz |
| Graphics (GPU) | 12-core VideoCore VII @ 800 MHz | 128-core NVIDIA Maxwell @ 921 MHz |
| Memory (RAM) | Up to 8GB LPDDR4X | 4GB 64-bit LPDDR4 |
| Connectivity | Wi-Fi, Bluetooth, & Ethernet / 2x USB 3.0/2.0 | Ethernet, 5x USB 3.0 |
| AI Performance | External Raspberry Pi AI HAT+ 2 / Up to 40 TOPS | Up to 472 GFLOPS native |

#### Microcontroller Unit (MCU): Teensy 4.1 vs. STM32F407

Motor control and active cable tension management must be properly managed by a microcontroller unit. The MCU acts as the real-time system of the robot, translating velocity commands from the SBC into motor movements while reading motor encoders, exchanging data between the SBC, and sensor polling.

The STM32F407 processor runs at 168 MHz with 192 KB of SRAM, which may not be sufficient for this application given its high bandwidth processing requirements. While cost-effective and equipped with numerous I/O ports, it lacks the processing bandwidth required to concurrently manage hardware interrupts, the motor control loop, and communication with the Pi 5 with minimal latency.

The Teensy 4.1 is powered by an ARM Cortex-M7 processor operating at 600 MHz and can be overclocked if necessary. It includes 1024 KB of RAM and approximately 8 MB of Flash memory. While it has fewer GPIO pins than the STM32F407, it has the right set of ports for this application and outperforms the STM32F407 in raw processing power.

| Feature | Teensy 4.1 | STM32 F407 |
|------------------|--------------------|--------------------|
| Core Architecture | 32-bit ARM Cortex-M7 with FPU | 32-bit ARM Cortex-M4 with FPU |
| Clock Speed | 600 MHz | 168 MHz |
| RAM (SRAM) | 1024 KB | 192 KB |
| Flash Memory | 7936 KB | 512 KB |
| Total GPIO Pins | 55 | 82 |
| UART/Serial Ports | 8 | 3 |
| SPI Ports | 3 | 3 |
| I2C Ports | 3 | 3 |
| CAN Bus Interfaces | 3 (Includes 1 CAN FD) | 2 |

#### Low-Level OS: Zephyr RTOS vs. Bare Metal Execution
Bare metal programming offers the lowest memory footprint and consistently low interrupt latency, as the application runs directly on the hardware without any intermediate abstractions. While this is ideal for simple, single-purpose applications, the complexity of scheduling concurrent tasks — such as managing communication network stacks with the Pi 5, reading sensors, and executing motor control — rapidly becomes overwhelming without an operating system. Zephyr RTOS provides a highly reusable, deterministic task scheduler and robust inter-process communication primitives such as mutexes and message queues. Because the Teensy 4.1 has 1024 KB of RAM and a 600 MHz clock speed, the minimal overhead introduced by Zephyr is negligible, and it provides the necessary structural framework to reliably run the CIRCE platform.

| Feature | Zephyr RTOS | Bare Metal (No OS) |
|--------------------|--------------------|--------------------|
| Execution Structure | Preemptive and cooperative multithreading via a scheduler. | Single main() infinite loop relying entirely on polling and ISRs. |
| Hardware Abstraction | Extensive, utilizing a standardized Linux-style Device Tree. | None; requires direct register manipulation or vendor-specific HALs. |
| Memory Footprint | Moderate to large due to kernel overhead. | Extremely minimal; only consumes memory for the exact code written. |
| Task Synchronization | Built-in primitives (mutexes, semaphores, message queues). | Must be manually implemented using volatile flags and interrupt masking. |
| Ecosystem & Drivers | Massive library of built-in drivers, networking stacks, and power management. | Requires writing custom drivers for every peripheral and sensor from scratch. |
| Complexity & Scaling | High initial learning curve, but scales exceptionally well. | Simple to start but becomes highly complex and difficult to maintain. |

## IV. High-Level Solution

The CIRCE system integrates five electrical subsystems into a cohesive, semi-autonomous platform capable of deploying Ethernet cables in GPS-denied, RF-contested environments. The solution prioritizes mission reliability, personnel safety, and adherence to the specifications set forth by DEVCOM while remaining within the constraints of the available budget and timeline.

At the core of the system is the Rover Robotics 4WD Rover Zero 3, which serves as both the drivetrain and chassis for CirceBot. The platform was selected for its rugged outdoor performance, ROS 2 compatibility, and sufficient payload capacity to carry 100 meters of Cat5e Ethernet cable along with all onboard electronics. A Raspberry Pi 5 running Ubuntu 24.04 LTS and ROS 2 Jazzy Jalisco serves as the high-level computing platform, coordinating sensor fusion, SLAM-based navigation, and communication with the CirceSoft operator interface. A Teensy 4.1 microcontroller running Zephyr RTOS handles all real-time operations including motor control, cable tension management via PWM, and telemetry sensor polling.

Navigation in GPS-denied environments is achieved through the fusion of LiDAR and depth camera data processed through a SLAM algorithm, enabling CirceBot to map its environment and navigate to operator-specified ECEF waypoints without reliance on satellite positioning. Obstacle detection is handled in real time, with the system autonomously rerouting around or over detected obstacles before resuming its assigned path. All navigation commands and telemetry data including position, velocity, remaining cable length, battery status, and error codes are transmitted at a minimum of 10 Hz via WebSocket protocol over the Cat5e Ethernet cable being deployed, ensuring jam-resistant communication throughout the mission.

Power is supplied by two lithium-ion polymer batteries managed by a dedicated Battery Management System. The first battery powers all primary systems including the drivetrain, onboard computing, and sensors, while the second powers the cable-laying mechanism. Non-isolated buck converters regulate voltage for each subsystem, and a hardware E-STOP provides immediate power cutoff to all actuators in the event of an emergency while preserving power to the microcontroller and logging systems.

The cable spool and laying mechanism are designed and fabricated by the Mechanical Engineering team, with the Teensy 4.1 providing PWM-based tension control signals to the spool motor to maintain cable tension within the 25 pounds-force maximum specified by ANSI/TIA-568.2-D. This EE and ME interface is the primary integration point between the two teams and is managed through designated liaisons to minimize the risk of cross-team communication gaps.

This design minimizes risk by leveraging proven platforms, the Rover Zero 3, Raspberry Pi 5, and ROS 2, while addressing the novel integration challenge of autonomous cable deployment in contested environments. Resource utilization is optimized by treating the Rover Zero 3 as a prior-cycle asset and concentrating new procurement within the $1,070 budget ceiling.

### Requirements Traceability

The architecture directly satisfies each specification set forth by DEVCOM. The requirement for GPS-denied navigation is met by the SLAM-based Nav2 stack fusing LiDAR and depth camera data with IMU and wheel odometry, no satellite positioning is required at any point during the mission. The 10 Hz minimum telemetry frequency is satisfied by the ROS 2 Telemetry and Communication Node serializing position, velocity, cable length, battery status, and error codes via WebSocket over the deployed Cat5e cable; this path is entirely hardwired and immune to RF jamming, simultaneously satisfying the RF-contested communication requirement. The 20-minute minimum runtime is addressed by two LiPo batteries independently sized for the drivetrain and spool loads, with a dedicated BMS monitoring both. The 25 lbf maximum cable tension limit per ANSI/TIA-568.2-D is enforced in hardware through ADC feedback from a spool-mounted strain gauge to the Teensy 4.1's PWM control loop, which actively adjusts spool motor speed to stay within tolerance. The 100-meter cable capacity and tool-free reel replacement within 2 minutes are addressed at the ME/EE interface, the EE team's deliverable is a stable PWM tension signal. The ME team's deliverable is a motor-driven spool that responds to it.

### Risk Mitigation

Three primary integration risks have been identified and mitigated in the architecture. First, ME/EE integration risk: the cable spool mechanism is the primary physical interface between the two teams and has been flagged by DEVCOM as a historical failure point in cross-team projects. This risk is mitigated by defining a hard interface contract, PWM signal out from the Teensy 4.1, spool motor response from the ME team, and managing coordination through designated liaisons on a recurring basis. Second, SLAM reliability in outdoor GPS-denied environments: fusing LiDAR, depth camera, IMU, and wheel odometry reduces single-sensor failure exposure, and the ENU/UTM coordinate system bounds all path planning within a local frame that does not depend on satellite signals. Third, budget overrun risk: the Rover Zero 3's transfer as a prior-cycle asset removes $4,000 from the gross cost. The net budget of $986.43 sits $83.57 under the $1,070 ceiling, with power subsystem BMS and E-STOP line items still pending final confirmation, intentionally surfacing that cost uncertainty now rather than during fabrication.

### Hardware Block Diagram

![Hardware Block Diagram](/Reports/ConceptualDesign_images/block_diagram.png)

### Operational Flow Chart

![Operational Flow Chart](/Reports/ConceptualDesign_images/operational_flowchart.png)

## V. Atomic Subsystem Specifications

### A. Power System

- CirceBot shall run on two lithium-ion polymer batteries. The first battery shall power most of the robot's systems, including the tracks and motors, the microcontroller, all sensors, and operating systems. The second lithium-ion polymer battery shall power the cable-laying device (assuming the ME team uses the device suggested).
- CirceBot shall require buck converters for different power needs. Three buck converters shall be of different voltages: two at 5.5V (one for the Raspberry Pi, one for the LiDAR and ultrasonic sensor) and one at 3.3V (for the depth sensor and the Teensy 4.1). By implementing a PDM (Power Distribution Module), voltage can be regulated so that each subsystem can distribute different amounts of power to multiple circuits while minimizing the need for a complex system of fuses and relays [18].
- Each subsystem shall have a dedicated fuse connected in series to prevent overcurrent conditions and protect wiring and components [19].
- The CirceBot has four motors, one for each wheel. The motors and motor drivers shall be powered directly from the first battery, as high-current loads require direct connection to the main power bus. Each motor shall be individually protected by a fuse, including the two drivetrain motors (Brushless Dual FSESC4.20 100A Hall Effect Quadrature). Each motor shall have an isolated buck converter implemented in its circuitry to help prevent voltage surges from affecting the operation of other subsystems.
- CirceBot shall have at least one Battery Management System (BMS) to monitor the activity of both batteries. The BMS shall communicate the state of charge (%), state of health, and battery temperature for both batteries back to the system operator to ensure safe operation and prevent overcharge, over-discharge, and thermal faults [20, 21]. The BMS(s) shall have a dedicated fuse implemented in the circuit to prevent overcurrent.
- There shall be a dedicated, easy-access emergency stop (E-STOP) button to cut power to CirceBot's motors by sending a dedicated hard-wire E-STOP signal to the motor drivers, wheel motors, cable-laying motor, and high-current loads. Maintaining power to low-power logic, microcontroller, sensors, and Raspberry Pi to ensure continuous event logging, in accordance with emergency stop safety principles for machinery [22].

![E-STOP System Flowchart](/Reports/ConceptualDesign_images/estop.png)

### B. Navigation

![Navigation Signal/Wiring Flow Chart (Simplified)](/Reports/ConceptualDesign_images/nav.png)

- As opposed to relying on GPS coordinates and satellites to localize the robot, CirceBot shall locate itself using a local ENU coordinate system paired with UTM map projections to precisely localize itself without relying on satellite signals.
- CirceBot shall track itself within the ENU coordinate system using onboard IMU and onboard wheel rotation tracking.
- CirceBot shall autonomously avoid obstacles using a sensor fusion algorithm to combine LiDAR, depth camera data, and ultrasonic data.

### C. Hardwired Communication

- CirceBot shall send and receive commands at a minimum of 10 Hz.
- CirceBot shall communicate with CirceSoft using standard WebSocket protocol.
- CirceSoft shall send commands in the format supplied in `CirceSoft2CirceBot.proto` to CirceBot.
- CirceBot shall transmit telemetry data in the `CirceBot2CirceSoft.proto` spec to CirceSoft.
- The telemetry data shall include the remaining cable length, last known GPS coordinates, velocity, position, battery status, and error codes.
- CirceBot shall communicate with CirceSoft using the ethernet cable being deployed.
- CirceBot shall carry 100 meters of ethernet cable.
- CirceBot shall be able to operate for a minimum of 20 minutes.

![Hardwired Communication System Flowchart](/Reports/ConceptualDesign_images/hardwired.png)

### D. Robot Operating System

The OS subsystem serves as the main system driving the entire CIRCE platform. It is a software architecture consisting of a high-level OS responsible for sensor fusion, mapping, and path planning, and a low-level embedded OS responsible for executing motor control, active cable management, and reading telemetry sensor data.

#### High-Level Operating System and Middleware

Ubuntu 24.04 LTS is utilized to provide the necessary kernel features, advanced memory management, and extensive driver support for complex peripherals like LiDAR and depth camera. Sitting on top of the Linux kernel is ROS 2, which acts as the core middleware framework driving the autonomous behavior of CIRCE. Within ROS 2, the software architecture is divided into discrete nodes:

- The **Sensor Fusion Node** subscribes to the hardware interfaces to ingest raw environmental data. It translates incoming LiDAR data streams into standard `sensor_msgs/LaserScan` or `sensor_msgs/PointCloud2` message formats.
- The **Navigation and Path Planning Node (Nav2)** utilizes the `nav2_costmap_2d` framework to generate detailed mapping based on LiDAR data. It calculates obstacle-free trajectories toward the ECEF waypoints provided by the remote CirceSoft interface.
- The **Telemetry and Communication Node** acts as the gateway to the physical Ethernet tether. It aggregates real-time Cartesian position, velocity vectors, remaining cable length, battery charge status, and hardware error codes, then serializes this data into Google Protocol Buffers to meet the `CirceBot2CirceSoft.proto` specification.

#### Interfaces

- The Raspberry Pi 5 communicates with the Teensy 4.1 via **UART** serial communication, sending high-level velocity and navigation commands as output and receiving low-level telemetry and encoder feedback as input.
- The Raspberry Pi 5 receives sensor data from the LiDAR and depth camera via **USB**, ingesting raw point cloud and depth frame data for the SLAM and navigation nodes.
- The Raspberry Pi 5 communicates with CirceSoft via the deployed Cat5e Ethernet cable using the **WebSocket** protocol, transmitting serialized telemetry data in the `CirceBot2CirceSoft.proto` format and receiving navigation waypoints and commands in the `CirceSoft2CirceBot.proto` format at a minimum frequency of 10 Hz.

#### Low-Level Real-Time Operating System (RTOS)

The Teensy 4.1 microcontroller runs Zephyr RTOS to guarantee deterministic execution across concurrent tasks:

- **UART** is dedicated to maintaining high-speed communication of commands and telemetry between the Teensy 4.1 and the Raspberry Pi 5.
- **PWM** is utilized by the motor control loops to govern the locomotion drive motors and the active cable spool motor.
- **ADC** actively monitors analog voltage feedback from the spool-mounted strain gauge or load cell, translating physical pulling tension into digital values to ensure the tether remains below the 25 pounds-force pulling tension limit specified by ANSI/TIA-568.2-D.
- **I2C and SPI** are used for high-frequency polling of onboard telemetry sensors and battery voltage monitoring.
- **Hardware Interrupts via GPIO** are assigned the highest execution priority to handle emergency events such as triggering the system to a halt upon detecting cable snags and reading high-frequency encoder pulses for odometry.

#### OS Shall Statements

- The operating system subsystem shall run Ubuntu 24.04 LTS and ROS 2 Jazzy Jalisco natively on the Raspberry Pi 5 without virtualization or containerization.
- The OS shall implement a Sensor Fusion Node capable of processing LiDAR and depth camera data into standard ROS 2 message formats including `sensor_msgs/LaserScan` and `sensor_msgs/PointCloud2`.
- The OS shall implement a Navigation and Path Planning Node using the Nav2 framework to calculate obstacle-free trajectories to operator-specified ECEF waypoints.
- The OS shall implement a Telemetry and Communication Node that serializes and transmits telemetry data to CirceSoft at a minimum frequency of 10 Hz via WebSocket protocol over the deployed Ethernet cable.
- The OS shall receive navigation waypoints and commands from CirceSoft in the `CirceSoft2CirceBot.proto` format and transmit telemetry in the `CirceBot2CirceSoft.proto` format.
- The Teensy 4.1 shall run Zephyr RTOS to provide deterministic scheduling of motor control, sensor polling, and communication tasks.
- The RTOS shall manage UART communication between the Teensy 4.1 and the Raspberry Pi 5 for command and telemetry exchange.
- The RTOS shall generate PWM signals to control the drivetrain motors and the cable spool motor.
- The RTOS shall read ADC feedback from the cable tension sensor and maintain spool tension below 25 pounds-force as specified by ANSI/TIA-568.2-D.
- The RTOS shall poll telemetry sensors via I2C and SPI at sufficient frequency to maintain accurate state estimation.
- The RTOS shall assign hardware interrupts the highest execution priority for emergency stop events and encoder pulse reading.

![OS Operational Signal Chart](/Reports/ConceptualDesign_images/Operating.png)

### E. Drivetrain

The drivetrain for CIRCE is based on the Rover Robotics 4WD Rover Zero 3 platform, which provides a rugged and reliable foundation for operation in outdoor and uneven environments. The platform uses two brushless motors to drive all four wheels through a tracked drivetrain, allowing for stable movement and improved traction across rough terrain. The Rover Zero 3 offers similar functionality to higher-end platforms at a lower cost, making it a practical choice for this application.

- The platform has a height of 25.4 cm, a width of 39 cm, a length of 62 cm, and a ground clearance of 7.9 cm.
- The platform weighs 11 kg.
- The platform is driven by four 24V DC motors with a max power output of 80W/motor.
- The platform is capable of carrying a max weight of 50 kg.
- The platform is capable of an approximate runtime of 3 hours and is integrable with the ROS 2 platform.
- The platform costs $4,000 before tax.
- The microcontroller will communicate with the motors to determine the speeds and torque needed to follow the designated path.

#### Drivetrain Shall Statements

- The drivetrain shall use the Rover Robotics 4WD Rover Zero 3 as the base platform.
- The drivetrain shall be driven by four 24V DC motors with a maximum power output of 80W per motor.
- The drivetrain shall maintain a minimum ground clearance of 7.9 cm to traverse uneven terrain.
- The drivetrain shall support a maximum payload capacity of 50 kg.
- The drivetrain shall receive velocity and directional commands from the Teensy 4.1 via PWM signals.
- The drivetrain shall transmit encoder feedback to the Teensy 4.1 via GPIO to support odometry calculations.
- The drivetrain shall support native integration with the ROS 2 platform for autonomous motor control.
- The drivetrain shall be capable of operating for a minimum of 20 minutes under full load on the onboard power supply.
- The drivetrain shall be capable of navigating outdoor uneven terrain without becoming immobilized.

![Drivetrain Chart](/Reports/ConceptualDesign_images/driveTrainC.png)

### F. M.E. Team Systems

The cable spool and laying mechanism are designed and fabricated entirely by the Mechanical Engineering team. The ME team's scope encompasses the mechanical design, fabrication, and integration of the cable deployment hardware, managed entirely within the ME team's budget. The Teensy 4.1 provides PWM-based tension control signals to the spool motor as the primary EE–ME interface point.

## VI. Ethical, Professional, and Standards Considerations

### A. Broader Impacts

The team will take into consideration ethics, standards, and constraints when designing and implementing the CirceBot. This project will have impacts on various aspects of culture, society, the environment, public health, public safety, and the economy.

**Societal trust and overall culture of robots:** Robots are able to increase productivity and safety among humans [23]. The CirceBot shall be designed such that less risk is involved for humans in contested environments, which will aid in the positive relationship between robots and humans.

**Effect of batteries on the environment:** Heavy metals such as lead, mercury, nickel, cadmium, zinc, lithium, and manganese can leach into the surrounding soil and groundwater when batteries are not properly disposed of [24]. Special care will be taken to ensure any batteries needing disposal are properly handled.

**Consideration of material waste on the environment:** Special care shall be given when designing this project to ensure materials are used with intention, minimizing this project's negative impact on the environment.

**Increased safety and health of humans:** Rather than putting humans at risk when reestablishing communication in a contested environment, CirceBot shall autonomously install the cable, reducing the risk of injury or exposure to enemy threats and environmental hazards.

**Decreased burden on the economy:** The cost of a human soldier is approximately $50,000 to $100,000 in the United States [25]. CirceBot shall reduce those costs as humans will undergo less risk in contested environments, with savings realized on deployment, training, and medical expenses.

**Opportunities for economic growth:** This project requires knowledge across several different disciplines, creating more opportunities for employment in computer science, electrical engineering, and mechanical engineering.

### B. Standards

**Standards Considerations for Ethics:** The IEEE Code of Ethics will be used to ensure our work is done with the highest ethical and professional conduct [26]. Our decisions will be made such that the safety, health, and welfare of the public is prioritized.

**Standards Considerations for Power Systems:** Battery systems and energy storage components shall follow IEEE standards for rechargeable battery systems [27], as well as UL 2271 and IEC 62133 guidelines for lithium-ion battery performance and safety [20, 21]. System integration, electrical wiring, and overcurrent protection shall follow NFPA 70 (National Electrical Code) [19]. The E-STOP system shall be implemented in accordance with ISO 13850 standards [22], and safety conditions shall follow ISO 12100 for risk assessment and OSHA guidelines [28, 29].

**Standards Considerations for Hardwired Communication:** The standards for ethernet communication shall be defined by the IEEE 802.3 standards [30]. Additionally, the ANSI/TIA 568 standard shall be used to ensure proper wiring of the ethernet cable [31].

### C. Constraints

- The CIRCE system must operate in tactically contested environments where RF-based communications may be jammed, monitored, or unreliable, requiring a hard-wired Ethernet connection between CirceBot and CirceSoft.
- The CIRCE system must operate in GPS-denied environments, requiring alternative methods of navigation and path following.
- Power management is critical, with a minimum required operation time of 20 minutes on an independent power source.
- The system must properly handle and deploy Ethernet cable during operation, maintaining acceptable tension and avoiding damage such as excessive bending or tangling.
- The robot must complete its mission without external assistance once deployed.

## VII. Resources

### CIRCE Master Budget — EE Team

| Subsystem | Item | Qty | Unit Cost | Subtotal | Notes |
|--------------------|--------------------|------|------------|------------|--------------------|
| *Power system — Brady* | | | | | |
| Power | Battery pack | 1 | $60.00 | $60.00 | Brady's confirmed price |
| Power | Buck converters | 3 | $10.00 | $30.00 | Brady's confirmed price |
| Power | Fuses | 12 | $4.17 | $50.00 | Brady's confirmed price |
| Power | Diodes | 10 | $2.00 | $20.00 | Brady's confirmed price |
| Power | BMS | 1 | — | TBD | Not listed in Brady's BoM; pending confirmation |
| Power | E-STOP button | 1 | — | TBD | Not listed in Brady's BoM; pending confirmation |
| **Power subtotal** | | | | **$160.00** | BMS and E-STOP pending Brady confirmation |
| *Hardwired communication — Summer* | | | | | |
| Comm | Ethernet to USB adapter | 1 | $12.00 | $12.00 | |
| Comm | Rotatable Ethernet extender | 1 | $10.00 | $10.00 | ✓ Have |
| Comm | Crimping kit | 1 | $28.00 | $28.00 | |
| Comm | Cat5e Ethernet cable (100 m) | 1 | $120.00 | $120.00 | Plenum-rated 1000 ft spool |
| **Comm subtotal** | | | | **$170.00** | |
| *Operating system — Sharif & Gerardo* | | | | | |
| OS | Raspberry Pi 5 (8 GB) | 1 | $172.72 | $172.72 | ✓ Have |
| OS | Teensy 4.1 | 1 | $31.50 | $31.50 | |
| OS | USB Hub 4-port 480 Mbps | 1 | $111.14 | $111.14 | ✓ Have |
| **OS subtotal** | | | | **$315.36** | |
| *Navigation — Nick* | | | | | |
| Nav | LiDAR sensor | 1 | — | — | ✓ Have |
| Nav | Depth camera (Intel RealSense) | 1 | — | — | ✓ Have |
| Nav | A02YYUW Ultrasonic sensor | 4 | $17.88 | $71.52 | Short-range obstacle detection |
| Nav | USB-C to USB-A data cable | 1 | $8.49 | $8.49 | For Intel RealSense depth camera |
| Nav | GPS waterproof antenna | 1 | $10.99 | $10.99 | GPS simulation mode support |
| Nav | GPS module | 1 | $11.39 | $11.39 | GPS simulation mode support |
| Nav | Miscellaneous (unforeseen) | 1 | $30.00 | $30.00 | Buffer for unexpected nav components |
| **Nav subtotal** | | | | **$132.39** | |
| *Drivetrain / chassis — Daniel* | | | | | |
| Drivetrain | Rover Zero 3 (4WD platform) | 1 | $4,000.00 | $4,000.00 | ✓ Have · Transferred from ME dept. prior cycle. Included in gross total only |
| **Drivetrain subtotal** | | | | **$4,000.00** | Included in gross total only |
| *Mechanical — ME team* | | | | | |
| ME | Spool / cable laying mechanism | — | — | — | Managed entirely by ME team budget |
| *Prototyping & miscellaneous* | | | | | |
| — | PETG filament | 1 | $24.64 | $24.64 | Printing mounting stands |
| — | Threaded insert pack | 1 | $7.98 | $7.98 | Fastening 3D printed parts |
| — | 22AWG stranded wire (×3 colors) | 3 | $3.69 | $11.07 | VCC, GND, sensor data lines |
| — | DuPont connector kit | 1 | $14.99 | $14.99 | Generic wire connections |
| — | Custom PCB | 3 | $50.00 | $150.00 | |
| **Prototyping subtotal** | | | | **$208.68** | |
| **Gross total (full system theoretical cost)** | | | | **$5,060.43** | Includes Rover Zero 3 at full market value |
| **Net total (EE team current cycle spend)** | | | | **$986.43** | Rover Zero 3 excluded, transferred from ME dept. |
| **Original proposal budget ceiling** | | | | **$1,070.00** | |

*Note: The Rover Robotics Zero 3 platform ($4,000) was transferred to the EE team from the ME department as a prior-cycle asset and is not charged against the current EE team budget. The net total of $986.43 is $83.57 under the original proposal ceiling of $1,070. Power subsystem BMS and E-STOP figures are pending final confirmation from the power subsystem lead. Brady's confirmed power subtotal is $160.00.*

## VIII. Division of Labor

- **Daniel Davis:** Constraints section of ethical, professional, and standards considerations; atomic subsystem for drivetrain.
- **Brady Harkleroad:** Introduction, comparative analysis of potential solutions, budget and flowchart for power subsystem, atomic subsystem specifications, and standards considerations for power subsystem.
- **Summer Morris:** Comparative analysis of potential solutions, budget and flowchart for hardwired communication subsystem, atomic subsystem specifications, ethical considerations, and standards considerations for ethics and hardwired communication subsystem.
- **Gerardo Ramirez:** High-level solution narrative, hardware block diagram, unified operational flowchart, master budget compilation and reconciliation across all subsystems, operating system subsystem co-lead alongside Sharif Zahra, project coordination and subsystem integration oversight, and overall document assembly for the conceptual design submission.
- **Nick Romsdal:** Navigation sub system (Obstacle Avoidance and Localization methods)
- **Sharif Zahra:** Restating the fully formulated problem, OS atomic subsystem specifications, OS comparative analysis.
- **M.E. Team:** Cable laying device.

## IX. Timeline

![Timeline / Gantt Chart](/Reports/ConceptualDesign_images/timeLineG.png)

## References — Section 3

[1] U.S. Army, "Armor in a Space-Contested Environment: Reclaiming the Maneuver Advantage," U.S. Army. [Online]. Available: https://www.army.mil/article/289382/armor_in_a_space_contested_environment_reclaiming_the_maneuver_advantage

[2] FS, "ANSI/TIA-568.2-D," FS. [Online]. Available: https://www.fs.com/glossary/ansitia5682d-g73.html

[3] IEEE, "IEEE 1872.2-2021," IEEE Standards Association. [Online]. Available: https://standards.ieee.org/ieee/1872.2/7094/

[4] IEEE, "IEEE 1012-2016: Verification and Validation (V&V)," ANSI Blog. [Online]. Available: https://blog.ansi.org/ansi/ieee-1012-2016-verification-validation-vv/

[5] ATIS Protection Engineers Group, "National Electric Safety Code (NESC) Update," ATIS. [Online]. Available: https://peg.atis.org/wp-content/uploads/2019/03/NESC_UpdateTBowmer.pdf

[6] SlamTec, *RPLIDAR A1 Low Cost 360 Degree Laser Range Sensor*, Feb. 2019.

[7] U.S. Department of Energy, "Lithium-Ion Batteries Basics," energy.gov. [Online]. Available: https://www.energy.gov/

[8] Panasonic, "Nickel Metal Hydride Batteries Technical Handbook," Panasonic. [Online]. Available: https://www.panasonic.com/

[9] "Lead Acid Battery Characteristics," Battery University. [Online]. Available: https://batteryuniversity.com/

[10] Texas Instruments, "Understanding Buck Power Stages in Switchmode Power Supplies," Texas Instruments. [Online]. Available: https://www.ti.com/

[11] Analog Devices, "Isolated Power Supply Design Guide," Analog Devices. [Online]. Available: https://www.analog.com/

[12] Texas Instruments, "Synchronous vs Asynchronous Buck Converters," Texas Instruments. [Online]. Available: https://www.ti.com/

[13] B. Leo, "Ethernet Cables Types: Cat 5 Gigabyte Category Explained," Guru99, Dec. 2025. [Online]. Available: https://www.guru99.com/ethernet-cables-types.html

[14] ThinkRobotics, "Jetson Nano vs. Raspberry Pi 5 for AI: The Ultimate Value Comparison," ThinkRobotics. [Online]. Available: https://thinkrobotics.com/blogs/learn/jetson-nano-vs-raspberry-pi-5-for-ai-the-ultimate-performance-and-value-comparison

[15] XDA Developers, "Raspberry Pi 5 vs. Jetson Nano: General Purpose or AI-Focused," XDA Developers. [Online]. Available: https://www.xda-developers.com/raspberry-pi-5-vs-jetson-nano/

[16] "Robotics Enhancement Proposals: REP-2000," Open Robotics. [Online]. Available: https://reps.openrobotics.org/rep-2000/

[17] ROS, "ROS 2 Releases and Target Platforms," ROS. [Online]. Available: https://www.ros.org/reps/rep-2000.html

[18] High Performance Academy, "What is a PDM and Why Do You Need One?" High Performance Academy. [Online]. Available: https://www.hpacademy.com/technical-articles/what-is-a-pdm-and-why-do-you-need-one/

[19] NFPA, "National Electrical Code (NEC)," NFPA. [Online]. Available: https://www.nfpa.org/

[20] IEC, "Secondary Cells and Batteries Containing Alkaline or Other Non-Acid Electrolytes — Safety Requirements for Portable Sealed Secondary Cells," IEC. [Online]. Available: https://www.iec.ch/

[21] UL, "Batteries for Use in Light Electric Vehicle Applications," UL. [Online]. Available: https://www.ul.com/

[22] ISO, "Safety of Machinery — Emergency Stop Function — Principles for Design," ISO. [Online]. Available: https://www.iso.org/

[23] Meegle, "Robotics Impact On Society," Meegle.com, Jan. 2025. [Online]. Available: https://www.meegle.com/en_us/topics/robotics/robotics-impact-on-society

[24] IERE Team, "Are Batteries Harmful to the Environment?" The Institute for Environmental Research and Education, May 2025. [Online]. Available: https://iere.org/are-batteries-harmful-to-the-environment/

[25] Army University Press, "The Ethics of Robots in War?" NCO Journal, 2024. [Online]. Available: https://www.armyupress.army.mil/Journals/NCO-Journal/Archives/2024/February/The-Ethics-of-Robots-in-War/

[26] "Ethics," IEEE. [Online]. Available: https://ewh.ieee.org/cmte/pa/Status/Ethics.html

[27] IEEE, "IEEE Recommended Practice for Maintenance, Testing, and Replacement of Battery Systems for Industrial Applications," IEEE Xplore. [Online]. Available: https://ieeexplore.ieee.org/

[28] ISO, "Safety of Machinery — General Principles for Design — Risk Assessment and Risk Reduction," ISO. [Online]. Available: https://www.iso.org/

[29] OSHA, "Occupational Safety and Health Standards," OSHA. [Online]. Available: https://www.osha.gov/

[30] "IEEE Ethernet Standards," Study-ccna.com, Jan. 2016. [Online]. Available: https://study-ccna.com/ieee-ethernet-standards/

[31] "The ANSI/TIA 568 Series of Specifications: What is Most Important to Know for Copper," trueCABLE. [Online]. Available: https://www.truecable.com/blogs/cable-academy/the-ansi-tia-568-series-of-specifications-what-is-most-important-to-know-for-copper

[32] Open Robotics, "Humble Hawksbill (humble)," ROS 2 Documentation, May 2022. [Online]. Available: https://docs.ros.org/en/humble/Releases/Release-Humble-Hawksbill.html

[33] Open Robotics, "Jazzy Jalisco (jazzy)," ROS 2 Documentation, May 2024. [Online]. Available: https://docs.ros.org/en/jazzy/Releases/Release-Jazzy-Jalisco.html

[34] S. Macenski, "slam_toolbox," GitHub repository. [Online]. Available: https://github.com/SteveMacenski/slam_toolbox

[35] Open Robotics, "robot_localization," ROS Index. [Online]. Available: https://index.ros.org/p/robot_localization/

[36] Open Robotics, "Navigation 2 (Nav2)," Nav2 Documentation. [Online]. Available: https://docs.nav2.org/


# 4. Detailed Design

*Originally submitted April 24, 2026 (ECE 4961). Each subsystem keeps its own reference list.*

## A. Power Subsystem

### Function of the Power Subsystem

The power system serves as the skeleton of the overall design of CirceBot. Its function is the centralized source of energy distribution to all components that require power to operate. Building on the system's conceptual design, the primary role of the subsystem is to provide stable power to each subsystem of CirceBot. This includes the drivetrain and motors, operating system, navigation system, hard-wire communication interface, and the cable laying spooling mechanism. Also, keep in mind that the system is modular.

The subsystem is designed with mindfulness of practicality, efficiency, and compactness, limiting the complexity of wiring and focusing on the reliability of the system overall. To ensure clear design implementation and easy maintenance, minimizing unnecessary interconnections and maximizing power distribution are central to achieving the power system's goal. Keeping in mind the limitation of space inside the platform body of the robot. Not just delivering power, the power system is responsible for regulating voltage across different components that will need different amounts of voltage to operate. For example, the Raspberry Pi requires a regulated 5V supply to operate continuously; however, other systems, such as the motor drive and wheels, can surge in voltage when moving from a resting position.

The power system functions as a smart protective layer for the other subsystems located inside CirceBot. Incorporating overcurrent protection, voltage regulation, reverse-polarity protection, brown-out prevention, short circuit protection, and back EMF. Some of which are already incorporated within CirceBot (the drivetrain and motors within the platform), and some that need to be implemented, like the cable laying device and the sensitive electronics to prevent damage. This subsystem is an active essential system of the robot's architecture, producing robust, safe, and reliable operation across a variety of challenging operating conditions.

### Specifications and Constraints for the Power Subsystem

#### Specifications:

- CirceBot shall have a dedicated, independent, rechargeable DC power source capable of delivering at least 20 minutes of runtime for the robot.
- CirceBot shall relay the battery state of charge (SOC), state of health (SOH), and temperature data to the user interface.
- CirceBot shall have a dedicated E-STOP button integrated into the power system that will allow the user to quickly and easily disconnect power from the robot.
- CirceBot shall be made modular to allow for easy installation and removal of the added power connections to the platform robot, as well as isolated system test runs.
- CirceBot shall have all necessary safety features and components to allow the robot to operate safely without the risk of faults or failure.

#### Constraints:

- There is limited space for housing within the CirceBot platform chassis, affecting battery placement and intricate wire management. Proper management is crucial for safety, requiring careful routing to prevent overheating, insulation damage, and increased fire risk [1].
- With limited space, drilling exit holes into the chassis of CirceBot is not recommended, as CirceBot needs to be modular so it can be reverted into the pre-bought platform robot that can be used for other future projects.
- CirceBot's weight cannot exceed the capacity of the torque generated from the wheel motors of the platform robot.

### Overview of Proposed Solution/Interface with Other Subsystems

The proposed solution of the power subsystem is based on the integrated power system of the pre-bought platform robot. The platform robot is powered directly from a single, centralized battery installed inside its chassis to power the entire system. The platform robot includes a dual motor controller, two brushless motors, one 14V lithium-ion battery, and an anti-spark switch (handles inrush current at start up to prevent arcing).

The battery that comes with the platform robot does not cover the specifications of CirceBot's runtime, reaching at least 20 minutes. So, the primary battery for the CirceBot power system will be two 14.8V, 4-cell, 96.2Wh lithium-ion polymer (LiPo) batteries connected in parallel. The calculations for the selected battery pack solution are shown below.

### Power Consumption

The design of the power subsystem is to have it implemented as a de-rated system. Designing a de-rated system increases reliability, extends component lifespan, and reduces thermal stress. This method is incorporated as a safety buffer, compensating for potential unforeseen operating conditions. Having this safety buffer is crucial for implementing a power system that could potentially change in later stages of development and testing. Including adding onto the CirceBot system, which could potentially consume even more power from the source. Designing a de-rated system includes calculating each component (that draws power or current) at its maximum rating, then adding a small percentage for sizing conductors and estimating heat, particularly for loads operating over a continuous time [2].

There are three voltage rails added onto the platform robot to distribute power to all specific subsystems and components that will be integrated into CirceBot. The first is a 5V rail, which is responsible for powering most of the sensitive electronics that will be added onto CirceBot. The second is a 3.3V rail specifically to power the three ultrasonic sensors that will be mounted onto CirceBot. The third is a direct feed to the cable laying system from the BMS. This rail contains an electric DC motor and a motor driver module with it. There will be a buck converter attached to each voltage rail except for the cable laying rail; each buck converter contains power loss as well.

Connections must be made between the different electronics and motors across the different voltage rails as well. These wires will, on average, have a 2ft round trip throughout CirceBot. Based on the American Wire Gauge (AWG), the cross-sectional area of each gauge is an important factor for determining its current-carrying capacity [3]. The choice of the size for each wire was calculated based on keeping the voltage drop as minimal as possible, especially for the sensitive electronics, but at the same time, checking ampacity to prevent insulation melting and fire hazards. The 5V rail will use AWG 18, the 3.3V rail will use AWG 26, and the cable-laying rail will use AWG 14. Also, not accounting for power loss through wires already installed in the platform section of CirceBot.

#### Platform robot:

The 2 Justock-3650-G2.1-21.5T brushless motors draw 3A of current with no load current and output a maximum of 115W [4]. Assuming 85% efficiency, typical for small, well-loaded motors, based on the assumption that the motors will draw more current with the added weight to the robot, the input power to the motor would be 135W.

$$\textbf{(1)} \quad \frac{P_{out}}{P_{in}} \times 100 = \eta = 135\text{W}$$

Assuming the max amount of input voltage is 11.1V, based on the datasheet, the maximum amount of current being pulled by each motor would be around 12A.

$$\textbf{(2)} \quad I = \frac{135\text{W}}{11\text{V}} \approx 12\text{A}$$

Inferencing a normal load current of between 6 and 10A, 10A for max current, the output power of each motor would be 110W. This conclusion, of the load current, was made based on the specifications from DEVCOM stating CirceBot would be tested on flat ground with the robot being weighted more heavily. Based on this, the total power consumption from the motors is predicted to be 220W.

The Dual FSESC4.20 100A does not draw a significant power loss to the system; the motor controller is well rated above the maximum current flowing through the system during multiple current spikes, as well as the spikes coming from the motors during startup or stalling [5].

The Anti Spark Switch's power consumption is negligible, as its purpose is to "sense" when the power button is turned on or off. It operates as a simple, high-efficiency MOSFET switch.

#### 5V Rail:

The Raspberry Pi 5's peak current draw is 5A, but that is at its maximum operating level; that amount of stress on the Pi is not within the scope of the project, so the projected max current the Pi will put out is around 3A. From Ohm's law, based on equation (2), the max power consumption through the Pi 5 is 15W [6].

The D456 Camera's peak current draw is 700mA, so for safety measures, estimate the max current draw is 800mA. The max power consumption is 4W [7].

The RP LIDAR A1M8 Sensor's peak current is 500mA, accounting for both the scanning and motor system together. However, that motor can surge in current during start-up, so the max current pull is increased to 600mA. The max power consumption is 3W [8].

The Teensy 4.1's peak current is 0.1A, which can easily be neglected, but just to stay uniform, the max current pull from it can be up to 0.2A. The max power consumption is 1W [9].

The 5V/10A non-isolated Buck Converter has a conversion efficiency greater than 94%, for a de-rated system, calculate for the 94%. Buck converters don't convert power from a higher to a lower level perfectly; there is some energy loss in the process, and that energy loss is dependent on the make and model of the buck converter [10]. Calculate the difference between the input power and output power to find the loss, equation (1). The max power loss is 3.2W.

The AWG 18 wire was calculated from measuring the resistance in Ohms/ft multiplied by the length of the wire in equation (3).

$$\textbf{(3)} \quad R = \left(\frac{\Omega}{ft}\right) \times L$$

The resistance calculated for the 18-wire is 12.77mΩ, based on the wire chart. Then multiply it by the combined current running through the rail (multiplied by 125%, safety margin [2]) to calculate a voltage loss of 0.07V. Voltage drop is calculated by equation (4) below.

$$\textbf{(4)} \quad V_{drop} = \frac{V_{loss}}{V_{rail}} \times 100 = 1.4\%$$

The power loss is then calculated as 0.36W, which is very small and can be negligible.

#### 3.3V Rail:

The A02YYUW Waterproof Ultrasonic Sensor's peak current is less than 8mA, max current pull is 8mA. The max power consumption is 0.03W for all three [11].

The 3.3V/2A Continuous non-isolated Buck Converter's power loss is negligible based on the low voltage and even lower current passing through the rail. It will produce a very small power loss to the system, not worth documenting [12].

The power loss through AWG 26 is even smaller compared to the power loss through the 18-wire, resulting in it being negligible.

#### Cable laying Rail:

The Electric DC Motor's peak current draw during startup is 6A. For the de-rated system, the max current draw will be scaled up to 7A, with its input voltage rated at 13.5V; the max power consumption is 94.5W [13].

The Motor Driver Module handles current spikes from the motor that is dispensing the wire. Based on the datasheet, there is a path resistance between the MOSFETs in the H-bridge, one high side and the other low side, which averages around 16mΩ [14]. If the current spikes to 15A from the cable-laying motor, the power loss would be 3.6W. If there was poor temperature regulation, the loss could jump up to 5W. However, this is an efficient motor driver (97.6%), and the threat of added power loss through heat is minimal.

The AWG 14 has a cross-sectional area of 2.525mΩ, based on equations (3) and (4), and using the total max current running through the rail (15A), the power loss is 1.13W.

### Table 1: Total Power Summary

| Voltage Rails         | Power    |
|--------------------|--------|
| Drive System          | 220W     |
| 5V Electronics        | 23W      |
| 3.3V Electronics      | 0.03W    |
| Cable Laying System   | 94.5W    |
| Conversion + Wiring Loss | 8–10W |
| **Total Subsystem Power** | **~350W** |

From the table above, the total subsystem power is roughly 350W. CirceBot must run for at least 20 minutes. Based on the equation below, the watt-hours needed to run CirceBot for the specified time are ~117 Wh.

$$\textbf{(5)} \quad Wh = P_{total} \times \frac{20}{60}$$

Referring previously to the two batteries that will be used for the power subsystem, each battery is 14.8V, 6500mAh, and 96.2Wh. So, two batteries in parallel supply the power system with 192.4Wh, which is more than enough for CirceBot to achieve at least 20 minutes of runtime.

### Buildable Schematic

The KiCad diagram below is a block diagram laying out the power subsystem of CirceBot. The Block Diagram shows the four voltage rails implemented into CirceBot, the two battery packs used to power the system, a BMS, and an emergency stop button. The green lines are the DC wire distributed to each component, supplying power throughout the system of CirceBot. The diagram also shows the safety components implemented throughout the power system, as well, with a legend explaining each one of them. The entire power subsystem is Starpoint grounded to the chassis of the robot, where each component has a ground node attached to it.

![Power Subsystem](/Reports/Detailed%20Design/Power%20Systems/blockDiagram.png)

### Flowchart

![E-STOP Flowchart](/Reports/Detailed%20Design/Power%20Systems/CapstoneConFC.png)

The flowchart below explains what happens to the power system and the CirceBot when the E-STOP button is pressed. When the emergency condition is set, based on feedback from the system or for test purposes, the emergency stop button is pressed. When this occurs, the circuit is opened, and the entire power subsystem loses power completely. Then, the data is sent to the user interface to explain that the E-STOP button has been pressed and requires manual reset/restart.

### Bill of Materials (BOM)

| Component | Part # | Vendor | Qty | Unit $ | Subtotal $ | URL |
|--------------------|------------|-------------|------|--------|-----------|-------|
| LiPo Battery 14.8V | 4S 6500mAh | Ovonic | 2 | 74.56 | 149.12 | [Link](https://us.ovonicshop.com/products/ovonic-80c-14-8v-6500mah-4s-lipo-battery-xt90) |
| 5V/10 A Buck Converter | — | Geekworm | 1 | 12.90 | 12.90 | [Link](https://geekworm.com/products/dc-dc_step-down_converter) |
| 3.3V Buck Converter | — | Amazon | 1 | 7.99 | 7.99 | [Link](https://www.amazon.com/NOYITO-Waterproof-Overcurrent-Short-Circuit-Undervoltage/dp/B07HCTNHL7) |
| Gear Motor | PN01007 | MakerMotor | 1 | 75.00 | 75.00 | [Link](https://makermotor.com/pn01007-10mm-2-flat-shaft-electric-gear-motor-12v-low-speed-50-rpm-gearmotor-dc/) |
| Wheel Encoder | SEN-12629 | SparkFun | 1 | 13.95 | 13.95 | [Link](https://www.sparkfun.com/wheel-encoder-kit.html) |
| Motor Driver | BTS7960 | Amazon | 1 | 15.99 | 15.99 | [Link](https://www.amazon.com/HiLetgo-BTS7960-Driver-Arduino-Current/dp/B00WSN98DC) |
| Power Connectors | 30A Set | Amazon | 1 | 13.99 | 13.99 | [Link](https://www.amazon.com/smseace-Connectors-Disconnect-connectors-Retardant/dp/B0CT4ZQ9FX) |
| E-Stop Button | — | Amazon | 1 | 16.99 | 16.99 | [Link](https://www.amazon.com/Emergency-Latching-Aluminum-Waterproof-Self-Locking/dp/B0BZRN4Z83) |
| Relay (12V) | PC792A | DigiKey | 1 | 2.39 | 2.39 | [Link](https://www.digikey.com/en/products/detail/picker-components/PC792A-1C-C1-12C-N-X/12352857) |
| 14 AWG Wire | — | Ace Hardware | 1 | 9.99 | 9.99 | [Link](https://www.acehardware.com/p/3009572) |
| 18 AWG Wire | — | Parts Express | 1 | 6.98 | 6.98 | [Link](https://www.parts-express.com/Consolidated-Stranded-18-AWG-Hook-Up-Wire-25-ft.-Blue-UL-Rat-101-726?quantity=1) |
| 26 AWG Wire | — | Parts Express | 1 | 3.79 | 3.79 | [Link](https://www.parts-express.com/Consolidated-Stranded-26-AWG-Hook-Up-Wire-25-ft.-Red-UL-Rate-101-702?quantity=1) |
| Diodes (1N4007) | — | DigiKey | 5 | 0.21 | 1.05 | [Link](https://www.digikey.com/en/products/detail/onsemi/1N4007G/1485479) |
| 4A Fuse | 0287004 | DigiKey | 5 | 0.44 | 2.20 | [Link](https://www.digikey.com/en/products/detail/littelfuse-inc/0287004.PXCN/3102554) |
| 1A Fuse | 0287001 | DigiKey | 5 | 0.44 | 2.20 | [Link](https://www.digikey.com/en/products/detail/littelfuse-inc/0287001.PXCN/3102551) |
| 0.25A Fuse | 0235.250 | DigiKey | 5 | 1.35 | 6.75 | [Link](https://www.digikey.com/en/products/detail/littelfuse-inc/0235.250HXP/778114) |
| Electrolytic Caps | — | DigiKey | 5 | 0.90 | 4.50 | [Link](https://www.digikey.com/en/products/detail/rubycon/35PK1000M10X20/5430090) |
| Ceramic Caps | — | DigiKey | 10 | 0.28 | 2.80 | [Link](https://www.digikey.com/en/products/detail/kemet/C318C104Z5U5TA/12700016) |
| Rev Voltage Protect | 5389 | Pololu | 2 | 8.49 | 16.98 | [Link](https://www.pololu.com/product/5389) |

**Total Cost: $365.56**

### Design Analysis

The calculation of the total power consumption and loss through the power system of CirceBot resulted in the decision of the two battery packs stated previously. Two battery packs in parallel were chosen rather than one big battery pack because the two batteries can split the current, reducing the load (amperage) on each battery. Two batteries sharing a load decreases stress, reduces heat generation, and improves efficiency. Some safety precautions are that both batteries should have the same voltage to prevent damage, and both batteries must be the same make, capacity, and age to prevent one battery from overstressing the other. Also, lithium-ion batteries tend to unevenly dissipate cell voltage. Cell imbalance is a result of different process variations, temperature, and aging that cause some cells to discharge faster or retain less charge than others [15]. To prevent this imbalance, a BMS is connected between the charging input and battery to actively track the health of each cell. The Battery Management System (BMS) ensures the safety, efficiency, and longevity of the battery packs by monitoring, protecting, and balancing cells [16]. The BMS balances the charge across all cells, preventing the weaker cells from hindering the pack's performance. Also, it constantly monitors cell voltage, current, and temperature to quickly shut the power system down if the cells' health moves outside of normal operating conditions. The ideal BMS has not been determined yet for its specifications for the power system; this can be solved between semesters or during the start of the next semester.

The BMS branches out to four different voltage rails efficiently distributing power, a 5V rail, a 3.3V rail, a cable-laying system, and the rail leading into the platform robot. From the BMS, there are 2 reverse voltage protectors connected in parallel to protect the electrical components throughout the system from incorrect power polarity. There will be many connections made between the different systems throughout CirceBot, which also increases the chance of incorrect wire installment. If this were to happen during later stages, these two components will block current flow or shunt power away, shutting down the device or continuing normal operation while avoiding permanent failure or overheating [17]. The reasoning for two in parallel is due to the limitation of finding one with a higher rated current protection. To utilize two, they must run wires that are the same in length and must be physically close to each other to reduce resistance mismatch and improve current sharing between the two. An uneven load or unequal wires could cause one module to do all the work, creating a risk of failure. After the voltage protectors, there will be one fuse before the intersection of each voltage rail. This fuse will be the main fuse that protects the entire system. This fuse is used as a last resort safety for the system against the unlikely event that the BMS internal electronics malfunction. The specific type of fuse must be a slow-blow fuse. Slow-blow fuses are used for current spikes generated by motors during start-up. Current spikes are only momentary, so slow-blow fuses feature a delayed response. They allow for brief surges but blow if the overcurrent lasts for a sustained period, protecting against damage [18]. Each fuse must be rated at least 125% of the current passing through it [2]. This fuse hasn't been specified yet due to the issue of not finding the proper BMS; this will be addressed in later stages. There will be two non-isolated buck converters utilized for the 5V and 3.3V rails, as these converters will be responsible for stepping down the voltage to the correct level to safely power the components located on each rail.

The 5V rail is responsible for powering most of the electronics, transmitting data for CirceBot. One caution of this design, for example, is that the Raspberry Pi 5 is very sensitive to voltage sag, as it is a side effect of actuator systems (motor systems) during the initial start-up of the motors. These spikes can cause electronics to malfunction and potentially damage sensitive components. The Pi 5 cannot experience a voltage sag of 5% or the electronic will reset, as the brownout triggers a fault, causing the Pi to fail. By adding a bulk capacitor (electrolytic) right after the voltage rail, the slow, big energy changes will be absorbed by the capacitor, mitigating the effects of brownout. The value of the capacitor was calculated by using the equation of current with respect to the capacitor over time.

$$\textbf{(6)} \quad I = C\frac{dv}{dt}$$

Since the Pi could experience about 1A extra from brownout, the process of brownout for the longest time could be around 1ms, and 5% of sage on the 5V rail, the value of the capacitor is calculated at 4000μF based on equation 6. The buck converter already handles some of the brownout caused by the motors, so the value of the capacitor can be scaled down 25%. The electrolytic capacitor's value is 1000μF, and this rating is correct for limiting voltage sag to less than 5% for the electronics. However, smaller voltage oscillations (voltage ripples) bypass this capacitor due to the faster, smaller spikes. These ripples are caused by the switching of the buck converters, rapidly turning the current on/off as the current passes through the capacitor's Equivalent Series Resistance (ESR) [19]. The use of a Ceramic capacitor nullifies the voltage ripples caused by the converter. The capacitor is based on frequency response and impedance.

$$\textbf{(7)} \quad z = \frac{1}{2\pi f C}$$

Since the minimum frequency transmitted to the Pi from the Ethernet cable is 1 MHz, the estimated value of the capacitor is around 0.1μF. Using equation 7, the calculated capacitor impedance is 1.6Ω, which is low enough to absorb fast spikes and high-frequency noise. This capacitor will be added to every sensitive electronic component implemented into CirceBot. Also, there must be an inline fuse on the power line leading to each electronic device; more specifically, these fuses must be fast blow fuses. Fast blow fuses immediately interrupt high-current, short-circuit faults to protect sensitive electrical components, preventing overheating [18]. The method is used for redundancy and testing reasons, to easily identify and locate a fault within the system, and to keep the power system uniform.

The 3.3V rail is responsible for powering the three ultrasonic sensors that will be mounted onto CirceBot. The reason for having a dedicated voltage rail to power the ultrasonic sensors is due to them communicating data and information through UART (Universal Asynchronous Receiver-Transmitter). UART's output voltage precisely mirrors the input UART signal voltage. However, the Teensy has output pins designed into the board to be able to supply a constant 3.3V to the sensor, but at the same time, it increases the load on the Teensy's processing power. The Teensy is needed to communicate with the Pi, the other sensitive electronics, and the motors implemented into the CirceBot system. By avoiding further stress on the Teensy microcontroller, installing a separate voltage rail for the sensors is the best design solution.

The cable-laying rail is responsible for supplying voltage to the motor that is going to actively lay cable as the CirceBot moves to the desired location. The design for the motor laying the cable is a general replacement of the cable-laying system that the ME team is going to design. The reason for this design is to be used as a backup plan if the ME team's spool/cable laying system fails. The reasoning of the motor calculated is from creating the dimension of the spool itself and the cable that will be wrapped and deployed from this spool. The dimensions of the CAT5e Ethernet cable are 5.5mm (d), the length of the cable will be 100m (L), then the wire volume is found to be 2.376m³.

$$\textbf{(8)} \quad V_{wire} = L \times \pi \times \left(\frac{d}{2}\right)^2$$

The equation above calculates the physical volume the wire occupies. However, wires do not pack perfectly, but when wrapped around a spool, the packing factor is higher. Based on this, and working with CAT5e, the packing factor would typically be 0.8 [20].

$$\textbf{(9)} \quad V_{required} = \frac{V_{wire}}{0.8} \approx 2.97\text{mm}^3$$

To design the spool mechanism to calculate the amount of force needed to deploy the wire, the inner core diameter, spool width, and outer flange diameter must be determined. A standard 100mm core is recommended to prevent stress on the internal copper pairs to ensure that the physical geometry of the cable (twist rate) remains intact [21]. Avoiding potential failure to meet CAT5e performance standards. A width of 150mm (W) is a common standard for 100mm portable cable reels, providing stability during winding and unwinding. This specific width ensures the cable wraps securely without overlapping or slipping off the sides [21]. Using the volume of a hollow cylinder (the space between the core and the outer edge), the outer diameter can be found.

$$\textbf{(10)} \quad V_{spool} = W \times \pi \left(({\frac{D_{outer}}{2})^2} - ({\frac{D_{inner}}{2})^2}\right)$$

Based on equation 10, the outer diameter would be around 190mm. The material of the spool can be 3D printed to support the weight of the cable (6.6–8.8lbs). The standard installation tension for CAT5e is 10–30N. For safe design purposes, assume 30N, considering drag, bends, and minor snags. To find the required torque, the spool geometry must be converted to radius (r_inner = 0.05m, r_outer = 0.095m). The torque requirement is worst at the largest radius.

$$\textbf{(11)} \quad T = F \times r_{outer}$$

The torque required is 2.85 Nm, double the force for a high margin of safety, to where the torque needed is 5.7Nm.

A wheel encoder will be attached near the actuator of the motor to measure actual cable movement, not spool rotation. The wheel encoder will generate simple digital pulses that will be transmitted to the Teensy to determine position and speed. A motor driver will be installed leading into the cable-laying motor, providing necessary current amplification to manage speed, direction, and braking [22]. This will be used instead of a buck converter because DC motors require current for effective speed and load control, rather than voltage regulation. Also, for safety reasons, this motor will have a slow-blow fuse protecting the rail.

An emergency stop button must be designed into the power system in case CirceBot starts operating outside of its normal operations to shut down the system entirely. The button will be added to the main voltage bus after the BMS. The highest current risk is the cable-laying motor (15A); the E-STOP button should have a higher current rating because DC voltage is harder to interrupt compared to AC voltage. DC voltage maintains a constant, high-energy current; when a switch opens to break a DC circuit, the arc that forms can be sustained, intense, and difficult to break. A relay coil can be used to help make sure the circuit is broken. Ensuring that if the relay itself fails, the machine shuts down [23]. However, the risk of the E-STOP button getting damaged is still relevant, as well as the electronics from the abrupt interruption. A flyback diode will be connected across the relay coil to eliminate sudden, high-voltage spikes that occur when the power is turned off [24].

The power system will be entirely modular, so when the objective of CirceBot is accomplished, all the added material and components can be removed, and it will return to the platform robot it was before. The installation of power pole connectors will allow the system to be modular, located at the beginning of each voltage rail, allowing for easy disconnection and testing. Also, implementing the new batteries does not negatively impact the motor controller and motors that were already installed in the platform section of CirceBot. The voltage increase is only 0.8V, not large enough to cause any system problems, but it does slightly improve motor performance. Overall, the integration of high-capacity power delivery, voltage regulation, and protective measures demonstrates that the design not only meets the operational requirements of the robot but also ensures long-term stability and system reliability.

### References

[1] Balaji Switchgears, "Why proper cable management matters for long-term safety," [Online]. Available: https://balajiswitchgears.com/why-proper-cable-management-matters-for-long-term-safety/

[2] Electrical License Renewal, "NEC Content – Electrical Continuing Education Courses," [Online]. Available: https://www.electricallicenserenewal.com/Electrical-Continuing-Education-Courses/NEC-Content.php?sectionID=32

[3] Wikipedia, "American wire gauge," [Online]. Available: https://en.wikipedia.org/wiki/American_wire_gauge

[4] Hobbywing, "Electronic Speed Controller Manual," [Online]. Available: https://www.hobbywing.com/en/uploads/file/20221013/a395bfd32f9e35e94f46fb2ac7ac10cd.pdf

[5] "Dual FSESC4.20 100A Manual," Scribd, [Online]. Available: https://www.scribd.com/document/772852801/Dual-FSESC4-20-100A-MANUAL-20181106-pdf

[6] Richard Electronics, "Raspberry Pi 5 pinout, specs, datasheet," [Online]. Available: https://www.richardelectronics.com/blog/projects/raspberry%20pi/raspberry-pi-5-pinout-specs-datasheet-projects

[7] Intel, "RealSense D456 Datasheet," [Online]. Available: https://static.generation-robots.com/media/Intel-RealSense-D456-Datasheet-en.pdf

[8] Slamtec, "RPLIDAR A1M8 Datasheet," [Online]. Available: https://www.generationrobots.com/media/rplidar-a1m8-360-degree-laser-scanner-development-kit-datasheet-1.pdf

[9] PJRC, "Teensy 4.1 Development Board," [Online]. Available: https://www.pjrc.com/store/teensy41.html

[10] Geekworm, "DC-DC Step Down Converter," [Online]. Available: https://geekworm.com/products/dc-dc_step-down_converter

[11] DFRobot, "DC-DC Buck Converter Module," [Online]. Available: https://www.dfrobot.com/product-1935.html

[12] Amazon, "NOYITO Waterproof Buck Converter," [Online]. Available: https://www.amazon.com/NOYITO-Waterproof-Overcurrent-Short-Circuit-Undervoltage/dp/B07HCTNHL7

[13] MakerMotor, "12V Low-Speed Gear Motor PN01007," [Online]. Available: https://makermotor.com/pn01007-10mm-2-flat-shaft-electric-gear-motor-12v-low-speed-50-rpm-gearmotor-dc/

[14] Wikipedia, "American wire gauge," [Online]. Available: https://en.wikipedia.org/wiki/American_wire_gauge

[15] Large Battery, "Lithium battery cells imbalancing prevention," [Online]. Available: https://www.large-battery.com/blog/lithium-battery-cells-imbalancing-prevention/

[16] Flux Power, "Battery Management System: The brain of lithium-ion battery pack," [Online]. Available: https://www.fluxpower.com/blog/battery-management-system-the-brain-of-the-lithium-ion-battery-pack

[17] Monolithic Power Systems, "Reverse polarity protection circuits," [Online]. Available: https://www.monolithicpower.com/learning/resources/designing-a-reverse-polarity-protection-circuit-part-i

[18] Ariat-Tech, "Understanding slow-blow vs fast-blow fuses," [Online]. Available: https://www.ariat-tech.com/blog/understanding-slow-blow-vs.fast-blow-fuses.html

[19] Texas Instruments, "Output ripple in switching regulators," [Online]. Available: https://www.ti.com/lit/an/slvaed3a/slvaed3a.pdf

[20] Standard Wire, "Cable design formulas," [Online]. Available: https://standard-wire.com/resource/cable-design-formulas/

[21] RepRap, "Filament spool," [Online]. Available: https://reprap.org/wiki/Filament_spool

[22] Monolithic Power Systems, "Introduction to motors and motor drivers," [Online]. Available: https://www.monolithicpower.com/learning/resources/an-introduction-to-stepper-motors-dc-motors-and-motor-drivers

[23] Shenler, "DC power relay explained," [Online]. Available: https://www.shenler.com/an/new/dc-power-relay-explained-working-principle-types-and-uses/

[24] CircuitBread, "How does a flyback diode work," [Online]. Available: https://www.circuitbread.com/ee-faq/how-does-a-flyback-diode-work


## B. Navigation Subsystem

[Link to Detailed Block Diagram](https://lucid.app/lucidchart/a8185fd5-f90d-4644-bcab-a16ba6563003/edit?beaconFlowId=3A3960EEFA645D94&invitationId=inv_8c0ef14b-ae71-4fa5-bc44-34a20c63f79f&page=0_0#)

### Function of the Subsystem

The navigation subsystem for CIRCE serves as the brains and eyes of its autonomous movement. Its primary functions include determining the robot’s position and orientation in space, planning safe and efficient paths toward specified goals when pre-defined paths are unfeasible, and executing motion commands to reach those destinations while avoiding obstacles. This system integrates real-time localization, environment mapping, sensor fusion, and precise motor control, enabling CIRCE to autonomously explore and navigate a maximum distance of 100 meters from its start location in both GPS-denied and GPS-available environments.  

### Specifications and Constraints

- CirceBot shall carry up to 100 meters (approximately 10 lbs.) of Ethernet cable.  
    - ANSI/TIA-568.2-D: This standard specifies the maximum allowable length for twisted-pair Ethernet cables in standard networking applications. The maximum length is defined as 109 yards (328 feet or approximately 100 meters), beyond which signal attenuation, latency, and packet loss can degrade network performance. To extend connectivity beyond this limit, additional hardware such as repeaters, switches, or fiber optic solutions are required. For this project it is intended to stick with the initial 100 meters.
- CirceBot shall report error codes via self diagnosis.
    - The customer, DEVCOM, has specified that error codes shall be reported using a self diagnosis system. 
- CirceBot shall receive Next Position waypoints and navigate to the next waypoint. 
    - The customer, DEVCOM, has specified that navigation shall be conducted using a waypoint-to-waypoint system.  
- CirceBot shall transmit real-time data, including current position, current velocity, heading, and error codes if any occur. 
    - The customer, DEVCOM, has specified the required data to be transmitted and displayed for the current operation.  
- CirceBot shall transmit data at a minimum speed of 10 Hz.
    - The customer, DEVCOM, has specified the data should be transmitted at a speed no lower than 10 Hz.
- CirceBot shall use minor obstacle avoidance to avoid collisions. This will allow the robot to go around obstacles and avoid any collisions that could possibly damage the system.  
    - ANSI/RIA R15.08: This standard establishes safety requirements for autonomous mobile robots (AMRs), including obstacle detection and avoidance. It defines acceptable sensor technologies, response times, and stopping distances to ensure safe operation in dynamic environments.  

**Constraints include:**  

● CirceBot shall use approximately 70–85% of the Raspberry Pi 4’s CPU and 1.2–1.8 GB of RAM during operation, with the depth camera posing the highest processing demand (balanced via ROS optimization).  

● CirceBot shall synchronize all sensor data inputs (LiDAR, depth camera, wheel encoders, and inertial measurement unit (IMU)) with a maximum time skew of ±20 milliseconds. 

● CirceBot shall complete the full navigation processing loop within 100 milliseconds to maintain a consistent 10 Hz update rate.

● CirceBot shall maintain a positional accuracy within ±2% of the total distance traveled over time.

● CirceBot shall not accumulate drift exceeding 10 cm per meter traveled under nominal terrain and sensor conditions.

### Overview of Proposed Solution

The system uses the following integrated components:  

- Raspberry Pi 5: Executes Simultaneous Localization and Mapping (SLAM), positioning, minor path planning, and environmental mapping using Robot Operating System (ROS) and nav2. It collects sensor data from the LiDAR and RealSense camera to build a real-time occupancy map and fuses this with inertial and odometric feedback.  The bulk of the path planning shall be determined by CirceSoft at C2, however CIRCE should be capable of adjusting to the environment if CirceBot comes across an impassable obstacle making waypoint unachievable. 

- Teensy 4.0/4.1: Handles Battery Management Systems (BMS) monitoring, internal temperature monitoring, cable spool deployment velocity, cable stapling frequency, and ultrasonic sensor interfacing and signal processing.  The microcontroller will perform light signal processing and assign a confidence value to the ultrasonic sensor data

- SLAM and Path Planning: Navigation is guided using the A* algorithm. These methods will rely on the LiDAR and RealSense depth camera for accuracy and functionality. 
    - To ensure CirceBot is compliant with ANSI/RIA R15.08 standards, sensor placement and orientation is governed by the stopping distance of CirceBot on wet grass with no braking assistance from the drivetrain.  Assuming CirceBot is braking on flat ground (i.e. not attempting to brake while travelling downhill) from the manufacturer specified top speed of $5.6~mph$ ($2.5~m/s$), CirceBot is expected to come to a complete stop in $2.98~ft$ ($0.910~meters$). 

- Sensors
    - The LiDAR sensor will be mounted on the immediate top of the robot chassis to detect obstacles taller than 8 inches including but not limited to buildings, trees, and tall impassable shrubbery. As this sensor is not in the exact center of the robot, a ROS2 transform will be applied to account for the sensor's position and orientation relative to the origin of the base frame of CIRCEBot.  This, paired with the depth camera, will provide updates to global and local cost maps, should minor path corrections be necessary.   
    - Paired with the LiDAR sensor, the depth camera will be installed above the LiDAR camera. Positioning the depth camera above the LiDAR will allow for greater negative pitch angle on the depth camera with the intention of improving hole detection for CIRCEBot.  Using 70% of the tire diameter as a reference for a hole depth deemed impassable, we estimate a negative pitch angle of $20^\circ$ placed above the LiDAR sensor will suffice in allowing for CIRCEBot to detect impassable holes while still being able to detect above ground obstacles. In a similar fashion to the LiDAR, due to the depth camera being offset from the origin of the base frame for CIRCEBot, a ROS2 transform will be applied to the depth camera data to account for the sensor's orientation and position.  
    - Ultrasonic will serve as a last line of defense to prevent the robot from colliding with an impassable obstacle.  To mitigate the risk of false positives, a moving average filter will be applied to the ultrasonic sensor data points on the Teensy. To integrate the ultrasonic sensors into the system from the Teensy to the RPi while meeting the 100ms time constraint, the sensors will run on a separated loop from the main processing loop and run at a slower clock speed. Within this slower loop, data from all three sensors and the IMU will be filtered and processed to determine whether the robot is in immediate danger to hitting an obstacle. Should the sensors indicate a high probability or hitting an obstacle a hardware semaphore will be raised, triggering a movement sequence within the faster loop to pause current drive commands, rotate the robot 90 in the opposite direction of the obstacle, travel a minimum of 1 length of the robot, and resume to the current waypoint.  Should the robot detect an obstacle directly in the center of its current path, the robot will be programmed to rotate in a default direction.  
    - Wheel Encoders with Hall Sensors: Each DC motor is equipped with a Hall-effect-based quadrature encoder. These generate two out-of-phase digital signals, interpreted by the Teensy to determine both speed and direction of each wheel. Combined with the IMU[^1] via ROS2 nodes and topics, they provide dead-reckoning odometry, crucial for short-term localization and motor control feedback.  

Below: Side view of the approximate vertical field of views (FOVs) of each sensor.

![Detailed_Design_Sensor_FOV_Side_View](/Reports/Detailed%20Design/Navigation/Detailed_Design_Sensor_FOV_Side_View.png)

- Coordinate System Integration:  
    - Earth-Centered Earth-Fixed (ECEF): Maps real-world 3D positions relative to  
the Earth’s surface. Useful when interfacing CIRCE with global positioning
systems.
    - Local Cartesian Frame: CIRCE builds a local 2D/3D occupancy map in Cartesian space where all obstacle detection and  any small path planning modifications take place. This is  the robot's immediate operational frame.  
    - The aforementioned coordinate systems are converted via transformation matrices inside the Pi’s software stack (e.g., using ROS tf package). ECEF supports geographic referencing, and the Cartesian map offers immediate spatial decision-making.  
- Under GPS-denied conditions,  CIRCEBot will rely solely on the IMU, wheel encoders, and other onboard sensors for dead reckoning localization. When configured to operate in GPS-enabled conditions, CIRCE will include the GPS module using its associated ROS2 node and have the GPS feed into the EKF should the GPS receive inaccurate data from minimal satellite connections.  

### Interface with Other Subsystems

● Power System: Supplies 5V and 12V to Raspberry Pi, Teensy, sensors, and motors. A regulated buck converter ensures voltage consistency.  

● Motor Controls: UART over serial allows for the Teensy to send linear and angular velocity commands to the motor controller for precise movement. 

● Operating System: This subsystem is almost directly linked to the operating subsystem, since the operating system will control the linking between the Raspberry Pi and the Teensy. 

Integrating navigation, drivetrain, and OS subsystems together will primarily be done through ROS2 node architecture.  A simplified example of the navigation and drivetrain communication is shown below.  This abstract representation condenses mapping and path planning into the 'Waypoint Publisher' block and omits the emergency stop system entirely to focus on the ROS2 architecture.  For a detailed view of what is encompassed under 'Waypoint Publisher' block, see the Flowcharts section below.  The navigation subsystem will operate under the pretense that the waypoints will be determined by CIRCESoft using an A* algorithm. Any onboard sensor will be used to both locate CIRCEBot and provide feedback should CIRCEBot need to make corrections for unforeseen obstacles.  

When operating in GPS-allowed scenarios, a GPS publisher node will be included and feed the `robot_localization` node, providing more accurate localization albeit at a slower rate compared to the odometer and IMU nodes. 
![Navigation Drivetrain ROS2 Nodes](/Reports/Detailed%20Design/Navigation/Navigation%20Drivetrain%20ROS2%20Nodes.png)

### Buildable Schematic

● Navigation Wiring Schematic:

[Navigation Wiring Diagram V1 (PDF)](/Reports/Detailed%20Design/Navigation/Navigation_Wiring_Diagram_V1.pdf)

### Flowcharts

![Navigation Flow Chart](https://github.com/TnTech-ECE/S25_Team1_MyCapstoneProject/blob/10d3efb81b0ea03eddc34559ae15cbe6cb8677a0/Detail%20Design/Navigation/CIRCE%20Navigation%20Flowchart%20%281%29.jpg?raw=true)

Within the navigation system, a close range collision (CRC) software watchdog will be implemented to allow the ultrasonic sensors adequate sampling periods to produce reliable and confident data.  The planned flow chart is shown below. 

![CRC Watchdog Loop](/Reports/Detailed%20Design/Navigation/CRC%20Watchdog%20Loop.png)

### Navigation and Drivetrain ROS2 integration

![Navigation Drivetrain ROS2 Nodes](/Reports/Detailed%20Design/Navigation/Navigation%20Drivetrain%20ROS2%20Nodes.png)

### Navigation and Operating System ROS2/Nav2 Integration

![Navigation Nav2 Flowchart](/Reports/Detailed%20Design/Navigation/Navigation%20Nav2%20Flowchart.png)

### Bill of Materials

| Product                   | Manufacturer | Part Number    | Distributor | Distributor Part Number | Quantity | Price (USD) | Purchasing URL                                                                                           |
|--------------------|---------------|-----------------|--------------|--------------------|-----------|-----------|--------------|
| A02YYUW Ultrasonic Sensor | DF Robot     | SEN0311        | DFRobot     | SEN0311                 | 3        | $51.42      | [Link](https://www.dfrobot.com/product-1935.html)                                                      |
| PETG 3D Printer Filament  | OVERTURE     | OVPETG175      | Amazon      | OVPETG175               | 1        | $14.99      | [Link](https://www.amazon.com/OVERTURE-Filament-Consumables-Dimensional-Accuracy/dp/B07PDV9RC8)      |
| Threaded Insert Kit M2-M6 | Okxiri       | XMKJ1210-LMTQJ | Amazon      | XMKJ1210-LMTQJ          | 1        | $6.99       | [Link](https://www.amazon.com/Threaded-Inserts-Assortment-Printing-Components/dp/B0FVS6W7RF/ref=sr_1_12?sr=8-12) |
| Total                     |              |                |             |                         |          | $73.40      |                                                                                                          |

### Analysis

The CIRCE autonomous navigation subsystem has been thoughtfully designed to meet the constraints and fulfill the intended function of guiding a mobile robot up to 100 meters with full autonomy. It integrates a suite of complementary technologies, SLAM, real-time path planning, and obstacle avoidance using RPLIDAR A1 and the Intel RealSense D456. These enable CIRCE to operate within dynamic environments while avoiding collisions, adhering to standards. Real-time sensor fusion—combining LiDAR, depth imaging, Hall-effect wheel encoders, and IMU data—ensures robust localization and reliable obstacle detection even in GPS-denied or cluttered environments.

To achieve CIRCE’s goal of autonomous outdoor navigation with reliable obstacle avoidance and path planning over distances of up to 100 meters, a combination of LiDAR, stereo depth camera, and inertial sensing is employed. The RPLIDAR A1 offers 360° scanning with an angular resolution of approximately 1° and a range of up to 12 meters, providing sufficient accuracy (±2–3 cm at 1.5 m) for 2D SLAM and obstacle detection. This unit will also refresh at a rate of 10 Hz (10 full scans per second) at a proper optimization of the D456 and sensor fusion. The Intel RealSense D456 depth camera complements this with high-resolution 3D depth perception, delivering depth accuracy within ±2% at 2 meters and a maximum effective range of 5–10 meters. Together, these sensors enable CIRCE to detect and navigate around objects with a positional accuracy requirement of ±10 cm. However, IMUs inherently drift over time, particularly in yaw, and must be corrected through sensor fusion techniques. This drift is mitigated by fusing IMU data with wheel encoder feedback, LiDAR scans, and stereo vision via algorithms such as the SLAM frameworks, ensuring robust and consistent localization throughout autonomous operation. To mitigate vibration noise affecting CIRCE’s IMU, the IMU should be isolated from the robot's motors and other vibrating components using vibration-dampening materials such as rubber mounts or foam pads. Additionally, a Kalman filter should be implemented to fuse the IMU data with other sensor inputs, smoothing out high-frequency vibration noise and providing more accurate estimates of the robot’s orientation and position. To mitigate adverse effects of false positives from the ultrasonic sensors, median filters may be applied to the ultrasonic sensor data. Regular sensor calibration should also be performed to further reduce residual noise and improve accuracy.

Furthermore, CIRCE satisfies critical constraints such as limited power and processing capacity through modular hardware selection and software optimization within ROS. The navigation system draws anywhere from 8-10.5 W and transmits 10 Hz telemetry, including all specified metrics—position, velocity, cable length remaining, heading, and fault states—as required by the customer (DEVCOM). By delegating high-level planning to the Raspberry Pi 4 and real-time control to the Teensy 4.1, CIRCE achieves efficient task partitioning that maintains system responsiveness under computational limits.

Designed for modular upgrades and future scalability, the CIRCE subsystem can accommodate expanded capabilities such as GPS integration or advanced motion planning modules. The design reflects a balance of cutting-edge navigation techniques with practical embedded systems engineering. Its ability to maintain accuracy over time, respond to real-world uncertainties, and deliver transparent diagnostics confirms that CIRCE is a reliable and field-ready autonomous solution.  

### References
[1] "CIRCE_Autonomous_Navigation_Subsystem_Design", Spring 2025 DEVCOM CirceBot Team, https://github.com/TnTech-ECE/S25_Team1_MyCapstoneProject/blob/main/Detail%20Design/Navigation/CIRCE_Autonomous_Navigation_Subsystem_Design.md (accessed April 23, 2026)
[2] "Principles of GNSS, Inertial, and Multisensor Integrated Navigation Systems", 2nd Ed., P. Groves, accessed April, 2026
[3] "Kalman Filters", M. Budge Jr., accessed April, 2026

[^1]: IMU: Inertial Measurement Unit


## C. Hardwired Communication Subsystem

*Subsystem designed by: Summer Morris*

### Subsystem Integration with Project:
  The hardwired communication subsystem serves as the main mode of transportation for important data between CirceBot and CirceSoft via Ethernet cable. The subsystem uses a WebSocket protocol to support bidirectional communication for real time data transmission. The hardwired communication subsystem is crucial for relaying telemetry data such as GPS coordinates, velocity, position, cable length, battery status, and error codes. Effective communication is needed for this project to ensure the robotic tasks can be performed semi-autonomously and with exceptional precision. Due to the nature of the environment being radio frequency contested, continuous communication through the Ethernet cable is necessary to ensure the robot can properly execute the tasks it is given. 

### Specifications:

#### Communication:
* CirceBot shall communicate with CirceSoft using a standard WebSocket Protocol (RFC 6455) that is implemented over a Transmission Control Protocol (TCP) [1]
* CirceBot shall send and receive commands at a minimum of 10 Hz
* Communication between CirceSoft and CirceBot shall not exceed an average latency of 20 ms from end-to-end
* Packet loss (loss of messages) between CirceSoft and CirceBot shall be no greater than 1% of the total messages transmitted during operation

#### Data formatting:
* CirceSoft shall send commands in the format supplied in CirceSoft2CirceBot.proto spec to CirceBot
* CirceBot shall transmit telemetry data in the format supplied in the CirceBot2CirceSoft.proto spec to CirceSoft

#### Telemetry data: 
* The telemetry data shall include the remaining cable length, last known GPS coordinates, current velocity, current position, commanded velocity, commanded position, battery status, and error codes

#### Ethernet cable:
* CirceBot shall communicate with CirceSoft using the Ethernet cable being deployed by CirceBot
* CirceBot shall carry 100 meters of Ethernet cable

#### Environment:
* CirceBot shall operate in tactically contested (GPS denied) environments which require the use of a hardwired Ethernet connection between CirceBot and CirceSoft

#### Operational requirements:
* CirceBot shall operate for a minimum of 20 minutes on an independent power source
* CirceBot shall be able to handle and deploy an Ethernet cable during operation by maintaining proper tension and avoiding unnecessary damage due to excessive bending or tangling (specifications for the M.E. team design)

### Constraints:

#### IEEE 802.3 Ethernet Standards [2]
* IEEE 802.3 are standards for communication over Ethernet
* They standardize the physical layer including signal encoding, cable types, and transmission speeds
* They standardize the data link layer including aspects such as framing, addressing, and error detection
* These standards specify the allowable data rates, signaling methods, and electrical characteristics used to determine the selection of Ethernet Cable for CirceBot
  - Cat5e Ethernet cable was chosen for CirceBot
* These standards will ensure the bandwidth requirements are met for CirceBot
* CAT5e and CAT6 Ethernet cables have speeds up to 1 Gbps at cable lengths up to 100 meters
* These standards will define the hardware and communication protocols to maintain a steady data flow rate in the frequency-contested environment
* These standards will ensure the safety and reliability of the Ethernet cable

#### ANSI/TIA 568 Standard [3]
* ANSI/TIA 568 is the standard for wiring schemes regarding twisted-pair cables for consistent connectivity
  - These standards will be used to ensure the connectors are properly attached to the Ethernet cable
* These standards set specifications for the performance of copper cabling categories
* They specify the maximum length of twisted-pair Ethernet cables to be 100 meters, which is the specification for CirceBot

#### RFC 6455 WebSocket Protocol [1]
* RFC 6455 defines the specifications for 2-way communication over WebSocket protocol using a TCP connection
  - RFC 6455 will be used to ensure CirceBot can communicate quickly with CirceSoft
* It defines specifications for establishing and maintaining connections over WebSocket protocol

#### Stakeholder Constraints: 
* This subsystem shall operate in a radio frequency denied and GPS denied environment
* This subsystem shall operate in a Tennessee environment
* This subsystem shall transmit and receive data at a 10 Hz minimum

### Synopsis of Suggested Solution:
  Communication to and from CirceSoft will be conducted through Cat5e Ethernet cable over WebSocket Protocols. The Cat5e Ethernet cable will ensure the 10 Hz frequency minimum is met while communicating between CirceBot and CirceSoft. The Raspberry Pi 5 connected to CirceBot will receive commands and data from CirceSoft. The Raspberry Pi will then communicate with other subsystems to provide the necessary data to semi-autonomously navigate through the frequency contested environment. The Raspberry Pi helps execute the navigation logic, via sensor fusion, as well as provide adequate motor control [4]. A second microcontroller will be connected to the Raspberry Pi and will likely be a Teensy 4.1. The second microcontroller will be used to communicate with parts such as the Battery Management System (BMS). The navigation will be accomplished with devices such as LiDAR (Light Detection and Ranging) and a depth camera. The commands sent to the motors from the microcontrollers will be accomplished over a USB (Universal Serial Bus) connection. While CirceSoft is sending commands and data to CirceBot, the Raspberry Pi on CirceBot will simultaneously gather and send telemetry data from each subsection back to CirceSoft using the same Ethernet cable being laid. CirceSoft and CirceBot will use the CirceSoft2CirceBot.proto and CirceBot2CirceSoft.proto files respectively when transmitting the telemetry data and commands over the Ethernet cable. The M.E. team plans to design a cable laying system that will alleviate excess tension on the Ethernet cable due to navigation or potential obstacles, which will ensure the connection over the cable is not heavily affected by CirceBot’s movement. The M.E. team’s design includes a contraption that will reduce tension on the cable by staking the Ethernet cable to the ground as CirceBot moves. A motor will be used to feed the cable from CirceBot, as CirceBot moves, to further relieve tension. 

### Interfaces to Other Subsystems:
  The hardwired communication subsystem establishes the main communication between CirceBot and CirceSoft. The subsystem shall exchange telemetry data and commands through an Ethernet connection using a WebSocket Protocol for bidirectional communication. Reliance on the Ethernet cable as the main communication method will enable operation in frequency contested environments, as is required for the project’s constraints set by the stakeholders. 

#### Inputs to CirceBot:
Waypoints and Commands sent by CirceSoft:
* The format for data transmission is defined in CirceSoft2CirceBot.proto spec
* Data is sent to the Raspberry Pi over Cat5e Ethernet cable using a WebSocket Protocol
* Data is received by the Raspberry Pi connected to CirceBot
* The Raspberry Pi will transmit the data given by CirceSoft to every subsection as needed (over USB)
* Telemetry data received includes the position, velocity, cable length, battery life, and error codes
* Data is received at a minimum frequency of 10 Hz

#### Outputs from CirceBot:
Telemetry data sent to CirceSoft
* The format for data transmission is defined in CirceBot2CirceSoft.proto spec
* Data is sent from the Raspberry Pi over Cat5e Ethernet cable using a WebSocket Protocol
* Data is received by CirceSoft on a computer
* The telemetry data received includes the position, velocity, cable length, battery life, and error codes
* Data is sent at a minimum frequency of 10 Hz

#### CirceSoft:
CirceSoft consists of 4 main parts that are interconnected with one another
* The backend controls all API endpoints and WebSocket data
* The frontend consists of the user interface (UI)
  - The user shall interact with CirceSoft via the user interface (UI) to trigger commands manually
  - Commands triggered by the user through CirceSoft are transmitted to the Raspberry Pi connected to CirceBot over Ethernet cable using a WebSocket Protocol
  - The UI will be used to set the waypoints and obstacles that CirceBot will need to navigate
* The A* path-finding algorithm finds the shortest path based on the waypoints and given obstacles
* The simulation simulates a robot’s progress along a path and sends the data via a WebSocket
  - The simulation was designed to simulate CirceBot and is not required to run CirceBot [5]

### Operational Flowchart:
 ![Flowchart](/Reports/Detailed%20Design/Hardwired%20Communication/HardwiredCommunicationFlowChart.png)

### Hardwired Communication Diagram:

![Diagram](/Reports/Detailed%20Design/Hardwired%20Communication/HardwiredCommunicationDiagram.png)

  This is a simplified diagram of the hardwired communication subsystem. The Cat5e Ethernet cable is connected to both CirceSoft on a computer and CirceBot through the Raspberry Pi. The Ethernet cable will allow bidirectional data transmission between CirceBot and CirceSoft through WebSocket Protocols. The Ethernet cable goes through the cable laying system, which will be designed by the M.E. team, before connecting to the Raspberry Pi. The Raspberry Pi is connected to the other subsystems, such as navigation, power, the Robot Operating System (ROS), and the drive train. The Raspberry Pi will take the data or commands given from CirceSoft and give them to their respective subsystems while simultaneously collecting and sending telemetry data from the subsystems back to CirceSoft. 

### Comprehensive Bill of Materials:

| Name | Purpose | Manufacturer | Part # | Distributor| Distributer Part # |Qty| Cost | URL |
|--------------------|--------------------|---------------|---------------|--------------|------------------|------|--------------------|-------|
|Ethernet to USB adapter|Used to connect the microcontroller to the computer |Amazon |U3-GE-1P |Amazon |B00M77HMU0 |1|$12|[Link](https://www.amazon.com/AmazonBasics-1000-Gigabit-Ethernet-Adapter/dp/B00M77HMU0/ref=sr_1_4?crid=C9QFSSJ7YZLH&dib=eyJ2IjoiMSJ9.K27jUa-yk0kiU3qmPPA4Xt8WZrKKatqPaLOKXzWoML6fvYhE_5lnnJh-zjydaBPc0eEbrvh0yfvrX19ws-juUVE1QqrzmRl_mCcGGliLJaeqlSdalcDnPTQqJF5cZJYbIGmgwtJuC5x7y7iGms1664pbUvTQ0VNdbcXHCjaQIAEIalrhIhWf_zXNY0_PS_KO7VZ8hqPtbdalsaHbmPgvC6Q5m_l8hQysLUvDJO6FvXk.s4hHGSSWJQyVa7IjINbcVP8ig6U9hxOp-iTZMAXhC4A&dib_tag=se&keywords=ethernet%2Bto%2Busb%2Badapter&qid=1774156703&sprefix=Ethernet%2Bto%2BUSB%2Ba%2Caps%2C150&sr=8-4&th=1)|
|Rotatable Ethernet Extender (already have) |Just in case- minimizes tension on Ethernet connections due to motion |JUXIN|731433618240|Amazon|B0BNMJT39G|1|$10 | [Link](https://www.amazon.com/Ethernet-Extenders-Extension-Connector-RightAngle/dp/B0BNMJT39G/ref=sr_1_4?crid=15Q9TO7BG8553&dib=eyJ2IjoiMSJ9.T-xCiC-cPk7tvbMJlWBOeEM4BULx7LMtQ3r1V6O7at80T2NowN_f5sfurzVoL8KjeLOXsDEen-KQcM5afnqZPTJ7XfgcY0M6db4GdIZSWjwYkHLXBjT_N7OYxmGyVaaThDbOOWPd4dP5Rs4NC6Ml9QzFsrPf6LBv69UiNrtp6yYy7-09DK_yjoDzOtTFpI54BNJkc9EwWlFbbceZoImOSji8IWYitWMGCOBfdTZar7I.tHtyDHHorpOzek3Yjx2f4RTmx8Yz4LQLpp2LkCTgIaY&dib_tag=se&keywords=ethernet%2BRJ45%2Bswivel&qid=1774157843&sprefix=ethernet%2Brj45%2Bswivel%2Caps%2C137&sr=8-4&th=1)|
|Crimping Kit|Used to add connectors to the Ethernet cable|WEETOTUNG|YS-52QY-IR7P|Amazon|B0B9KH4RSY|1|$20 (estimated max $28)|[Link](https://www.amazon.com/WEETOTUNG-Crimper-including-Connecter-product/dp/B0B9KH4RSY/ref=sr_1_1_sspa?dib=eyJ2IjoiMSJ9.vpKLuOzv38MUDHQAVjRFBzKHcW5WSPG8GykqVjK3TQcc5-MjaSit2opJNu_NJ_OrBMrPRIRxfOm1hqRcMwhy3kL7zFWCi9Ct6elAfOgpQQj9ST1gjuTbZxyFi_i6v2nonMUzMR5ZLLxnt0ORKxbf8YHl5quW8fV5mCQ0X2g7s9ucANJeUv4AXIMNo30Y8Pbe62ZXooAOY2BwmrujKKGLFca7mEA26dxstFAWBBnNN55Km2zYEsoq0gWT0deQpWeo4QdXqtBNRff4t0iN4c70n114vVXYk6p4YuQTHHnKgnQ.E3uhpBIckjfMhC6DdQaJoyqhMmxPDPDC3ir4OgVZCZw&dib_tag=se&keywords=RJ45%2Bcrimping%2Btool&qid=1774719026&sr=8-1-spons&sp_csd=d2lkZ2V0TmFtZT1zcF9hdGY&th=1)|
|Ethernet Cable|For communication|Cmple|1016-Amazon|Amazon|B00AM15FIE|1|$110 (price fluctuates so estimate of $120)| [Link](https://www.amazon.com/dp/B00AM15FIE?niid=nl_cl_lst_a_2_1&ref_=nl_cl_lst_a_2_1&nrid=TB0781X0071ESNBP7THH&th=1)|
|||||||Total Cost:|$152 estimate $170||

  The total cost is estimated to be $170 to account for any fluctuations in pricing that may occur. The cost of each item is what was listed at the time of making the bill of materials and is subject to change. The rotatable Ethernet extender is listed because the part is already bought (by the previous group) and may be used in extenuating circumstances. In the event that this part is needed, testing will be done on the rotatable Ethernet extender to ensure the minimum transmission speeds are met. The rotatable Ethernet extender, if used, will help ease the tension on the Ethernet port due to the cable laying system and movement by CirceBot. All materials were found on Amazon to allow for easier ordering. The 1000 foot CAT5e Ethernet cable was chosen in order to make a few 100 meter Ethernet cables. Several Ethernet cables are required to test CirceBot’s ability to replace the Ethernet cable in under 2 minutes, and as a backup in the event an Ethernet cable breaks. The crimping kit will be used to safely add the connectors to the Ethernet cable to ensure a proper and secure connection. The Ethernet to USB adaptor will be used to connect the Ethernet cable to a laptop/computer. 

### Analysis of Crucial Design Decisions:
The hardwired communication subsystem is designed to meet all constraints and accomplish its intended function. This subsystem is designed such that bidirectional communication is enabled between CirceBot and CirceSoft in frequency-contested and GPS-denied Tennessee environments.  The subsystem shall send and receive commands at 10 Hz and have a run time of at least 20 minutes. 

#### Standards:
The standards regarding the hardwired communication subsystem were chosen to ensure all constraints are met for CirceBot. IEEE 802.3 Ethernet standards ensure the communication over Ethernet cable follows industry standards. These standards will allow for compatibility and reliability regarding different Ethernet equipment. IEEE 802.3 standards define the data rates for CAT5e Ethernet cables of up to 1 Gbps for cable lengths up to 100 meters. Those data rates will ensure the CAT5e ethernet cable can transmit and receive telemetry data of at least 10 Hz. Following the IEEE 802.3 standards shall also help meet the need for quick reloading of Ethernet cable, while the robot is deployed in warzones, due to standardization [2]. ANSI/TIA 568 standards will ensure that any wiring done on the Ethernet cable follows standards set by the industry. This will ensure the connectivity of the Ethernet cable for twisted-pair cabling types is consistent, even when CirceBot is reloaded for reuse [3]. The RFC 6455 WebSocket Protocol will standardize the bidirectional communication accomplished with the Ethernet cable between CirceBot and CirceSoft. Using this protocol will guarantee that the connection to CirceBot is able to be established in a timely manner and is able to be maintained for long periods of time [1]. 

#### Communication in frequency contested environments:
  The use of Ethernet cable shall ensure that communication can be established between CirceSoft and CirceBot in frequency contested environments. Communication through the Ethernet cable will give CirceBot a greater chance of succeeding at its goal of installing Ethernet cable, in an active war zone, due to the lack of reliance on radio frequencies. Ethernet cable will give CirceBot a more secure connection with CirceSoft which will allow for the fast transmission of important data. 

#### GPS switch:
  A switch will be used to ensure CirceBot can semi-autonomously navigate with and without the help of GPS. The switch will turn off the GPS module connected to the Raspberry Pi. The switch is necessary to simulate a real-world scenario in which GPS may or may not be available. 

#### Environmental:
  The Tennessee environment is best characterized as a humid subtropical climate, with varying degrees of humidity and temperature. Tennessee is home to a diverse landscape ranging from forests, mountains, or cities. The M.E. team plans to design a cable laying device to alleviate tension in the cable and guarantee the connectivity is able to remain established during important missions. The use of CAT5e Ethernet cable shall provide sufficient flexibility, due to the lack of shielding, to allow for more movement when avoiding obstacles without the concern of losing the connection [6].

#### Data transmission:
  The hardwired communication subsystem is designed such that the telemetry data and commands will be transmitted at a minimum of 10 Hz when communicating through the Ethernet cable. Cat5e cable was selected for its cost-effectiveness and adequate data throughput capabilities. The suggested Cat5e cable chosen in the bill of materials supports data rates up to 1 Gbps, as well as a 350 MHz bandwidth, which is well within the requirements for CirceBot. Given that CirceBot requires a minimum telemetry stream of 10 Hz, the expected telemetry data throughput is estimated to require less than 100 kbps, which is well within the 1 Gbps rating. Choosing a cable that supports large data rates will ensure information and commands are passed on in a timely manner, which is beneficial when obstacles need to be quickly avoided. 

#### WebSocket Protocol:
  The WebSocket protocol shall be used to establish and maintain bidirectional communication over Ethernet cable. This will ensure all telemetry data can be sent from CirceBot to CirceSoft, as well as any commands from CirceSoft to CirceBot using the .proto spec formats. The WebSocket Protocol that is implemented over a Transmission Control Protocol (TCP) will ensure the users have access to the latest data and can issue commands in a timely manner [1]. Although TCP is not traditionally chosen for real-time communication systems, due to the added latency, the low data rate requirements for CirceBot make TCP an acceptable option to use [7]. 

#### Error codes:
  The hardwired communication subsystem shall send error codes alongside the telemetry data to and from CirceSoft in the event of a fault. Example errors that could potentially be used include a cable dispense error, CirceBot is stuck error, or CirceBot is overheating error. These examples demonstrate the types of faults CirceBot may need to detect.  CirceSoft will record the data given by CirceBot, such as the position, in JSON formatted files that can be used for diagnosing issues. The use of error codes and adequate data collection will minimize the need for intervention by humans in the warzone, as well as establish a well-organized record of important data [5]. 

#### Communication performance:
  The communication performance will be evaluated based on the average end-to-end latency, frequency of the commands, and packet loss. A smaller latency will ensure messages sent to and from CirceBot are transmitted in a timely manner. A low percentage of packet loss will help prevent important commands and data from becoming lost during communication. A high command frequency will ensure valuable data and commands are sent out frequently. These metrics will ensure the communication subsystem is able to provide fast and reliable communication between CirceSoft and CirceBot.

### References:

[1]    I. Fette and A. Melnikov, “The WebSocket Protocol,” RFC, Dec. 2011, doi: https://doi.org/10.17487/rfc6455.

[2]    “Standard for Ethernet,” IEEE Standards Association, 2018. https://standards.ieee.org/ieee/802.3/12400/.

[3]    D. Schultz, “T568a vs T568b, Which to Use,” trueCABLE, Dec. 29, 2022. https://www.truecable.com/blogs/cable-academy/t568a-vs-t568b 

[4]    Raspberry Pi, “Raspberry Pi Documentation,” www.raspberrypi.com. https://www.raspberrypi.com/documentation/ 

[5]    ttu-bburchfield, “CirceSoft,” GitHub, 2025. https://github.com/ttu-bburchfield/CirceSoft (accessed Apr. 19, 2026).

[6]    Cable Matters, “Cat5e vs. Cat6 | Cable Matters Blog,” Cablematters.com, 2020. https://www.cablematters.com/blog/Networking/cat5e-vs-cat6 

[7]    amar.thodupunoori, “How Do TCP and UDP Differ in Real-Time Application Use Cases?,” DevOps Training Institute, Jul. 30, 2025. https://www.devopstraininginstitute.com/blog/how-do-tcp-and-udp-differ-in-real-time-application-use-cases (accessed Apr. 24, 2026).


## D. Operating System Subsystem

### Function of the Subsystem

The Operating System (OS) subsystem serves as the central coordination and integration layer for all major functional blocks of the CIRCE system. It is responsible for managing system-wide communication, synchronizing data exchange between the Raspberry Pi 5 and Teensy 4.1, initiating startup procedures in the correct sequence, and overseeing subsystem interdependencies required for autonomous navigation and cable dispensing. The OS also manages a custom Python launch sequence that initializes nodes in the corresponding order. CIRCE's OS architecture is divided into two layers:

1. **High-Level Processing on RPi 5** : Responsible for operating the ROS 2 Jazzy middleware, including node lifecycle management, sensor fusion, generating an environmental map, and navigation.

2. **Low-Level Processing on Teensy 4.1** : Responsible for operating bare-metal firmware in C++ to control the stepper motor of the cable dispenser, reading the Battery Management System (BMS), and reading ultrasonic sensors.

### Specifications

- The OS subsystem shall initiate all CIRCE's subsystems during boot, including navigation, motor control, sensor fusion, and serial communications.
- The OS shall manage bidirectional serial communication between the Raspberry Pi 5 and Teensy 4.1, receiving battery state, cable length remaining, and ultrasonic sensor readings.
- The OS shall relay telemetry data via a WebSocket at a minimum of 10 Hz, including battery state, cable length remaining, velocity, and position.
- The OS shall support modular task scheduling through ROS 2 launch configurations, enabling future node additions or subsystem upgrades without requiring a complete system rewrite.
- The Teensy 4.1 shall control the stepper motor of the cable dispensing mechanism via PWM output.
- The Teensy 4.1 shall poll the BMS over I2C and report battery state of charge and health back to the Raspberry Pi 5.
- The Teensy 4.1 shall read ultrasonic sensor data and transmit readings to the Raspberry Pi 5 at a minimum of 10 Hz.
- The Teensy 4.1 shall execute all tasks deterministically within a single cooperative bare-metal control loop.

### Constraints

**Raspberry Pi 5:**

- The Pi's SoC will throttle CPU if the processor exceeds 85°C. Running multiple ROS 2 nodes under sustained load in an enclosed chassis can push the processor toward this threshold.
- The Pi 5 requires a steady 5V/5A supply to reliably process ROS 2 nodes while simultaneously handling USB data from LiDAR, Depth Camera, and Teensy 4.1.
- ROS 2 nodes must launch in a corresponding sequence for stable operation (ROS 2 Core → Drivers → Serial Communication → Autonomy Stack).
- The Pi 5 boots and logs from a microSD card, which has limited write cycles and is vulnerable to unexpected power loss that can cause data loss.
- The LiDAR, Depth Camera, Teensy 4.1, and Dual FSESC Controller all share the Pi's USB bus. The Pi 5 must reliably handle its USB buffer to prevent any loss of data.

**Teensy 4.1:**

- The Teensy 4.1 operates at 3.3V logic on its GPIO pins. Any 5V sensors or peripherals require logic level shifting or are connected through interfaces that handle the conversion natively.
- The bare-metal firmware must service all tasks, stepper PWM, I2C polling, ultrasonic reads, and USB serial, within a single control loop iteration without blocking on any one task long enough to violate the 10 Hz telemetry requirement.
- USB serial communication is dependent on the Raspberry Pi 5 maintaining an active connection. The Teensy firmware must handle the case where the Pi has not yet initialized or has temporarily dropped the connection without halting execution.
- The I2C bus speed must be compatible with the selected BMS module's communication requirements.

### Overview of Proposed Solution

This system includes the following devices:

1. **Raspberry Pi 5 (8GB model)** : Single Board Computer running ROS 2 Jazzy and coordinating the system.
2. **Teensy 4.1** : Low-level real-time controller for cable dispensing, battery monitoring, and ultrasonic readings.
3. **Intel RealSense D456** : Depth camera with integrated IMU (Gyro/Accel).
4. **RPLIDAR A1** : 2D LiDAR sensor for obstacle detection and mapping.
5. **Dual FSESC Motor Controller** : Controlled directly from the Pi 5 using the `roverrobotics_driver` package.
6. **Powered USB Hub** : Supplies stable power and data connectivity to USB peripherals, linked to the Pi 5.

The Teensy 4.1 runs bare-metal C++ firmware compiled using the Arduino framework for Teensy (Teensyduino). It executes a cooperative control loop that cycles through each of its hardware responsibilities in sequence: stepping the cable spool motor, polling the BMS via I2C, reading the ultrasonic sensors, and pushing a telemetry packet to the Raspberry Pi 5 over USB serial. The Pi sends cable dispense commands to the Teensy, and the Teensy responds with telemetry including battery state of charge, cable remaining, and ultrasonic readings. These values are then published by the Pi onto the appropriate ROS 2 topics for consumption by the navigation and communication nodes.

### Interface with Other Subsystems

| Subsystem | Interface Type | Devices | Communication to Pi | Data Exchanged |
|--------------------|-----------------|--------------------|--------------------|-------------------------|
| Navigation | ROS 2 Topics | RPLIDAR A1, RealSense Camera w/ IMU | RPLIDAR → Pi 5; Camera → Pi 5; Both via USB | LiDAR publishes 2D scan data on `/scan`. Camera publishes depth point clouds on `/camera/depth`, IMU data on `/imu`, and RGB streams on `/camera/image_raw`. `nav2`, `slam_toolbox`, and `robot_localization` consume these topics for path planning, obstacle detection, and localization. |
| Motor Control | ROS 2 Topics | Dual FSESC + Hall Effect Encoders | Pi 5 → Motor Controller via USB | The `roverrobotics_driver` node subscribes to `/cmd_vel` from nav2 and translates velocity commands into motor output. Encoder feedback is published on `/odom` for use by `robot_localization` and the navigation stack. |
| Cable Dispenser | USB + PWM | Teensy 4.1 + Stepper Motor | Teensy 4.1 → Pi 5 via USB; Teensy 4.1 → Motor via PWM pins | The Pi sends cable dispense start/stop commands to the Teensy. The Teensy controls the stepper motor and reports cable length remaining to the Pi. Pi publishes this on `/cable_remaining`. |
| Power Management | USB + I2C | Teensy 4.1 + BMS | BMS → Teensy 4.1 via I2C | The Teensy polls the BMS for battery state of charge and transmits it to the Pi. The Pi publishes this on `/battery_state`. |
| Short-Range Obstacle Detection | GPIO + USB Serial | Ultrasonic Sensors + Teensy 4.1 | Sensors → Teensy 4.1 via GPIO; Teensy 4.1 → Pi 5 via USB | Teensy reads ultrasonic echo return times and transmits distance readings to the Pi, which publishes them for consumption by the navigation stack. |

### 3D Model of Physical Components

**Raspberry Pi 5**

![Raspberry Pi 5](/Reports/Detailed%20Design/Operating%20System/Raspberry%20Pi%205.png)

**Teensy 4.1**

![Teensy 4.1](/Reports/Detailed%20Design/Operating%20System/Teensy%204.1.png)

### Signal Flow Chart

![ROS2 Flow Chart](/Reports/Detailed%20Design/Operating%20System/ROS2%20Flow%20Chart.png)

### Bill of Materials (BOM)

| Item | Quantity | Part Number | Description | Store Link | Unit Price ($) |
|--------------|-----------|-------------|--------------------|----------------|--------------------|
| Raspberry Pi 5 | 1 | SC1432 | Single Board Computer, 8 GB RAM | [View on DigiKey](https://www.digikey.com/en/products/detail/raspberry-pi/SC1432/21658257) | 172.72 (Currently Have) |
| Teensy 4.1 | 1 | N/A | Microcontroller Unit, ARM Cortex-M7 @ 600 MHz | [View on SparkFun](https://www.sparkfun.com/products/16771) | 31.50 |
| USB Hub | 1 | USBG-4U2ML | USB Hub 4-Port 480 Mbps | [View on DigiKey](https://www.digikey.com/en/products/detail/coolgear/USBG-4U2ML/12318669) | 111.14 (Currently Have) |

### Analysis of Design Choices

#### ROS Middleware

The Raspberry Pi 5 runs CIRCE's entire autonomy stack through the ROS 2 Jazzy middleware framework on Ubuntu 24.04 LTS. ROS 2 operates on a decentralized publish-subscribe architecture powered by DDS, where each functional component runs as an independent node that communicates by publishing and subscribing to named topics. There is no central master process. Nodes discover each other through DDS peer-to-peer discovery over the Pi's loopback interface and shared memory transport. This architecture enables CIRCE to operate autonomously in GPS-denied and RF-denied environments.

CIRCE's node graph consists of six to eight nodes, each responsible for a distinct function. This includes sensor driver nodes (`rplidar_ros` for RPLIDAR A1, `realsense2_camera` for the Intel RealSense D456), the `roverrobotics_driver` for FSESC motor control, a custom serial bridge node for Teensy 4.1 communication, and the full navigation stack (`slam_toolbox`, `robot_localization`, and `nav2`).

These nodes execute concurrently as separate processes scheduled by the Linux kernel. ROS 2 Jazzy supports both single-threaded and multi-threaded executors, allowing nodes with high callback frequency, such as the sensor drivers publishing at a rate of at least 10 Hz. The Pi 5's quad-core ARM Cortex-A76 processor at 2.4 GHz distributes this workload across four cores, and the DDS shared memory transport minimizes inter-node communication latency.

#### Potential Failures Handling

##### Unresponsive Node

For an autonomous system like CIRCE, each node should be built as Lifecycle Nodes. Unlike standard nodes that allocate resources to their constructor and start publishing immediately. Lifecycle Nodes possess a managed state machine with specific states:

- **Unconfigured**: The node is instantiated but holds no state. No hardware connections are open, and no network resources are active.
- **Inactive**: The node has allocated memory and established its parameters. It is not actively reading or publishing data to the network.
- **Active**: The node is fully operational, reading and publishing data to the network.
- **Finalized**: A state reached immediately before the node is safely destroyed to free memory.

A software watchdog monitors these nodes continuously. The watchdog uses DDS Quality of Service (QoS) policies to track system health. If a node crashes, the watchdog detects the missed deadlines from those nodes. A supervisor script can then issue a request to the ROS2 lifecycle manager to transition dead nodes back to Unconfigured, re-initialize its parameters via a configure transition, and push it back to the Active state to resume normal operation.

##### USB Disconnects

When a USB disconnects and reconnects in a Linux environment, the kernel assigns it the next available device node. The motor controller, MCU, depth camera, and LiDAR will all register as generic serial-to-USB devices (ttyACM* or ttyUSB* slots). If a disconnect happens and then reconnects, the kernel will race to reassign ttyUSB0, ttyUSB1, and ttyUSB2 based on which device boots the fastest. Binding specific hardware IDs to symlinks guarantees that `/dev/circe/motor_controller` or `/dev/circe/teensy` always points to the right hardware, regardless of the order in which the kernel registers the reconnected devices.

While udev handles the operating system's device mapping, it cannot detect if a device is locked up, dropping packets, or electrically overwhelmed. Causes of non-physical USB failures: brownouts, electromagnetic interference from the motors, buffer overflow and firmware hangs, and serial communication desync. To manage these scenarios, except for brownouts, these devices must be initialized as a lifecycle node. If a driver node detects a read/write error, it can autonomously transition itself from Active down to Unconfigured. It can then attempt to re-initialize the connection by reopening the `/dev/circe/` port and transitioning back to Active.

#### Verification and Validation Plan

To ensure the ROS2 system initializes reliably, the system needs to launch each node in a corresponding order (Base Drivers -> Sensors -> MCU -> Autonomy & Localization -> WebSocket). If an autonomy or localization node is initialized before the base drivers or sensors, they will attempt to subscribe to topics that have not yet been initialized. This can cause a crash or hang indefinitely. A Python launch script will utilize `RegisterEventHandler` and `OnProcessStart`. Where the `RegisterEventHandler` allows the system to monitor process states and the `OnProcessStart` will trigger an action when an event occurs. To verify the stability of CIRCE's OS, `ros2 doctor` is used to check the health, environment, network, and running nodes of the system for potential issues or misconfigurations.

#### Custom Python Launch Sequence

CIRCE's startup is managed by a custom Python launch file built using the ROS 2 `launch` library. Rather than launching all nodes simultaneously, the script initializes subsystems in a defined sequence. Hardware drivers first, then serial communication with the Teensy 4.1, then the full autonomy stack, to prevent nodes from attempting to subscribe to topics that have not yet been published. The pseudocode below outlines the intended launch logic:

```python
# circe_launch.py : CIRCE ROS 2 Startup Sequence (Pseudocode)
# Uses ROS 2 launch library: from launch import LaunchDescription
# and launch_ros.actions import Node

def generate_launch_description():

    # -------------------------------------------------------
    # STAGE 1: Hardware Drivers
    # Launch sensor and motor driver nodes first so that
    # all hardware interfaces are active before any
    # autonomy nodes attempt to subscribe to their topics.
    # -------------------------------------------------------

    rplidar_node        # rplidar_ros : publishes /scan
    realsense_node      # realsense2_camera : publishes /camera/depth, /imu, /camera/image_raw
    roverrobotics_node  # roverrobotics_driver : subscribes to /cmd_vel, publishes /odom

    # -------------------------------------------------------
    # STAGE 2: Serial Communication (Teensy 4.1 Bridge)
    # Wait for hardware drivers to be ready, then open the
    # Teensy's virtual COM port and begin exchanging telemetry.
    # Bridge publishes /battery_state, /cable_remaining,
    # and ultrasonic distance data received from the Teensy.
    # Pi sends cable dispense commands back to Teensy.
    # -------------------------------------------------------

    wait_for_drivers_ready()    # confirm /scan and /odom are being published

    teensy_serial_bridge_node   # custom node : opens /dev/ttyACM0 (Teensy USB CDC)
                                # publishes: /battery_state, /cable_remaining, /ultrasonic
                                # subscribes: /cable_dispense_cmd

    # -------------------------------------------------------
    # STAGE 3: Autonomy Stack
    # Launch SLAM, localization, and navigation only after
    # sensor data and serial comms are confirmed active.
    # -------------------------------------------------------

    wait_for_serial_ready()     # confirm /battery_state is being published

    slam_toolbox_node           # builds occupancy map from /scan, publishes /map
    robot_localization_node     # fuses /odom + /imu → publishes /odometry/filtered, /tf
    nav2_node                   # path planning : subscribes /map, /odometry/filtered
                                # publishes /cmd_vel to roverrobotics_driver

    # -------------------------------------------------------
    # STAGE 4: Communication Interface
    # Launch WebSocket bridge last: all telemetry topics
    # must be live before CirceSoft can connect.
    # -------------------------------------------------------

    websocket_bridge_node       # serializes telemetry into CirceBot2CirceSoft.proto
                                # relays CirceSoft2CirceBot.proto waypoints to nav2
                                # minimum publish rate: 10 Hz

    return LaunchDescription([
        rplidar_node,
        realsense_node,
        roverrobotics_node,
        teensy_serial_bridge_node,
        slam_toolbox_node,
        robot_localization_node,
        nav2_node,
        websocket_bridge_node,
    ])
```

#### Teensy 4.1: Low-Level Controller

##### Bare-Metal Firmware Over RTOS

The CIRCE conceptual design originally designated Zephyr RTOS for the Teensy 4.1 to provide deterministic preemptive scheduling across concurrent tasks. During detailed design, the scope of the Teensy's responsibilities was narrowed significantly from the original conception. The Teensy is no longer responsible for drivetrain motor control, which is handled directly by the Rover Zero 3 platform's existing FSESC motor controller interfaced through the Raspberry Pi 5 via the `roverrobotics_driver` ROS 2 package. With drivetrain control removed, the Teensy's remaining workload consists of four well-bounded tasks: stepper PWM generation, I2C BMS polling, ultrasonic sensor reads, and USB serial communication.

At 600 MHz, the Teensy 4.1's ARM Cortex-M7 processor can complete each of these operations in microseconds. Stepper pulse generation for a standard stepper driver requires toggling a GPIO pin at a fixed frequency, which is handled by a hardware timer peripheral and does not consume meaningful CPU cycles. I2C transactions to the BMS are initiated at a low polling rate, as battery state does not change fast enough to require high-frequency reads. Ultrasonic sensor reads involve triggering a pulse and measuring the echo return time, a process that takes on the order of single-digit milliseconds for nearby obstacles. USB serial transmission of a compact telemetry struct at 10 Hz is well within the bandwidth of USB Full Speed.

The combined execution time of one full loop iteration is well under the 100 ms budget imposed by the 10 Hz telemetry floor. A preemptive RTOS scheduler would add memory overhead, a device tree configuration burden, and a steeper bring-up cost with no meaningful benefit given that none of the Teensy's tasks need to preempt one another. The bare-metal approach results in a simpler, more auditable firmware codebase that is easier to debug during integration and testing.

##### USB Serial Communication to the Raspberry Pi 5

The Teensy 4.1 connects to the Raspberry Pi 5 over USB, appearing as a CDC serial device. This interface was selected for several reasons. First, it requires no additional wiring beyond a single USB cable, which simplifies physical integration inside the chassis. Second, the Raspberry Pi 5's USB host controller provides stable power to the Teensy, eliminating the need for a separate regulated supply for the microcontroller. Third, USB serial is natively supported by both the Teensyduino framework and the Linux kernel on the Pi, requiring no custom driver development. The ROS 2 serial bridge node on the Pi opens the Teensy's virtual COM port and handles the framing and parsing of telemetry packets, publishing the received values onto the `/battery_state` and `/cable_remaining` topics consumed by the rest of the autonomy stack.

##### I2C for BMS Communication

The BMS module is polled by the Teensy over I2C rather than through a direct analog voltage measurement or a dedicated SPI interface. I2C was selected because it requires only two signal lines shared across the bus, preserving GPIO availability on the Teensy for stepper control and ultrasonic sensor trigger and echo pins. Standard BMS modules designed for lithium-ion polymer battery packs commonly expose an I2C interface with registers for state of charge, cell voltages, temperature, and fault flags. Polling over I2C at a low rate is entirely sufficient given that battery state of charge changes slowly relative to the robot's operational timescales.

##### Stepper Motor Control for Cable Dispensing

The cable spool mechanism designed by the ME team uses a stepper motor for controlled cable dispensing. The Teensy generates step and direction pulses to the stepper motor driver via GPIO. Using a stepper rather than a brushed DC motor provides open-loop position control without requiring encoder feedback, which simplifies the ME team's mechanical design and the firmware required to manage it. The Teensy controls dispense rate by adjusting the step pulse frequency in response to commands received from the Raspberry Pi 5, which can modulate cable payout speed based on the robot's current velocity reported by the drivetrain odometry.

#### Resource Utilization

##### Distributed Processing via MCU

To reserve the Raspberry Pi 5 for computationally expensive tasks for autonomy and navigation, all real-time hardware interfaces are offloaded to the Teensy 4.1. The MCU runs bare-metal C++ firmware. It operates a control loop that handles stepping the cable spool motor, polling the BMS via I2C, and reading ultrasonic sensors. By delegating these tasks to an MCU, the Pi 5's OS is freed from processing hardware interrupts that could disrupt ROS2 execution threads.

##### USB Bus Management and Network Overhead

Because the LiDAR, Depth Camera, MCU, and Dual FSESC Controller all share the Pi's USB bus, managing bandwidth is critical. Rather than allowing standard ROS2 nodes to flood the internal DDS network, Quality of Service (QoS) tuning is used for efficient resource usage. While QoS is technically a software network protocol, it has a good impact regarding the USB bandwidth and CPU utilization.

### References

[1] FS, "ANSI/TIA-568.2-D," *FS.com Glossary*, [Online]. Available: https://www.fs.com/glossary/ansitia5682d-g73.html. [Accessed: Apr. 22, 2026].

[2] IEEE, "IEEE 1872.2-2021 — Standard for Autonomous Robotics (AuR) Ontology," *IEEE Standards Association*, [Online]. Available: https://standards.ieee.org/ieee/1872.2/7094/. [Accessed: Apr. 22, 2026].

[3] IEEE, "IEEE 1012-2016 — Standard for System, Software, and Hardware Verification and Validation," *The ANSI Blog*, [Online]. Available: https://blog.ansi.org/ansi/ieee-1012-2016-verification-validation-vv/. [Accessed: Apr. 22, 2026].

[4] ATIS Protection Engineers Group, "National Electric Safety Code (NESC) Update," [Online]. Available: https://peg.atis.org/wp-content/uploads/2019/03/NESC_UpdateTBowmer.pdf. [Accessed: Apr. 22, 2026].

[5] Open Robotics, "REP-2000: ROS 2 Releases and Target Platforms," *Robotics Enhancement Proposals*, [Online]. Available: https://reps.openrobotics.org/rep-2000/. [Accessed: Apr. 22, 2026].

[6] XDA Developers, "Raspberry Pi 5 vs. Jetson Nano: General Purpose or AI-Focused," *XDA Developers*, [Online]. Available: https://www.xda-developers.com/raspberry-pi-5-vs-jetson-nano/. [Accessed: Apr. 22, 2026].

[7] ThinkRobotics, "Jetson Nano vs. Raspberry Pi 5 for AI: The Ultimate Performance and Value Comparison," *ThinkRobotics*, [Online]. Available: https://thinkrobotics.com/blogs/learn/jetson-nano-vs-raspberry-pi-5-for-ai-the-ultimate-performance-and-value-comparison. [Accessed: Apr. 22, 2026].

[8] ROS, "ROS 2 Releases and Target Platforms," *ROS.org*, [Online]. Available: https://www.ros.org/reps/rep-2000.html. [Accessed: Apr. 22, 2026].

[9] PJRC, "Teensy 4.1," *PJRC.com*, [Online]. Available: https://www.pjrc.com/store/teensy41.html. [Accessed: Apr. 22, 2026].

[10] PJRC, "Teensyduino: Using the Teensy with the Arduino IDE," *PJRC.com*, [Online]. Available: https://www.pjrc.com/teensy/teensyduino.html. [Accessed: Apr. 22, 2026].

[11] ARM, "Cortex-M7 Processor," *ARM Developer*, [Online]. Available: https://developer.arm.com/Processors/Cortex-M7. [Accessed: Apr. 22, 2026].


## E. Drivetrain Subsystem

### Function of the Drivetrain Subsystem

  The drivetrain subsystem is responsible for moving CirceBot. Its main function is to take navigation data from the navigation subsystem and convert it into motor outputs that control the robot’s speed and direction. This allows the robot to travel to a specified location.

  The drivetrain also serves as the base platform for the rest of the system, supporting all other subsystems and payload during operation.

### Specifications and Constraints

- Specifications
  - CirceBot shall operate in Tennessee environments
  - CirceBot shall be able to carry 100 meters of Ethernet cable. (approximately 10 lbs.)
  - CirceBot shall carry the weight of both the payload as well as the other subsystems.
  - CirceBot shall move once receiving a new specified location that is not its current location
  - CirceBot shall stop once specified destination has been reached.
  - CirceBot shall navigate around detected obstacles.
  - CirceBot shall transmit current position, current velocity, meters of cable left, heading, battery life as a percentage, and an error code if one occurs.

### Overview of Proposed Solutions

The following device will be used as the basis for the drivetrain of the CirceBot:
- 4WD Rover Zero 3 [1]:
  - The platform has a height of 25.4 cm (10"), a width of 39 cm (15.4"), a length of 62 cm (24.4"), and a ground clearance of 7.87 cm (3.1").
  - The platform weighs 11 kg.
  - The platform has a maximum speed of 9.01 km/hr (5.6 mph).
  - The platform is driven by two 2050 KV inrunner Brush-less Motors with a max power output of 115 W/motor.
  - The platform is capable carring a max weight of 50 kg.
  - The platform is capable of climbing hills, traversing sidewalks, and traversing gravel if the ground is dry.
  - The platform has a drive time of 1 to 2 hours and an idle time of 5 hours.
  - The platform costs $4,000 before tax.
  - The microcontroller will communicate to the motors the speed and torque needed to follow the designated path.

### Interface with Other Subsystems

- Power Subsystem:
The drivetrain is powered by an LiPo battery (98Wh), which provides the required voltage and current for motor operation.  

- Navigation Subsystem:
The drivetrain receives waypoint and movement data from CirceSoft and executes the required motion to follow the planned path. 

### 3D Model of Custom Mechanical Components

Full Rover:

![Full_rover](/Reports/Detailed%20Design/Drivetrain/Robot.png) [1]

![Rover_Schematic](/Reports/Detailed%20Design/Drivetrain/Robot%202.png) [1]

Motor:

![Motor](/Reports/Detailed%20Design/Drivetrain/Motor.png) [2]

![Motor_Schematic](/Reports/Detailed%20Design/Drivetrain/Motor%202.png) [2]

Anti-spark Switch:

![Anti-spark Switch](/Reports/Detailed%20Design/Drivetrain/Anti-spark%20Switch.png)[3]

Motor Controller:

![Motor Controller](/Reports/Detailed%20Design/Drivetrain/Motor%20Controller.png)[4]

### Electrical Schematic

![Electrical_schematic](/Reports/Detailed%20Design/Drivetrain/Robot%20Diagram.png)

![Motor_Connections](/Reports/Detailed%20Design/Drivetrain/Motor%20Controller%20to%20Motor.png)

How to connect motor[2]:
   1) Three power wires need to be connected to the motor, and they often differ in colors: Phase wire A is Blue, Phase wire B is
Yellow and Phase wire C is Orange. Please note the ESC mark while connecting ESC output wires to motor power wires and
ensure connections are: A-A, B-B and C-C.
   2) If you are using a sensored ESC, please insure Hall-sensor wires are clean and undamaged; then connect them in the correct
direction to the sensor ports of the motor & the ESC respectively. Warning: In such a case, the wire sequence of the ESC and
the motor must strictly follow the rules of A-A, B-B and C-C. Do not change the wires sequence.
   3) While if the ESC is a sensorless one, then connect the motor and the ESC according to the above way may cause the motor
to rotate in the opposite direction, because definitions of phase (#A / #B / #C) are different among manufacturers, at this time
you only need to swap any of two wire connections.

### Flow Diagram

![Flow_Chart](/Reports/Detailed%20Design/Drivetrain/FlOW.png)

### Design Analysis

The drivetrain design meets the required specifications for mobility, payload capacity, and operation time. The Rover Zero 3 platform provides enough power and stability to carry the required cable and subsystems while operating in outdoor environments.

The use of brushless motors improves efficiency and reliability, which is important for continuous operation. The system is capable of responding to navigation commands, avoiding obstacles, and stopping at the correct location.

Overall, the drivetrain provides a practical and reliable solution that supports the goals of the CIRCE system without unnecessary complexity.

#### References

[1] Rover Robotics, Inc. “Rover Zero UGV - Mobile Research Robot From Rover Robotics.” Rover Robotics, Inc., roverrobotics.com/products/4wd-rover-zero-unmanned-ground-vehicle.

[2] America, Hobbywing North. “JUSTOCK 3650SD G2.1 Brushless Motor.” HOBBYWING North America, www.hobbywingdirect.com/products/justock-3650sd-g2-1-brushless-motor?srsltid=AfmBOoq0r92gtzdq2ndY9y4VhTjJVl2GHVZ_qYih_iiaVfPHbzuYj1f3&variant=14796323258483.

[3] AliExpress, “Anti Spark Switch Pro V3.0 60V 600A for Electric Skateboard,” [Online]. Available: https://www.aliexpress.us/item/3256808290308473.html. Accessed: Apr. 24, 2026.

[4] Flipsky, “Dual FSESC4.20 Electronic Speed Controller (VESC-Based),” [Online]. Available: https://flipsky.net. Accessed: Apr. 24, 2026.


# 5. Experimental Analysis

*Completed November 2026 (ECE 4971). Subsystems are presented in the same order as Section 4.*

## A. Power Subsystem

### Experiment 1: Constructing Power Subsystem

#### Purpose and Justification
The purpose of this experiment was to validate proper installation of CIRCE's power subsystem during operation by incorporating subsystems together, as well as monitoring the power system. This includes the physical robot (CirceBot), the path-planning software with a hardline communication interface (CirceSoft), and the incorporation of the Mechanical team’s cable spooling system. The power subsystem is the skeleton of CirceBot; therefore, it must supply stable and effective power to each subsystem including drivetrain and motors, SBC and MCU system, sensors, and the cable laying spooling system. Also, keeping every connection added to the robot modular, allowing the robot to be reverted to its original platform system for future projects.

The absolute critical specification from the sponsor, DEVCOM, for the power subsystem required the CirceBot to operate during deployment for a minimum of 20 minutes. Following the request, the system is designed as a derated system, focusing on significantly improved reliability and extended lifespan. Reducing stress to the system lowers the rate of insulation degradation, a possible issue of it overheating from an extended amount of time, and component failure. Designing a derated system allows for repeated performance testing, enhanced safety, less stress on budget, and system stability. Makes power not a bottleneck.

A secondary specification is signal voltage be evenly and clearly distributed between each subsystem, so that data can be recorded accurately from each electronic incorporated into CirceBot. Electrolytic and ceramic capacitors were used to aid in subsystem integration. By adding the Electrolytic capacitor right after the voltage rail, big energy changes will be absorbed by the capacitor, mitigating the effects of the brownout. Ceramic capacitors were chosen to reduce the voltage ripple caused by the converters, and they are implemented right in front of connections to each sensitive electronic on the converter rails.

Another specification that was added to the list of specifications from DEVCOM was the incorporation of an emergency E-STOP button for the robot. The previous team did not add an E-STOP to their design, so this addition was added later in the design phase of project. DEVCOM requested that the E-STOP shut off power supplied to the motor controller located within CirceBot. Keeping the power distributed to the sensitive electronics separate from the button, so data can keep being transmitted between CirceSoft and the robot. In addition, there are two separate Lipo batteries with their own BMSs powering both the motor controller for CirceBot and the sensitive electronics mounted onto the robot separately. The BMSs ensures the safety, efficiency, and longevity of the battery packs by monitoring, protecting, and balancing the four voltage cells within each battery. Also, incorporating two reverse polarity protectors for each BMS circuit to protect the electrical components throughout from incorrect power polarity.

During full system integration, several additions had to be made to the power subsystem. After closely looking at the data sheet of the relay coil used for the E-STOP circuit, the relay coil input voltage must be greater than 7.5 volts to energize. Therefore, this requires adding a buck converter with a potentiometer to tune the output converter voltage to the 7.5 threshold. The relay uses two separate circuits to function. One circuit energizes the relay, indicated with a clicking noise, powering the second circuit. The second load circuit of the relay coil allows current to flow through it. This design requires a specific boot up sequence for CirceBot, requiring the electronics circuit to be powered first followed by the motor controller circuit.

Another addition to the power subsystem design includes two signal isolators to transmit UART communication between the BMSs and the Teensy. When the power subsystem was completely installed, the sensitive electronics cycled power through the UART cables that were connected to the micro-controller causing an accidental shared ground between the BMSs and the Teensy. This effectively prevents the BMS from operating as a shunt resistor when the circuit is powered off. The ISO654x provides galvanic isolation, allowing UART signals to pass between the BMSs and the Teensy without creating a direct electrical connection between their ground references \[1\]. These isolator chips need to be powered by the same voltage that is coming from the BMS UART to the Teensy. Another buck converter is implemented to step down the power connection from the UART cables (VGPS) to 3.3 volts to connect to the isolator chips, before connecting to the Teensy 3.3 volt rail.

#### Detailed Procedure
- Set up

Place the two fully charged batteries into the battery holder for them to be wired into the BMSs that are located toward the center of the top platform of the robot. The two BMSs that are installed into CirceBot accordingly, are labeled properly for which circuit they belong to, the BMS mounted closest to the front of the robot is the one connected to the electronics circuit and the BMS mounted on the other side is connected to the motor controller circuit. The labeling of the BMSs is crucial for proper data to be collected from the robot. Each BMS has premade, labeled, connectors for easy connection from battery voltage cells to BMS voltage cells.

There are WAGO connectors labeled to the respected load from each BMS. Make sure to check the label of the WAGO matches the label of the BMS (for example, Electronics BMS connected to 5V Electronics Buck Vout). Most of the power subsystem’s wiring was installed inside the chassis of the robot, leaving only two WAGO connectors to check and verify before going forward in the procedure. If the entire robot is stripped and needs to be rewired or needs to be installed onto a different robot, the wiring diagram is listed at the end of the document to use as a reference.

Replace the top cover of the PI 5 and Teensy to the 3D printed sensitive electronic housing, make sure the connections are made from the isolator chips to the Teensy, and check connections.

- Initialize

Each BMS has an indicator button connected to them to cycle power from the batteries, through them, to the load of their circuits. Proceed to press the left button on the side of the housing to cycle power to the electronics, wait a few seconds, then press the button to its right cycling power to the motor controller and spooling system. Two red lights should illuminate from the buttons, and the PI 5 fan should be spinning, indicating the electronics circuit is powered on and operating normally and the motor controller and stepper motor drivers should be illuminating as well, indicating the motor controller circuit is operating normally as well.

- Monitor system

Press the power button on the PI 5 to cycle power, establishing communication connection between the rest of the sensitive electronics (Teensy, Lidar, and Depth Camera). View the ROS program to access the UART data recording the BMS voltage package, temperature (°C), current draw, current capacity, battery percentage, and each individual voltage cell level. This data is retrieved by exporting the ROS bag information to excel spreadsheets after CirceBot runtime.

#### Expected Results
- The two BMS lights shall turn on, indicating the power system boots up properly during its sequence.
- Pi 5 powers up correctly, Teensy should follow with a flashing LED light.
- The lidar should spin up then stop indicating it is receiving power on boot up.
- The two BMSs shall communicate the state of charge (%), battery health voltage, current draw, power draw, and battery temperature from the two batteries on ROS.

#### Actual Results
| Battery          | BMS UART connection | State of Charge | Battery pack voltage | Current draw | Power draw | Battery Temperature |
|----------------|-------------------|---------------|--------------------|------------|----------|-------------------|
| Electronics      | Successful          | 83%             | 15.81 V              | 0.8 A        | 13 W       | 25 °C               |
| Motor Controller | Successful          | 90%             | 16.33 V              | 0.32 A       | 5 W        | 23 °C               |

*Table 1 data captured from ROS Program*

#### Interpretation and Conclusion
This experiment demonstrates that the power system designed for CirceBot is functional, safe, and reliable indicated by the data gathered from the two BMSs. The subsystem is working as intended monitoring the status of its circuitry and providing power to the rest of the subsystems. Overall, this experiment was a success.

### Experiment 2: Testing Sensitive Electronics and Motor Controller Runtime

#### Purpose and Justification
The purpose of this experiment was to test the life of the battery powering the sensitive electronic circuit, as well as the battery powering the motor controller circuit. This experiment tested the runtime specification given to us from DEVCOM stating CirceBot shall operate for at least 20 minutes during deployment. This request gives a good time frame of how long it should take for the robot to traverse Tennessee terrain, laying all the 100 meters of ethernet cable behind it.

#### Detailed Procedure
- Set up/Initialize
  - Power on the two BMSs and power on the Pi 5
  - View the status of the two isolated circuits from ROS, making sure the power subsystem is stable and operating accordingly during idle.
- Test runtime
  - Assign the waypoint for CirceBot and monitor the two BMSs during operation.
  - Extract ROS bag data from the program after the test run.

#### Expected Result
- The sensitive electronics receive the power needed to carry out their task during operation.
- The motor controller circuit receives sufficient power to advance CirceBot to its targeted location, while also providing sufficient power to the stepper motors unraveling and laying the ethernet cable behind it.

#### Actual Results
| Elapsed Time (s) | Pack Voltage (V) | Temperature (°C) | Current (A) | SOC (%) |
|----------------|----------------|----------------|-----------|-------|
| 0.99             | 14.90            | 24               | -0.80       | 42      |
| 1.99             | 14.90            | 24               | -0.80       | 42      |
| 2.99             | 14.90            | 24               | -0.72       | 42      |
| 3.99             | 14.90            | 24               | -0.72       | 42      |
| 4.99             | 14.90            | 24               | -0.80       | 42      |

*Table 2: Sensitive Electronic BMS Data*

| Elapsed Time (s) | Pack Voltage (V) | Temperature (°C) | Current (A) | SOC (%) |
|----------------|----------------|----------------|-----------|-------|
| 0.99             | 15.61            | 24               | -0.24       | 75      |
| 1.99             | 15.61            | 24               | -0.16       | 75      |
| 2.99             | 15.60            | 24               | -0.24       | 75      |
| 3.99             | 15.60            | 24               | -0.32       | 75      |
| 4.99             | 15.60            | 24               | -0.32       | 75      |

*Table 3: Motor Controller BMS Data*

![Figure 1: Sensitive Electronics Current Draw vs. Time](/Reports/EA_Power_images/sensitiveEDraw.png)

*Figure 1: Sensitive Electronics Current Draw vs. Time*

![Figure 2: Motor Controller Current Draw vs. Time](/Reports/EA_Power_images/motorCDraw.png)

*Figure 2: Motor Controller Current Draw vs. Time*

- Electronics draw 0.62 ± 0.07 A, about 9.7 hr runtime, 29× the 20-minute requirement
- Motors draw 1.28 ± 0.03 A, about 4 hr runtime, 12× the 20-minute requirement

#### Interpretation and Conclusion
The tables listed above are examples of data gathered from the first five seconds of the BMSs being powered on during a runtime experiment. They were extracted from ROS bags and then converted into an excel spreadsheet. Some of the spreadsheets have hundreds of rows of data, allowing for a great approximation of the total runtime for each battery across multiple test runs. Based on the approximation collected from the data, the experiment demonstrates the derated design for the CirceBot power subsystem exceeds the 20 minute runtime. Both Figure 1 and Figure 2 show the relationship between the amount of current being discharged from the batteries over certain periods of time. Specifically Figure 2 is helpful to see the moments in time when the robot was drawing current to move and when it stopped and sat idle. Essentially using it as a cross-reference to observe if UART data is being monitored correctly from the BMSs to the Pi 5.

The experiment met the specification issued by DEVCOM and exceeded it. This allowed the team to conduct multiple experiments at a time and decreasing the downtime of taking the batteries out of CirceBot, charging them, and then putting them back. For example, each battery took a little over an hour to charge from an almost depleted state. All values were well within the specifications for the power subsystem.

#### Power success Criteria
Created a power subsystem for CirceBot that prevented any kind of damage to the robot and/or to the people around it. Kept the installment of the system modular, allowing for easy removal of the CirceBot design and reverting it back to the platform robot that the team started with. Met and exceeded the runtime specification for the subsystem, also incorporating a system to monitor the state and health of the power system. Performing preventative maintenance on the robot as the creation of CirceBot developed over the semester.

#### Results

**Fully met**

#### Future Improvements
- Wire and cable management was a repetitive issue when constructing and de-constructing CirceBot, as well as trouble shooting.
- The implementation of a PCB power system board would reduce the amount of wires taking up the limited space on the robot, and make trouble shooting easier.

![Figure 3: Updated Sensitive Electronic Circuit](/Reports/EA_Power_images/updatedSensECircuit.png)

*Figure 3: Updated Sensitive Electronic Circuit*

![Figure 4: Updated Motor Controller Circuit](/Reports/EA_Power_images/updatedMotorCCircuit.png)

*Figure 4: Updated Motor Controller Circuit*

![Figure 5: Schematic layout for isolator chips](/Reports/EA_Power_images/schemIsoChips.png)

*Figure 5: Schematic layout for isolator chips*

### References

\[1\] Pololu, “ISO6541 4-Channel Digital Isolator Carrier, 3/1, Default High, Functional Isolation,” *Pololu*, Item \#5742. \[Online\]. Available: <https://www.pololu.com/product/5742>. \[Accessed: Dec. 2, 2026\].


## B. Navigation Subsystem

### Experiment 1: Navigation Accuracy

Navigation accuracy was tested to quantify CIRCEBot’s ability to follow given waypoints. At the time of testing, CIRCEBot was undergoing final assembly and troubleshooting. While CIRCEBot was unavailable for long distance real world full system testing, simulation testing was done in the Gazebo physics simulator which interfaced with our ROS2 architecture.  This setup therefore introduces more uncertainty as there is no real-world twin to validate the simulation.

#### Procedure:

Despite testing in simulation after extensive real-world testing became unrealistic, the following procedures were followed to gather data to determine the probable error of CIRCEBot’s navigation system.

1. Start Gazebo simulation window and RVIZ window.

a. Only for simulation: Ensure the Gazebo world has a grid of white squares over the entire face with larger red squares. This grid will be used to determine CIRCEBot’s position when away from the origin.

2. Record CIRCEBot’s starting location on an (x,y) cartesian plane.

3. Send CIRCEBot a command via the terminal to travel some distance in one axis and record that distance sent.

4. Wait for CIRCEBot to stop moving and to return “Goal Status: SUCCEEDED” in the command pose terminal. 

5. Using the grid on the map, determine CIRCEBot’s new position on the (x,y) cartesian coordinate frame. Record this new position.

6. Repeat steps 2-5 ensuring CIRCEBot travels in the same axis for 5 runs.

7. Repeat steps 2-5 again with CIRCEBot travelling in the axis perpendicular to the previous axis. 

8. Repeat steps 2-5 again with commanded paths requiring travel in both axes.

#### Data:

After running 4 to 5 trials of strictly X axis, strictly Y axis and XY travel, we have the following values for error between recorded final position and commanded position.

| Strictly X axis travel (“Down range”) error        | 2.8 ± 2.4 m                                                    |
|--------------------|--------------------|
| Strictly Y axis travel (“Cross range”) error       | 12 ± 8.9 m                                                     |
| X and Y axis travel (“Down and Cross range”) error | Down Range: 5.125 ± 0.78 m<br><br>Cross Range: -2.375 ± 0.31 m |

#### Analysis:

Initial testing indicates significant errors in strictly Y axis travel. Results of this test conclude an elliptical error probable of 0.57 meters.   One observation made during testing is that the robot appears to believe it is turning more than it is in the Gazebo simulations.  Reviewing CIRCEBot’s IMU and odometry data on angular motion about the z-axis during cross range testing indicates full 90-degree rotation towards parallel with y-axis while Gazebo simulation shows the robot rotating less than 90 degrees.  This however contradicts small scale real world around the Capstone lab where CIRCEBot successfully completed multiple differential drive turn maneuvers to rotate 90 degrees. Such a discrepancy may lead towards the conclusion of the physics simulator missing key factors.

Moving forward from initial testing, more tuning of the MPPI controller critics is necessary on top of completing and clearing CIRCEBot for real world extensive testing.  Using simulation data as a starting point for tuning, the Goal critic and PathFollow critics will be the first to be tuned.  When tuning values, the starting critic value, and new critic values will be recorded before running the steps outlined in the procedures section of the experiment again.  By collecting the old and new critic values, we can gain better understanding of how critic values affect error and tune with more insight.

### Inventory
| Item                              | Last Known Location       | Condition                                       |
|--------------------|--------------------|--------------------|
| Intel Realsense D456 Depth Camera | On CIRCEBot; Capstone Lab | Like new                                        |
| RPLiDAR A1                        | On CIRCEBot; Capstone Lab | Like new                                        |
| Threaded Insert Assortment        | Capstone Lab              | Missing Inserts (Some inserts used in CIRCEBot) |
| White 1.75mm PETG Filament        | Capstone Lab              | <200g remaining                                 |
| M2.5-M5 Screw Assortment          | Capstone Lab              | Missing screws (Screws used in CIRCEBot)        |
| Ultrasonic Sensors                | On CIRCEBot; Capstone Lab | JST connectors cut off                          |
| GPS Module                        | On CIRCEBot; Capstone Lab | JST connectors cut off                          |


## C. Hardwired Communication Subsystem

### Experiment 1: Establish communication

Purpose and Justification:

The purpose of this experiment was to determine whether a connection between the Raspberry Pi 5 and a laptop was able to be established. This experiment tested whether the laptop and Raspberry Pi 5 could send and receive simulated commands and telemetry data using proto formatting. This test was run with simulated python data and actual data using ROS nodes.  Achieving a connection is essential for the Hardwired Communication subsystem, as the subsystem’s purpose is to transmit telemetry data from CirceBot and receive commands from the user with CirceSoft. This experiment verified whether CirceBot could successfully communicate to and from CirceSoft on a laptop using a WebSocket and TCP connection. This test will ensure CirceBot can run on its own with an Ethernet connection.

Detailed Procedure:

The following procedure was used during the experiment:

- Set up
    - Power on the Raspberry Pi 5 (RPi) and laptop
    - Connect the laptop and Raspberry Pi 5 using a CAT5e ethernet cable and an ethernet adapter if need be
    - Temporarily connect the Raspberry Pi 5 to a mouse, keyboard, and monitor
    - Download Ubuntu on Raspberry Pi 5 if needed
- Initialize
    - Connect the Raspberry Pi 5 and the laptop to the internet and download the files needed to run the programs on both
    - Navigate to the folder with the program on the Raspberry Pi 5 and laptop and open a terminal on each
    - Download the required objects on RPi
        - sudo apt install python3-pip
        - python3 -m venv venv && source venv/bin/activate
        - pip install “websockets>=13” protobuf
    - If objects need to be updated run this code instead
        - sudo apt update
        - sudo apt install python3-websockets
    - Ensure python3 and the required objects are downloaded on the laptop in the CirceSoft folder
    - Using the terminal, locate the IP address on the Raspberry Pi 5 and laptop
        - For the RPi run hostname -I to find the IP address
        - For the laptop navigate to settings to find IP address
    - Use ping on both RPi and Laptop to ensure ethernet is connected
    - In the event that the laptop is not able to ping the RPi try the following:
        - Set a temporary IP address for the Pi
            - `sudo ip addr add <IP address> dev eth0`
            - `sudo ip link set eth0 up`
            - `ip addr show eth0`
        - Check your firewall and check what connections have access to your laptop
        - Enable communication to/from port 8000 on laptop firewall
    - Ensure all the files needed are in their respective folders on the RPi and laptop
        - The RPi and laptop need both proto files to run
        - To test the connection, the actual robot data is needed using ROS to properly test the connection (part of the navigation and O.S. subsystems)
        - A script with fake data under the same variable names may be used as an alternative method of communication for the RPi
- Test connection
    - Once the ping is tested and the required objects are downloaded run the given code
        - For the RPi run: python circebot_comm.py
        - For the laptop terminal run: python circesoft_comm.py
    - WebSocket’s/TCP connection should establish, and the proto files should be sent

Expected Results:

Hypothesis:

- The TCP connection and WebSocket connection will be established.
- CirceBot shall send telemetry data using the proto format.
- CirceSoft shall send commands using the proto format.
- CirceBot and CirceSoft will communicate bidirectionally using the proto format over the ethernet cable connection.

Actual Results:

|Trial type|Function Tested|Result|Conclusion|
|-----------------|--------------------|-------------|--------------------|
|Python Simulation|Websocket/TCP connection established|Successful|Connection can be established and recognized by the Raspberry Pi and the laptop.|
|Python Simulation|CirceBot sends telemetry|Successful|CirceBot can send simulated data to CirceSoft.|
|Python Simulation|CirceSoft sends  commands|Successful|CirceSoft can send simulated commands to the Raspberry Pi.|
|Python Simulation|Bidirectional communication established|Successful|CirceSoft and CirceBot can send and receive data/commands simultaneously.|
|Actual ROS Data|Websocket/TCP connection established|Successful|The connection can be established and recognized by the Raspberry Pi and the laptop.|
|Actual ROS Data|CirceBot sends telemetry|Successful|CirceBot can send simulated data to CirceSoft.|
|Actual ROS Data|CirceSoft sends  commands|Successful|CirceSoft can send simulated commands to the Raspberry Pi.|
|Actual ROS Data|Bidirectional communication established|Successful|CirceSoft and CirceBot can send and receive data/commands simultaneously.|

Discussion:

This experiment demonstrates that the Raspberry Pi 5 can successfully establish an ethernet connection over the WebSocket and TCP connection. The functionality of the WebSocket’s and TCP connection worked as expected. The user is able to receive telemetry data and send commands without the use of other means. This experiment confirms that the Hardwired Communication Subsystem is working as intended. Both simulated telemetry data (using a python script) and data from the actual robot (using ROS) were tested. Both methods were successful in establishing a WebSocket/TCP connection and sending the proto files bidirectionally.

Conclusion:

The experiment met all expectations and specifications tested. The WebSocket and TCP connection was able to be established between the Raspberry Pi 5 and laptop through ethernet connection. Both simulated and actual data and commands were able to be sent and received using the proto formatting. Overall, this experiment was a success.

### Experiment 2: Communication Specifications

Purpose and Justification:

The purpose of this experiment was to determine whether a connection between the Raspberry Pi 5 (RPi) and a laptop was able to be maintained during the expected time of operation. This experiment tested whether the laptop and RPi could send and receive simulated commands and telemetry data using proto formatting for a 20-minute minimum operation time. The experiment tested the latency, packet loss, and frequency to determine whether the minimum specifications were met for the hardwired communication subsystem. The hardwired communication subsystem is expected to run at a minimum frequency of 10 Hz, maintain an average latency of less than 20 ms, and keep the packet loss under 1% of the total messages sent during the operation time. Establishing and retaining a fast, strong communication subsystem is necessary for critical missions where information needs to be sent at a constant rate. This experiment was run with actual data using the ROS nodes.

Detailed Procedure:

- Set up and test the IP address using the ping command for CirceSoft and CirceBot in the same manner as the previous experiment
- Once the ping is tested and the required items are downloaded run the given code
    - For the RPi run: python circebot_comm.py
    - For the laptop terminal run: python circesoft_comm.py
- The circesoft_comm.py will display the frequency, packet loss, RTT, and average latency
- Record data points at regular intervals manually or with an automatic program such as ping_logger.py in the terminal
- Reset and run the experiment for a minimum of 3 times for accurate data

Expected Results:

Hypothesis:

- The connection will be under the maximum allowable latency (20 ms) during the whole 20-minute operation
- The connection will be under the maximum allowable packet loss (1%) during the whole 20-minute operation
- The connection will not drop below the 10 Hz minimum frequency during the whole 20-minute operation

Actual Results:

|Trial Number|Function Tested|Statistical model or method|Sample size or duration|Average Value|Result|Conclusion|
|------------|---------------|--------------------|--------------------|-------------|----------|--------------------|
|1|Latency|Histogram and Bar Chart|20 minutes|5.21 ms|Success|The average latency measured was below the 20 ms maximum.|
|1|Packet Loss|Scatter Plot|20 minutes|0 %|Success|There was no packet loss, which is below the 1 % maximum.|
|1|Frequency|Histogram|20 minutes|19.998 Hz|Success|The average frequency was well above the 10 Hz minimum.|



![Figure 1: Box and Whisker Chart of latency](/Reports/EA_Hardwired_images/latencyBoxPlot.png)

Figure 1: Box and Whisker Chart of latency.

![Figure 2: Histogram of latency values measured](/Reports/EA_Hardwired_images/latencyHistogram.png)  
Figure 2: Histogram of latency values measured.

![Figure 3: Box and Whisker Chart of frequency measured](/Reports/EA_Hardwired_images/frequencyBoxPlot.png)  
Figure 3: Box and Whisker Chart of frequency measured.

![Figure 4: Scatter plot of measured packet loss](/Reports/EA_Hardwired_images/packetLossScatter.png)

Figure 4: Scatter plot of measured packet loss.

Discussion:

Based on the experiments run on the hardwired communication subsystem, the communication is expected to deliver stable and fast messages during the time of operation. The experiment verified that CirceBot can maintain a connection above the minimum frequency and below the maximum allowable packet loss and latency. The average latency was 5.21 ms, where the maximum latency was 14.685 ms and the minimum latency was 1.88 ms.  The standard deviation of the latency was 3.06 ms, while the median was 4.55 ms. The average frequency was 19.998 Hz, where the minimum frequency was 18 Hz and the maximum frequency was 21 Hz. The standard deviation of the frequency was 0.55 Hz, and the median of the frequency was 19.9 Hz.  There was no loss of message packets during the whole 20-minute operation. All values were well within the specifications listed for the hardwired communication subsystem.

Conclusion:

The experiment met all expectations and specifications for the hardwired communication subsystem. The data and commands are able to be sent at a fast rate while maintaining a secure connection. Each value tested was well within the specifications. Thus, CirceBot should be able to run in its expected environment (Tennessee) at its expected operation time (20 minutes).

### Hardwired Communication Success Criteria

Success Criterion: Establish and maintain a reliable and fast ethernet connection for communication between CirceBot and CirceSoft capable of transmitting telemetry data and user commands in the specified format.

Results:   Fully met

Evidence:

- The Raspberry Pi 5 can establish and send message packets in the .proto format to and from a laptop using the WebSocket/TCP connection
- The latency was under the 20 ms maximum latency as stated in the specifications
- The packet loss was under the 1% maximum as stated in the specifications
- The frequency was maintained at a rate above the minimum set in the specifications

Reason for Incomplete Success: none

### Future Improvements and Recommended Next Steps  

- Optimize the frequency and latency rates for faster communication
- Expand upon CirceSoft
    - Add advanced security features
    - Develop the CirceSoft terminal application


## D. Operating System Subsystem

**Purpose and Justification:**

The purpose of the operating system subsystem is to implement a middleware called “Robot Operating System (ROS)” that enables CIRCE’s capabilities to utilize sensor fusion which feeds to a network where it can be used to compute its behavior.  

**Setup:**

1. Install:

**a.** Install ROS2 Jazzy and Python:

```
ros-jazzy-rmw-cyclonedds-cpp \
ros-jazzy-navigation2 ros-jazzy-nav2-bringup \
ros-jazzy-slam-toolbox ros-jazzy-robot-localization \
ros-jazzy-realsense2-camera ros-jazzy-realsense2-description \
ros-jazzy-laser-filters \
ros-jazzy-xacro ros-jazzy-robot-state-publisher ros-jazzy-joint-state-publisher \
ros-jazzy-diagnostic-updater ros-jazzy-diagnostic-aggregator \
ros-jazzy-rosbag2-storage-mcap ros-jazzy-tf2-tools \
ros-jazzy-joy ros-jazzy-teleop-twist-joy ros-jazzy-teleop-twist-keyboard \
ros-jazzy-rviz-imu-plugin ros-jazzy-rqt-robot-monitor ros-jazzy-rqt-graph \
ros-jazzy-ros-gz-sim ros-jazzy-ros-gz-bridge
sudo apt install -y python3-numpy python3-scipy python3-serial python3-psutil \
python3-websockets python3-protobuf protobuf-compiler libprotobuf-dev setserial python3-pip python3-venv
```

**b.** Clone the repo:

```
git clone --recurse-submodules https://github.com/TnTech-ECE/S26_Team4_DEVCOM-CIRCE-BOT.git ~/S26_Team4_DEVCOM-CIRCE-BOT
ln -s ~/S26_Team4_DEVCOM-CIRCE-BOT/Software/circe_ws ~/circe_ws
```

**c.** Teensy 4.0 firmware (PlatformIO):

```
curl -fsSL -o /tmp/get-platformio.py https://raw.githubusercontent.com/platformio/platformio-core-installer/master/get-platformio.py
python3 /tmp/get-platformio.py
cd ~/circe_ws/src/circe_teensy && ~/.platformio/penv/bin/pio run -t upload
```

**d.** Build and add ROS environment:

*i.* Build the workspace:

```
colcon build --symlink-install
```

*ii.* Open ~/.bashrc in the terminal:

```
nano ~/.bashrc
```

*iii.* Add this at the end of the file and save:

```
source /opt/ros/jazzy/setup.bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export CYCLONEDDS_URI=file:///etc/cyclonedds/rover.xml
export ROS_DOMAIN_ID=42
source ~/circe_ws/install/setup.bash
```

2. Setup laptop:

**a.** `~/circe_ws/laptop/setup.sh`

3. Connect to Pi5 via SSH:

**a.** `ssh devcom@10.104.132.133`

**b.** Password: circe2026

4. Launch circe_bringup and RVIZ:

**a.** `cd ~/circe_ws`

**b.** On ethernet:

*i.* On pi:

```
ros2 launch circe_bringup circe_bringup.launch.py
#  wait for "CIRCE IS UP"
ip -br addr   # confirm 192.168.50.1 is on the wired port
```

*ii.* On laptop:

```
CIRCE_CABLE=1 ~/circe_ws/laptop/view_robot.sh
```

**c.** On wifi:

*i.* On pi:

```
export CYCLONEDDS_URI=file://$HOME/cyclonedds_wifi.xml
ros2 launch circe_bringup circe_bringup.launch.py
source ~/circe_ws/laptop/env.sh
export CYCLONEDDS_URI=file://$HOME/circe_ws/laptop/cyclonedds_wifi.xml
```

*ii.* On laptop:

```
rviz2 -d ~/circe_ws/src/circe_nav/rviz/nav2_view.rviz
```

**d.** The Pi5 has Tailscale SSH which allows to connect to Pi5 over a different network (go to: <https://tailscale.com/> to set up connection between laptop and pi5):

*i.* On pi:

```
CYCLONEDDS_URI=file://$HOME/circe_ws/pi/cyclonedds_tailscale.xml ros2 launch circe_bringup circe_bringup.launch.py
```

*ii.* On laptop:

```
CIRCE_TAILSCALE=1 ~/circe_ws/laptop/view_robot.sh
```

**Results & Expectations:**

### Launch

When launching circe_bringup, every node is expected to launch in a sequential order. Before the next node initialization, the current node must be verified that it has actually launched. This ensures stability across topics so that each node can subscribe or publish to topics. The launch order follows as: drivers -> sensors -> MCU -> autonomy -> WebSocket. Additionally, the bringup also includes _rosbags,_ records everything that is happening on the network. This can include topics, QoS profiles, topic rates, subscribers/publishers, etc.  

CIRCE utilizes the Raspberry Pi 5 as its single board computer. The pi5 includes a 4-core ARM-A76 CPU @2.4GHz with 8GB of RAM. The pi CPU is enough to process ROS2 for CIRCE’s task, though it still has its limitations.

To determine the stability of the launch script, the script ran ten times. Timing each launch to see how fast it can boot up CIRCE and check for any launch errors.  Each node has a timeout and a respawn=true that allows the script to relaunch the node if it fails during the bringup.

|**Run**|**Drivers**|**LiDAR**|**Camera**|**Sensors**|**EKF**|**Nav2**|**SLAM**|**Total time (s)**|
|------|----------|--------|---------|----------|-------|-------|-------|--------------|
|**1**|5.5|9.5|19.1|19.7|21.8|24.9|28.0|41.6|
|**2**|5.3|7.4|16.7|17.3|19.9|22.5|25.6|39.8|
|**3**|5.1|7.2|16.5|17.0|19.0|21.2|24.0|35.7|
|**4**|5.0|7.1|16.3|16.8|18.8|21.2|23.9|36.8|
|**5**|4.9|7.1|16.4|16.9|18.8|21.3|24.1|37.0|
|**6**|5.0|FAIL|-|-|-|-|-|failed|
|**7**|4.9|11.2|20.4|20.9|22.7|25.4|28.0|40.7|
|**8**|4.8|7.0|16.2|16.7|18.6|21.1|23.8|36.7|
|**9**|4.9|7.0|16.2|16.7|18.9|21.4|24.2|35.5|
|**10**|4.8|7.0|16.2|16.8|18.8|21.1|23.7|36.0|

Table 1: Timing of each node launch ten times.

In run #6, the LiDAR launch failed. The lidar answered its health check and the driver then started the motor and asked for a scan. The lidar replied with a code that was invalid that caused the bringup to stop. The code was likely a stale byte that was left in the buffer from the previous launch. Waiting a moment before restarting the bringup can prevent this from happening.

### Data Flow Integrity

**Purpose**

SLAM, EKF, and Nav2 require topics that stream at reasonably good rate for CIRCEBot to keep up with its autonomy This experiment checks that every sensor and Teensy data stream arrives on the Pi at its designated rate.

**Procedure**

1. Start the full stack.

2. From _rosbag,_ check each topic: rate, jitter, message age (time received minus timestamp in message)

3. Check the Teensy serial link for lost frames. The Teensy sends a heartbeat counter to the pi to check liveliness.

**Expectation**

1. Each topic streams at its configured rate.

|**Stream**|**Configured**|**Measured**|**Jitter**|**Longest gap**|**Message Age**|**Verdict**|
|---------------------|-------------|-----------------|---------|---------------|------------|--------------------|
|**Lidar /scan_raw → /scan → /scan_filtered**|10 Hz|6.35 Hz|7–11 ms|0.24 s|158 / 170 ms|Limited by the A1 itself; fails the 10 Hz design line|
|**D456 depth image**|5 Hz|5.00 Hz|9 ms|0.28 s|24 / 39 ms|OK|
|**D456 IMU (raw)**|200 Hz|199.5 Hz|2.5 ms|0.17 s|1.5 / 9 ms|OK|
|**/imu/data (fused)**|100 Hz|99.9 Hz|3.5 ms|0.17 s|2 / 11 ms|OK|
|**/imu/attitude**|10 Hz|10.0 Hz|6 ms|0.22 s|3 / 11 ms|OK|
|**Wheel odometry**|15 Hz|15.0 Hz (trial 2)|–|0.2 s (trial 2)|1 / 4 ms|OK|
|**EKF /odometry/filtered**|30 Hz|30.0 Hz|4 ms|0.18 s|10 / 21 ms|OK|
|**Terrain grid**|5 Hz|5.0 Hz|13 ms|0.29 s|12 / 26 ms|OK|
|**Teensy ultrasonic ×2**|≥10 Hz|10.5 Hz|8 ms|0.22 s|1 / 6 ms|OK|
|**Teensy spool status**|5 Hz|5.0 Hz|7 ms|0.36 s|1 / 5 ms|OK|
|**Teensy BMS ×2, GPS, heartbeat**|1 Hz|1.0 Hz|6–10 ms|≤ 1.13 s|≤ 8 ms|OK|
|**Local / global costmap**|5 / 1 Hz|3.2 / 0.62 Hz|–|0.44 / 2.15 s|–|Nav2 scheduling, not data loss|

Table 2: Topic publishing frequency.

- **RPLiDAR A1:** The driver stamps each scan with the time the revolution started, so about 155 ms of the 158 ms is the revolution itself. Actual delivery delay is a few ms.
- **Costmaps:** Publishes at about 63% of their configured rate. It’s a Nav2 timing issue that skips some cycles; every map that is sent is complete.

### QoS Configuration and Stability

Every ROS2 topic has QoS (Quality of Service) profile that sets how data is being delivered.

- **Reliability:** _Reliable_ retries lost packets for guaranteed delivery; _Best Effort_ skips retrying to send lost packets and send the next newest message.
- **Durability:** _Transient Local_ retains recent messages for late-joining subscribers; _Volatile_ only delivers messages to active subscribers.

Topics with _Reliable_ profile can send to both _Best Effort_ and _Reliable._ While _Best Effort_ can only send to another _Best Effort._ This can cause publishers and subscribers to disagree and silently drop messages. This experiment checks every connection in CIRCE matches, and that each profile behaves as intended.

**Procedure:**

1. Start the full stack.

2. Run `for t in $(ros2 topic list); do echo "=== $t"; ros2 topic info -v $t; done` to list active publishers and subscribers along with their QoS policies.

3. Check for negative control when a topic subscribes to a *Best Effort* (e.g. /imu/data) with a *Reliable* request.

```
# Should be refused: prints the "incompatible QoS ... RELIABILITY" warning, then no data
timeout 5 ros2 topic echo /imu/data --qos-reliability reliable
#  Should work: messages arrive
timeout 5 ros2 topic echo /imu/data --qos-reliability best_effort
```

4. Check if late-joiners receive data

```
# Transient local: the stored value prints immediately
ros2 topic echo --once /teensy/connected --qos-reliability reliable --qos-durability transient_local
# Volatile: nothing arrives, because the value is only sent when it changes
timeout 5 ros2 topic echo --once /teensy/connected --qos-durability volatile
```

5. Load test that sends 2,000 numbered messages at 200 Hz while the stack is running. Runs six times.

**a.** Terminal 1:

```
# Count what arrives (one CSV line per message)
ros2 topic echo /e3_load std_msgs/msg/UInt32 --csv \
  --qos-reliability reliable --qos-history keep_last --qos-depth 10 | wc -l
```

**b.** Terminal 2:

```
# Send 2,000 messages at 200 Hz with the matching profile
ros2 topic pub -r 200 -t 2000 /e3_load std_msgs/msg/UInt32 "{data: 1}" \
  --qos-reliability reliable --qos-history keep_last --qos-depth 10
```

| **Test**                                             | **Result**                                                                                                                       |
|--------------------|---------------------|
| Topics and pub/sub pairs checked                     | about 145 topics, 1,417–1,499 pairs per run                                                                                      |
| Incompatible pairs                                   | 0 in all 6 runs                                                                                                                  |
| QoS mix (216 publishers)                             | 125 reliable/volatile, 83 reliable/transient local, 8 best effort (D456 depth and IMU, /imu/data, /imu/attitude, /scan_filtered) |
| "Incompatible QoS" in bringup logs                   | 0.                                                                                                                               |
| Negative control (Reliable on best-effort /imu/data) | Refused 3/3: 1 RELIABILITY event, 0 messages. Best-effort request: about 500 messages in 5 s                                     |
| Late joiner, transient local                         | Value received 9/9 times, within 4–31 ms                                                                                         |
| Late joiner, volatile                                | 0 messages, 9/9 times                                                                                                            |


## E. Drivetrain Subsystem

### Introduction

The purpose of the drivetrain experimental analysis is to evaluate the functionality and performance of the Rover Robotics 4WD Rover Zero 3 platform selected for the CIRCE system. The drivetrain is responsible for converting navigation commands into physical movement while supporting the weight of the Ethernet cable and additional subsystems.

Experimentation focuses on motor control, wheel odometry, waypoint navigation, payload capacity, and terrain traversal. These experiments are intended to determine whether the drivetrain satisfies the specifications and constraints established in the Conceptual Design and Detailed Design reports.

The results of each experiment are compared against the original design requirements to identify limitations, verify functionality, and determine whether further modifications or testing are necessary.

### Critical Success Criteria

- The drivetrain shall respond correctly to velocity and directional commands.
- The drivetrain shall provide wheel encoder feedback to support odometry calculations.
- The drivetrain shall support integration with ROS 2.
- The drivetrain shall navigate to specified waypoints and stop upon reaching its destination.
- The drivetrain shall support the weight of the Ethernet cable and additional subsystems.
- The drivetrain shall operate on uneven outdoor terrain without becoming immobilized.

### Experiment 1: Motor Control and Drivetrain Functionality

**Purpose and Justification**

The purpose of this experiment was to verify that the drivetrain subsystem could successfully receive and execute movement commands through ROS 2. This experiment directly addresses the drivetrain design requirement to convert navigation data into motor outputs that control the robot's speed and direction.

The experiment also evaluates communication between ROS 2 and the Rover Zero motor controller. Establishing reliable motor control is necessary before implementing autonomous waypoint navigation and integrating the remaining CIRCE subsystems.

**Detailed Procedure**

**Equipment Used:**

- Rover Robotics 4WD Rover Zero
- Dual FSESC 4.20 motor controller
- Integrated brushless motors
- Integrated Hall effect encoders
- Rover battery
- USB communication cable
- Computer running Ubuntu 22.04 through WSL2
- ROS 2 Humble

**Experimental Procedure:**

1. Power on the Rover Zero and establish a USB connection between the Rover and the computer running ROS 2 Humble.
2. Launch the Rover Robotics driver to establish communication between ROS 2 and the drivetrain.
3. Publish a positive linear velocity command to the /cmd_vel topic and observe the forward movement of the Rover.
4. Publish a negative linear velocity command and observe the reverse movement of the Rover.
5. Publish angular velocity commands and observe the rotational movement of the Rover.
6. Publish a zero-velocity command to verify that the Rover stops.
7. Launch keyboard teleoperation to verify that the Rover responds to manual directional commands.
8. Monitor the /odometry/wheels topic to verify that the wheel odometry updates in response to physical movement.
9. Record whether the Rover successfully executes each movement command and identify any unexpected behavior.

**Data Collection:**

Testing was conducted indoors. The physical response of the Rover was visually observed following each movement command. Position and orientation feedback were monitored through the /odometry/wheels topic. Each tested function was evaluated on a pass/fail basis.

**Trials:**

Movement commands were tested during initial drivetrain development. However, the exact number of repetitions was not formally recorded.

**Potential Sources of Error:**

- Wheel slippage during movement and rotation.
- Communication delays between ROS 2 and the motor controller.
- Accumulated wheel odometry error.
- Subjectivity associated with visually evaluating physical movement.

**Expected Results**

The Rover is expected to successfully execute forward, reverse, rotational, and stop commands received through ROS 2. The drivetrain should also respond correctly to keyboard teleoperation commands.

Additionally, the wheel odometry data is expected to update as the Rover changes its position and orientation, demonstrating that the drivetrain provides the necessary feedback for autonomous navigation.

**Actual Results**

The Rover successfully responded to linear and angular velocity commands published through the ROS 2 /cmd_vel topic. Forward movement, reverse movement, rotational movement, and keyboard teleoperation were successfully demonstrated on the physical Rover.

Wheel odometry data was monitored through the /odometry/wheels topic. Changes in the Rover's estimated position and orientation were observed during physical movement.

**Table 1: Drivetrain Functional Testing Results**

|**Test**|**Expected Result**|**Actual Result**|**Status**|
|--------------------|--------------------|--------------------|---------|
|Forward Movement|Rover moves forward|Rover moved forward|Pass|
|Reverse Movement|Rover moves backward|Rover moved backward|Pass|
|Rotational Movement|Rover changes heading|Rover successfully rotated|Pass|
|Stop Command|Rover stops moving|Rover stopped|Pass|
|Keyboard Teleoperation|Rover responds to keyboard inputs|Rover responded correctly|Pass|
|Position Feedback|Odometry position updates|Position updated|Pass|
|Orientation Feedback|Odometry orientation updates|Orientation updated|Pass|

**Interpretation and Conclusions**

The experimental results demonstrate that the drivetrain successfully receives and executes movement commands through ROS 2. The Rover Robotics driver provides the necessary interface between the software and the physical drivetrain.

The wheel odometry feedback also provides the position and orientation information necessary for implementing autonomous waypoint navigation.

The results matched the expected functional behavior of the drivetrain. However, actual velocity, positioning accuracy, and trial counts were not formally recorded during this experiment. Therefore, the results verify drivetrain functionality rather than quantitative performance.

The drivetrain satisfies the tested movement control requirements established in the Detailed Design and provides a foundation for further autonomous navigation and subsystem integration.

### Experiment 2: Wheel Odometry and Waypoint Navigation

**Purpose and Justification**

The purpose of this experiment was to evaluate the drivetrain's ability to utilize wheel odometry feedback to autonomously navigate to specified waypoints. This experiment directly addresses the drivetrain design requirements to move toward a specified location, provide position and heading feedback, and stop upon reaching its destination.

Additionally, the experiment evaluates the drivetrain's response to a loss of odometry feedback to prevent continued autonomous movement when positioning information becomes unavailable.

Successful implementation of wheel odometry-based navigation is particularly important for the CIRCE system because the robot must be capable of operating in environments where GPS information is unavailable.

**Detailed Procedure**

**Equipment Used:**

- Rover Robotics 4WD Rover Zero
- Dual FSESC 4.20 motor controller
- Integrated brushless motors
- Integrated Hall effect encoders
- Rover battery
- USB communication cable
- Computer running Ubuntu 22.04 through WSL2
- ROS 2 Humble
- CIRCE waypoint controller
- Python and Matplotlib waypoint visualization software

**Experimental Conditions:**

|**Parameter**|**Value**|
|--------------------|--------------|
|Testing Environment|Indoors|
|Surface|Tile|
|Additional Payload|None|
|Positioning Method|Wheel Odometry|
|Commanded Linear Velocity|0.10 m/s|
|Maximum Commanded Angular Velocity|0.30 rad/s|
|Initial Waypoint Tolerance|0.15 m|
|Final Waypoint Tolerance|0.05 m|
|Random Waypoint Generation Area|3 m × 3 m|
|Number of Random Waypoints|5|
|Odometry Timeout Threshold|1.0 s|
|GPS Assistance|None|
|LiDAR Assistance|None|

**Experimental Procedure:**

1. Position the Rover on a flat indoor tile surface with sufficient space for autonomous movement.
2. Power on the Rover and establish communication with the computer running ROS 2 Humble.
3. Launch the Rover Robotics driver to enable motor control and wheel odometry feedback.
4. Launch the CIRCE waypoint controller and waypoint visualization software.
5. Verify that wheel odometry data is being received through the /odometry/wheels topic.
6. Configure a single waypoint at coordinates (0.50 m, 0.00 m) with an acceptance tolerance of 0.15 m.
7. Start the autonomous navigation mission and observe the Rover's movement toward the specified waypoint.
8. Record the final position reported by the wheel odometry and calculate the remaining distance to the target.
9. Configure four waypoints forming a 0.50 m × 0.50 m square.
10. Start the square navigation mission and observe the Rover's ability to transition between consecutive waypoints and return toward its starting position.
11. Record the final estimated position and calculate the remaining distance to the final waypoint.
12. Reduce the waypoint acceptance tolerance from 0.15 m to 0.05 m.
13. Generate five random waypoints within a 3 m × 3 m coordinate area.
14. Record the generated waypoint coordinates.
15. Start the random waypoint navigation mission and observe the Rover's ability to reach all five waypoints without manual intervention.
16. Monitor the estimated position and traveled path of the Rover using the waypoint visualization software.
17. Verify that the Rover stops upon reaching the final waypoint and that the waypoint controller reports successful mission completion.
18. Record the final estimated position and calculate the remaining distance to the final waypoint.
19. Record a video of the random waypoint navigation experiment.
20. During a separate autonomous navigation test, terminate the Rover Robotics driver to simulate a loss of odometry feedback.
21. Record the time required for the waypoint controller to detect the loss of feedback.
22. Restart the Rover Robotics driver and verify that autonomous movement does not automatically resume without a new start command.

**Data Collection:**

Position and orientation data were obtained through the /odometry/wheels topic. Position was recorded in meters, while heading information was obtained from the orientation data provided by the wheel odometry.

The waypoint visualization software was used to monitor the estimated position of the Rover relative to the specified waypoints. The software displayed the target waypoints and the estimated path traveled by the Rover throughout the navigation mission.

The ROS 2 terminal output was monitored to determine when individual waypoints were reached and when the overall navigation mission was completed.

The random waypoint experiment was also recorded on video to document the physical movement of the Rover, real-time waypoint visualization, and terminal output.

The remaining distance between the estimated Rover position and the target waypoint was calculated using the Euclidean distance equation:  

$$d = \sqrt{(x_t - x_r)^2 + (y_t - y_r)^2}$$  

Where:

- d = Remaining distance to the target waypoint (m)
- $x_t$ = Target x-coordinate (m)
- $y_t$= Target y-coordinate (m)
- $x_r$ = Estimated Rover x-coordinate (m)
- $y_r$= Estimated Rover y-coordinate (m)

The waypoint controller considers a waypoint reached when the calculated distance is within the specified acceptance tolerance.

The waypoint completion rate was calculated using the following equation:

$$\text{Completion Rate} = \frac{\text{Number of Waypoints Reached}}{\text{Total Number of Waypoints}} \times 100$$

**Trials:**

Testing was performed progressively, beginning with a single waypoint, followed by a square navigation path and a random waypoint navigation path. One recorded trial of the five-waypoint random navigation experiment was conducted.

Each navigation experiment evaluated a different level of complexity. The single-waypoint experiment evaluated basic autonomous movement, the square-path experiment evaluated consecutive waypoint transitions, and the random waypoint experiment evaluated navigation through a less predictable path with a reduced acceptance tolerance.

The number of repetitions was insufficient to establish statistical repeatability.

**Potential Sources of Error:**

- Wheel slippage on the tile surface.
- Accumulated wheel odometry error over extended distances.
- Differences between commanded and actual motor velocities.
- Communication delays between ROS 2 and the drivetrain.
- Differences between the estimated and actual physical position of the Rover.
- Rounding of waypoint coordinates displayed in the ROS 2 terminal.
- Limited number of experimental trials.
- Lack of an independent physical positioning measurement system.

**Expected Results**

The Rover is expected to autonomously navigate toward each specified waypoint using wheel odometry feedback. The waypoint controller should continuously calculate the remaining distance and heading relative to the target waypoint and generate the appropriate linear and angular velocity commands.

Upon reaching the specified acceptance tolerance, the Rover should proceed to the next waypoint. After reaching the final waypoint, the Rover should stop without requiring manual intervention.

For the single-waypoint and square-path experiments, the Rover is expected to reach each specified waypoint within an estimated distance of 0.15 m.

For the random waypoint experiment, the Rover is expected to successfully navigate through all five randomly generated waypoints using a reduced acceptance tolerance of 0.05 m. The expected waypoint completion rate is 100%.

The waypoint visualization software is expected to display the estimated position and traveled path of the Rover throughout the navigation mission.

During a loss of odometry feedback, the waypoint controller is expected to detect the interruption within approximately one second, suspend autonomous navigation, and issue a zero-velocity command. Autonomous navigation should not resume automatically when communication is restored.

**Actual Results**

The Rover successfully completed the single-waypoint, square-path, and random-waypoint navigation experiments.

**Single Waypoint Navigation:**

The Rover was commanded to navigate toward a waypoint located at (0.50 m, 0.00 m) with an acceptance tolerance of 0.15 m.

The final position reported by the wheel odometry was approximately (0.3953 m, -0.0052 m).

The remaining distance to the target waypoint was calculated as:

$$d = \sqrt{(0.50 - 0.3953)^2 + (0 - (-0.0052))^2}$$  

$$d = 0.1048\ \text{m}$$

The estimated remaining distance was approximately 10.48 cm, which was within the specified acceptance tolerance of 15 cm.

The Rover successfully completed the single-waypoint navigation experiment and stopped without requiring manual intervention.

**Square Waypoint Navigation:**

The Rover was commanded to navigate through four waypoints forming a 0.50 m × 0.50 m square.

The waypoint coordinates are provided in the following table.

|**Waypoint**|**X-Coordinate (m)**|**Y-Coordinate (m)**|**Result**|
|-----------|----------------|----------------|----------|
|1|0.50|0.00|Reached|
|2|0.50|0.50|Reached|
|3|0.00|0.50|Reached|
|4|0.00|0.00|Reached|

The Rover successfully navigated through all four waypoints. The final position reported by the wheel odometry was approximately (0.0182 m, 0.1077 m).

The remaining distance to the final waypoint was calculated as:

$$d = \sqrt{(0 - 0.0182)^2 + (0 - 0.1077)^2}$$

$$d = 0.1092\ \text{m}$$

The estimated remaining distance was approximately 10.92 cm, which was within the specified acceptance tolerance of 15 cm.

The waypoint completion rate was calculated as:

$$\text{Completion Rate} = \frac{4}{4} \times 100\% = 100\%$$

The Rover successfully transitioned between consecutive waypoints and stopped upon completing the square navigation mission.

**Random Waypoint Navigation:**

The random waypoint navigation experiment was conducted on September 28, 2026. Five random waypoints were generated within a 3 m × 3 m coordinate area. The waypoint acceptance tolerance was reduced from 0.15 m to 0.05 m to evaluate navigation using a more restrictive positioning criterion.

The following waypoint coordinates were obtained from the ROS 2 terminal output displayed in the recorded experiment.

|**Waypoint**|**X-Coordinate (m)**|**Y-Coordinate (m)**|**Result**|
|-----------|----------------|----------------|----------|
|1|0.17|1.34|Reached|
|2|2.86|1.13|Reached|
|3|1.97|2.98|Reached|
|4|0.10|1.59|Reached|
|5|1.13|3.00|Reached|

The Rover began near the origin of its odometry coordinate system and autonomously navigated through all five waypoints using wheel odometry feedback. The estimated position and traveled path of the Rover were displayed in real time using the waypoint visualization software.

Throughout the experiment, the waypoint controller generated linear and angular velocity commands based on the estimated position and orientation of the Rover relative to the current target waypoint.

The final position reported by the wheel odometry was approximately (1.1331 m, 2.9868 m).

Using the final waypoint coordinates displayed in the terminal, the estimated remaining distance to the final waypoint was calculated as:

$$d = \sqrt{(1.13 - 1.1331)^2 + (3.00 - 2.9868)^2}$$

$$d = 0.0136\ \text{m}$$

The estimated remaining distance of approximately 1.36 cm was within the specified acceptance tolerance of 5 cm. This calculated distance is approximate because the displayed target coordinates were rounded.

The ROS 2 terminal confirmed successful completion of the navigation mission by displaying the following messages:

WAYPOINT 5 REACHED!

MISSION COMPLETE - All waypoints reached!

The waypoint completion rate was calculated as:

$$\text{Completion Rate} = \frac{5}{5} \times 100\% = 100\%$$

The Rover successfully reached all five waypoints without manual intervention during the recorded mission, resulting in a waypoint completion rate of 100% for this trial. The Rover automatically transitioned between consecutive waypoints and stopped upon completing the navigation mission.

A video recording approximately 64 seconds in length documents the physical movement of the Rover, real-time waypoint visualization, wheel odometry feedback, and successful mission completion.

[Random Waypoint Navigation Experiment Video](https://www.youtube.com/watch?v=j0UbDJDEi-8)

**Odometry Loss Detection:**

During a separate autonomous navigation experiment, the Rover Robotics driver was terminated to simulate a loss of odometry feedback. The waypoint controller was configured with an odometry timeout threshold of 1.0 second.

The waypoint controller detected the loss of feedback after approximately 1.04 seconds.

The difference between the configured timeout threshold and the observed detection time was calculated as:

$$\Delta t = t_{\text{observed}} - t_{\text{threshold}}$$

$$\Delta t = 1.04 - 1.00$$

$$\Delta t = 0.04\ \text{s}$$

The observed detection time exceeded the configured timeout threshold by approximately 40 milliseconds.

The controller suspended autonomous navigation and published a zero-velocity command. The Rover stopped moving during the interruption. However, because the Rover Robotics driver had been terminated, delivery of the zero-velocity command to the physical motor controller could not be independently verified.

After the Rover Robotics driver was restarted, autonomous navigation did not automatically resume. A new start command was required before autonomous navigation could continue.

**Table 2: Waypoint Navigation Experimental Results**

|**Test**|**Expected Result**|**Actual Result**|**Status**|
|--------------------|--------------------|--------------------|---------|
|Single Waypoint Navigation|Reach specified waypoint|1 of 1 waypoints completed|Pass|
|Single Waypoint Final Position|Remaining distance within 0.15 m|0.1048 m estimated remaining distance|Pass|
|Square Waypoint Navigation|Complete all four waypoints|4 of 4 waypoints completed|Pass|
|Square Path Final Position|Remaining distance within 0.15 m|0.1092 m estimated remaining distance|Pass|
|Square Waypoint Completion Rate|100%|100%|Pass|
|Random Waypoint Navigation|Complete all five waypoints|5 of 5 waypoints completed|Pass|
|Reduced Waypoint Tolerance|Waypoints accepted within 0.05 m|All five waypoints accepted by controller|Pass|
|Random Waypoint Final Position|Remaining distance within 0.05 m|Approximately 0.0136 m estimated remaining distance|Pass|
|Random Waypoint Completion Rate|100%|100%|Pass|
|Autonomous Movement|No manual intervention|No manual intervention required|Pass|
|Destination Stop|Stop after final waypoint|Rover stopped|Pass|
|Real-Time Path Visualization|Display estimated position and traveled path|Successfully displayed|Pass|
|Odometry Loss Detection|Detect loss after approximately 1.0 s|Detected after 1.04 s|Pass|
|Communication Recovery|Prevent automatic mission resumption|Manual start command required|Pass|

**Table 3: Comparison of Navigation Experiment Results**

|**Parameter**|**Single Waypoint**|**Square Path**|**Random Waypoints**|
|--------------------|---------------|-----------|----------------|
|Total Waypoints|1|4|5|
|Waypoints Reached|1|4|5|
|Completion Rate|100%|100%|100%|
|Acceptance Tolerance (m)|0.15|0.15|0.05|
|Final Estimated Remaining Distance (m)|0.1048|0.1092|0.0136|
|Manual Intervention Required|No|No|No|
|Mission Completed|Yes|Yes|Yes|

**Interpretation and Conclusions**

The experimental results demonstrate that the drivetrain can utilize wheel odometry feedback to autonomously navigate through multiple specified waypoints without manual intervention.

The single-waypoint and square-path experiments demonstrated successful navigation within the initial acceptance tolerance of 0.15 m. The random waypoint experiment further demonstrated that the waypoint controller could complete a more complex navigation mission using a reduced acceptance tolerance of 0.05 m.

The reduction in waypoint acceptance tolerance was calculated as:

$$\text{Tolerance Reduction} = \frac{0.15 - 0.05}{0.15} \times 100\%$$

$$\text{Tolerance Reduction} = 66.67\%$$

Despite the 66.67% reduction in the allowable estimated distance from each target waypoint, the Rover successfully completed all five randomly generated waypoints without manual intervention.

The random waypoint experiment resulted in a final estimated remaining distance of approximately 0.0136 m, which was below the specified acceptance tolerance of 0.05 m. All three navigation experiments achieved a waypoint completion rate of 100%.

The recorded random waypoint experiment provides visual evidence of the Rover's autonomous movement, real-time odometry feedback, waypoint transitions, and successful mission completion. The experiment also demonstrates that basic autonomous waypoint navigation can be achieved without assistance.

The odometry loss experiment demonstrated that the waypoint controller could detect an interruption in positioning feedback and suspend autonomous navigation. The observed detection time of 1.04 seconds was approximately 40 milliseconds greater than the configured timeout threshold. Requiring a manual start command following communication recovery prevents unintended automatic mission resumption.

However, the position measurements were obtained directly from wheel odometry rather than an independent positioning system. Therefore, the calculated remaining distances represent estimated positioning errors rather than independently verified physical positioning errors. The reduced estimated remaining distance observed during the random waypoint experiment does not independently establish an improvement in physical navigation accuracy.

The drivetrain satisfies the tested functional requirements for autonomous waypoint navigation, position feedback, and destination stopping. However, further integration and experimentation are necessary to verify autonomous navigation accuracy, repeatability, and reliability under the complete CIRCE system operating conditions.

### Overall Drivetrain Conclusion

The drivetrain experimental analysis was conducted to evaluate the functionality and performance of the Rover Robotics 4WD Rover Zero platform selected for the CIRCE system. The completed experiments focused on motor control, ROS 2 integration, wheel odometry feedback, autonomous waypoint navigation, and the response to a loss of odometry feedback.

The motor control experiment demonstrated that the drivetrain successfully receives and executes linear and angular velocity commands through ROS 2. Forward movement, reverse movement, rotational movement, stopping, and keyboard teleoperation were successfully demonstrated. Wheel odometry feedback was also verified, providing the necessary position and orientation information for autonomous navigation.

The waypoint navigation experiment demonstrated that the Rover could autonomously navigate through single, square, and randomly generated waypoint configurations without manual intervention. All three navigation experiments achieved a waypoint completion rate of 100%. The random waypoint experiment demonstrated successful navigation through five randomly generated waypoints using an acceptance tolerance of 0.05 m, with a final estimated remaining distance of approximately 0.0136 m.

Additionally, the odometry loss detection experiment demonstrated that the waypoint controller could detect a loss of positioning feedback after approximately 1.04 seconds, suspend autonomous navigation, and prevent automatic mission resumption following communication recovery.

### Summary of Drivetrain Design Requirement Verification

Although the completed experiments demonstrated successful drivetrain functionality, several limitations remain. Testing was conducted indoors on a tile surface without additional payload. Furthermore, positioning measurements were obtained using wheel odometry rather than an independent positioning system. Consequently, the actual physical positioning accuracy and long-term reliability of the drivetrain have not yet been established.

Additional experimentation is necessary to evaluate payload capacity, outdoor terrain traversal, operational endurance, positioning accuracy, and integration with the remaining CIRCE subsystems.

Based on the currently available experimental results, the Rover Zero platform remains a suitable candidate for the CIRCE drivetrain subsystem. The completed experiments demonstrate that the drivetrain satisfies several of the original functional design requirements. However, complete verification of the drivetrain subsystem cannot be established until the remaining experimental requirements have been evaluated.


## F. Final Component Inventory

Final inventory sheet, physical count of November 29, 2026.

| Item | Quantity | Last Known Location | Last Known Condition | Date Updated | Notes |
|------------------|----|--------------|--------------|----------|--------------|
| Banana Plug to Assortment adapters | 1 | Conard Murray's lab | Like new | 12/09/2026 | Returned to Conard Murray's lab on 12/09/2026 |
| CAT 5e Ethernet Cable - 103.2 m | 1 | Capstone Lab | Both ends terminated | 11/29/2026 |  |
| Cat 5e Ethernet Cable - 3.0 m | 1 | Capstone Lab | Both ends terminated | 11/29/2026 |  |
| CAT 5e Ethernet Cable - 9.37 m | 1 | Capstone Lab | One end terminated | 11/29/2026 |  |
| CAT 5e Ethernet Cable Box | 1 | Capstone Lab | <1000ft remaining; Unterminated | 11/29/2026 |  |
| D456 Intel Realsense Depth Camera | 1 | CIRCEBot | Like new | 11/29/2026 |  |
| Ethernet Crimping Kit (WEETOTUNG YS-52QY-IR7P) | 1 | Capstone Lab -- Tool Chest | Like new | 11/29/2026 | Kit includes the crimp tool, sheath cutting/stripping tool, RJ45 connectors and strain-relief covers, and cable tester. The crimp tool and stripper were counted on 11/29; the connectors and covers are listed separately below; the cable tester was not recorded in the count. |
| Rover Zero 3 Blue Front Plate | 1 | Capstone Lab -- Black pelican style box | Like new; Missing attachment screws | 11/29/2026 |  |
| Rover Zero 3 Li ion Battery Pack 14V 7Ah | 1 | Capstone Lab -- Black pelican style box | Like new; Wago style connectors | 11/29/2026 |  |
| Roverrobotics Rover Zero 3 Chassis | 1 | CIRCEBot | Reversable modifications made | 11/29/2026 |  |
| RPi 5 | 1 | CIRCEBot | Like new | 11/29/2026 |  |
| RPLiDAR A1 | 1 | CIRCEBot | Like new | 11/29/2026 |  |
| Teensy 4.0 | 1 | CIRCEBot | Scratched to power off GPIO pins | 11/29/2026 |  |
| Emergency E-Stop | 1 | Capstone Lab | Like new | 11/29/2026 |  |
| Emergency E-Stop | 1 | CIRCEBot | Like new | 11/29/2026 |  |
| 1mF 35V Electrolytic Capacitor | 4 | Capstone Lab | Like new | 11/29/2026 |  |
| JKBMS Smart Active Balance BMS ("Chinese BMS") | 2 | CIRCEBot | Like new | 11/29/2026 |  |
| Inline Fuse Holder 15A/16AWG | 7 | Capstone Lab | Like new | 11/29/2026 |  |
| Memory Card MicroSD 64GB | 1 | CIRCEBot | Like new | 11/29/2026 |  |
| SBC 2.4 GHz 4 Core 8GB RAM | 1 | CIRCEBot | Like new | 11/29/2026 |  |
| Ethernet strain relief and connector pack (from the crimping kit) | 1 | Capstone Lab | Missing parts used on CIRCEBot | 11/29/2026 |  |
| Teensy 4.0 breakout board | 1 | CIRCEBot | Like new | 11/29/2026 |  |
| 1.25 mm pitch 4 pin cable | 1 | CIRCEBot | Like new | 11/29/2026 |  |
| USB-A to USB-C 1m cable | 1 | CIRCEBot | Like new | 11/29/2026 |  |
| USB 2.0 500V Voltage Isolators | 2 | CIRCEBot | Soldered Pins; Like new | 11/29/2026 |  |
| 1000V Standard Diode 1A Axial | 4 | Capstone Lab | Like new | 11/29/2026 |  |
| 1000V Standard Diode 1A Axial | 1 | CIRCEBot | Soldered | 11/29/2026 |  |
| 1A Auto Fuse 32 VDC | 7 | Capstone Lab | Like new | 11/29/2026 |  |
| DC to DC Buck Converter 3.3V | 2 |  |  |  |  |
| 4A Auto Fuse 32 VDC | 7 | Capstone Lab(6) and CIRCEBot(1) | Like new | 11/29/2026 |  |
| Relay Automotive SPDT 40A 12V | 2 | Capstone Lab(1) and CIRCEBot(1) | Soldered Pins; Like new | 11/29/2026 |  |
| 250mA Glass Fuse 250VAC 5X20MM | 7 | Capstone Lab(4) and CIRCEBot(3) | Like new | 11/29/2026 |  |
| Ethernet to USB adapter | 1 | Capstone Lab | Like new | 11/29/2026 |  |
| Rotatable Ethernet Extender | 2 | Capstone Lab(1) and CIRCEBot(1) | Like new | 11/29/2026 |  |
| GPS Module | 1 | CIRCEBot | Like new | 11/29/2026 |  |
| Waterproof Ultrasonic Sensor | 2 | CIRCEBot | Like new | 11/29/2026 |  |
| Wheel Encoder Kit | 2 | Capstone Lab(1) and MISSING | Untouched | 11/29/2026 |  |

# 6. Lessons Learned

**Confirm requirements with the client early, in writing.** DEVCOM's specification sheet listed 200 yards of cable while the robot was meant to run 100 m, and the E-STOP scope (motor circuit only, electronics left powered) came from a DEVCOM request partway through the design. Both were settled in meetings. Writing each answer down at the time would have kept the later documents from carrying the old numbers.

**Record design switches as they happen.** The Detailed Design called for a Teensy 4.1 polling the BMS over I2C; once parts were ordered and integration began, the team switched to a Teensy 4.0 and JK BMS boards that talk over UART. The code followed each switch immediately. Logging each switch in a short interface table at the time made the final revision record (Section 1.3) straightforward to assemble and would make it easier for the next team to follow.

**Size the architecture to the workload.** Zephyr RTOS made sense when the Teensy was expected to run the drivetrain. Once the Rover Zero's own motor controller took that job, a bare-metal loop was simpler to write, debug, and hand off. Revisiting the decision when the scope changed saved bring-up time.

**Integration finds what bench tests miss.** A shared ground through the BMS UART cables, the relay coil's 7.5 V threshold, the boot order between the two power circuits, and a stale LiDAR byte that stopped one launch all appeared only when the subsystems were assembled together. Leaving room in the schedule for integration problems, not just integration, matters.

**Simulation is not validation.** The Gazebo model under-rotated on turns while the physical rover completed 90-degree turns in the lab. Simulation was useful for setting up Nav2 and starting MPPI tuning, but navigation accuracy has to be measured on the real robot.

**Design experiments for the claim being made.** Several results rest on one trial or on the robot's own odometry. Planning the number of trials and an independent measurement method before testing begins makes the results defensible and the remaining work clear.

**Treat the ME/EE interface as a contract.** DEVCOM had flagged cross-team communication as a historical failure point. Shared models, motor specifications, and mounting plans exchanged in regular meetings with the ME team kept the spool integration moving; a written interface definition kept current through fabrication would have reduced the remaining back-and-forth.

**Plan for maintenance as well as assembly.** Wire management was a recurring problem when building, rebuilding, and troubleshooting the robot. Labeled connectors, WAGO terminals, and a modular layout helped, and a power distribution PCB would help further.

**Expect parts to disappear between semesters.** Many power components priced in Capstone I were no longer sold when the team ordered in Capstone II, so the power subsystem had to re-source them. Buying a spare of each part raised the power budget from about $366 to $550 but kept testing moving when parts failed.

**Check the base platform first.** The Rover Zero 3 arrived with a manufacturing issue that had to be fixed before any integration could start. Inspecting borrowed or inherited hardware at the start of the semester protects the schedule.

**Starting from scratch can be the faster path.** The CirceSoft code from the previous cycle was built around a simulation, not a physical robot. CirceSoft was redesigned completely from scratch without using any of the previous team's code. Starting over allowed more creativity and produced a design that fit the project specifications better than adapting the old one would have.

**Ask for help early.** No one on the team was an expert in everything. What one person did not know, a teammate, advisor, or the ME team often did, and asking early saved time.

**Test sensors in the conditions they will see.** The LiDAR turned out to be sensitive to direct sunlight, which only showed up outdoors and came too late to fix within the budget and schedule.

**Size software to the computer you have.** The default MPPI settings loaded the Raspberry Pi heavily; reducing the sample batch size kept the autonomy stack within the Pi's CPU budget.

**Record every test, including the informal ones.** The outdoor drive across Tennessee terrain went well, but no usable data was captured, so it cannot be counted as a verified result.

**Keep one source of truth for the software.** A single repository holding the launch files, udev rules, configuration, and a running status log let several people work on the same Raspberry Pi without losing track of its state.

## Team Reflections

These reflections were presented at the final presentation on December 3, 2026.

- **Sharif Zahra:** Persistence and patience is a vital skill for engineers.
- **Summer Morris:** Engineers would not exist if all problems had a clear solution. It is ok to not be an expert in everything.
- **Nick Romsdal:** Engineering is realizing your mistakes from 3 months ago, every 3 months. Engineers never stop learning.
- **Brady Harkleroad:** Failure is not absolute, especially in this field, it takes many failures before reaching a goal.
- **Daniel Davis:** Keep a record of every test. You can't learn from a failure you didn't write down.
- **Gerardo Ramirez:** Communication is everything, especially when it comes to a cross-departmental project like this.
- **Best practices:** Talk across teams early and often; DEVCOM warned that EE–ME communication broke down in earlier cycles, and it was our biggest schedule risk too. Consider how much another group's work affects a project; the old CirceSoft was designed around a simulation and not an actual robot, so designing a new CirceSoft was more beneficial for CirceBot.

# 7. Future Work

1. **Run the complete mission.** Deploy the full 100 m of cable with the ME spool on outdoor Tennessee terrain, in both GPS-enabled and GPS-denied modes, for at least 20 minutes, and check every specification in Section 2.IV in the same run, including cable tension (25 lbf maximum), bend radius, and reel replacement in under 2 minutes without tools.
2. **Finish navigation tuning and test on hardware.** Tune the MPPI Goal and PathFollow critics using the before/after procedure in Section 5.B, find the cause of the simulated under-rotation, and measure real-world waypoint accuracy against an independent ground truth such as surveyed markers.
3. **Address the LiDAR rate and sunlight sensitivity.** The RPLiDAR A1 delivered 6.35 Hz against a 10 Hz design line and was affected by direct sunlight outdoors. Evaluate a faster LiDAR or show that the navigation stack meets its requirements at the A1's rate, and relocate the LiDAR behind the depth camera or add a sunshade so it is shielded from direct sun without limiting the depth camera's vertical field of view. Rearranging the components on the rover so the LiDAR sits in constant shadow may also improve LiDAR performance outdoors. Also look into the Nav2 costmap update rates.
4. **Quantify drivetrain performance outdoors.** The fully loaded robot has driven about 98 m indoors and traversed Tennessee terrain outdoors, but the outdoor run produced no usable data. Repeat the outdoor tests with logging, independent position measurement, and multiple trials, and measure endurance on uneven terrain.
5. **Repeat the communication tests.** Run at least three 20-minute trials, including one over the full deployed cable while the robot is moving. Test each subsystem and the whole system many times so issues are found early.
6. **Improve communication stability.** Latency occasionally spikes briefly during operation; find the cause and reduce these spikes.
7. **Further develop CirceSoft.** Improve the CirceSoft operator terminal for ease of use and appearance, and add the proposed security features.
8. **Add safety features.** Add software and hardware safety features to better protect users and the robot's hardware.
9. **Build a power distribution PCB.** Replace the hand-wired harness to save space and simplify troubleshooting, carrying over the isolator and relay changes from Section 5.A.
10. **Reduce CPU usage on the Raspberry Pi.** Profile the 26 ROS nodes and the MPPI controller to free headroom for perception and navigation.

# 8. Statement of Contributions

| Member | Subsystem | Report contributions |
|--------------|------------------------|------------------------------------------------|
| Gerardo Ramirez | Project lead | Compiled the final report; Sections 1, 6, and 7; assisted Daniel Davis with outdoor drivetrain testing; assisted Nick Romsdal with the component inventory |
| Sharif Zahra | Operating system | Sections regarding the operating system |
| Nick Romsdal | Navigation | Sections regarding navigation; component inventory |
| Summer Morris | Hardwired communication | Sections regarding hardwired communication |
| Brady Harkleroad | Power | Sections regarding power |
| Daniel Davis | Drivetrain | Sections regarding the drivetrain |
