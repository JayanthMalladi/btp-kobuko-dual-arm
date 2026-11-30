# Literature review tracker

Status values: Unverified (from memory, may be wrong), Found (exists, not read), Read, Extracted.
Nothing here may be cited until it is at least Found.

## Search plan
- Sources: Google Scholar, IEEE Xplore, arXiv cs.RO, Robotics and Autonomous Systems.
- Keywords: bimanual manipulation; dual-arm robot; dual-arm mobile manipulator; low-cost robot arm; 4-DOF manipulator; mobile manipulator tip-over stability; cable-driven / remote actuation arm; cooperative dual-arm object lifting; floor object picking mobile robot.
- Target: 25 to 40 papers with real numbers.

## Papers

Checked 2026-09-30: "Found" = exists at the link (abstract or spec page opened); "Read" = full text opened.

| # | Paper / source | Why relevant | Status |
| --- | --- | --- | --- |
| 1 | Smith, Karayiannidis, Nalpantidis, et al., "Dual arm manipulation: A survey", Robotics and Autonomous Systems, 2012 ([ScienceDirect](https://www.sciencedirect.com/science/article/abs/pii/S092188901200108X), [free PDF](https://www.diva-portal.org/smash/get/diva2:544032/FULLTEXT02.pdf)) | Survey for the review's intro; cooperative (both arms on one object) manipulation | Found |
| 2 | Krebs & Asfour, "A Bimanual Manipulation Taxonomy", IEEE RA-L, 2022, doi 10.1109/LRA.2022.3196158 ([ResearchGate](https://www.researchgate.net/publication/364083731_A_Bimanual_Manipulation_Taxonomy)) | Vocabulary to classify our task (symmetric, tightly coupled lift) | Found |
| 3 | Fu, Zhao, Finn, "Mobile ALOHA: Learning Bimanual Mobile Manipulation with Low-Cost Whole-Body Teleoperation", 2024 ([arXiv 2401.02117](https://arxiv.org/abs/2401.02117)) | Dual arms on a mobile base: closest match to ours | Read (hardware section) |
| 4 | Zhao, Kumar, Levine, Finn, ALOHA, "Learning Fine-Grained Bimanual Manipulation with Low-Cost Hardware", RSS 2023 ([arXiv 2304.13705](https://arxiv.org/abs/2304.13705)) | Low-cost dual arms | Read (hardware section) |
| 5 | Gealy et al., "Quasi-Direct Drive for Low-Cost Compliant Robotic Manipulation" (Blue arm), ICRA 2019 ([arXiv 1904.03815](https://arxiv.org/abs/1904.03815)) | Low-cost actuator design | Found |
| 6 | Barrett WAM product page ([barrett.com/wam](https://barrett.com/wam), [robotsguide](https://robotsguide.com/robots/wam)) | Phase 5: cable drive, motors in the shoulder | Found (spec page) |
| 7 | Yoshikawa, "Manipulability of Robotic Mechanisms", IJRR 4(2), 1985 ([SAGE](https://journals.sagepub.com/doi/10.1177/027836498500400201)) | Manipulability metric for Phase 6 | Found |
| 8 | Papadopoulos & Rey, "A new measure of tipover stability margin for mobile manipulators" (force-angle measure), ICRA 1996 ([ResearchGate](https://www.researchgate.net/publication/3631758_New_measure_of_tipover_stability_margin_for_mobile_manipulators)) | Standard tip-over criterion for Phase 2 | Found |
| 9 | Li, Wu, Sun, Song, "Online Dynamic Tip-Over Analysis for a Wheeled Mobile Dual-Arm Robot with an Improved Tip-Over Moment Stability Criterion", Journal of Robotics, 2021 ([ResearchGate](https://www.researchgate.net/publication/353198245)) | Tip-over for a DUAL-ARM wheeled robot; method to copy for E2.3 | Found |
| 10 | "Moment-Height Tip-Over Measure for Stability Analysis of Mobile Robotic Systems" ([ResearchGate](https://www.researchgate.net/publication/224685594)) | Alternative tip-over measure | Found |
| 11 | "On the dynamic tip-over stability of wheeled mobile manipulators" ([ResearchGate](https://www.researchgate.net/publication/234809780)) | Dynamic (moving) tip-over | Found |
| 12 | Kobuki specifications ([Kobuki docs](https://iclebo-kobuki.readthedocs.io/en/latest/specifications.html)) and Kobuki User Guide v1.0.6 ([PDF](http://file.ncnynl.com/ros/Kobuki-UserGuide.pdf)) | Phase 2 inputs | Read |
| 13 | "Real-World Cooperative Bimanual Dexterous Grasp of Large Objects from Single-View Observations", 2026 ([arXiv 2608.10383](https://arxiv.org/html/2608.10383v1)) | Cooperative two-arm lift by squeezing from both sides | Read (results) |
| 14 | "Learning Dual-Arm Coordination for Grasping Large Flat Objects", 2025 ([arXiv 2504.03500](https://arxiv.org/abs/2504.03500)) | Two-arm grasp of objects too big for one hand (RL, Isaac Gym to real) | Found (abstract; no numbers) |
| 15 | Curated list: awesome-bimanual-manipulation ([GitHub](https://github.com/Skylark0924/awesome-bimanual-manipulation)) | Source of more papers | Found |
| 16 | Fu, Zhao, Finn et al. ALOHA 2, 2024 ([arXiv 2405.02292](https://arxiv.org/abs/2405.02292)) | Improved low-cost bimanual hardware | Found |
| 17 | Kemp et al., "The Design of Stretch: A Compact, Lightweight Mobile Manipulator for Indoor Human Environments", ICRA 2022 ([arXiv 2109.10892](https://arxiv.org/abs/2109.10892)) | Light mobile manipulator; how payload scales with base mass, width and reach | Read |
| 18 | Yamamoto et al., "Human Support Robot as Research Platform of Domestic Mobile Manipulator", RoboCup 2019 ([PDF](https://2019.robocup.org/downloads/program/YamamotoEtAl2019.pdf)) | A 4-DOF arm on a mobile base that picks from the floor | Read |
| 19 | Trossen LoCoBot specifications ([docs](https://docs.trossenrobotics.com/interbotix_xslocobots_docs/specifications.html)) | Arms on a Kobuki base: the closest hardware match | Read |
| 20 | ROBOTIS OpenMANIPULATOR-X specification ([e-Manual](https://emanual.robotis.com/docs/en/platform/openmanipulator_x/specification/)) | 4-DOF + gripper arm, servo-driven | Read |
| 21 | TheRobotStudio SO-ARM100 / SO-101 ([GitHub](https://github.com/TheRobotStudio/SO-ARM100), [spec page](https://www.roboticscenter.ai/hardware/so-101)) | Low-cost arm built from the same Feetech STS3215 servos we chose | Read |
| 22 | XLeRobot, dual-arm mobile home robot ([GitHub](https://github.com/Vector-Wangel/XLeRobot)) | Two SO-101 arms on a small differential base, about $660 | Read (README) |
| 23 | Wu et al., TidyBot++, CoRL 2024 ([arXiv 2412.10447](https://arxiv.org/abs/2412.10447), [site](https://tidybot2.github.io)) | Open mobile base for arms; odometry drift numbers | Read (site) |
| 24 | PAL Robotics TIAGo datasheet ([PDF](https://pal-robotics.com/wp-content/uploads/2024/04/Datasheet-TIAGo.pdf)) | Commercial mobile manipulator, 0 to 2 arms | Read |
| 25 | "Industrial Dual-Arm Box Handling via Online Inertial Estimation and Convex Wrench Optimization", 2026 ([arXiv 2605.22021](https://arxiv.org/html/2605.22021)) | Two arms hold a box by friction pads on opposite faces: the same grasp as ours | Read (method, results) |
| 26 | Lin, Church, Yang, Li, Lloyd, Zhang, Lepora, "Bi-Touch", RA-L 2023 ([arXiv 2307.06423](https://arxiv.org/abs/2307.06423)) | Dual-arm tactile pushing and reorienting; notes unwanted squeezing | Found |
| 27 | Kim, "Design of Low Inertia Manipulator with High Stiffness and Strength using Tension Amplifying Mechanisms" (LIMS), IROS 2015 ([PDF](https://www.cs.cmu.edu/~cga/c/0749.pdf)) | Phase 5: motors moved to the shoulder with tendons | Read |
| 28 | ABB YuMi IRB 14000 ([RoboDK](https://robodk.com/robot/ABB/YuMi-IRB-14000-Dual-Arm)) and Baxter ([UMD](https://facilities.robotics.umd.edu/rml/equipment/baxter.html)) | Commercial dual-arm payload-per-arm reference points | Read (spec pages) |
| 29 | Thakur, Schmid, Krovi, "Benchmarking the Localization Accuracy of 2D SLAM Algorithms on Mobile Robotic Platforms", 2020 ([PDF](https://par.nsf.gov/servlets/purl/10215454)) | How close SLAM alone gets a small base to a goal | Read |
| 30 | Meng et al., "Aim My Robot: Precision Local Navigation to Any Object", 2024 ([arXiv 2411.14770](https://arxiv.org/html/2411.14770v1)) | Camera-based final approach to an object | Read |
| 31 | Abbas, Aslam, Berns, Muhammad, "Analysis and Improvements in AprilTag Based State Estimation", Sensors 2019 ([MDPI](https://www.mdpi.com/1424-8220/19/24/5480)) | Fiducial-marker accuracy for a final approach | Read |
| 32 | Engineering ToolBox friction table ([link](https://www.engineeringtoolbox.com/friction-coefficients-d_778.html)) | Rubber on cardboard friction range | Read |

## Verified facts (usable as backing)

| Fact | Value | Source |
| --- | --- | --- |
| Kobuki rated payload | 5 kg hard floor, 4 kg carpet | Kobuki docs, User Guide |
| Kobuki max speed | 0.70 m/s translation, 180 deg/s rotation | Kobuki docs |
| Kobuki battery | Li-ion 14.8 V, 2200 mAh (small) or 4400 mAh (large) | Kobuki docs |
| Kobuki power outputs | 12 V/5 A (labelled "arm power supply" in the User Guide), 12 V/1.5 A, 5 V/1 A, 19 V/2 A | User Guide |
| Kobuki climbing | thresholds and rugs up to 12 mm | Kobuki docs |
| Mobile ALOHA arms | ViperX 300, 750 g payload per arm, 1.5 kg bimanual | arXiv 2401.02117 |
| Mobile ALOHA stability | 14 kg battery mounted low "serves as a balancing weight to avoid tipping over"; base payload 100 kg, total 75 kg | arXiv 2401.02117 |
| Blue arm | 7 DOF, 2 kg payload, under $5000, 4 mm repeatability | arXiv 1904.03815 |
| Kobuki mass, size | 2.35 kg (small battery), diameter 351.5 mm, height 124.8 mm | [kobuki.yujinrobot.com/about2](http://kobuki.yujinrobot.com/about2/) |
| Kobuki contact points | wheels at y=+-0.115 m, casters at x=+0.115 and -0.135 m, wheel radius 0.035 m | [kobuki_description URDF](https://github.com/yujinrobot/kobuki_description/blob/master/urdf/kobuki.urdf.xacro) |
| Dynamixel continuous torque | "Continuous Torque = Stall Torque * 0.20" | [ROBOTIS torque ratings](https://www.robotis.us/robotis-blog/torque-ratings/) |
| Dynamixel XL430-W250 | 57.2 g, stall 1.5 N*m @12 V | [e-Manual](https://emanual.robotis.com/docs/en/dxl/x/xl430-w250/) |
| Dynamixel XM430-W350 | 82 g, stall 4.1 N*m @12 V | [e-Manual](https://emanual.robotis.com/docs/en/dxl/x/xm430-w350/) |
| Dynamixel XM540-W270 | 165 g, stall 10.6 N*m @12 V | [e-Manual](https://emanual.robotis.com/docs/en/dxl/x/xm540-w270/) |
| Feetech ST3215 (12 V) | stall 30 kg*cm (2.94 N*m), rated 10 kg*cm (0.98 N*m); mass 55 g | [datasheet](https://download.kamami.pl/p1203183-17bcda86-6ebc-4dc5-b704-7e06e8de6af9.pdf), [servodatabase](https://servodatabase.com/servo/feetech/sts3215) |
| Feetech STS3215 bench test | backlash 0.87 deg, repeatability +-0.3 mm at 10 cm, held 1.5 kg at 10 cm for 10 min (+15 C) | [Robonine test](https://robonine.com/testing-of-feetech-sts3215-servomotor-backlash-repeatability-and-torque/) |
| Feetech STS3250 (12 V) | 74.5 g, stall 50 kg*cm (4.9 N*m), rated 16 kg*cm (1.57 N*m), stall current 4.2 A | [Feetech](https://www.feetechrc.com/en/562636.html) |
| TowerPro MG996R | 55 g, ~1.08 N*m @6 V, no position feedback | [servodatabase](https://servodatabase.com/servo/towerpro/mg996r) |
| Nav2 goal tolerance defaults | xy 0.25 m, yaw 0.25 rad | [Nav2 docs](https://docs.nav2.org/configuration/packages/nav2_controller-plugins/simple_goal_checker.html) |
| Rubber friction (single value) | mu_s = 0.84 (one inclined-plane measurement; weak source) | [Physics Factbook](https://hypertextbook.com/facts/2005/rubber.shtml) |
| Rubber on cardboard friction | static 0.5 to 0.8 (clean, dry) | [Engineering ToolBox](https://www.engineeringtoolbox.com/friction-coefficients-d_778.html) |
| Feetech servo current | STS3250-12V: no-load 0.28 A, stall 4.2 A. STS3215-12V: no-load 0.18 A, stall 2.7 A | [Feetech STS3250](https://www.feetechrc.com/en/562636.html), [Feetech STS3215](https://www.feetechrc.com/525603.html) |
| Equipment masses | RealSense D435 72 g; RPLIDAR C1 110 g; Raspberry Pi 5 about 46 to 50 g; Jetson Orin Nano devkit 174 g | [Intel forum](https://community.intel.com/t5/Items-with-no-label/D435-D415-weight/td-p/499902), [Slamtec](https://www.slamtec.com/en/c1/spec), [ghacks](https://www.ghacks.net/2023/09/28/raspberry-pi-5-specs-price-and-more/), [NVIDIA forum](https://forums.developer.nvidia.com/t/jetson-orin-nano-devkit-weight/302055) |
| SLAM-only localisation error (TurtleBot3) | 6.9 to 22.5 cm average, depending on algorithm and path | paper 29 |
| Camera-based approach to an object | real kitchen: 2.0 to 8.7 cm and 0.1 to 0.9 degrees | paper 30 |
| AprilTag pose error | about 1.0 cm mean (x); up to 4.4 cm at 70 cm range; 16 cm when the camera is off-centre | paper 31 |
| TidyBot++ odometry drift | under 1 cm per metre and under 1 degree per turn | paper 23 |
| Two-arm friction box hold | pads with mu 0.4, 7 x 10 cm contact; 1.7 to 2.2 kg box held without slip | paper 25 |

## Early observations
- The Kobuki maker labels its 12 V/5 A output an "arm power supply", so a small arm powered from the base is an intended use (60 W available on that port).
- Mobile ALOHA solved tipping with a heavy low battery as counterweight. Our base's whole payload is 5 kg, so a counterweight costs payload budget directly; this trade-off is worth an explicit calculation in Phase 2.
- Paper 9 is a dual-arm wheeled tip-over analysis; its workspace-sampling method maps directly onto experiment E2.3.

## Extraction table (one row per robot/paper once read)

| Robot / paper | Base + payload | DOF per arm | Link lengths / reach | Arm mass / arm payload | Motor type | Motor placement | Task + success | Cost |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| Mobile ALOHA (2024) | AgileX Tracer, 100 kg payload | 7 incl. gripper (ViperX 300; 14 arm DOF for two arms) | reach 100 cm from base, 65-200 cm height | payload 750 g per arm | Dynamixel-based (ViperX) - verify | at joints | household tasks, see paper | $32,000 total |
| ALOHA (2023) | fixed table | 6 + gripper (ViperX 300 follower) | reach 750 mm | payload 750 g per arm | Dynamixel | at joints | 6 fine tasks, 80 to 90% success | under $20k for the full rig |
| LoCoBot PX100 (Trossen) | Kobuki or Create 3; whole robot 7.72 kg (base alone 6.95 kg) | 4 incl. wrist, + gripper | reach 300 mm | payload 50 g | Dynamixel XL430 / XM430 | at joints | research platform | not recorded |
| LoCoBot WX200 / WX250 6DOF | same bases; 9.45 / 11.25 kg total | 5 / 6, + gripper | reach 550 / 750 mm | payload 200 / 250 g | Dynamixel | at joints | research platform | not recorded |
| OpenMANIPULATOR-X | none (table) | 4 + gripper | reach 380 mm | 0.70 kg arm, 500 g payload, repeatability under 0.2 mm | Dynamixel XM430-W350 | at joints | education | not recorded |
| SO-101 / SO-ARM100 | none (table) | 5 + gripper (6 servos) | reach about 500 mm | payload about 500 g | Feetech STS3215 (same as our elbow and wrist) | at joints | LeRobot imitation learning | about $122 per follower arm |
| XLeRobot | small differential base, laptop or Pi on board | 2 x SO-101 | as SO-101 | as SO-101 | Feetech STS3215 | at joints | household tasks | from $660 |
| Stretch RE1 (2022) | own base, 23 kg, 34 cm wide | 1 telescoping arm (lift + extend + wrist) | long telescoping reach | 3.46 kg at full reach (their test) | brushless in base | 3 of 4 actuators and the batteries in the base | home assistance | about $20k |
| Toyota HSR (2019) | own base, 37 kg, under 50 cm wide | 4 + torso lift + gripper | arm 600 mm; grasps from floor to 725 mm | 1.2 kg at full extension | not recorded | at joints | picks 43 object classes from floor to desk; uses base motion instead of extra arm DOF | not sold |
| TIAGo | own base, 70 kg, 54 cm diameter | 7 per arm, 0 to 2 arms | reach 87 cm | 3 kg | not recorded | at joints | service robotics | not recorded |
| Dual-arm box handling (2026, paper 25) | fixed | 7 (Kinova) | not recorded | box 1.7 to 2.2 kg held by pads, mu 0.4 | Kinova actuators | at joints | slip-free carrying with both centre-of-mass layouts tested | not recorded |
| Cooperative bimanual grasp (2026, paper 13) | Unitree H1-2 humanoid | 7 + 6-DOF hands | not recorded | not recorded | not recorded | at joints | large objects squeezed from both sides; 61.9% success overall, boxes 47 to 67% | not recorded |
| LIMS (2015, paper 27) | fixed | 7 | not recorded | moving part 3.37 kg; peak elbow torque 48.8 N*m | tendon drives | 4 elbow and wrist motors moved to the shoulder | high-speed manipulation | not recorded |
| Barrett WAM | fixed | 4 or 7 | not recorded | payload up to about 6 to 8 kg (upgraded) | brushless + cable drives | motors in the shoulder, cables to joints | research | not recorded |
| YuMi / Baxter | fixed | 7 per arm | 559 mm / 1210 mm | 0.5 kg / 2.2 kg per arm | industrial / series elastic | at joints | industry | not recorded |

## What the literature says about our questions (synthesis)
- **Small base, small payload.** Every arm that sits on a Kobuki-class base (LoCoBot) carries 50 to 250 g per arm. Payloads over 1 kg come from bases of 23 kg and more (Stretch, HSR, TIAGo). Stretch's authors state that payload grows with base mass and width and shrinks with reach. Our 0.5 kg object shared by two arms (0.25 kg each) is at the high end for a 2.35 kg base, and our tip-over calculation agrees.
- **Four arm joints can be enough on a mobile base.** HSR uses a 4-DOF arm and picks objects from the floor by moving its base instead of adding arm joints. This supports our 4-motor answer when the base handles coarse positioning.
- **Squeezing a box between two pads is an established grasp.** Paper 25 holds 1.7 to 2.2 kg boxes with friction pads (mu 0.4) on opposite faces. Paper 13 squeezes large objects from both sides, and Bi-Touch reports that uncontrolled squeezing is a real failure mode. This supports our pad-squeeze design and says the squeeze force should be limited, not maximised.
- **Moving motors to the shoulder pays off on big, fast arms.** LIMS and the WAM do it to cut moving inertia for speed and safety. At our scale our own calculation (E5) found only a 4% gain, and small hobby arms (SO-101, OpenMANIPULATOR-X, LoCoBot) all keep motors at the joints.
- **Feetech STS3215 is a proven choice.** SO-101 and XLeRobot use it, and an independent bench test measured 0.87 degree backlash and held 1.5 kg at 10 cm.
- **Navigation accuracy.** SLAM alone gets a small robot within about 7 to 22 cm, too loose for our ±5 cm need. Camera-based final approaches reach 2 to 9 cm and under 1 degree, and AprilTags about 1 cm at close range.
