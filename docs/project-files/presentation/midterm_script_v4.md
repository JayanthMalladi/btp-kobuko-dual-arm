# Midterm Presentation Script

**Deck:** midterm_deck_v4.html (14 slides). Press **N** in the deck to see each slide's lines on screen.
**Time:** 7 minutes. About 800 spoken words, which is a little over 6 minutes at a calm pace.
**Speakers:** **J** = Sree Jayanth Malladi, **D** = Dev Vrath Tewatia.
**Split:** Jayanth presents slides 1 to 5 and 9 to 14; Dev presents slides 6 to 8. Slide 13 (references) is not spoken.

| Slide | Title | Speaker | Time |
|---|---|---|---|
| 1 | Title | J | 0:00 – 0:15 |
| 2 | Contributions | J | 0:15 – 0:35 |
| 3 | Outline | J | 0:35 – 0:45 |
| 4 | Introduction and Problem Statement | J | 0:45 – 1:15 |
| 5 | Literature Review and Motivation | J | 1:15 – 2:00 |
| 6 | First Design Study: Why 4 DOF Was Not Enough | D | 2:00 – 2:50 |
| 7 | Design Experiment: How Many Joints? | D | 2:50 – 3:40 |
| 8 | Proposed Design | D | 3:40 – 4:30 |
| 9 | Verification Methodology | J | 4:30 – 5:10 |
| 10 | Results and Discussion | J | 5:10 – 6:15 |
| 11 | Remaining Work | J | 6:15 – 7:00 |
| 12 | Acknowledgement | J | 7:00 – 7:10 |
| 13–14 | References, Thank You | J | questions |

---

## Slide 1. Title (J)

> Good morning. We are Jayanth and Dev, working under Dr. Atul Thakur. Our project is a two-armed robot on a small mobile base that finds fallen household objects and stands them back up. In the next seven minutes we will show how we arrived at the design, and the evidence behind each choice.

## Slide 2. Contributions (J)

> Briefly, who did what. I worked on the problem definition and the literature review, the verification method, the results and the mass, torque and tipping budget, and I wrote the report. Dev led the joint-count experiment and the seven-joint arm and hand design. The first four-joint study and the design decisions were joint work. I will present the background, Dev will take you through the design, and I will come back for verification and results.

## Slide 3. Outline (J)

> The talk has four parts: the background, how we arrived at the design, how we evaluated it, and what remains.

## Slide 4. Introduction and Problem Statement (J)

*Point at the room figure, then at the robot.*

> The problem is simple to state. Objects like bottles and cans fall over. We want a robot that finds them, lifts each one with two hands, rotates it ninety degrees while holding it, and places it upright. The hard constraint is the base. We use a Kobuki, a cheap teaching platform rated for only five kilograms. So the real question is: can a useful two-armed task fit inside that limit, and if not, exactly which limit breaks?

## Slide 5. Literature Review and Motivation (J)

*Point at the Research Gap box at the end.*

> We began with a review of thirty-two sources. Four findings shaped the design. First, holding one object in two hands is the most tightly coupled bimanual task, and squeezing between the arms is a documented failure. Second, the arm built for a Kobuki-class base carries at most a quarter of a kilogram; anything heavier sits on bases ten times heavier. Third, tipping is the limit to check first. Fourth, mapping alone positions a robot to about ten centimetres, but grasping needs millimetres, so a close-range camera is required. No system we found combined two-armed reorientation with a base this small, and that is our gap.

*Hand over: "Dev will now show how we arrived at the design."*

## Slide 6. First Design Study: Why 4 DOF Was Not Enough (D)

*Point at the equation, then at the last row of the table.*

> Our first design used four joints per arm, sized for lifting a box from the floor, and it fit the base easily. When the task became standing objects upright, the hand had to turn with the object. That is this equation. The team's first Gazebo arm had four joints, and it gripped angled objects crooked and never finished the flip. So the number of joints had to come from the motion, not be assumed.


## Slide 7. Design Experiment: How Many Joints? (D)

*Point at the bar chart, then at the elbow circle.*

> We turned that argument into a test. We took forty flip poses and asked which arms could solve them. Six joints solve all forty. Five solve four. Four solve none. The missing wrist angles are not small either, up to a hundred and sixty degrees, so this is not a marginal result. Six joints then had a new problem: the hand hit its own forearm. A seventh joint, a shoulder roll, lets the elbow swing around this circle. Together with a slimmer forearm, that turned a twenty-millimetre collision into positive clearance and gave us a fully two-handed flip.

## Slide 8. Proposed Design (D)

*Point at the two-hand flip picture, then at the hand close-up.*

> Here is the final robot. Each arm has seven joints and a spherical wrist, so inverse kinematics is solved in closed form, which is fast enough to check every waypoint offline. The hands use curling fingertips and suction cups. By calculation, suction gives about eighty-five newtons against a four-newton bottle. The literature warned about arms squeezing each other, so one hand grips firmly and the other only supports. In Gazebo that cut the force on the wrist from nineteen and a half newtons to eight.

*Hand over: "Jayanth will now explain how we verified it."*

## Slide 9. Verification Methodology (J)

*Point at the three layers, then at the four sections.*

> We verified in three layers. Two hundred and one offline checks test the geometry at every waypoint in seconds. A headless harness runs the real control code against a simulated robot. Only then do we run Gazebo with full physics. Every run ends in a numeric pass or fail, scored by a separate node that reads the true object positions from the simulator, not a visual impression. We built the task up in four sections, from a fixed-base pick-and-place to the full navigation task.

## Slide 10. Results and Discussion (J)

*Point at the Navigate row of the table, then at the 5.05 kg bar and the shoulder bar.*

> Our answer first: shoulder torque and loaded full reach are the limits that break. In Gazebo, in one run per section, the full robot does the complete job. In the navigation run it scanned the room, found the two fallen objects, drove to each and stood them up to within half a degree. The LiDAR wall fit corrected the wheel odometry, and the robot parked within about a centimetre, with a simulated sensor in a known room. Gazebo's masses are not realistic yet, so we checked the design against the base by calculation. With the heaviest object it is right at the payload rating, and the shoulder needs more torque than our continuous limit for that motor. Throughout the stand-up it stays stable. Only at full reach with the box would it tip, so we need a reach limit. These are exactly the limits our problem statement asked us to find.


## Slide 11. Remaining Work (J)

> What remains is clear because every gap comes from a number we calculated or measured. Objects sometimes end up a few centimetres from where we want them after release, so placement is next. The shoulder needs a counterbalance spring and the arms need their own battery. The caster position in our model must match the real Kobuki, together with a reach limit for loaded arms and a braking limit for hard stops. Then we will repeat the runs to give success rates, and move towards hardware, using servos from the lab and 3D-printed links.

## Slide 12. Acknowledgement (J)

> We thank Dr. Atul Thakur for his guidance, and in particular for asking that every design decision be backed by a calculation, the literature or an experiment, and the department for its support.

*Click past the references to the Thank You slide.*

## Slide 14. Thank You (J)

> Thank you. We are happy to take questions.

---

## Likely questions and short answers

| Question | Answer |
|---|---|
| Why not use one arm? | Turning a rigid object needs its orientation controlled at both ends. With only one hand, the 70° to 90° part of the flip failed in the 6-DOF stage. |
| Isn't six joints the textbook minimum? | Six joints solved all 40 flip poses, but the hand hit its own forearm (−19.6 mm). The seventh joint plus a slimmer forearm fixed it (+2.0 mm), and IK stays closed-form [37]. |
| How realistic is the simulation? | Not fully. The link masses in the model are 5 to 10 times too light, and the report states this as a limitation. The torque and tipping figures come from the budget calculation, not from Gazebo dynamics. |
| Is the Kobuki strong enough? | Only just: 5.05 kg against a 5 kg rating, and the shoulder needs a spring. That is the main finding, not a hidden problem. |
| Where does 3.53 N·m come from? | One third of the XM540's 10.6 N·m stall torque. The datasheet gives stall only, so the continuous limit is our assumption. |
| Your literature says SLAM gives 7–22 cm. How do you get a centimetre? | We don't run SLAM. We fit the walls of a room whose layout is known, with a noise-free simulated LiDAR. Real accuracy will be worse, which is why the camera does the final approach. |
| How is suction simulated? | It isn't. Gazebo attaches the object rigidly to the holding palm; the sim tests the motion, and the 84.8 N hold is a calculation. |
| How many runs? | One per section so far. Repeated, randomised runs are next. |
| Why 20 mm, 400 and 0.003 in the planner? | 20 mm and 3 mm are chosen margins; 400 and 0.003 were tuned in simulation until measured overlaps went away. |
| What happens when it brakes? | Planned stops are gentle. Hard stops can rock the base onto its front caster; a deceleration limit is on our list. |
| Why 1/3 and 2/3 in the table? | Every object stood upright. The failures were in final position: round objects rolled on the shelf, and the can was set down away from its original spot. Placement is the next task. |
| Did your 4-DOF arm fail the flip? | Our MuJoCo 4-DOF arm was built to lift a box and never tested on flipping. The team's first Gazebo arm had 4 joints; it could only tilt its hand in one vertical plane, so objects at −37° and +42° were gripped diagonally. The 0/40 count comes from the joint test on slide 7. |
| What did each of you do? | Point to slide 2: Jayanth did the problem, literature, verification, results and budget, and the report; Dev did the joint-count experiment and the 7-DOF arm and hand; the 4-DOF study was joint. |

## Delivery tips
- Practise with a timer. If you run over, shorten slide 9, not the results.
- Look at the panel, not the screen; the pointing cues above say where to look.
- Say the numbers slowly: 40 out of 40, minus 19.6 millimetres, 5.05 kilograms.
