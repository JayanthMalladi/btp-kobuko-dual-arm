# Figures for the BTP report and where to get them

This list covers 17 figures. Figure numbers match the current report. Save each one as a PNG named after its number (for example `fig_2_1.png`) and send the files to Jayanth.

## Setup (once)
Each section folder is its own colcon workspace:
```
cd navigate-7dof
colcon build --symlink-install
source install/setup.bash
sudo apt install ros-jazzy-rqt-graph ros-jazzy-rqt-image-view liburdfdom-tools graphviz
pip install pylint matplotlib     # pylint provides pyreverse
```
Start the full simulation with `ros2 launch navigate_gazebo navigate.launch.py`. Add `autostart:=false` if you want the robot to stay still while you take pictures.

## A. Screenshots from Gazebo or RViz (8 figures)
Use the OS screenshot key and hide the side panels so the 3D view fills the window.

| Fig | What it should show | How to get it |
|---|---|---|
| 1.1 | The whole room seen from above, with the robot at the centre and the bottle, can and box in place | navigate launch with `autostart:=false`. Move the Gazebo camera to look straight down. |
| 2.1 | The robot from the side: base, mast, LiDAR, both cameras, and one arm reaching forward | Same launch, camera level with the robot, side on. Take it during a run, while the arm is reaching. |
| 2.3 | Both hands holding one object partway through the flip, tilted at about 60° | `ros2 launch reorient_gazebo reorient.launch.py` in `reorient-7dof`. Screenshot during the flip. |
| 2.6 | Close-up of one hand closed on the bottle, showing the pads and the curled tips | Same reorient run, zoomed in on the hand at grasp. Turn on Gazebo's transparent or wireframe view so the cups show. |
| 2.7 | What each camera sees | Run `ros2 run rqt_image_view rqt_image_view`. Capture the `/camera` image (mast camera, across the room) and the `/workspace_cam` image (close in). Put the two images side by side as (a) and (b). |
| 2.8 | The LiDAR scan with the room walls showing as lines | Run `rviz2`. Set the fixed frame to `odom`, add a LaserScan display on `/scan` and a RobotModel display. Screenshot it. |
| 2.9 | The node and topic diagram | While the sim is running, run `ros2 run rqt_graph rqt_graph`. Choose "Nodes/Topics (active)" and hide debug nodes, then use the save button to export the image. |
| 2.2 | The joint chain of one arm | `xacro src/navigate_description/urdf/robot.urdf.xacro > robot.urdf`, then `urdf_to_graphviz robot.urdf`. This writes a PDF of the link and joint tree. Crop it to one arm. |

## B. Generated from the code (1 figure)
| Fig | What it should show | How to get it |
|---|---|---|
| 2.10 | The class diagram of the task code | `pyreverse -o png -p navigate src/navigate_behavior/navigate_behavior`. This writes `classes_navigate.png`. |

## C. Plots from our scripts (4 figures)
Run `python3.12 mass_budget_7dof.py` from the repo root and plot the numbers it prints with matplotlib. Use one simple bar chart per figure.

| Fig | What it should show | Data |
|---|---|---|
| 3.1 | Out of 40 flip poses, how many each arm type can solve: 7 joints, 6 joints, 5 joints, 4 joints | Re-run the DOF test. Note that `test_flip.py` line 1231 still uses the 6-DOF joint numbering and gives the wrong result on the 7-DOF arm. The report's numbers are 40 / 4 / 0 for 6, 5 and 4 joints. |
| 3.2 | Mass on the base while holding the 0.50 kg box, with lines at 5 kg (rated) and 4 kg (carpet) | The "MASS INVENTORY" section of the output |
| 3.3 | Torque needed at each joint compared with the motor's continuous rating | The "JOINT TORQUE" section |
| 3.4 | Centre of mass position for each pose, with lines at the 140 mm and 115 mm front edges | The "CENTRE OF MASS AND TIPPING" section |

## D. Concept sketches to draw in draw.io (5 figures)
No tool produces these. They are simple boxes and lines.

| Fig | What to draw |
|---|---|
| 2.4 | IK in three steps: find the wrist centre, then shoulder and elbow by the cosine rule, then the wrist angles |
| 2.5 | The elbow circle: a 6-joint arm can only reach its top and bottom points, while the 7th joint can reach any point (angle ψ) |
| 2.11 | A 2×2 grid of the four test sections: rows "told / sees the objects", columns "fixed / driving base" |
| 2.12 | Three stacked layers of testing: offline tests, then the harness, then Gazebo |
| 2.7 (labels) | If the camera images alone don't show the blind stretch, add a small strip showing the far-camera range, the blind gap and the near-camera range |

When you send the files, say which section and run each screenshot came from. The captions will then match the images.
