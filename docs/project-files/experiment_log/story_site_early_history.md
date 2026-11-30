# Early history facts for the interactive story site (Sep to Nov 2026)

Source: btp/README.md, decisions.md, worklog.md, scope.md, coordinator memory. For the story site brief (29 Nov 2026).

1. Start (Sep 2026). B.Tech final-year robotics project at IIT Patna under Dr. Atul Thakur. Assets: a Kobuki
   base (old SLAM code lost, decided to rebuild fresh), an older simulation (not reused). Goal: two arms on the
   Kobuki that together lift one object from the floor. The guide wanted it run as research: every decision backed by
   a calculation, a paper or an experiment. Guide's questions: base payload, link lengths/reach, motors and weight,
   motor placement, is 4 DOF enough.
2. Literature review: 32 sources, 16 robots (e.g. Toyota HSR supports a 4-DOF arm).
3. Design loop 1 (30 Sep, Python + MuJoCo + calculations, no hardware):
   - payload 0.5 kg object; Kobuki rated 5 kg (planned 4 kg); tip-over limit 1.40 kg with real equipment; grip slip 1.1 kg
   - links 0.12 m upper / 0.14 m forearm (sweep of 5,000 designs), ~0.40 kg per arm, 20x20x1.5 mm aluminium tube
   - Feetech STS3250 at yaw and shoulder, STS3215 at elbow and wrist; motors at the joints
   - 4 DOF per arm = yaw, shoulder pitch, elbow pitch, wrist roll + rubber pads (no gripper); side squeeze grasp,
     100% success in the tolerance study vs 53-65% for gripper layouts
   - servos need their own 12 V supply; base must stop within +-5 cm / +-12 deg -> camera-guided final approach
4. 2 to 5 Oct: reviewed the teammate's (Dev Vrath Tewatia) 7-DOF ROS 2/Gazebo repo (two 7-DOF arms, grippers +
   suction, stands objects upright). Decision D15 (5 Oct): follow the teammate's 7-DOF approach; the 4-DOF study
   becomes background.
5. 6 to 9 Oct: joint B.Tech report (IITP template), midterm deck, panel on 9 Oct. Honest notes: suction in Gazebo
   is a rigid weld, 84.8 N is a calculation.
6. 24 Nov guide meeting, new plan: test whether 6-DOF arms with shared information can replace 7-DOF; two new
   tasks (open a bottle cap, open a desk drawer); size motors (lab has NEMA23); 3D-printed cycloidal gear; study
   base-mounted actuators. Constraint: no spending.
7. 24 Nov: coordinator + coding-agent setup (specs written by Claude, code and sims by Hermes on AWS); 25 Nov the
   whole workspace moved to Jayanth's PC (AWS deleted).
8. 25 Nov 03:37 IST: Jayanth drops the stand-up/reorient task; goal = 6-DOF in the cap and drawer workspaces.
   Then the experiment loop EXP-A to EXP-I (24-29 Nov), see EXPERIMENT_LOG.md.
