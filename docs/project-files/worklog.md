# Work log (newest first)


## 2026-10-06 (Gazebo 7-DOF runs)
- Dev ran pick-place, perceive and navigate 7-DOF in Gazebo (logs: report/gazebo_logs/). A: task complete, verify 1/3 (bottle/can rolled 42/46 mm on shelf). C: 3/3 upright. D (first navigate run ever): can+box stood up, verify 2/3 (can 93 mm from start, tol 30). Reorient-7dof not in the logs.
- Report updated: new Table 3.2, localisation numbers from Gazebo, cost now 'budget to be decided, lab servos + 3D printed links', chapter 4 renamed 'Conclusions and Remaining Work', removed the 'not run in Gazebo' limitation.

## 2026-10-06 (generated figures)
- Replaced Fig 2.10 (pyreverse class diagram) and Figs 3.1-3.4 (matplotlib from mass_budget_7dof.py output and a 7-DOF-index re-run of the DOF test: 40/4/0) in the report. Scripts in report/generated_figures/. Concept sketches as draw.io files in report/drawio/. Dev to capture 8 sim screenshots (report/figure_sources.md).

## 2026-10-06 (report revision 3)
- Per Jayanth: removed refs [43]/[44] and caption source notes (log citations back to [33]); kept the [29] author fix. Headings now "1 Introduction" (no "Chapter"). Teammate: Dev Vrath Tewatia, 2301ME16. Only the report was changed, not the guide or handoff.
- Contributions are not split per person in the report. AI-figure policy question goes to Dr. Thakur.

## 2026-10-06 (report revision 2)
- Report rewritten as a joint team report; supervisor set to Dr. Atul Thakur; certificate, declaration and acknowledgements name both students.
- Figures audited against the repo code: fixed the room map (scan point at room centre, object positions from navigate.sdf), hand (cups in the pad faces, 22 mm tip), topic labels, shared modules (choreography.py). Captions now cite their source.
- Added refs [43] earlier 4-DOF study and [44] development log; corrected ref [29] authors.
- Overlap with the public repo docs: 1.6% (7-word shingles). Not checked against internet sources.
- Study guide and handoff PDF updated with the same fixes.
- **Next:** teammate name and roll number for the title page.

## 2026-10-05 (handoff doc)
- Jayanth asked for problem / solution / blockers / backing as a chat answer, then as a proper handoff PDF: handoff/BTP_Handoff_2026-10-05.pdf (4 pages; source handoff.html, render with pdf.js via Playwright).

## 2026-10-05 (verification plan)
- Jayanth asked for an implementation plan to get the design verified. Wrote verification_plan.md: setup, reproduce offline checks, fix caster/mass-budget/link masses, make checks fail-able, safety limits, Gazebo runs (navigate first ever), 20 random layouts, spring/battery sizing, evidence pack.

## 2026-10-05 (B.Tech project report)
- Wrote the B.Tech project report on the 7-DOF design in the IITP template format, modelled on Jayanth's internship report: report/BTP_Report_Sree_Jayanth_Malladi.docx (38 pages; PDF preview alongside). 4 chapters, 17 figures, 15 tables, 42 references, glossary and how-to-run appendix.
- Placeholders highlighted in yellow: supervisor name, teammate name. The report credits the teammate with the code and lists Jayanth's own contributions (4-DOF study, comparison, repo re-verification, caster finding) in section 1.6.
- New calculation in it (not re-simulated): with the real Kobuki front caster at 0.115 m, tipping margins become +23 mm at stand-up and -22 mm at full loaded extension; braking limit at stand-up 1.32 m/s^2 (was 2.73).
- Rebuild: report/run.sh (docx-js build.js, then pages.py fills the contents page numbers from the rendered PDF). Needs LibreOffice Writer (installed with apt in this session) and pypdfium2.

## 2026-10-05 (going with the teammate's approach)
- Jayanth chose the teammate's 7-DOF approach (D15, supersedes D14). Our 4-DOF loop is now background; its hardware checks (real caster geometry, payload, power) feed the new direction.
- Built a 17-chapter visual study guide of the repo: https://claude.ai/artifact/AqczkWR2Avu9RiwEkpVURW (source guide/standup_guide.html). Covers mission, body, kinematics, 7-joint arm, hands, the 9-step stand-up (interactive), cameras, wall localisation, ROS 2 architecture, sections, testing, mass/torque/tipping budget, open items, how to run, glossary, quiz.
- **Next:** Jayanth studies the guide; a natural first task is correcting the Kobuki caster position in the repo and re-running mass_budget_7dof.py.

## 2026-10-02 (ours vs the teammate's design)
- Jayanth said the repo is his more experienced teammate's live project, and he leans towards it. Wrote a structured comparison (Claude Doc): https://claude.ai/code/artifact/c9cfce61-5446-4168-8167-4a9131c5c29b
- Weighted score: merged (our arm + his ROS 2 software) 4.40, ours 3.95, teammate's 2.70. Deciding question for the guide: is standing objects upright required? If yes, 4 DOF cannot do it and his 7-DOF direction wins, but the arm must be slimmed to fit the Kobuki.
- D14 (reference only) is now open again pending that answer.

## 2026-10-02 (reviewed the GitHub repo)
- Read JayanthMalladi/btp-kobuko-dual-arm (commit d3ba899): the earlier 7-DOF stand-objects-upright project, ROS 2 Jazzy + Gazebo. All four 7-DOF offline suites pass under Python 3.12 (77/56/26/42 checks).
- It conflicts with our 4-DOF floor-box design in task, DOF, motors and mass. Found its Kobuki casters at +-0.15 m vs the real +0.115/-0.135, so its forward tip margins are ~25 mm optimistic. Full write-up: repo_review.md.
- Jayanth chose: repo is reference only (D14). Our 4-DOF design stands; reuse navigate-7dof / perceive-7dof ideas in the SLAM + camera-approach phase.

## 2026-10-01 (separate literature and experiments decks)
- Built two more decks for the guide, split from the professor deck. Reference numbers [1]-[35] are the same in all three decks.
- Literature review deck (26 slides): https://claude.ai/artifact/CeuEheZvHCXVjctqafQRuo. Covers the questions, the search method, the 16 robots, stability, Kobuki, actuators, servos, DOF, navigation, friction, synthesis, gaps, limits, references. Papers read only as abstract are labelled.
- Design experiments deck (30 slides): https://claude.ai/artifact/DtgRjoH8bc8CAXVguioJD3. One setup and one result slide per experiment (E2.3, E3.1, E4, E5.1, E6.1, E7.2, E8.1-E8.3), plus model, validation against MuJoCo, decisions, limits, next steps, how to reproduce.
- Builder scripts copied to deck/ (decklib.py, lit_build.py, exp_build.py). Decks are private until shared from the page's Share menu.
- Wrote a teammate onboarding doc (Claude Doc): https://claude.ai/code/artifact/d59387d5-4d62-4abe-a494-623f968c4219
- **Next:** unchanged: guide's OK on D5 (wrist roll instead of gripper), then the SLAM rebuild in simulation.

## 2026-09-30 (professor deck)
- Built the design-review slide deck (32 slides): https://claude.ai/artifact/6E93n4ScWpht73rFiHSLt9 . Every slide footer cites numbered references; 35 references tagged P (paper), D (datasheet/official), W (test/handbook/forum), plus S (our simulation) and E (estimate).
- Generator script: deck/build_slides.py (edit and re-run to regenerate slide files).
- Re-verified Stretch (23 kg, 34 cm, 3.46 kg worst-case payload at 0.693 m reach) and LoCoBot specs at source. Fixed Bi-Touch first author (Lin et al.).

## 2026-09-30 (closing the open items)
- Literature: 32 sources, extraction table of 16 robots, and a synthesis in literature.md.
- E8.1 friction: published rubber-cardboard 0.5-0.8; design holds with SF 1.5 across it; minimum 0.34 with no margin. MuJoCo lifts 0.5 kg even at 0.25.
- E8.2 power: 8 servos draw an estimated 4.0-5.8 A holding and up to 6.3 A lifting. The Kobuki 12 V / 5 A port is too small; use a separate 12 V supply (new D12).
- E8.3 equipment from real parts: 0.75 kg (Pi 5 + lidar + camera). Tip limit 1.40 kg; total 2.06 kg of the 4 kg budget. A laptop would use 95% of it.
- Base accuracy: SLAM alone 7-22 cm, a camera-guided approach 2-9 cm. Plan SLAM to ~50 cm, then a camera-guided approach.
- **Next:** guide's OK on the wrist roll instead of a gripper (D5); then Phase 0 (SLAM rebuild in simulation) and a camera-guided final approach in simulation. Hardware checks when allowed: pad tilt test, servo current.

## 2026-09-30 (design loop 1: all questions answered in simulation)
- Verified Kobuki mass/size/contact points and datasheets for 6 servos (see literature.md).
- Built the analytic design model and a MuJoCo model (sim/). Ran E3.1 sweep (5,000 designs), E4 motor loop, E5 placement, E6.1 tolerance study, E2.3 payload/tip, E7.2 MuJoCo lift.
- Result: 4 DOF per arm is enough with yaw-pitch-pitch-wristroll + pads (no gripper); L1 0.12, L2 0.14 m; STS3250/STS3250/STS3215/STS3215; 0.40 kg per arm; 0.5 kg design object. Full summary in answers.md.
- MuJoCo matched hand calculations (tip mass 2.9 kg calc vs 2.8-2.9 sim; slip 1.1 kg calc vs 1.0-1.2 sim; shoulder torque 0.80 vs 0.80).
- **Next:** get the guide's OK on replacing the gripper with a wrist roll (D5); finish literature extraction (25-40 papers); measure pad friction; check power budget; Phase 0 SLAM rebuild in simulation.

## 2026-09-30 (literature pass 1)
- Verified seed papers 1, 2, 3, 5, 7 exist; ALOHA (4) and Barrett WAM (6) still unverified.
- Verified Kobuki payload 5 kg / 4 kg, speed, battery, power outputs (12 V/5 A labelled "arm power supply"). Kobuki mass and dimensions still unverified.
- Found tip-over papers: Papadopoulos & Rey force-angle measure (1996) and a 2021 dual-arm wheeled robot tip-over paper (Li et al.) whose method fits E2.3.
- Extracted Mobile ALOHA hardware numbers (first extraction row).
- **Next:** find Kobuki mass/dimensions; verify ALOHA and WAM; search 4-DOF low-cost arms and cooperative dual-arm lifting; aim for 25+ papers.

## 2026-09-30
- Wrote the research plan (Claude Doc, linked in README.md): approach, glossary, phases 0 to 7, experiments, decision log.
- Jayanth answered scoping questions (see scope.md): fresh sim, fresh SLAM, floor pick, collaborative lift of one object, 4 DOF includes gripper, no hardware yet, solo.
- Set up these markdown logs. Picked MuJoCo for design simulation (D6).
- Raised H1: 4 DOF incl. gripper leaves 3 positioning joints; pads instead of grippers may free a joint for a wrist.
- **Next:** verify seed papers and Kobuki datasheet; begin extraction table.

## 2026-10-07 Midterm deck (HTML)
- Built btp/presentation/midterm_deck.html (14 slides, self-contained) in the layout of the ME3205 sample deck: blue side bar, bold italic titles with rule, IITP logo, yellow "Fig :" captions, footer, Contributions/Outline/Acknowledgement/References/Thank You slides.
- Content from midterm_script.md; figures from the report (fig/). Speaker script per slide on key N. Preview PDF: midterm_deck_preview.pdf. Rebuild: python3 build_deck.py <out.html> (needs /home/claude/rep/fig and logo_raw.png).
- Contributions slide says "contributed jointly" (default; edit if the split differs). Results slide shows tipping margin +3 mm (model edge) and -22 mm (real Kobuki edge), matching the report.

## 2026-10-07 Deck redesign (minimal academic)
- midterm_deck.html restyled: Source Serif 4 titles + Inter body (fonts embedded, works offline), single navy accent, section kickers (01 Problem ... 08 Next steps), booktabs-style tables, plain grey figure captions, hairline footer with names and page n/14. Content and speaker notes unchanged.
- Previous IITP-sample style kept as midterm_deck_iitp_style.html (builder build_deck_iitp_style.py in scratch only). Styles in new_css.css; fonts in presentation/fonts/.
