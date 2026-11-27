# Discovery shortlist

Drafts for the founder. No message in this file has been sent. No organization listed here has replied, booked a call, or paid. A public product page is not evidence that the organization has the failure this repository can check.

The conversation to test is a question, not a proposal at the Stage 2 or Stage 3 prices in `PILOT.md`. Stage 1 is mentioned only if they ask what a first engagement would be.

Rank is a guess about who can make a small technical decision and whose published work is close to recorded robot behavior. It is not a forecast.

## Ranked prospects

1. **Fictionlab** (Leo Rover). They published a field-bag replay workflow and the failure mode where too little was recorded to reconstruct a mission. Source: [rosbag in Field Testing](https://fictionlab.pl/blog/rosbag-in-field-testing-what-to-record-what-it-costs-and-how-to-replay-it/). Question: when a field failure cannot be reproduced, which topics do you now treat as mandatory in the bag?

2. **PickNik Robotics.** MoveIt Pro documents continuous integration for Objectives and a path that installs a validated build on hardware. Source: [Set Up Continuous Integration](https://docs.picknik.ai/how_to/computer_configuration/ci_cd_for_objectives/). Question: after those tests pass, which recorded hardware signals, if any, are compared before that build is installed on a robot?

3. **Robotiq.** Force Copilot is documented for insertion, surface finding, polishing, and assembly, and the manual says a force-torque sensor is not by itself a complete safety measure. Source: [Force Copilot instruction manual](https://assets.robotiq.com/website-assets/support_documents/document/Force_Copilot_Instruction_Manual_PDF_20190227.pdf). Question: when an integrator says an insertion met the programmed force and still failed the part, which recorded signals do application engineers ask for before a visit?

4. **OnRobot.** The HEX manual defines insertion success from push force, distance, and a timeout, and it warns that a zero taken while the tool is already in contact will not stop at the intended limit. Source: [HEX user manual for UR](https://media.ecosphere-solutions.de/instructions/de/onrobot/HEX/User_Manual_For_UR_Robots_HEX-E_H_QC_v1.17.0_EN.pdf). Question: after a program or gain change, do you compare a recorded insertion trace with the accepted setup, or is the only check the live exit condition?

5. **Formic.** They publish on-site commissioning, remote diagnostics, and over-the-air upgrades for tending cells they continue to run. Source: [Full Service Automation](https://formic.co/full-service-automation). Question: when an OTA update ships, do you compare a recorded cycle from the previous program with a cycle from the new one, or is acceptance the live cell?

6. **Olis Robotics.** They publish remote diagnosis from synchronized video, logs, and I/O, and the Connect manual separates monitor mode from operate mode. Sources: [Automation World, 2025](https://www.automationworld.com/factory/robotics/article/55297514/remote-automation-diagnostics-with-olis-robotics-app) and the [Olis Connect user manual](https://www.universal-robots.com/marketplace/products/01tP40000071NWvIAM/SR-120462/files/Olis%20User%20Manual%20UR%201_8_5.pdf). Question: after a remote session, is the telemetry kept in a form that can be rechecked against the next program version?

7. **Vention.** They publish factory acceptance, commissioning, and recorded playback of cell video for up to seven days, plus remote troubleshooting. Source: [Applications](https://vention.com/applications). Question: besides that video, do you keep controller joint or force logs across a software change, or is the replay only visual?

8. **Flexiv.** The compressor tube-plugging case study describes force-controlled insertion, failure detection, and real-time data monitoring. Source: [Automated Tube Plugging](https://www.flexiv.us/case-studies/Automated_Tube_Plugging_Solution_for_Compressors). Question: when that failure detection fires, which signals are retained, and is a later software build compared with that recording?

9. **Wandelbots.** NOVA's FAQ says the same planner is used in simulation and on the robot, and that unsuitable training episodes are filtered. Source: [FAQ](https://www.wandelbots.com/faq). Question: when a real-robot episode is rejected, which recorded signals are kept so the rejection can be checked again after the policy changes?

10. **Polymath Robotics.** `replay_testing` turns MCAP fixtures into CI asserts, including required input topics. Source: [polymathrobotics/replay_testing](https://github.com/polymathrobotics/replay_testing/). Question: after those topic asserts pass, which physical residuals do you still review outside the unittest?

11. **Plus One Robotics.** Yonder stores the image and the Crew Chief's pick selection so the perception model can be trained. Source: [Yonder datasheet](https://20177788.fs1.hubspotusercontent-na2.net/hubfs/20177788/POR%20Datasheet_Yonder_2024.pdf). Question: when a pick fails after that selection, is the robot joint or gripper trace stored with the image, or only the image and the click? This repository does not score images.

12. **Apera AI.** VuePod describes a pick that is detected, gripped, checked, and regripped. Source: [VuePod](https://apera.ai/vuepod/). Question: when the pose check fails after the gripper has closed, is the robot's joint or gripper recording kept, or only the vision event?

13. **Micropsi Industries.** MIRAI 2 records skill episodes and can stop on an abnormal condition, including skills trained without a force-torque sensor. Source: [The Robot Report on MIRAI 2](https://www.therobotreport.com/micropsi-industries-mirai-2-offers-faster-deployment-and-scalability/). Question: when that stop fires, is the joint recording kept for the next version of the skill?

14. **Path Robotics.** They describe capturing sensor data, process history, and the requested weld result on production parts. Source: [Welding Was Just the Beginning](https://www.path-robotics.com/blog/welding-was-the-beginning). Question: is the robot motion time series retained with the weld-quality flag so a later model can be compared on the same seam?

15. **Mujin.** Their controller team describes catching camera-path regressions in simulation and reconstructing a remote incident timeline. Source: [Mujin OS backend](https://gembawalk.mujin.co.jp/teams/mujin-os/backend-system). Question: when a customer-site mispick is diagnosed from that timeline, is it compared with a known-good cycle of the same task?

16. **Intrinsic.** They describe evaluating pose estimators by whether a real robot completes a pick-and-place, using remote hardware. Source: [perception post](https://www.intrinsic.ai/blog/posts/accelerating-advances-in-ai-driven-perception-to-unlock-new-value-for-industry). Question: after a skill change, do you compare a recorded hardware pick with the previous skill on the same cell? A small diagnostic is a poor match for their scale; the question is the useful part.

17. **Quatern Labs.** `replaydiff` compares JointState and a few other types across two code versions and states that root-cause diagnosis is a non-goal. Source: [quatern-labs/replaydiff](https://github.com/quatern-labs/replaydiff). Question: when the compare exits as a regression, which extra recording evidence do you still have to open by hand?

18. **Cerulion.** Their replay guide says a rosbag or other MCAP that Cerulion did not record is not a supported input for `--resim`. Source: [Replay an MCAP recording in CI](https://cerulion.com/guides/replay-mcap-in-ci). Question: what do you tell a user who already has a native rosbag2 MCAP and wants a check that does not require re-recording?

19. **io-intelligence.** The FoldingTShirt DualArx R5a sample card publishes real teleop MCAP episodes with `joint_cmd` and `joint_states`. This repository ran one episode; that run is not a relationship with them. Source: [dataset card](https://huggingface.co/datasets/io-intelligence/FoldingTShirt_DualArxR5a_Samples). Question: are later controller revisions of the same fold kept for comparison, or is each episode only a training sample?

20. **NVIDIA Seattle Robotics Lab**, as described by Flexiv's note on GB300 tray assembly using force-controlled insertion. Source: [Flexiv on the NVIDIA work](https://www.flexiv.com/news/NVIDIA-GB300Assembly). Question: the note says learning-based insertion used force-torque inputs; are those recordings kept so a later policy can be compared on the same insertion? Ranked last because a small fixed diagnostic is unlikely to be how that lab buys.

## Unsent note

The founder can adapt this. It has not been sent.

> We are looking for one recorded cycle where a robot program, controller, or mechanism changed and someone still had to decide whether the behavior got worse. We can inspect a native ROS 2 MCAP locally and report which checks are supported. We do not need the file before we agree how it will be handled, and we do not claim the check will find a failure. If that matches a question you already have, the useful next step is a short call. The question I wanted to ask you is: [the one question above].

Do not attach a safety certification, a hardware-write offer, or a statement that this repository has already verified that organization's robot.
