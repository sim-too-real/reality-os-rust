# Founder approval packet

No message in this file has been sent. No organization here has replied or paid. Prices in `PILOT.md` are hypotheses. Do not describe the runtime Governor as a certified safety product.

The ten organizations below are the first ten in `DISCOVERY.md`. That file already holds the source for each question. A later section adds the next ten from that file, and a separate section names companies whose funding was reported on a page linked there. No message has been sent.

Offer only if they ask:

- Free local evaluation: they run the published binary on their own recording. No file transfer.
- Bounded diagnostic: one recording and one engineering question, after confidentiality, rights, retention, and deletion are agreed. No turnaround is promised.
- Paid integration: a fixed scope for custom messages, dataset QA, CI, physical-verification rules, fleet recordings, or engineering-requirement import. A USD 6,000–15,000 figure is a hypothesis for work of that size, not a market rate. A smaller engagement is acceptable when it produces a reusable result.

## Questions ready for the founder to edit

1. **Fictionlab.** When a field failure cannot be reproduced, which topics do you now treat as mandatory in the bag?
2. **PickNik Robotics.** After the Objective CI tests pass, which recorded hardware signals, if any, are compared before that build is installed on a robot?
3. **Robotiq.** When an integrator says an insertion met the programmed force and still failed the part, which recorded signals do application engineers ask for before a visit?
4. **OnRobot.** After a program or gain change, do you compare a recorded insertion trace with the accepted setup, or is the only check the live exit condition?
5. **Formic.** When an OTA update ships, do you compare a recorded cycle from the previous program with a cycle from the new one, or is acceptance the live cell?
6. **Olis Robotics.** After a remote session, is the telemetry kept in a form that can be rechecked against the next program version?
7. **Vention.** Besides the retained cell video, do you keep controller joint or force logs across a software change, or is the replay only visual?
8. **Flexiv.** When the tube-plugging failure detection fires, which signals are retained, and is a later software build compared with that recording?
9. **Wandelbots.** When a real-robot episode is rejected, which recorded signals are kept so the rejection can be checked again after the policy changes?
10. **Polymath Robotics.** After the `replay_testing` topic asserts pass, which physical residuals do you still review outside the unittest?

## Unsent messages

None of these has been sent. The public binary is https://github.com/sim-too-real/reality-os-rust/releases/tag/v0.1.0. Each note uses the same measured result. The numbers are observations of two Apache-2.0 DualArx recordings, not confirmed physical failures and not a customer evaluation.

Shared result: `realityos-shadow` 0.1.0 decoded 24,892 non-camera messages from the 152,310,520-byte episode and 25,133 from the 149,379,258-byte episode. The median `joint_states` header-minus-log time was −724,123,536 ns on the first and −2,000,118,717 ns on the second. The largest arm residuals were 0.41085460880148084 rad (`left_joint6`) and 0.5181667234627241 rad (`right_joint6`), with no residual limit configured. Windows, Linux glibc, and Linux musl produced evidence hashes `fc12533c8b9d0497699566bf0a47b716efcd2687e340fd1a88fa200fa24e5c37` and `a9c5d9dfde29a60f68c924c86cf0b51bae6cf4143f9a9d74441d85b3be60c9b3`. Camera payloads were not decoded. The download is the release above. No file needs to be transferred for a local run.

1. **Fictionlab.** When a field failure cannot be reproduced, which topics do you now treat as mandatory in the bag? The local tool can be run on your own recording from the public release above. No file needs to be transferred.
2. **PickNik Robotics.** After the Objective CI tests pass, which recorded hardware signals, if any, are compared before that build is installed on a robot? The same local run is available from the public release above. No file needs to be transferred.
3. **Robotiq.** When an integrator says an insertion met the programmed force and still failed the part, which recorded signals do application engineers ask for before a visit? The same local run is available from the public release above. No file needs to be transferred.
4. **OnRobot.** After a program or gain change, do you compare a recorded insertion trace with the accepted setup, or is the only check the live exit condition? The same local run is available from the public release above. No file needs to be transferred.
5. **Formic.** When an OTA update ships, do you compare a recorded cycle from the previous program with a cycle from the new one, or is acceptance the live cell? The same local run is available from the public release above. No file needs to be transferred.
6. **Olis Robotics.** After a remote session, is the telemetry kept in a form that can be rechecked against the next program version? The same local run is available from the public release above. No file needs to be transferred.
7. **Vention.** Besides the retained cell video, do you keep controller joint or force logs across a software change, or is the replay only visual? The same local run is available from the public release above. No file needs to be transferred.
8. **Flexiv.** When the tube-plugging failure detection fires, which signals are retained, and is a later software build compared with that recording? The same local run is available from the public release above. No file needs to be transferred.
9. **Wandelbots.** When a real-robot episode is rejected, which recorded signals are kept so the rejection can be checked again after the policy changes? The same local run is available from the public release above. No file needs to be transferred.
10. **Polymath Robotics.** After the `replay_testing` topic asserts pass, which physical residuals do you still review outside the unittest? The same local run is available from the public release above. No file needs to be transferred.

These ten messages have not been sent.

## Next ten from DISCOVERY.md, unsent

Sources for these questions are the same numbered entries in `DISCOVERY.md`. None has been sent.

11. **Plus One Robotics.** When a pick fails after the Crew Chief's selection, is the robot joint or gripper trace stored with the image, or only the image and the click? The public binary can be run locally. No file needs to be transferred. This check does not score images.
12. **Apera AI.** When the pose check fails after the gripper has closed, is the robot's joint or gripper recording kept, or only the vision event? The same local run is available from the public release. No file needs to be transferred.
13. **Micropsi Industries.** When a MIRAI skill stops on an abnormal condition, is the joint recording kept for the next version of the skill? The same local run is available from the public release. No file needs to be transferred.
14. **Path Robotics.** Is the robot motion time series retained with the weld-quality flag so a later model can be compared on the same seam? The same local run is available from the public release. No file needs to be transferred.
15. **Mujin.** When a customer-site mispick is diagnosed from a remote timeline, is it compared with a known-good cycle of the same task? The same local run is available from the public release. No file needs to be transferred.
16. **Intrinsic.** After a skill change, do you compare a recorded hardware pick with the previous skill on the same cell? The same local run is available from the public release. No file needs to be transferred.
17. **Quatern Labs.** When `replaydiff` exits as a regression, which extra recording evidence do you still have to open by hand? The same local run is available from the public release. No file needs to be transferred.
18. **Cerulion.** What do you tell a user who already has a native rosbag2 MCAP and wants a check that does not require re-recording? The same local run is available from the public release. No file needs to be transferred.
19. **io-intelligence.** Are later controller revisions of the same fold kept for comparison, or is each episode only a training sample? The local check of two public episodes is not a relationship with them. No file needs to be transferred.
20. **NVIDIA Seattle Robotics Lab,** as described by Flexiv's note on the GB300 tray insertion. Are the force-torque recordings kept so a later policy can be compared on the same insertion? The same local run is available from the public release. No file needs to be transferred.

## Funding-cited companies, unsent

These are not in the first twenty discovery entries. The funding sentence is only what the linked page reports. None of these messages has been sent. No defense technical data is attached.

21. **Dyna Robotics.** Their March 25, 2025 release says a $23.5 million seed round, and their September 15, 2025 release says a $120 million Series A. Sources: [seed](https://www.prnewswire.com/news-releases/dyna-robotics-raises-23-5-million-to-commercialize-embodied-ai-with-low-cost-robots-302410263.html) and [Series A](https://www.lgtechventures.com/en/news/dyna-robotics-raises-120-million-to-advance-robotic-foundation-models-on-the-path-to-physical-artificial-general-intelligence). When a folding episode is kept for the next model, which joint and gripper channels are in the recording? The public binary can be run on a local MCAP. No file needs to be transferred.
22. **Chef Robotics.** Their March 31, 2025 post says a $43.1 million Series A in equity and debt. Source: [company post](https://www.chefrobotics.ai/post/weve-raised-43-1m-to-accelerate-our-ai-enabled-robot-deployments). When a serving run is kept as training data, is the arm's joint recording retained with the outcome, or only the production count? The same local run is available from the public release. No file needs to be transferred.
23. **Sunday Robotics.** Their March 12, 2026 post says a $165 million Series B. Source: [company post](https://www.sunday.ai/blog/series-b). When a home-robot episode is rejected before deployment, which recorded signals are kept so the rejection can be checked again? The same local run is available from the public release. No file needs to be transferred.
24. **Sereact.** Their April 27, 2026 post says a $110 million Series B. Source: [company post](https://sereact.ai/posts/series-b). When a warehouse pick needs remote help, which robot signals are retained with that event? The same local run is available from the public release. No file needs to be transferred.
25. **Generalist.** Their June 4, 2026 post announces $400 million of funding, and TechCrunch on August 25, 2026 describes that round as a Series B. Sources: [company post](https://generalistai.com/blog/accelerating-the-next-phase-of-physical-ai) and [TechCrunch](https://techcrunch.com/2026/08/25/robotics-startup-generalist-reaches-3b-valuation-sources-say/). When a real-world episode is kept for the next model, which joint channels are retained? The same local run is available from the public release. No file needs to be transferred.
26. **Apptronik.** Their March 18, 2025 announcement says a $403 million Series A. Source: [company news](https://apptronik.com/news-collection/apptronik-closes-additional-series-a-funding). When a commercial manipulation cycle fails, which joint or force signals are kept for the next software build? The same local run is available from the public release. No file needs to be transferred.
27. **Reflex Robotics.** The Robot Report describes a teleoperated mobile manipulator and, at the time of that article, a $7 million round led by Khosla Ventures. Source: [The Robot Report](https://www.therobotreport.com/rbr50-company-2025/wheeled-mobile-manipulator-uses-teleoperation-to-multi-task/). When a teleoperation episode is kept, which joint and gripper topics are treated as mandatory? The same local run is available from the public release. No file needs to be transferred.
28. **Physical Intelligence.** CNBC reported on November 4, 2024 that the company raised $400 million after a seed round. Source: [CNBC](https://www.cnbc.com/2024/11/04/jeff-bezos-and-openai-invest-in-robot-startup-physical-intelligence.html). When a demonstration is kept for the next model, which joint and gripper channels are retained? The same local run is available from the public release. No file needs to be transferred.
29. **Jacobi Robotics.** Their July 11, 2024 post says a $5 million seed round. Source: [company post](https://jacobirobotics.com/blog/jacobi-launches-with-5m-financing). When a palletizing program changes, which joint recordings are kept so the new motion can be compared with the previous one? The same local run is available from the public release. No file needs to be transferred.
30. **Inbolt.** Their September 19, 2024 post says a €15 million Series A. A September 30, 2026 post says a further €11 million and does not name that round's series. Sources: [Series A](https://www.inbolt.com/resources/blog/inbolt-raises-e15-million-to-make-industrial-robots-smarter-with-ai/) and [2026 round](https://www.inbolt.com/resources/newsroom/inbolt-raises-11m-funding/). When a guided industrial cycle misses the part, which robot and camera signals are retained? The same local run is available from the public release. No file needs to be transferred.
31. **Collaborative Robotics.** Their July 26, 2023 release says a $30 million Series A. Source: [PR Newswire](https://www.prnewswire.com/news-releases/collaborative-robotics-raises-30m-series-a-backed-by-sequoia-capital-khosla-ventures-and-mayo-clinic-launches-flywheel-program-301885727.html). When a field deployment fails, which topics are mandatory in the bag? The same local run is available from the public release. No file needs to be transferred.
32. **NEURA Robotics.** Their January 15, 2025 announcement says a €120 million Series B. Source: [company post](https://neura-robotics.com/neura-robotics-secures-euro-120-million-series-b). When a cognitive-cobot cycle is kept, which joint or force signals are retained for the next software build? The same local run is available from the public release. No file needs to be transferred.

This section has twelve linked Seed, Series A, or Series B pages. That is not fifteen. Rounds reported as Series C were not added. None of these notes has been sent.
