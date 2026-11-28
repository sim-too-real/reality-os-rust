# Founder approval packet

No message in this file has been sent. No organization here has replied or paid. Prices in `PILOT.md` are hypotheses. Do not describe the runtime Governor as a certified safety product.

The ten organizations below are the first ten in `DISCOVERY.md`. That file already holds the source for each question. No further prospect list was added.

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

None of these has been sent. There is no public release URL, so none of them can be sent yet. Each one uses the same measured result. The numbers are observations of two Apache-2.0 DualArx recordings, not confirmed physical failures and not a customer evaluation.

Shared result: `realityos-shadow` 0.1.0 decoded 24,892 non-camera messages from the 152,310,520-byte episode and 25,133 from the 149,379,258-byte episode. The median `joint_states` header-minus-log time was −724,123,536 ns on the first and −2,000,118,717 ns on the second. The largest arm residuals were 0.41085460880148084 rad (`left_joint6`) and 0.5181667234627241 rad (`right_joint6`), with no residual limit configured. Windows, Linux glibc, and Linux musl produced evidence hashes `fc12533c8b9d0497699566bf0a47b716efcd2687e340fd1a88fa200fa24e5c37` and `a9c5d9dfde29a60f68c924c86cf0b51bae6cf4143f9a9d74441d85b3be60c9b3`. Camera payloads were not decoded.

1. **Fictionlab.** When a field failure cannot be reproduced, which topics do you now treat as mandatory in the bag? The local tool can be run on your own recording after a public download exists. No file needs to be transferred.
2. **PickNik Robotics.** After the Objective CI tests pass, which recorded hardware signals, if any, are compared before that build is installed on a robot? The same local run is available after a public download exists. No file needs to be transferred.
3. **Robotiq.** When an integrator says an insertion met the programmed force and still failed the part, which recorded signals do application engineers ask for before a visit? The same local run is available after a public download exists. No file needs to be transferred.
4. **OnRobot.** After a program or gain change, do you compare a recorded insertion trace with the accepted setup, or is the only check the live exit condition? The same local run is available after a public download exists. No file needs to be transferred.
5. **Formic.** When an OTA update ships, do you compare a recorded cycle from the previous program with a cycle from the new one, or is acceptance the live cell? The same local run is available after a public download exists. No file needs to be transferred.
6. **Olis Robotics.** After a remote session, is the telemetry kept in a form that can be rechecked against the next program version? The same local run is available after a public download exists. No file needs to be transferred.
7. **Vention.** Besides the retained cell video, do you keep controller joint or force logs across a software change, or is the replay only visual? The same local run is available after a public download exists. No file needs to be transferred.
8. **Flexiv.** When the tube-plugging failure detection fires, which signals are retained, and is a later software build compared with that recording? The same local run is available after a public download exists. No file needs to be transferred.
9. **Wandelbots.** When a real-robot episode is rejected, which recorded signals are kept so the rejection can be checked again after the policy changes? The same local run is available after a public download exists. No file needs to be transferred.
10. **Polymath Robotics.** After the `replay_testing` topic asserts pass, which physical residuals do you still review outside the unittest? The same local run is available after a public download exists. No file needs to be transferred.
