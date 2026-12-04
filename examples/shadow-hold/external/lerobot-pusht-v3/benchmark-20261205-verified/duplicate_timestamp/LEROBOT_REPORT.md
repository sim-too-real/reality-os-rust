# LeRobot v3 regression report

- Dataset version: `v3.0`
- Episodes in metadata: 206
- Numeric episodes checked: 206
- Semantic fingerprint: `08057fdfd016393db191b1670f11e85c20ecf41063a82b50ed1515cac25440fd`
- Evidence SHA-256: `3962cd07e9069433006ae8617207baa84ce6f1280c14c89f351aab4ec4da126d`
- Camera alignment: not claimed
- Physical measurement: no

- **fail** — approved_baseline_comparison: numeric signal content differs from the selected baseline for episodes [0]; this is a baseline deviation, not proof of physical failure
- **pass** — episode_metadata_integrity: episode indices and global row ranges match the dataset totals and length metadata
- **pass** — outcome_label_feature:next.success: declared bool outcome labels are summarized as annotations
- **pass** — required_feature:action: feature is declared in meta/info.json
- **pass** — required_feature:observation.state: feature is declared in meta/info.json

## Episode 0

Rows: 161 / 161. Tasks: Push the T-shaped block onto the T-shaped target..

- **pass** — episode_row_boundaries: observed 161 global index values; expected ordered half-open range [0, 161)
- **pass** — episode_row_count: read 161 rows; metadata declares 161
- **pass** — numeric_validity:action: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:observation.state: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:timestamp: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — outcome_label_integrity:next.success: observed label counts {"false": 161}; null rows 0 are retained as unknown
- **fail** — timestamp_order: timestamp is missing, invalid, repeated, decreasing, or absent from the shard
- Signal `action` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 161, min: Some(93.0), max: Some(375.0), mean: Some(209.0062111801242) }, ComponentSummary { component_index: 1, count: 161, min: Some(71.0), max: Some(449.0), mean: Some(288.3105590062112) }]
- Signal `observation.state` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 161, min: Some(93.70186614990234), max: Some(373.7308044433594), mean: Some(209.93535201742043) }, ComponentSummary { component_index: 1, count: 161, min: Some(84.27986145019531), max: Some(448.178466796875), mean: Some(284.3281340984084) }]
- Signal `timestamp` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 161, min: Some(0.0), max: Some(16.0), mean: Some(7.999378882117153) }]

## Episode 1

Rows: 118 / 118. Tasks: Push the T-shaped block onto the T-shaped target..

- **pass** — episode_row_boundaries: observed 118 global index values; expected ordered half-open range [161, 279)
- **pass** — episode_row_count: read 118 rows; metadata declares 118
- **pass** — numeric_validity:action: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:observation.state: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:timestamp: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — outcome_label_integrity:next.success: observed label counts {"false": 118}; null rows 0 are retained as unknown
- **pass** — timestamp_order: LeRobot timestamp is finite and strictly increasing within this episode
- Signal `action` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 118, min: Some(44.0), max: Some(359.0), mean: Some(182.94915254237287) }, ComponentSummary { component_index: 1, count: 118, min: Some(158.0), max: Some(453.0), mean: Some(318.3474576271187) }]
- Signal `observation.state` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 118, min: Some(44.42692184448242), max: Some(357.2509765625), mean: Some(179.60536488031937) }, ComponentSummary { component_index: 1, count: 118, min: Some(164.6827850341797), max: Some(450.07659912109375), mean: Some(317.80267825369106) }]
- Signal `timestamp` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 118, min: Some(0.0), max: Some(11.699999809265137), mean: Some(5.850000001805818) }]

## Episode 2

Rows: 141 / 141. Tasks: Push the T-shaped block onto the T-shaped target..

- **pass** — episode_row_boundaries: observed 141 global index values; expected ordered half-open range [279, 420)
- **pass** — episode_row_count: read 141 rows; metadata declares 141
- **pass** — numeric_validity:action: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:observation.state: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:timestamp: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — outcome_label_integrity:next.success: observed label counts {"false": 141}; null rows 0 are retained as unknown
- **pass** — timestamp_order: LeRobot timestamp is finite and strictly increasing within this episode
- Signal `action` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 141, min: Some(85.0), max: Some(247.0), mean: Some(142.31914893617022) }, ComponentSummary { component_index: 1, count: 141, min: Some(56.0), max: Some(374.0), mean: Some(229.4964539007092) }]
- Signal `observation.state` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 141, min: Some(85.97830200195313), max: Some(243.020751953125), mean: Some(142.91183671883658) }, ComponentSummary { component_index: 1, count: 141, min: Some(59.068504333496094), max: Some(370.3690490722656), mean: Some(226.8919720480628) }]
- Signal `timestamp` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 141, min: Some(0.0), max: Some(14.0), mean: Some(7.000000000158523) }]

## Episode 3

Rows: 159 / 159. Tasks: Push the T-shaped block onto the T-shaped target..

- **pass** — episode_row_boundaries: observed 159 global index values; expected ordered half-open range [420, 579)
- **pass** — episode_row_count: read 159 rows; metadata declares 159
- **pass** — numeric_validity:action: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:observation.state: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:timestamp: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — outcome_label_integrity:next.success: observed label counts {"false": 159}; null rows 0 are retained as unknown
- **pass** — timestamp_order: LeRobot timestamp is finite and strictly increasing within this episode
- Signal `action` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 159, min: Some(200.0), max: Some(511.0), mean: Some(336.0503144654088) }, ComponentSummary { component_index: 1, count: 159, min: Some(168.0), max: Some(444.0), mean: Some(260.62264150943395) }]
- Signal `observation.state` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 159, min: Some(206.25775146484375), max: Some(486.3685302734375), mean: Some(338.2234215886338) }, ComponentSummary { component_index: 1, count: 159, min: Some(170.81578063964844), max: Some(437.28338623046875), mean: Some(259.8756229232692) }]
- Signal `timestamp` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 159, min: Some(0.0), max: Some(15.800000190734863), mean: Some(7.900000002539758) }]

## Episode 4

Rows: 159 / 159. Tasks: Push the T-shaped block onto the T-shaped target..

- **pass** — episode_row_boundaries: observed 159 global index values; expected ordered half-open range [579, 738)
- **pass** — episode_row_count: read 159 rows; metadata declares 159
- **pass** — numeric_validity:action: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:observation.state: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:timestamp: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — outcome_label_integrity:next.success: observed label counts {"false": 159}; null rows 0 are retained as unknown
- **pass** — timestamp_order: LeRobot timestamp is finite and strictly increasing within this episode
- Signal `action` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 159, min: Some(175.0), max: Some(390.0), mean: Some(288.70440251572325) }, ComponentSummary { component_index: 1, count: 159, min: Some(129.0), max: Some(384.0), mean: Some(243.31446540880503) }]
- Signal `observation.state` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 159, min: Some(172.0), max: Some(388.7538146972656), mean: Some(287.4283470297759) }, ComponentSummary { component_index: 1, count: 159, min: Some(135.97093200683594), max: Some(380.4165954589844), mean: Some(243.15211630767246) }]
- Signal `timestamp` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 159, min: Some(0.0), max: Some(15.800000190734863), mean: Some(7.900000002539758) }]

## Episode 5

Rows: 157 / 157. Tasks: Push the T-shaped block onto the T-shaped target..

- **pass** — episode_row_boundaries: observed 157 global index values; expected ordered half-open range [738, 895)
- **pass** — episode_row_count: read 157 rows; metadata declares 157
- **pass** — numeric_validity:action: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:observation.state: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:timestamp: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — outcome_label_integrity:next.success: observed label counts {"false": 157}; null rows 0 are retained as unknown
- **pass** — timestamp_order: LeRobot timestamp is finite and strictly increasing within this episode
- Signal `action` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 157, min: Some(106.0), max: Some(420.0), mean: Some(247.9044585987261) }, ComponentSummary { component_index: 1, count: 157, min: Some(107.0), max: Some(325.0), mean: Some(213.56687898089172) }]
- Signal `observation.state` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 157, min: Some(108.98236846923828), max: Some(413.4433898925781), mean: Some(249.67263876556592) }, ComponentSummary { component_index: 1, count: 157, min: Some(111.1684341430664), max: Some(323.4803771972656), mean: Some(213.36723653222344) }]
- Signal `timestamp` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 157, min: Some(0.0), max: Some(15.600000381469727), mean: Some(7.800000002572111) }]

## Episode 6

Rows: 69 / 69. Tasks: Push the T-shaped block onto the T-shaped target..

- **pass** — episode_row_boundaries: observed 69 global index values; expected ordered half-open range [895, 964)
- **pass** — episode_row_count: read 69 rows; metadata declares 69
- **pass** — numeric_validity:action: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:observation.state: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:timestamp: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — outcome_label_integrity:next.success: observed label counts {"false": 69}; null rows 0 are retained as unknown
- **pass** — timestamp_order: LeRobot timestamp is finite and strictly increasing within this episode
- Signal `action` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 69, min: Some(163.0), max: Some(452.0), mean: Some(278.30434782608694) }, ComponentSummary { component_index: 1, count: 69, min: Some(143.0), max: Some(277.0), mean: Some(203.94202898550725) }]
- Signal `observation.state` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 69, min: Some(164.99789428710938), max: Some(448.040283203125), mean: Some(287.50146241118944) }, ComponentSummary { component_index: 1, count: 69, min: Some(145.11705017089844), max: Some(263.76129150390625), mean: Some(205.34206843721694) }]
- Signal `timestamp` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 69, min: Some(0.0), max: Some(6.800000190734863), mean: Some(3.3999999989418015) }]

## Episode 7

Rows: 169 / 169. Tasks: Push the T-shaped block onto the T-shaped target..

- **pass** — episode_row_boundaries: observed 169 global index values; expected ordered half-open range [964, 1133)
- **pass** — episode_row_count: read 169 rows; metadata declares 169
- **pass** — numeric_validity:action: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:observation.state: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:timestamp: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — outcome_label_integrity:next.success: observed label counts {"false": 169}; null rows 0 are retained as unknown
- **pass** — timestamp_order: LeRobot timestamp is finite and strictly increasing within this episode
- Signal `action` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 169, min: Some(78.0), max: Some(348.0), mean: Some(182.46745562130178) }, ComponentSummary { component_index: 1, count: 169, min: Some(80.0), max: Some(346.0), mean: Some(230.3550295857988) }]
- Signal `observation.state` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 169, min: Some(79.53374481201172), max: Some(342.08184814453125), mean: Some(182.87251394599147) }, ComponentSummary { component_index: 1, count: 169, min: Some(80.88134002685547), max: Some(343.3939514160156), mean: Some(230.04134648791432) }]
- Signal `timestamp` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 169, min: Some(0.0), max: Some(16.799999237060547), mean: Some(8.400000002389476) }]

## Episode 8

Rows: 80 / 80. Tasks: Push the T-shaped block onto the T-shaped target..

- **pass** — episode_row_boundaries: observed 80 global index values; expected ordered half-open range [1133, 1213)
- **pass** — episode_row_count: read 80 rows; metadata declares 80
- **pass** — numeric_validity:action: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:observation.state: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:timestamp: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — outcome_label_integrity:next.success: observed label counts {"false": 80}; null rows 0 are retained as unknown
- **pass** — timestamp_order: LeRobot timestamp is finite and strictly increasing within this episode
- Signal `action` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 80, min: Some(70.0), max: Some(397.0), mean: Some(195.15) }, ComponentSummary { component_index: 1, count: 80, min: Some(142.0), max: Some(401.0), mean: Some(272.5125) }]
- Signal `observation.state` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 80, min: Some(74.15430450439453), max: Some(392.0697021484375), mean: Some(202.46532173156737) }, ComponentSummary { component_index: 1, count: 80, min: Some(148.3805694580078), max: Some(411.0), mean: Some(274.43262748718263) }]
- Signal `timestamp` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 80, min: Some(0.0), max: Some(7.900000095367432), mean: Some(3.9500000002793967) }]

## Episode 9

Rows: 134 / 134. Tasks: Push the T-shaped block onto the T-shaped target..

- **pass** — episode_row_boundaries: observed 134 global index values; expected ordered half-open range [1213, 1347)
- **pass** — episode_row_count: read 134 rows; metadata declares 134
- **pass** — numeric_validity:action: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:observation.state: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:timestamp: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — outcome_label_integrity:next.success: observed label counts {"false": 134}; null rows 0 are retained as unknown
- **pass** — timestamp_order: LeRobot timestamp is finite and strictly increasing within this episode
- Signal `action` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 134, min: Some(149.0), max: Some(418.0), mean: Some(252.8134328358209) }, ComponentSummary { component_index: 1, count: 134, min: Some(66.0), max: Some(411.0), mean: Some(175.84328358208955) }]
- Signal `observation.state` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 134, min: Some(152.77777099609375), max: Some(432.0), mean: Some(255.85288625688696) }, ComponentSummary { component_index: 1, count: 134, min: Some(67.14715576171875), max: Some(402.1631164550781), mean: Some(178.66516101894095) }]
- Signal `timestamp` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 134, min: Some(0.0), max: Some(13.300000190734863), mean: Some(6.650000003013593) }]

## Episode 10

Rows: 188 / 188. Tasks: Push the T-shaped block onto the T-shaped target..

- **pass** — episode_row_boundaries: observed 188 global index values; expected ordered half-open range [1347, 1535)
- **pass** — episode_row_count: read 188 rows; metadata declares 188
- **pass** — numeric_validity:action: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:observation.state: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:timestamp: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — outcome_label_integrity:next.success: observed label counts {"false": 188}; null rows 0 are retained as unknown
- **pass** — timestamp_order: LeRobot timestamp is finite and strictly increasing within this episode
- Signal `action` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 188, min: Some(33.0), max: Some(320.0), mean: Some(155.5531914893617) }, ComponentSummary { component_index: 1, count: 188, min: Some(126.0), max: Some(468.0), mean: Some(305.8989361702128) }]
- Signal `observation.state` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 188, min: Some(38.7999267578125), max: Some(316.6011962890625), mean: Some(157.20795229648022) }, ComponentSummary { component_index: 1, count: 188, min: Some(128.84408569335938), max: Some(461.5414733886719), mean: Some(305.3911799167065) }]
- Signal `timestamp` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 188, min: Some(0.0), max: Some(18.700000762939453), mean: Some(9.350000006206175) }]

## Episode 11

Rows: 149 / 149. Tasks: Push the T-shaped block onto the T-shaped target..

- **pass** — episode_row_boundaries: observed 149 global index values; expected ordered half-open range [1535, 1684)
- **pass** — episode_row_count: read 149 rows; metadata declares 149
- **pass** — numeric_validity:action: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:observation.state: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:timestamp: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — outcome_label_integrity:next.success: observed label counts {"false": 149}; null rows 0 are retained as unknown
- **pass** — timestamp_order: LeRobot timestamp is finite and strictly increasing within this episode
- Signal `action` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 149, min: Some(86.0), max: Some(329.0), mean: Some(179.58389261744966) }, ComponentSummary { component_index: 1, count: 149, min: Some(141.0), max: Some(490.0), mean: Some(349.83892617449663) }]
- Signal `observation.state` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 149, min: Some(92.16726684570313), max: Some(328.20599365234375), mean: Some(181.02842046750473) }, ComponentSummary { component_index: 1, count: 149, min: Some(130.0), max: Some(489.0152893066406), mean: Some(346.2706144192075) }]
- Signal `timestamp` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 149, min: Some(0.0), max: Some(14.800000190734863), mean: Some(7.400000002710211) }]

## Episode 12

Rows: 140 / 140. Tasks: Push the T-shaped block onto the T-shaped target..

- **pass** — episode_row_boundaries: observed 140 global index values; expected ordered half-open range [1684, 1824)
- **pass** — episode_row_count: read 140 rows; metadata declares 140
- **pass** — numeric_validity:action: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:observation.state: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:timestamp: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — outcome_label_integrity:next.success: observed label counts {"false": 140}; null rows 0 are retained as unknown
- **pass** — timestamp_order: LeRobot timestamp is finite and strictly increasing within this episode
- Signal `action` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 140, min: Some(139.0), max: Some(461.0), mean: Some(276.2) }, ComponentSummary { component_index: 1, count: 140, min: Some(130.0), max: Some(445.0), mean: Some(297.98571428571427) }]
- Signal `observation.state` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 140, min: Some(148.17295837402344), max: Some(457.3655700683594), mean: Some(279.51392517089846) }, ComponentSummary { component_index: 1, count: 140, min: Some(133.2402801513672), max: Some(442.4948425292969), mean: Some(297.78029512677875) }]
- Signal `timestamp` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 140, min: Some(0.0), max: Some(13.899999618530273), mean: Some(6.950000000159656) }]

## Episode 13

Rows: 125 / 125. Tasks: Push the T-shaped block onto the T-shaped target..

- **pass** — episode_row_boundaries: observed 125 global index values; expected ordered half-open range [1824, 1949)
- **pass** — episode_row_count: read 125 rows; metadata declares 125
- **pass** — numeric_validity:action: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:observation.state: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:timestamp: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — outcome_label_integrity:next.success: observed label counts {"false": 125}; null rows 0 are retained as unknown
- **pass** — timestamp_order: LeRobot timestamp is finite and strictly increasing within this episode
- Signal `action` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 125, min: Some(75.0), max: Some(393.0), mean: Some(157.96) }, ComponentSummary { component_index: 1, count: 125, min: Some(36.0), max: Some(414.0), mean: Some(215.464) }]
- Signal `observation.state` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 125, min: Some(79.59827423095703), max: Some(390.5105895996094), mean: Some(162.41394885253905) }, ComponentSummary { component_index: 1, count: 125, min: Some(39.15431594848633), max: Some(409.91693115234375), mean: Some(212.91151123046876) }]
- Signal `timestamp` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 125, min: Some(0.0), max: Some(12.399999618530273), mean: Some(6.200000000178814) }]

## Episode 14

Rows: 107 / 107. Tasks: Push the T-shaped block onto the T-shaped target..

- **pass** — episode_row_boundaries: observed 107 global index values; expected ordered half-open range [1949, 2056)
- **pass** — episode_row_count: read 107 rows; metadata declares 107
- **pass** — numeric_validity:action: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:observation.state: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:timestamp: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — outcome_label_integrity:next.success: observed label counts {"false": 107}; null rows 0 are retained as unknown
- **pass** — timestamp_order: LeRobot timestamp is finite and strictly increasing within this episode
- Signal `action` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 107, min: Some(110.0), max: Some(411.0), mean: Some(272.78504672897196) }, ComponentSummary { component_index: 1, count: 107, min: Some(152.0), max: Some(482.0), mean: Some(329.85046728971963) }]
- Signal `observation.state` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 107, min: Some(116.35305786132813), max: Some(408.9531555175781), mean: Some(272.7415542602539) }, ComponentSummary { component_index: 1, count: 107, min: Some(160.8635711669922), max: Some(478.77850341796875), mean: Some(330.8959066800982) }]
- Signal `timestamp` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 107, min: Some(0.0), max: Some(10.600000381469727), mean: Some(5.3000000037740325) }]

## Episode 15

Rows: 153 / 153. Tasks: Push the T-shaped block onto the T-shaped target..

- **pass** — episode_row_boundaries: observed 153 global index values; expected ordered half-open range [2056, 2209)
- **pass** — episode_row_count: read 153 rows; metadata declares 153
- **pass** — numeric_validity:action: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:observation.state: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:timestamp: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — outcome_label_integrity:next.success: observed label counts {"false": 153}; null rows 0 are retained as unknown
- **pass** — timestamp_order: LeRobot timestamp is finite and strictly increasing within this episode
- Signal `action` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 153, min: Some(54.0), max: Some(318.0), mean: Some(171.84967320261438) }, ComponentSummary { component_index: 1, count: 153, min: Some(190.0), max: Some(498.0), mean: Some(346.6666666666667) }]
- Signal `observation.state` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 153, min: Some(63.35775375366211), max: Some(313.9506530761719), mean: Some(171.9359147065605) }, ComponentSummary { component_index: 1, count: 153, min: Some(202.75401306152344), max: Some(476.6988830566406), mean: Some(348.5190938313802) }]
- Signal `timestamp` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 153, min: Some(0.0), max: Some(15.199999809265137), mean: Some(7.600000001392723) }]

## Episode 16

Rows: 126 / 126. Tasks: Push the T-shaped block onto the T-shaped target..

- **pass** — episode_row_boundaries: observed 126 global index values; expected ordered half-open range [2209, 2335)
- **pass** — episode_row_count: read 126 rows; metadata declares 126
- **pass** — numeric_validity:action: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:observation.state: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:timestamp: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — outcome_label_integrity:next.success: observed label counts {"false": 126}; null rows 0 are retained as unknown
- **pass** — timestamp_order: LeRobot timestamp is finite and strictly increasing within this episode
- Signal `action` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 126, min: Some(135.0), max: Some(436.0), mean: Some(278.4047619047619) }, ComponentSummary { component_index: 1, count: 126, min: Some(149.0), max: Some(385.0), mean: Some(229.38095238095238) }]
- Signal `observation.state` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 126, min: Some(137.1174774169922), max: Some(433.3304138183594), mean: Some(277.3019365583147) }, ComponentSummary { component_index: 1, count: 126, min: Some(151.9138946533203), max: Some(368.12579345703125), mean: Some(230.162597171844) }]
- Signal `timestamp` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 126, min: Some(0.0), max: Some(12.5), mean: Some(6.250000000177395) }]

## Episode 17

Rows: 102 / 102. Tasks: Push the T-shaped block onto the T-shaped target..

- **pass** — episode_row_boundaries: observed 102 global index values; expected ordered half-open range [2335, 2437)
- **pass** — episode_row_count: read 102 rows; metadata declares 102
- **pass** — numeric_validity:action: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:observation.state: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:timestamp: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — outcome_label_integrity:next.success: observed label counts {"false": 102}; null rows 0 are retained as unknown
- **pass** — timestamp_order: LeRobot timestamp is finite and strictly increasing within this episode
- Signal `action` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 102, min: Some(110.0), max: Some(351.0), mean: Some(219.58823529411765) }, ComponentSummary { component_index: 1, count: 102, min: Some(272.0), max: Some(459.0), mean: Some(376.2156862745098) }]
- Signal `observation.state` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 102, min: Some(113.64682006835938), max: Some(349.45489501953125), mean: Some(219.61798768884995) }, ComponentSummary { component_index: 1, count: 102, min: Some(274.6772155761719), max: Some(457.4360656738281), mean: Some(374.6942174574908) }]
- Signal `timestamp` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 102, min: Some(0.0), max: Some(10.100000381469727), mean: Some(5.050000003959034) }]

## Episode 18

Rows: 86 / 86. Tasks: Push the T-shaped block onto the T-shaped target..

- **pass** — episode_row_boundaries: observed 86 global index values; expected ordered half-open range [2437, 2523)
- **pass** — episode_row_count: read 86 rows; metadata declares 86
- **pass** — numeric_validity:action: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:observation.state: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:timestamp: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — outcome_label_integrity:next.success: observed label counts {"false": 86}; null rows 0 are retained as unknown
- **pass** — timestamp_order: LeRobot timestamp is finite and strictly increasing within this episode
- Signal `action` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 86, min: Some(100.0), max: Some(365.0), mean: Some(184.25581395348837) }, ComponentSummary { component_index: 1, count: 86, min: Some(262.0), max: Some(457.0), mean: Some(342.0348837209302) }]
- Signal `observation.state` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 86, min: Some(101.60979461669922), max: Some(357.2878112792969), mean: Some(188.52179194605628) }, ComponentSummary { component_index: 1, count: 86, min: Some(262.0017395019531), max: Some(450.8521728515625), mean: Some(343.80855932901073) }]
- Signal `timestamp` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 86, min: Some(0.0), max: Some(8.5), mean: Some(4.250000000259904) }]

## Episode 19

Rows: 75 / 75. Tasks: Push the T-shaped block onto the T-shaped target..

- **pass** — episode_row_boundaries: observed 75 global index values; expected ordered half-open range [2523, 2598)
- **pass** — episode_row_count: read 75 rows; metadata declares 75
- **pass** — numeric_validity:action: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:observation.state: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:timestamp: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — outcome_label_integrity:next.success: observed label counts {"false": 75}; null rows 0 are retained as unknown
- **pass** — timestamp_order: LeRobot timestamp is finite and strictly increasing within this episode
- Signal `action` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 75, min: Some(145.0), max: Some(422.0), mean: Some(321.6533333333333) }, ComponentSummary { component_index: 1, count: 75, min: Some(42.0), max: Some(242.0), mean: Some(146.17333333333335) }]
- Signal `observation.state` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 75, min: Some(143.0), max: Some(415.97186279296875), mean: Some(317.7006064860026) }, ComponentSummary { component_index: 1, count: 75, min: Some(43.492271423339844), max: Some(234.14227294921875), mean: Some(143.60406901041668) }]
- Signal `timestamp` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 75, min: Some(0.0), max: Some(7.400000095367432), mean: Some(3.700000000298023) }]

## Episode 20

Rows: 142 / 142. Tasks: Push the T-shaped block onto the T-shaped target..

- **pass** — episode_row_boundaries: observed 142 global index values; expected ordered half-open range [2598, 2740)
- **pass** — episode_row_count: read 142 rows; metadata declares 142
- **pass** — numeric_validity:action: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:observation.state: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:timestamp: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — outcome_label_integrity:next.success: observed label counts {"false": 142}; null rows 0 are retained as unknown
- **pass** — timestamp_order: LeRobot timestamp is finite and strictly increasing within this episode
- Signal `action` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 142, min: Some(102.0), max: Some(430.0), mean: Some(259.2535211267606) }, ComponentSummary { component_index: 1, count: 142, min: Some(141.0), max: Some(461.0), mean: Some(279.40845070422534) }]
- Signal `observation.state` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 142, min: Some(104.99613952636719), max: Some(427.49267578125), mean: Some(263.4308392162054) }, ComponentSummary { component_index: 1, count: 142, min: Some(149.75831604003906), max: Some(460.0020751953125), mean: Some(278.8540021869498) }]
- Signal `timestamp` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 142, min: Some(0.0), max: Some(14.100000381469727), mean: Some(7.050000002843813) }]

## Episode 21

Rows: 115 / 115. Tasks: Push the T-shaped block onto the T-shaped target..

- **pass** — episode_row_boundaries: observed 115 global index values; expected ordered half-open range [2740, 2855)
- **pass** — episode_row_count: read 115 rows; metadata declares 115
- **pass** — numeric_validity:action: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:observation.state: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:timestamp: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — outcome_label_integrity:next.success: observed label counts {"false": 115}; null rows 0 are retained as unknown
- **pass** — timestamp_order: LeRobot timestamp is finite and strictly increasing within this episode
- Signal `action` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 115, min: Some(237.0), max: Some(431.0), mean: Some(326.4869565217391) }, ComponentSummary { component_index: 1, count: 115, min: Some(86.0), max: Some(377.0), mean: Some(243.9304347826087) }]
- Signal `observation.state` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 115, min: Some(240.1260528564453), max: Some(428.3973083496094), mean: Some(326.42866608992864) }, ComponentSummary { component_index: 1, count: 115, min: Some(89.18560791015625), max: Some(367.69061279296875), mean: Some(246.62049812648607) }]
- Signal `timestamp` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 115, min: Some(0.0), max: Some(11.399999618530273), mean: Some(5.700000000194363) }]

## Episode 22

Rows: 109 / 109. Tasks: Push the T-shaped block onto the T-shaped target..

- **pass** — episode_row_boundaries: observed 109 global index values; expected ordered half-open range [2855, 2964)
- **pass** — episode_row_count: read 109 rows; metadata declares 109
- **pass** — numeric_validity:action: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:observation.state: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:timestamp: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — outcome_label_integrity:next.success: observed label counts {"false": 109}; null rows 0 are retained as unknown
- **pass** — timestamp_order: LeRobot timestamp is finite and strictly increasing within this episode
- Signal `action` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 109, min: Some(44.0), max: Some(437.0), mean: Some(140.94495412844037) }, ComponentSummary { component_index: 1, count: 109, min: Some(157.0), max: Some(470.0), mean: Some(331.45871559633025) }]
- Signal `observation.state` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 109, min: Some(47.15570831298828), max: Some(430.4400634765625), mean: Some(146.8757653542615) }, ComponentSummary { component_index: 1, count: 109, min: Some(169.26327514648438), max: Some(462.9868469238281), mean: Some(327.57720387310064) }]
- Signal `timestamp` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 109, min: Some(0.0), max: Some(10.800000190734863), mean: Some(5.400000003704784) }]

## Episode 23

Rows: 110 / 110. Tasks: Push the T-shaped block onto the T-shaped target..

- **pass** — episode_row_boundaries: observed 110 global index values; expected ordered half-open range [2964, 3074)
- **pass** — episode_row_count: read 110 rows; metadata declares 110
- **pass** — numeric_validity:action: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:observation.state: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:timestamp: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — outcome_label_integrity:next.success: observed label counts {"false": 110}; null rows 0 are retained as unknown
- **pass** — timestamp_order: LeRobot timestamp is finite and strictly increasing within this episode
- Signal `action` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 110, min: Some(32.0), max: Some(212.0), mean: Some(116.95454545454545) }, ComponentSummary { component_index: 1, count: 110, min: Some(91.0), max: Some(399.0), mean: Some(243.7) }]
- Signal `observation.state` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 110, min: Some(33.85976028442383), max: Some(208.5804443359375), mean: Some(116.3704107804732) }, ComponentSummary { component_index: 1, count: 110, min: Some(93.42576599121094), max: Some(393.8877258300781), mean: Some(242.13261052911932) }]
- Signal `timestamp` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 110, min: Some(0.0), max: Some(10.899999618530273), mean: Some(5.450000000203198) }]

## Episode 24

Rows: 98 / 98. Tasks: Push the T-shaped block onto the T-shaped target..

- **pass** — episode_row_boundaries: observed 98 global index values; expected ordered half-open range [3074, 3172)
- **pass** — episode_row_count: read 98 rows; metadata declares 98
- **pass** — numeric_validity:action: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:observation.state: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:timestamp: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — outcome_label_integrity:next.success: observed label counts {"false": 98}; null rows 0 are retained as unknown
- **pass** — timestamp_order: LeRobot timestamp is finite and strictly increasing within this episode
- Signal `action` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 98, min: Some(116.0), max: Some(453.0), mean: Some(199.53061224489795) }, ComponentSummary { component_index: 1, count: 98, min: Some(208.0), max: Some(463.0), mean: Some(339.01020408163265) }]
- Signal `observation.state` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 98, min: Some(122.18997192382813), max: Some(446.3001403808594), mean: Some(206.42552885717276) }, ComponentSummary { component_index: 1, count: 98, min: Some(208.56756591796875), max: Some(456.8788757324219), mean: Some(336.2619670945771) }]
- Signal `timestamp` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 98, min: Some(0.0), max: Some(9.699999809265137), mean: Some(4.850000002174353) }]

## Episode 25

Rows: 133 / 133. Tasks: Push the T-shaped block onto the T-shaped target..

- **pass** — episode_row_boundaries: observed 133 global index values; expected ordered half-open range [3172, 3305)
- **pass** — episode_row_count: read 133 rows; metadata declares 133
- **pass** — numeric_validity:action: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:observation.state: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:timestamp: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — outcome_label_integrity:next.success: observed label counts {"false": 133}; null rows 0 are retained as unknown
- **pass** — timestamp_order: LeRobot timestamp is finite and strictly increasing within this episode
- Signal `action` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 133, min: Some(117.0), max: Some(355.0), mean: Some(235.21804511278197) }, ComponentSummary { component_index: 1, count: 133, min: Some(262.0), max: Some(470.0), mean: Some(369.77443609022555) }]
- Signal `observation.state` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 133, min: Some(117.65253448486328), max: Some(354.9441223144531), mean: Some(235.68166947902594) }, ComponentSummary { component_index: 1, count: 133, min: Some(264.42108154296875), max: Some(468.8337707519531), mean: Some(370.1151129930539) }]
- Signal `timestamp` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 133, min: Some(0.0), max: Some(13.199999809265137), mean: Some(6.6000000016021545) }]

## Episode 26

Rows: 158 / 158. Tasks: Push the T-shaped block onto the T-shaped target..

- **pass** — episode_row_boundaries: observed 158 global index values; expected ordered half-open range [3305, 3463)
- **pass** — episode_row_count: read 158 rows; metadata declares 158
- **pass** — numeric_validity:action: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:observation.state: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:timestamp: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — outcome_label_integrity:next.success: observed label counts {"false": 158}; null rows 0 are retained as unknown
- **pass** — timestamp_order: LeRobot timestamp is finite and strictly increasing within this episode
- Signal `action` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 158, min: Some(166.0), max: Some(448.0), mean: Some(323.9113924050633) }, ComponentSummary { component_index: 1, count: 158, min: Some(156.0), max: Some(381.0), mean: Some(280.0126582278481) }]
- Signal `observation.state` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 158, min: Some(168.79812622070313), max: Some(447.61236572265625), mean: Some(326.58907994137536) }, ComponentSummary { component_index: 1, count: 158, min: Some(157.34735107421875), max: Some(375.4910888671875), mean: Some(282.35752463038966) }]
- Signal `timestamp` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 158, min: Some(0.0), max: Some(15.699999809265137), mean: Some(7.85000000134865) }]

## Episode 27

Rows: 112 / 112. Tasks: Push the T-shaped block onto the T-shaped target..

- **pass** — episode_row_boundaries: observed 112 global index values; expected ordered half-open range [3463, 3575)
- **pass** — episode_row_count: read 112 rows; metadata declares 112
- **pass** — numeric_validity:action: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:observation.state: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:timestamp: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — outcome_label_integrity:next.success: observed label counts {"false": 112}; null rows 0 are retained as unknown
- **pass** — timestamp_order: LeRobot timestamp is finite and strictly increasing within this episode
- Signal `action` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 112, min: Some(33.0), max: Some(307.0), mean: Some(149.33928571428572) }, ComponentSummary { component_index: 1, count: 112, min: Some(213.0), max: Some(441.0), mean: Some(376.1607142857143) }]
- Signal `observation.state` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 112, min: Some(33.12774658203125), max: Some(299.4576110839844), mean: Some(147.41268832342965) }, ComponentSummary { component_index: 1, count: 112, min: Some(223.72691345214844), max: Some(433.2906799316406), mean: Some(373.61676025390625) }]
- Signal `timestamp` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 112, min: Some(0.0), max: Some(11.100000381469727), mean: Some(5.550000003605549) }]

## Episode 28

Rows: 107 / 107. Tasks: Push the T-shaped block onto the T-shaped target..

- **pass** — episode_row_boundaries: observed 107 global index values; expected ordered half-open range [3575, 3682)
- **pass** — episode_row_count: read 107 rows; metadata declares 107
- **pass** — numeric_validity:action: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:observation.state: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:timestamp: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — outcome_label_integrity:next.success: observed label counts {"false": 107}; null rows 0 are retained as unknown
- **pass** — timestamp_order: LeRobot timestamp is finite and strictly increasing within this episode
- Signal `action` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 107, min: Some(260.0), max: Some(451.0), mean: Some(350.0841121495327) }, ComponentSummary { component_index: 1, count: 107, min: Some(45.0), max: Some(280.0), mean: Some(193.81308411214954) }]
- Signal `observation.state` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 107, min: Some(264.6381530761719), max: Some(448.8357849121094), mean: Some(351.1161687262704) }, ComponentSummary { component_index: 1, count: 107, min: Some(49.346954345703125), max: Some(276.2367248535156), mean: Some(189.5948013590875) }]
- Signal `timestamp` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 107, min: Some(0.0), max: Some(10.600000381469727), mean: Some(5.3000000037740325) }]

## Episode 29

Rows: 115 / 115. Tasks: Push the T-shaped block onto the T-shaped target..

- **pass** — episode_row_boundaries: observed 115 global index values; expected ordered half-open range [3682, 3797)
- **pass** — episode_row_count: read 115 rows; metadata declares 115
- **pass** — numeric_validity:action: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:observation.state: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:timestamp: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — outcome_label_integrity:next.success: observed label counts {"false": 115}; null rows 0 are retained as unknown
- **pass** — timestamp_order: LeRobot timestamp is finite and strictly increasing within this episode
- Signal `action` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 115, min: Some(23.0), max: Some(409.0), mean: Some(127.21739130434783) }, ComponentSummary { component_index: 1, count: 115, min: Some(269.0), max: Some(492.0), mean: Some(403.6608695652174) }]
- Signal `observation.state` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 115, min: Some(23.596208572387695), max: Some(421.0), mean: Some(132.84471641208813) }, ComponentSummary { component_index: 1, count: 115, min: Some(270.6499938964844), max: Some(491.81256103515625), mean: Some(402.26560164741846) }]
- Signal `timestamp` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 115, min: Some(0.0), max: Some(11.399999618530273), mean: Some(5.700000000194363) }]

## Episode 30

Rows: 84 / 84. Tasks: Push the T-shaped block onto the T-shaped target..

- **pass** — episode_row_boundaries: observed 84 global index values; expected ordered half-open range [3797, 3881)
- **pass** — episode_row_count: read 84 rows; metadata declares 84
- **pass** — numeric_validity:action: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:observation.state: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:timestamp: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — outcome_label_integrity:next.success: observed label counts {"false": 84}; null rows 0 are retained as unknown
- **pass** — timestamp_order: LeRobot timestamp is finite and strictly increasing within this episode
- Signal `action` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 84, min: Some(77.0), max: Some(350.0), mean: Some(188.58333333333334) }, ComponentSummary { component_index: 1, count: 84, min: Some(322.0), max: Some(460.0), mean: Some(407.10714285714283) }]
- Signal `observation.state` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 84, min: Some(78.48310852050781), max: Some(348.703125), mean: Some(193.93808937072754) }, ComponentSummary { component_index: 1, count: 84, min: Some(336.9823303222656), max: Some(453.89044189453125), mean: Some(407.0408161708287) }]
- Signal `timestamp` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 84, min: Some(0.0), max: Some(8.300000190734863), mean: Some(4.150000004807398) }]

## Episode 31

Rows: 95 / 95. Tasks: Push the T-shaped block onto the T-shaped target..

- **pass** — episode_row_boundaries: observed 95 global index values; expected ordered half-open range [3881, 3976)
- **pass** — episode_row_count: read 95 rows; metadata declares 95
- **pass** — numeric_validity:action: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:observation.state: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:timestamp: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — outcome_label_integrity:next.success: observed label counts {"false": 95}; null rows 0 are retained as unknown
- **pass** — timestamp_order: LeRobot timestamp is finite and strictly increasing within this episode
- Signal `action` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 95, min: Some(47.0), max: Some(288.0), mean: Some(124.74736842105263) }, ComponentSummary { component_index: 1, count: 95, min: Some(102.0), max: Some(385.0), mean: Some(242.8736842105263) }]
- Signal `observation.state` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 95, min: Some(47.524559020996094), max: Some(271.92340087890625), mean: Some(127.30615001477693) }, ComponentSummary { component_index: 1, count: 95, min: Some(103.33938598632813), max: Some(382.0267333984375), mean: Some(237.17461459511205) }]
- Signal `timestamp` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 95, min: Some(0.0), max: Some(9.399999618530273), mean: Some(4.700000000235281) }]

## Episode 32

Rows: 148 / 148. Tasks: Push the T-shaped block onto the T-shaped target..

- **pass** — episode_row_boundaries: observed 148 global index values; expected ordered half-open range [3976, 4124)
- **pass** — episode_row_count: read 148 rows; metadata declares 148
- **pass** — numeric_validity:action: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:observation.state: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:timestamp: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — outcome_label_integrity:next.success: observed label counts {"false": 148}; null rows 0 are retained as unknown
- **pass** — timestamp_order: LeRobot timestamp is finite and strictly increasing within this episode
- Signal `action` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 148, min: Some(125.0), max: Some(358.0), mean: Some(259.2635135135135) }, ComponentSummary { component_index: 1, count: 148, min: Some(107.0), max: Some(470.0), mean: Some(291.14864864864865) }]
- Signal `observation.state` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 148, min: Some(125.68526458740234), max: Some(348.2301940917969), mean: Some(259.07123766718684) }, ComponentSummary { component_index: 1, count: 148, min: Some(93.0), max: Some(469.1025085449219), mean: Some(288.42226848086796) }]
- Signal `timestamp` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 148, min: Some(0.0), max: Some(14.699999809265137), mean: Some(7.350000001439774) }]

## Episode 33

Rows: 120 / 120. Tasks: Push the T-shaped block onto the T-shaped target..

- **pass** — episode_row_boundaries: observed 120 global index values; expected ordered half-open range [4124, 4244)
- **pass** — episode_row_count: read 120 rows; metadata declares 120
- **pass** — numeric_validity:action: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:observation.state: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:timestamp: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — outcome_label_integrity:next.success: observed label counts {"false": 120}; null rows 0 are retained as unknown
- **pass** — timestamp_order: LeRobot timestamp is finite and strictly increasing within this episode
- Signal `action` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 120, min: Some(73.0), max: Some(422.0), mean: Some(320.375) }, ComponentSummary { component_index: 1, count: 120, min: Some(99.0), max: Some(441.0), mean: Some(277.4166666666667) }]
- Signal `observation.state` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 120, min: Some(70.0), max: Some(420.91522216796875), mean: Some(316.92303841908773) }, ComponentSummary { component_index: 1, count: 120, min: Some(102.05841064453125), max: Some(441.0), mean: Some(279.920921643575) }]
- Signal `timestamp` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 120, min: Some(0.0), max: Some(11.899999618530273), mean: Some(5.9500000001862645) }]

## Episode 34

Rows: 142 / 142. Tasks: Push the T-shaped block onto the T-shaped target..

- **pass** — episode_row_boundaries: observed 142 global index values; expected ordered half-open range [4244, 4386)
- **pass** — episode_row_count: read 142 rows; metadata declares 142
- **pass** — numeric_validity:action: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:observation.state: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:timestamp: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — outcome_label_integrity:next.success: observed label counts {"false": 142}; null rows 0 are retained as unknown
- **pass** — timestamp_order: LeRobot timestamp is finite and strictly increasing within this episode
- Signal `action` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 142, min: Some(114.0), max: Some(423.0), mean: Some(241.30985915492957) }, ComponentSummary { component_index: 1, count: 142, min: Some(137.0), max: Some(436.0), mean: Some(247.28169014084506) }]
- Signal `observation.state` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 142, min: Some(119.71586608886719), max: Some(422.8999938964844), mean: Some(241.6743243580133) }, ComponentSummary { component_index: 1, count: 142, min: Some(138.49180603027344), max: Some(425.9674987792969), mean: Some(248.99858243700484) }]
- Signal `timestamp` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 142, min: Some(0.0), max: Some(14.100000381469727), mean: Some(7.050000002843813) }]

## Episode 35

Rows: 143 / 143. Tasks: Push the T-shaped block onto the T-shaped target..

- **pass** — episode_row_boundaries: observed 143 global index values; expected ordered half-open range [4386, 4529)
- **pass** — episode_row_count: read 143 rows; metadata declares 143
- **pass** — numeric_validity:action: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:observation.state: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:timestamp: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — outcome_label_integrity:next.success: observed label counts {"false": 143}; null rows 0 are retained as unknown
- **pass** — timestamp_order: LeRobot timestamp is finite and strictly increasing within this episode
- Signal `action` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 143, min: Some(66.0), max: Some(341.0), mean: Some(182.67132867132867) }, ComponentSummary { component_index: 1, count: 143, min: Some(118.0), max: Some(470.0), mean: Some(294.65734265734267) }]
- Signal `observation.state` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 143, min: Some(66.10475158691406), max: Some(337.7857360839844), mean: Some(182.37771003563088) }, ComponentSummary { component_index: 1, count: 143, min: Some(128.0709991455078), max: Some(469.9946594238281), mean: Some(295.9322268612735) }]
- Signal `timestamp` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 143, min: Some(0.0), max: Some(14.199999809265137), mean: Some(7.100000001490116) }]

## Episode 36

Rows: 142 / 142. Tasks: Push the T-shaped block onto the T-shaped target..

- **pass** — episode_row_boundaries: observed 142 global index values; expected ordered half-open range [4529, 4671)
- **pass** — episode_row_count: read 142 rows; metadata declares 142
- **pass** — numeric_validity:action: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:observation.state: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:timestamp: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — outcome_label_integrity:next.success: observed label counts {"false": 142}; null rows 0 are retained as unknown
- **pass** — timestamp_order: LeRobot timestamp is finite and strictly increasing within this episode
- Signal `action` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 142, min: Some(116.0), max: Some(296.0), mean: Some(198.50704225352112) }, ComponentSummary { component_index: 1, count: 142, min: Some(141.0), max: Some(467.0), mean: Some(269.4718309859155) }]
- Signal `observation.state` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 142, min: Some(116.19889831542969), max: Some(293.3325500488281), mean: Some(197.1063986764827) }, ComponentSummary { component_index: 1, count: 142, min: Some(146.12518310546875), max: Some(465.82830810546875), mean: Some(267.8610650720731) }]
- Signal `timestamp` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 142, min: Some(0.0), max: Some(14.100000381469727), mean: Some(7.050000002843813) }]

## Episode 37

Rows: 121 / 121. Tasks: Push the T-shaped block onto the T-shaped target..

- **pass** — episode_row_boundaries: observed 121 global index values; expected ordered half-open range [4671, 4792)
- **pass** — episode_row_count: read 121 rows; metadata declares 121
- **pass** — numeric_validity:action: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:observation.state: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:timestamp: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — outcome_label_integrity:next.success: observed label counts {"false": 121}; null rows 0 are retained as unknown
- **pass** — timestamp_order: LeRobot timestamp is finite and strictly increasing within this episode
- Signal `action` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 121, min: Some(98.0), max: Some(454.0), mean: Some(271.72727272727275) }, ComponentSummary { component_index: 1, count: 121, min: Some(121.0), max: Some(413.0), mean: Some(198.95867768595042) }]
- Signal `observation.state` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 121, min: Some(101.0434341430664), max: Some(453.5121765136719), mean: Some(276.813728963048) }, ComponentSummary { component_index: 1, count: 121, min: Some(121.26861572265625), max: Some(413.0), mean: Some(201.94547246507378) }]
- Signal `timestamp` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 121, min: Some(0.0), max: Some(12.0), mean: Some(6.000000000184725) }]

## Episode 38

Rows: 186 / 186. Tasks: Push the T-shaped block onto the T-shaped target..

- **pass** — episode_row_boundaries: observed 186 global index values; expected ordered half-open range [4792, 4978)
- **pass** — episode_row_count: read 186 rows; metadata declares 186
- **pass** — numeric_validity:action: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:observation.state: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:timestamp: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — outcome_label_integrity:next.success: observed label counts {"false": 186}; null rows 0 are retained as unknown
- **pass** — timestamp_order: LeRobot timestamp is finite and strictly increasing within this episode
- Signal `action` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 186, min: Some(49.0), max: Some(453.0), mean: Some(236.58064516129033) }, ComponentSummary { component_index: 1, count: 186, min: Some(97.0), max: Some(463.0), mean: Some(344.35483870967744) }]
- Signal `observation.state` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 186, min: Some(53.913211822509766), max: Some(451.9154052734375), mean: Some(239.35195457294424) }, ComponentSummary { component_index: 1, count: 186, min: Some(102.18232727050781), max: Some(460.61651611328125), mean: Some(341.81974845804194) }]
- Signal `timestamp` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 186, min: Some(0.0), max: Some(18.5), mean: Some(9.25000000012017) }]

## Episode 39

Rows: 99 / 99. Tasks: Push the T-shaped block onto the T-shaped target..

- **pass** — episode_row_boundaries: observed 99 global index values; expected ordered half-open range [4978, 5077)
- **pass** — episode_row_count: read 99 rows; metadata declares 99
- **pass** — numeric_validity:action: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:observation.state: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:timestamp: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — outcome_label_integrity:next.success: observed label counts {"false": 99}; null rows 0 are retained as unknown
- **pass** — timestamp_order: LeRobot timestamp is finite and strictly increasing within this episode
- Signal `action` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 99, min: Some(57.0), max: Some(472.0), mean: Some(159.57575757575756) }, ComponentSummary { component_index: 1, count: 99, min: Some(107.0), max: Some(379.0), mean: Some(250.55555555555554) }]
- Signal `observation.state` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 99, min: Some(58.801979064941406), max: Some(457.5270690917969), mean: Some(166.56955911655618) }, ComponentSummary { component_index: 1, count: 99, min: Some(109.44395446777344), max: Some(376.1446533203125), mean: Some(245.6475635875355) }]
- Signal `timestamp` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 99, min: Some(0.0), max: Some(9.800000190734863), mean: Some(4.900000004079005) }]

## Episode 40

Rows: 139 / 139. Tasks: Push the T-shaped block onto the T-shaped target..

- **pass** — episode_row_boundaries: observed 139 global index values; expected ordered half-open range [5077, 5216)
- **pass** — episode_row_count: read 139 rows; metadata declares 139
- **pass** — numeric_validity:action: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:observation.state: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:timestamp: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — outcome_label_integrity:next.success: observed label counts {"false": 139}; null rows 0 are retained as unknown
- **pass** — timestamp_order: LeRobot timestamp is finite and strictly increasing within this episode
- Signal `action` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 139, min: Some(27.0), max: Some(371.0), mean: Some(171.3884892086331) }, ComponentSummary { component_index: 1, count: 139, min: Some(94.0), max: Some(407.0), mean: Some(263.2589928057554) }]
- Signal `observation.state` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 139, min: Some(35.40935516357422), max: Some(376.0), mean: Some(174.54598732817945) }, ComponentSummary { component_index: 1, count: 139, min: Some(101.85174560546875), max: Some(405.6754455566406), mean: Some(263.31237710637157) }]
- Signal `timestamp` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 139, min: Some(0.0), max: Some(13.800000190734863), mean: Some(6.90000000290519) }]

## Episode 41

Rows: 73 / 73. Tasks: Push the T-shaped block onto the T-shaped target..

- **pass** — episode_row_boundaries: observed 73 global index values; expected ordered half-open range [5216, 5289)
- **pass** — episode_row_count: read 73 rows; metadata declares 73
- **pass** — numeric_validity:action: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:observation.state: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:timestamp: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — outcome_label_integrity:next.success: observed label counts {"false": 73}; null rows 0 are retained as unknown
- **pass** — timestamp_order: LeRobot timestamp is finite and strictly increasing within this episode
- Signal `action` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 73, min: Some(250.0), max: Some(449.0), mean: Some(326.93150684931504) }, ComponentSummary { component_index: 1, count: 73, min: Some(101.0), max: Some(355.0), mean: Some(261.8082191780822) }]
- Signal `observation.state` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 73, min: Some(250.00083923339844), max: Some(447.93548583984375), mean: Some(333.01104276474206) }, ComponentSummary { component_index: 1, count: 73, min: Some(111.1124038696289), max: Some(352.1584777832031), mean: Some(258.09319911590995) }]
- Signal `timestamp` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 73, min: Some(0.0), max: Some(7.199999809265137), mean: Some(3.5999999963869787) }]

## Episode 42

Rows: 136 / 136. Tasks: Push the T-shaped block onto the T-shaped target..

- **pass** — episode_row_boundaries: observed 136 global index values; expected ordered half-open range [5289, 5425)
- **pass** — episode_row_count: read 136 rows; metadata declares 136
- **pass** — numeric_validity:action: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:observation.state: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:timestamp: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — outcome_label_integrity:next.success: observed label counts {"false": 136}; null rows 0 are retained as unknown
- **pass** — timestamp_order: LeRobot timestamp is finite and strictly increasing within this episode
- Signal `action` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 136, min: Some(124.0), max: Some(444.0), mean: Some(299.36764705882354) }, ComponentSummary { component_index: 1, count: 136, min: Some(169.0), max: Some(400.0), mean: Some(301.8014705882353) }]
- Signal `observation.state` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 136, min: Some(135.4966583251953), max: Some(439.7339782714844), mean: Some(299.2799371831557) }, ComponentSummary { component_index: 1, count: 136, min: Some(170.3531494140625), max: Some(398.1095275878906), mean: Some(302.6699348898495) }]
- Signal `timestamp` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 136, min: Some(0.0), max: Some(13.5), mean: Some(6.750000000164351) }]

## Episode 43

Rows: 118 / 118. Tasks: Push the T-shaped block onto the T-shaped target..

- **pass** — episode_row_boundaries: observed 118 global index values; expected ordered half-open range [5425, 5543)
- **pass** — episode_row_count: read 118 rows; metadata declares 118
- **pass** — numeric_validity:action: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:observation.state: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:timestamp: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — outcome_label_integrity:next.success: observed label counts {"false": 118}; null rows 0 are retained as unknown
- **pass** — timestamp_order: LeRobot timestamp is finite and strictly increasing within this episode
- Signal `action` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 118, min: Some(151.0), max: Some(459.0), mean: Some(301.09322033898303) }, ComponentSummary { component_index: 1, count: 118, min: Some(317.0), max: Some(481.0), mean: Some(389.26271186440675) }]
- Signal `observation.state` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 118, min: Some(152.03712463378906), max: Some(457.4486999511719), mean: Some(305.6320361121226) }, ComponentSummary { component_index: 1, count: 118, min: Some(318.84234619140625), max: Some(480.0474853515625), mean: Some(389.6447076312566) }]
- Signal `timestamp` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 118, min: Some(0.0), max: Some(11.699999809265137), mean: Some(5.850000001805818) }]

## Episode 44

Rows: 127 / 127. Tasks: Push the T-shaped block onto the T-shaped target..

- **pass** — episode_row_boundaries: observed 127 global index values; expected ordered half-open range [5543, 5670)
- **pass** — episode_row_count: read 127 rows; metadata declares 127
- **pass** — numeric_validity:action: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:observation.state: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:timestamp: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — outcome_label_integrity:next.success: observed label counts {"false": 127}; null rows 0 are retained as unknown
- **pass** — timestamp_order: LeRobot timestamp is finite and strictly increasing within this episode
- Signal `action` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 127, min: Some(179.0), max: Some(387.0), mean: Some(291.73228346456693) }, ComponentSummary { component_index: 1, count: 127, min: Some(94.0), max: Some(405.0), mean: Some(245.29921259842519) }]
- Signal `observation.state` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 127, min: Some(186.5301513671875), max: Some(383.50958251953125), mean: Some(292.7708412230484) }, ComponentSummary { component_index: 1, count: 127, min: Some(96.53105926513672), max: Some(394.1567687988281), mean: Some(246.11496878796675) }]
- Signal `timestamp` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 127, min: Some(0.0), max: Some(12.600000381469727), mean: Some(6.300000003179696) }]

## Episode 45

Rows: 152 / 152. Tasks: Push the T-shaped block onto the T-shaped target..

- **pass** — episode_row_boundaries: observed 152 global index values; expected ordered half-open range [5670, 5822)
- **pass** — episode_row_count: read 152 rows; metadata declares 152
- **pass** — numeric_validity:action: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:observation.state: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:timestamp: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — outcome_label_integrity:next.success: observed label counts {"false": 152}; null rows 0 are retained as unknown
- **pass** — timestamp_order: LeRobot timestamp is finite and strictly increasing within this episode
- Signal `action` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 152, min: Some(47.0), max: Some(349.0), mean: Some(175.88815789473685) }, ComponentSummary { component_index: 1, count: 152, min: Some(156.0), max: Some(428.0), mean: Some(276.42105263157896) }]
- Signal `observation.state` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 152, min: Some(49.4310417175293), max: Some(342.84429931640625), mean: Some(176.34843751003868) }, ComponentSummary { component_index: 1, count: 152, min: Some(162.7536163330078), max: Some(430.0), mean: Some(277.75460915816456) }]
- Signal `timestamp` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 152, min: Some(0.0), max: Some(15.100000381469727), mean: Some(7.55000000265672) }]

## Episode 46

Rows: 83 / 83. Tasks: Push the T-shaped block onto the T-shaped target..

- **pass** — episode_row_boundaries: observed 83 global index values; expected ordered half-open range [5822, 5905)
- **pass** — episode_row_count: read 83 rows; metadata declares 83
- **pass** — numeric_validity:action: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:observation.state: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:timestamp: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — outcome_label_integrity:next.success: observed label counts {"false": 83}; null rows 0 are retained as unknown
- **pass** — timestamp_order: LeRobot timestamp is finite and strictly increasing within this episode
- Signal `action` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 83, min: Some(68.0), max: Some(267.0), mean: Some(168.66265060240963) }, ComponentSummary { component_index: 1, count: 83, min: Some(269.0), max: Some(437.0), mean: Some(341.09638554216866) }]
- Signal `observation.state` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 83, min: Some(71.31398010253906), max: Some(256.4076232910156), mean: Some(169.6633071899414) }, ComponentSummary { component_index: 1, count: 83, min: Some(269.133544921875), max: Some(432.9345397949219), mean: Some(341.67424103150887) }]
- Signal `timestamp` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 83, min: Some(0.0), max: Some(8.199999809265137), mean: Some(4.100000002567309) }]

## Episode 47

Rows: 109 / 109. Tasks: Push the T-shaped block onto the T-shaped target..

- **pass** — episode_row_boundaries: observed 109 global index values; expected ordered half-open range [5905, 6014)
- **pass** — episode_row_count: read 109 rows; metadata declares 109
- **pass** — numeric_validity:action: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:observation.state: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:timestamp: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — outcome_label_integrity:next.success: observed label counts {"false": 109}; null rows 0 are retained as unknown
- **pass** — timestamp_order: LeRobot timestamp is finite and strictly increasing within this episode
- Signal `action` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 109, min: Some(182.0), max: Some(444.0), mean: Some(336.6788990825688) }, ComponentSummary { component_index: 1, count: 109, min: Some(111.0), max: Some(464.0), mean: Some(245.77981651376146) }]
- Signal `observation.state` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 109, min: Some(184.13059997558594), max: Some(436.8359680175781), mean: Some(334.7033438026358) }, ComponentSummary { component_index: 1, count: 109, min: Some(115.72677612304688), max: Some(452.4164733886719), mean: Some(250.17495083590165) }]
- Signal `timestamp` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 109, min: Some(0.0), max: Some(10.800000190734863), mean: Some(5.400000003704784) }]

## Episode 48

Rows: 138 / 138. Tasks: Push the T-shaped block onto the T-shaped target..

- **pass** — episode_row_boundaries: observed 138 global index values; expected ordered half-open range [6014, 6152)
- **pass** — episode_row_count: read 138 rows; metadata declares 138
- **pass** — numeric_validity:action: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:observation.state: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:timestamp: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — outcome_label_integrity:next.success: observed label counts {"false": 138}; null rows 0 are retained as unknown
- **pass** — timestamp_order: LeRobot timestamp is finite and strictly increasing within this episode
- Signal `action` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 138, min: Some(44.0), max: Some(436.0), mean: Some(272.5289855072464) }, ComponentSummary { component_index: 1, count: 138, min: Some(114.0), max: Some(476.0), mean: Some(324.1159420289855) }]
- Signal `observation.state` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 138, min: Some(44.90613555908203), max: Some(435.1971130371094), mean: Some(269.15674339515573) }, ComponentSummary { component_index: 1, count: 138, min: Some(101.0), max: Some(473.9681091308594), mean: Some(322.0740951869799) }]
- Signal `timestamp` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 138, min: Some(0.0), max: Some(13.699999809265137), mean: Some(6.850000001544106) }]

## Episode 49

Rows: 83 / 83. Tasks: Push the T-shaped block onto the T-shaped target..

- **pass** — episode_row_boundaries: observed 83 global index values; expected ordered half-open range [6152, 6235)
- **pass** — episode_row_count: read 83 rows; metadata declares 83
- **pass** — numeric_validity:action: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:observation.state: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:timestamp: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — outcome_label_integrity:next.success: observed label counts {"false": 83}; null rows 0 are retained as unknown
- **pass** — timestamp_order: LeRobot timestamp is finite and strictly increasing within this episode
- Signal `action` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 83, min: Some(227.0), max: Some(429.0), mean: Some(325.6144578313253) }, ComponentSummary { component_index: 1, count: 83, min: Some(161.0), max: Some(333.0), mean: Some(258.8433734939759) }]
- Signal `observation.state` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 83, min: Some(223.0), max: Some(427.384033203125), mean: Some(324.1330235492752) }, ComponentSummary { component_index: 1, count: 83, min: Some(162.882080078125), max: Some(332.79315185546875), mean: Some(258.2483787077019) }]
- Signal `timestamp` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 83, min: Some(0.0), max: Some(8.199999809265137), mean: Some(4.100000002567309) }]

## Episode 50

Rows: 69 / 69. Tasks: Push the T-shaped block onto the T-shaped target..

- **pass** — episode_row_boundaries: observed 69 global index values; expected ordered half-open range [6235, 6304)
- **pass** — episode_row_count: read 69 rows; metadata declares 69
- **pass** — numeric_validity:action: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:observation.state: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:timestamp: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — outcome_label_integrity:next.success: observed label counts {"false": 69}; null rows 0 are retained as unknown
- **pass** — timestamp_order: LeRobot timestamp is finite and strictly increasing within this episode
- Signal `action` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 69, min: Some(114.0), max: Some(243.0), mean: Some(198.8985507246377) }, ComponentSummary { component_index: 1, count: 69, min: Some(312.0), max: Some(472.0), mean: Some(369.7826086956522) }]
- Signal `observation.state` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 69, min: Some(119.32772064208984), max: Some(242.8973846435547), mean: Some(201.59618565656137) }, ComponentSummary { component_index: 1, count: 69, min: Some(312.23828125), max: Some(458.5277404785156), mean: Some(373.4979433806046) }]
- Signal `timestamp` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 69, min: Some(0.0), max: Some(6.800000190734863), mean: Some(3.3999999989418015) }]

## Episode 51

Rows: 73 / 73. Tasks: Push the T-shaped block onto the T-shaped target..

- **pass** — episode_row_boundaries: observed 73 global index values; expected ordered half-open range [6304, 6377)
- **pass** — episode_row_count: read 73 rows; metadata declares 73
- **pass** — numeric_validity:action: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:observation.state: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:timestamp: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — outcome_label_integrity:next.success: observed label counts {"false": 73}; null rows 0 are retained as unknown
- **pass** — timestamp_order: LeRobot timestamp is finite and strictly increasing within this episode
- Signal `action` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 73, min: Some(100.0), max: Some(329.0), mean: Some(221.5205479452055) }, ComponentSummary { component_index: 1, count: 73, min: Some(30.0), max: Some(299.0), mean: Some(176.8904109589041) }]
- Signal `observation.state` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 73, min: Some(103.2234115600586), max: Some(323.9170227050781), mean: Some(218.5569734965285) }, ComponentSummary { component_index: 1, count: 73, min: Some(32.93829345703125), max: Some(291.48028564453125), mean: Some(176.8963964801945) }]
- Signal `timestamp` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 73, min: Some(0.0), max: Some(7.199999809265137), mean: Some(3.5999999963869787) }]

## Episode 52

Rows: 136 / 136. Tasks: Push the T-shaped block onto the T-shaped target..

- **pass** — episode_row_boundaries: observed 136 global index values; expected ordered half-open range [6377, 6513)
- **pass** — episode_row_count: read 136 rows; metadata declares 136
- **pass** — numeric_validity:action: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:observation.state: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:timestamp: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — outcome_label_integrity:next.success: observed label counts {"false": 136}; null rows 0 are retained as unknown
- **pass** — timestamp_order: LeRobot timestamp is finite and strictly increasing within this episode
- Signal `action` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 136, min: Some(48.0), max: Some(354.0), mean: Some(198.96323529411765) }, ComponentSummary { component_index: 1, count: 136, min: Some(112.0), max: Some(385.0), mean: Some(217.53676470588235) }]
- Signal `observation.state` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 136, min: Some(52.20856857299805), max: Some(351.1749572753906), mean: Some(197.79157714282766) }, ComponentSummary { component_index: 1, count: 136, min: Some(116.58424377441406), max: Some(383.9689025878906), mean: Some(218.8308016272152) }]
- Signal `timestamp` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 136, min: Some(0.0), max: Some(13.5), mean: Some(6.750000000164351) }]

## Episode 53

Rows: 173 / 173. Tasks: Push the T-shaped block onto the T-shaped target..

- **pass** — episode_row_boundaries: observed 173 global index values; expected ordered half-open range [6513, 6686)
- **pass** — episode_row_count: read 173 rows; metadata declares 173
- **pass** — numeric_validity:action: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:observation.state: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:timestamp: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — outcome_label_integrity:next.success: observed label counts {"false": 173}; null rows 0 are retained as unknown
- **pass** — timestamp_order: LeRobot timestamp is finite and strictly increasing within this episode
- Signal `action` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 173, min: Some(64.0), max: Some(400.0), mean: Some(267.2543352601156) }, ComponentSummary { component_index: 1, count: 173, min: Some(126.0), max: Some(420.0), mean: Some(244.96531791907515) }]
- Signal `observation.state` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 173, min: Some(67.00321197509766), max: Some(396.86883544921875), mean: Some(264.8695784993254) }, ComponentSummary { component_index: 1, count: 173, min: Some(126.32095336914063), max: Some(418.9306945800781), mean: Some(245.31024738818923) }]
- Signal `timestamp` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 173, min: Some(0.0), max: Some(17.200000762939453), mean: Some(8.600000006744283) }]

## Episode 54

Rows: 205 / 205. Tasks: Push the T-shaped block onto the T-shaped target..

- **pass** — episode_row_boundaries: observed 205 global index values; expected ordered half-open range [6686, 6891)
- **pass** — episode_row_count: read 205 rows; metadata declares 205
- **pass** — numeric_validity:action: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:observation.state: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:timestamp: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — outcome_label_integrity:next.success: observed label counts {"false": 205}; null rows 0 are retained as unknown
- **pass** — timestamp_order: LeRobot timestamp is finite and strictly increasing within this episode
- Signal `action` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 205, min: Some(120.0), max: Some(484.0), mean: Some(318.0) }, ComponentSummary { component_index: 1, count: 205, min: Some(76.0), max: Some(442.0), mean: Some(231.22926829268292) }]
- Signal `observation.state` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 205, min: Some(127.21826934814453), max: Some(482.59716796875), mean: Some(316.3231331057665) }, ComponentSummary { component_index: 1, count: 205, min: Some(85.67402648925781), max: Some(403.4900207519531), mean: Some(232.38874437285634) }]
- Signal `timestamp` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 205, min: Some(0.0), max: Some(20.399999618530273), mean: Some(10.200000000109032) }]

## Episode 55

Rows: 106 / 106. Tasks: Push the T-shaped block onto the T-shaped target..

- **pass** — episode_row_boundaries: observed 106 global index values; expected ordered half-open range [6891, 6997)
- **pass** — episode_row_count: read 106 rows; metadata declares 106
- **pass** — numeric_validity:action: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:observation.state: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:timestamp: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — outcome_label_integrity:next.success: observed label counts {"false": 106}; null rows 0 are retained as unknown
- **pass** — timestamp_order: LeRobot timestamp is finite and strictly increasing within this episode
- Signal `action` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 106, min: Some(23.0), max: Some(301.0), mean: Some(161.46226415094338) }, ComponentSummary { component_index: 1, count: 106, min: Some(136.0), max: Some(357.0), mean: Some(224.43396226415095) }]
- Signal `observation.state` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 106, min: Some(25.299732208251953), max: Some(298.9298095703125), mean: Some(159.2315335723589) }, ComponentSummary { component_index: 1, count: 106, min: Some(140.87852478027344), max: Some(351.50390625), mean: Some(226.13172610300893) }]
- Signal `timestamp` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 106, min: Some(0.0), max: Some(10.5), mean: Some(5.250000000210865) }]

## Episode 56

Rows: 105 / 105. Tasks: Push the T-shaped block onto the T-shaped target..

- **pass** — episode_row_boundaries: observed 105 global index values; expected ordered half-open range [6997, 7102)
- **pass** — episode_row_count: read 105 rows; metadata declares 105
- **pass** — numeric_validity:action: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:observation.state: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:timestamp: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — outcome_label_integrity:next.success: observed label counts {"false": 105}; null rows 0 are retained as unknown
- **pass** — timestamp_order: LeRobot timestamp is finite and strictly increasing within this episode
- Signal `action` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 105, min: Some(121.0), max: Some(420.0), mean: Some(245.32380952380953) }, ComponentSummary { component_index: 1, count: 105, min: Some(336.0), max: Some(476.0), mean: Some(397.57142857142856) }]
- Signal `observation.state` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 105, min: Some(123.88493347167969), max: Some(406.14300537109375), mean: Some(250.6658189319429) }, ComponentSummary { component_index: 1, count: 105, min: Some(338.0672302246094), max: Some(475.6741027832031), mean: Some(399.6722415015811) }]
- Signal `timestamp` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 105, min: Some(0.0), max: Some(10.399999618530273), mean: Some(5.2000000002128735) }]

## Episode 57

Rows: 83 / 83. Tasks: Push the T-shaped block onto the T-shaped target..

- **pass** — episode_row_boundaries: observed 83 global index values; expected ordered half-open range [7102, 7185)
- **pass** — episode_row_count: read 83 rows; metadata declares 83
- **pass** — numeric_validity:action: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:observation.state: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:timestamp: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — outcome_label_integrity:next.success: observed label counts {"false": 83}; null rows 0 are retained as unknown
- **pass** — timestamp_order: LeRobot timestamp is finite and strictly increasing within this episode
- Signal `action` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 83, min: Some(73.0), max: Some(276.0), mean: Some(150.65060240963857) }, ComponentSummary { component_index: 1, count: 83, min: Some(61.0), max: Some(375.0), mean: Some(253.0) }]
- Signal `observation.state` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 83, min: Some(76.47515106201172), max: Some(269.32122802734375), mean: Some(153.79815618675875) }, ComponentSummary { component_index: 1, count: 83, min: Some(55.0), max: Some(373.6920471191406), mean: Some(244.18868324555547) }]
- Signal `timestamp` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 83, min: Some(0.0), max: Some(8.199999809265137), mean: Some(4.100000002567309) }]

## Episode 58

Rows: 118 / 118. Tasks: Push the T-shaped block onto the T-shaped target..

- **pass** — episode_row_boundaries: observed 118 global index values; expected ordered half-open range [7185, 7303)
- **pass** — episode_row_count: read 118 rows; metadata declares 118
- **pass** — numeric_validity:action: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:observation.state: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:timestamp: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — outcome_label_integrity:next.success: observed label counts {"false": 118}; null rows 0 are retained as unknown
- **pass** — timestamp_order: LeRobot timestamp is finite and strictly increasing within this episode
- Signal `action` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 118, min: Some(265.0), max: Some(446.0), mean: Some(339.16101694915255) }, ComponentSummary { component_index: 1, count: 118, min: Some(74.0), max: Some(328.0), mean: Some(226.45762711864407) }]
- Signal `observation.state` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 118, min: Some(265.39019775390625), max: Some(444.147216796875), mean: Some(340.6316140384997) }, ComponentSummary { component_index: 1, count: 118, min: Some(77.36221313476563), max: Some(325.1756896972656), mean: Some(223.04508862252962) }]
- Signal `timestamp` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 118, min: Some(0.0), max: Some(11.699999809265137), mean: Some(5.850000001805818) }]

## Episode 59

Rows: 122 / 122. Tasks: Push the T-shaped block onto the T-shaped target..

- **pass** — episode_row_boundaries: observed 122 global index values; expected ordered half-open range [7303, 7425)
- **pass** — episode_row_count: read 122 rows; metadata declares 122
- **pass** — numeric_validity:action: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:observation.state: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:timestamp: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — outcome_label_integrity:next.success: observed label counts {"false": 122}; null rows 0 are retained as unknown
- **pass** — timestamp_order: LeRobot timestamp is finite and strictly increasing within this episode
- Signal `action` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 122, min: Some(106.0), max: Some(365.0), mean: Some(196.75409836065575) }, ComponentSummary { component_index: 1, count: 122, min: Some(240.0), max: Some(423.0), mean: Some(322.9590163934426) }]
- Signal `observation.state` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 122, min: Some(106.7415542602539), max: Some(364.086669921875), mean: Some(198.05275463667073) }, ComponentSummary { component_index: 1, count: 122, min: Some(242.4060821533203), max: Some(422.73028564453125), mean: Some(321.0346963601034) }]
- Signal `timestamp` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 122, min: Some(0.0), max: Some(12.100000381469727), mean: Some(6.050000003310012) }]

## Episode 60

Rows: 60 / 60. Tasks: Push the T-shaped block onto the T-shaped target..

- **pass** — episode_row_boundaries: observed 60 global index values; expected ordered half-open range [7425, 7485)
- **pass** — episode_row_count: read 60 rows; metadata declares 60
- **pass** — numeric_validity:action: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:observation.state: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:timestamp: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — outcome_label_integrity:next.success: observed label counts {"false": 60}; null rows 0 are retained as unknown
- **pass** — timestamp_order: LeRobot timestamp is finite and strictly increasing within this episode
- Signal `action` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 60, min: Some(89.0), max: Some(284.0), mean: Some(143.5) }, ComponentSummary { component_index: 1, count: 60, min: Some(114.0), max: Some(390.0), mean: Some(273.98333333333335) }]
- Signal `observation.state` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 60, min: Some(93.43318176269531), max: Some(263.5744934082031), mean: Some(147.34833793640138) }, ComponentSummary { component_index: 1, count: 60, min: Some(115.0), max: Some(383.4645690917969), mean: Some(264.04280344645184) }]
- Signal `timestamp` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 60, min: Some(0.0), max: Some(5.900000095367432), mean: Some(2.950000000372529) }]

## Episode 61

Rows: 150 / 150. Tasks: Push the T-shaped block onto the T-shaped target..

- **pass** — episode_row_boundaries: observed 150 global index values; expected ordered half-open range [7485, 7635)
- **pass** — episode_row_count: read 150 rows; metadata declares 150
- **pass** — numeric_validity:action: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:observation.state: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:timestamp: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — outcome_label_integrity:next.success: observed label counts {"false": 150}; null rows 0 are retained as unknown
- **pass** — timestamp_order: LeRobot timestamp is finite and strictly increasing within this episode
- Signal `action` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 150, min: Some(12.0), max: Some(294.0), mean: Some(130.88666666666666) }, ComponentSummary { component_index: 1, count: 150, min: Some(83.0), max: Some(482.0), mean: Some(328.4266666666667) }]
- Signal `observation.state` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 150, min: Some(19.967885971069336), max: Some(282.54913330078125), mean: Some(130.07625331878663) }, ComponentSummary { component_index: 1, count: 150, min: Some(68.0), max: Some(477.5727844238281), mean: Some(325.1386779785156) }]
- Signal `timestamp` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 150, min: Some(0.0), max: Some(14.899999618530273), mean: Some(7.450000000149012) }]

## Episode 62

Rows: 67 / 67. Tasks: Push the T-shaped block onto the T-shaped target..

- **pass** — episode_row_boundaries: observed 67 global index values; expected ordered half-open range [7635, 7702)
- **pass** — episode_row_count: read 67 rows; metadata declares 67
- **pass** — numeric_validity:action: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:observation.state: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:timestamp: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — outcome_label_integrity:next.success: observed label counts {"false": 67}; null rows 0 are retained as unknown
- **pass** — timestamp_order: LeRobot timestamp is finite and strictly increasing within this episode
- Signal `action` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 67, min: Some(53.0), max: Some(166.0), mean: Some(119.55223880597015) }, ComponentSummary { component_index: 1, count: 67, min: Some(49.0), max: Some(401.0), mean: Some(288.6119402985075) }]
- Signal `observation.state` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 67, min: Some(58.00455856323242), max: Some(159.67713928222656), mean: Some(116.0661958722926) }, ComponentSummary { component_index: 1, count: 67, min: Some(60.96760177612305), max: Some(398.9205017089844), mean: Some(278.4820130191632) }]
- Signal `timestamp` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 67, min: Some(0.0), max: Some(6.599999904632568), mean: Some(3.299999998910214) }]

## Episode 63

Rows: 140 / 140. Tasks: Push the T-shaped block onto the T-shaped target..

- **pass** — episode_row_boundaries: observed 140 global index values; expected ordered half-open range [7702, 7842)
- **pass** — episode_row_count: read 140 rows; metadata declares 140
- **pass** — numeric_validity:action: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:observation.state: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:timestamp: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — outcome_label_integrity:next.success: observed label counts {"false": 140}; null rows 0 are retained as unknown
- **pass** — timestamp_order: LeRobot timestamp is finite and strictly increasing within this episode
- Signal `action` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 140, min: Some(73.0), max: Some(370.0), mean: Some(199.14285714285714) }, ComponentSummary { component_index: 1, count: 140, min: Some(119.0), max: Some(463.0), mean: Some(288.35714285714283) }]
- Signal `observation.state` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 140, min: Some(79.11249542236328), max: Some(367.0513916015625), mean: Some(198.03374083382744) }, ComponentSummary { component_index: 1, count: 140, min: Some(124.70394897460938), max: Some(459.7248229980469), mean: Some(285.14825346810477) }]
- Signal `timestamp` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 140, min: Some(0.0), max: Some(13.899999618530273), mean: Some(6.950000000159656) }]

## Episode 64

Rows: 103 / 103. Tasks: Push the T-shaped block onto the T-shaped target..

- **pass** — episode_row_boundaries: observed 103 global index values; expected ordered half-open range [7842, 7945)
- **pass** — episode_row_count: read 103 rows; metadata declares 103
- **pass** — numeric_validity:action: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:observation.state: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:timestamp: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — outcome_label_integrity:next.success: observed label counts {"false": 103}; null rows 0 are retained as unknown
- **pass** — timestamp_order: LeRobot timestamp is finite and strictly increasing within this episode
- Signal `action` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 103, min: Some(35.0), max: Some(196.0), mean: Some(112.3495145631068) }, ComponentSummary { component_index: 1, count: 103, min: Some(151.0), max: Some(406.0), mean: Some(293.3495145631068) }]
- Signal `observation.state` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 103, min: Some(35.632259368896484), max: Some(184.60525512695313), mean: Some(112.58333735790067) }, ComponentSummary { component_index: 1, count: 103, min: Some(153.4105987548828), max: Some(402.3351745605469), mean: Some(290.17243142729825) }]
- Signal `timestamp` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 103, min: Some(0.0), max: Some(10.199999809265137), mean: Some(5.100000002068802) }]

## Episode 65

Rows: 166 / 166. Tasks: Push the T-shaped block onto the T-shaped target..

- **pass** — episode_row_boundaries: observed 166 global index values; expected ordered half-open range [7945, 8111)
- **pass** — episode_row_count: read 166 rows; metadata declares 166
- **pass** — numeric_validity:action: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:observation.state: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:timestamp: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — outcome_label_integrity:next.success: observed label counts {"false": 166}; null rows 0 are retained as unknown
- **pass** — timestamp_order: LeRobot timestamp is finite and strictly increasing within this episode
- Signal `action` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 166, min: Some(37.0), max: Some(338.0), mean: Some(198.81927710843374) }, ComponentSummary { component_index: 1, count: 166, min: Some(148.0), max: Some(493.0), mean: Some(327.65060240963857) }]
- Signal `observation.state` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 166, min: Some(38.45686721801758), max: Some(352.0), mean: Some(200.99907539551518) }, ComponentSummary { component_index: 1, count: 166, min: Some(151.07606506347656), max: Some(491.8148193359375), mean: Some(324.8811961714044) }]
- Signal `timestamp` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 166, min: Some(0.0), max: Some(16.5), mean: Some(8.25000000013465) }]

## Episode 66

Rows: 67 / 67. Tasks: Push the T-shaped block onto the T-shaped target..

- **pass** — episode_row_boundaries: observed 67 global index values; expected ordered half-open range [8111, 8178)
- **pass** — episode_row_count: read 67 rows; metadata declares 67
- **pass** — numeric_validity:action: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:observation.state: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:timestamp: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — outcome_label_integrity:next.success: observed label counts {"false": 67}; null rows 0 are retained as unknown
- **pass** — timestamp_order: LeRobot timestamp is finite and strictly increasing within this episode
- Signal `action` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 67, min: Some(46.0), max: Some(304.0), mean: Some(199.6417910447761) }, ComponentSummary { component_index: 1, count: 67, min: Some(108.0), max: Some(389.0), mean: Some(196.17910447761193) }]
- Signal `observation.state` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 67, min: Some(51.267940521240234), max: Some(302.43548583984375), mean: Some(195.41211882633948) }, ComponentSummary { component_index: 1, count: 67, min: Some(110.27448272705078), max: Some(375.4352111816406), mean: Some(201.69947302519387) }]
- Signal `timestamp` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 67, min: Some(0.0), max: Some(6.599999904632568), mean: Some(3.299999998910214) }]

## Episode 67

Rows: 104 / 104. Tasks: Push the T-shaped block onto the T-shaped target..

- **pass** — episode_row_boundaries: observed 104 global index values; expected ordered half-open range [8178, 8282)
- **pass** — episode_row_count: read 104 rows; metadata declares 104
- **pass** — numeric_validity:action: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:observation.state: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:timestamp: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — outcome_label_integrity:next.success: observed label counts {"false": 104}; null rows 0 are retained as unknown
- **pass** — timestamp_order: LeRobot timestamp is finite and strictly increasing within this episode
- Signal `action` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 104, min: Some(135.0), max: Some(400.0), mean: Some(273.75) }, ComponentSummary { component_index: 1, count: 104, min: Some(92.0), max: Some(417.0), mean: Some(237.4903846153846) }]
- Signal `observation.state` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 104, min: Some(142.14027404785156), max: Some(398.7113342285156), mean: Some(276.2489220545842) }, ComponentSummary { component_index: 1, count: 104, min: Some(92.95901489257813), max: Some(412.0227966308594), mean: Some(240.205738727863) }]
- Signal `timestamp` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 104, min: Some(0.0), max: Some(10.300000190734863), mean: Some(5.150000003882899) }]

## Episode 68

Rows: 90 / 90. Tasks: Push the T-shaped block onto the T-shaped target..

- **pass** — episode_row_boundaries: observed 90 global index values; expected ordered half-open range [8282, 8372)
- **pass** — episode_row_count: read 90 rows; metadata declares 90
- **pass** — numeric_validity:action: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:observation.state: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:timestamp: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — outcome_label_integrity:next.success: observed label counts {"false": 90}; null rows 0 are retained as unknown
- **pass** — timestamp_order: LeRobot timestamp is finite and strictly increasing within this episode
- Signal `action` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 90, min: Some(140.0), max: Some(422.0), mean: Some(263.27777777777777) }, ComponentSummary { component_index: 1, count: 90, min: Some(271.0), max: Some(485.0), mean: Some(384.3333333333333) }]
- Signal `observation.state` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 90, min: Some(142.31988525390625), max: Some(421.26690673828125), mean: Some(269.09915347629124) }, ComponentSummary { component_index: 1, count: 90, min: Some(252.0), max: Some(482.67047119140625), mean: Some(381.66506822374134) }]
- Signal `timestamp` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 90, min: Some(0.0), max: Some(8.899999618530273), mean: Some(4.450000000248353) }]

## Episode 69

Rows: 150 / 150. Tasks: Push the T-shaped block onto the T-shaped target..

- **pass** — episode_row_boundaries: observed 150 global index values; expected ordered half-open range [8372, 8522)
- **pass** — episode_row_count: read 150 rows; metadata declares 150
- **pass** — numeric_validity:action: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:observation.state: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:timestamp: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — outcome_label_integrity:next.success: observed label counts {"false": 150}; null rows 0 are retained as unknown
- **pass** — timestamp_order: LeRobot timestamp is finite and strictly increasing within this episode
- Signal `action` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 150, min: Some(15.0), max: Some(289.0), mean: Some(142.35333333333332) }, ComponentSummary { component_index: 1, count: 150, min: Some(128.0), max: Some(400.0), mean: Some(300.38666666666666) }]
- Signal `observation.state` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 150, min: Some(19.11469841003418), max: Some(287.81451416015625), mean: Some(141.51402051289875) }, ComponentSummary { component_index: 1, count: 150, min: Some(132.96913146972656), max: Some(396.0472106933594), mean: Some(298.80066579182943) }]
- Signal `timestamp` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 150, min: Some(0.0), max: Some(14.899999618530273), mean: Some(7.450000000149012) }]

## Episode 70

Rows: 186 / 186. Tasks: Push the T-shaped block onto the T-shaped target..

- **pass** — episode_row_boundaries: observed 186 global index values; expected ordered half-open range [8522, 8708)
- **pass** — episode_row_count: read 186 rows; metadata declares 186
- **pass** — numeric_validity:action: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:observation.state: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:timestamp: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — outcome_label_integrity:next.success: observed label counts {"false": 186}; null rows 0 are retained as unknown
- **pass** — timestamp_order: LeRobot timestamp is finite and strictly increasing within this episode
- Signal `action` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 186, min: Some(98.0), max: Some(396.0), mean: Some(205.39247311827958) }, ComponentSummary { component_index: 1, count: 186, min: Some(153.0), max: Some(483.0), mean: Some(337.60215053763443) }]
- Signal `observation.state` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 186, min: Some(100.63025665283203), max: Some(394.60980224609375), mean: Some(207.04396020212482) }, ComponentSummary { component_index: 1, count: 186, min: Some(156.7273406982422), max: Some(479.23052978515625), mean: Some(337.9835101712135) }]
- Signal `timestamp` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 186, min: Some(0.0), max: Some(18.5), mean: Some(9.25000000012017) }]

## Episode 71

Rows: 134 / 134. Tasks: Push the T-shaped block onto the T-shaped target..

- **pass** — episode_row_boundaries: observed 134 global index values; expected ordered half-open range [8708, 8842)
- **pass** — episode_row_count: read 134 rows; metadata declares 134
- **pass** — numeric_validity:action: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:observation.state: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:timestamp: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — outcome_label_integrity:next.success: observed label counts {"false": 134}; null rows 0 are retained as unknown
- **pass** — timestamp_order: LeRobot timestamp is finite and strictly increasing within this episode
- Signal `action` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 134, min: Some(40.0), max: Some(351.0), mean: Some(191.16417910447763) }, ComponentSummary { component_index: 1, count: 134, min: Some(62.0), max: Some(374.0), mean: Some(223.02985074626866) }]
- Signal `observation.state` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 134, min: Some(41.4387321472168), max: Some(349.31195068359375), mean: Some(188.98037554612802) }, ComponentSummary { component_index: 1, count: 134, min: Some(61.0), max: Some(370.9674987792969), mean: Some(219.56137158977452) }]
- Signal `timestamp` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 134, min: Some(0.0), max: Some(13.300000190734863), mean: Some(6.650000003013593) }]

## Episode 72

Rows: 148 / 148. Tasks: Push the T-shaped block onto the T-shaped target..

- **pass** — episode_row_boundaries: observed 148 global index values; expected ordered half-open range [8842, 8990)
- **pass** — episode_row_count: read 148 rows; metadata declares 148
- **pass** — numeric_validity:action: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:observation.state: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:timestamp: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — outcome_label_integrity:next.success: observed label counts {"false": 148}; null rows 0 are retained as unknown
- **pass** — timestamp_order: LeRobot timestamp is finite and strictly increasing within this episode
- Signal `action` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 148, min: Some(85.0), max: Some(346.0), mean: Some(194.47297297297297) }, ComponentSummary { component_index: 1, count: 148, min: Some(113.0), max: Some(458.0), mean: Some(297.3716216216216) }]
- Signal `observation.state` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 148, min: Some(87.67170715332031), max: Some(344.0153503417969), mean: Some(197.30459130776896) }, ComponentSummary { component_index: 1, count: 148, min: Some(96.0), max: Some(457.1276550292969), mean: Some(293.17482968923207) }]
- Signal `timestamp` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 148, min: Some(0.0), max: Some(14.699999809265137), mean: Some(7.350000001439774) }]

## Episode 73

Rows: 112 / 112. Tasks: Push the T-shaped block onto the T-shaped target..

- **pass** — episode_row_boundaries: observed 112 global index values; expected ordered half-open range [8990, 9102)
- **pass** — episode_row_count: read 112 rows; metadata declares 112
- **pass** — numeric_validity:action: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:observation.state: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:timestamp: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — outcome_label_integrity:next.success: observed label counts {"false": 112}; null rows 0 are retained as unknown
- **pass** — timestamp_order: LeRobot timestamp is finite and strictly increasing within this episode
- Signal `action` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 112, min: Some(167.0), max: Some(443.0), mean: Some(326.07142857142856) }, ComponentSummary { component_index: 1, count: 112, min: Some(217.0), max: Some(443.0), mean: Some(327.17857142857144) }]
- Signal `observation.state` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 112, min: Some(183.16500854492188), max: Some(440.3955383300781), mean: Some(324.61067022596086) }, ComponentSummary { component_index: 1, count: 112, min: Some(219.92176818847656), max: Some(444.0), mean: Some(331.7187156677246) }]
- Signal `timestamp` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 112, min: Some(0.0), max: Some(11.100000381469727), mean: Some(5.550000003605549) }]

## Episode 74

Rows: 118 / 118. Tasks: Push the T-shaped block onto the T-shaped target..

- **pass** — episode_row_boundaries: observed 118 global index values; expected ordered half-open range [9102, 9220)
- **pass** — episode_row_count: read 118 rows; metadata declares 118
- **pass** — numeric_validity:action: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:observation.state: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:timestamp: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — outcome_label_integrity:next.success: observed label counts {"false": 118}; null rows 0 are retained as unknown
- **pass** — timestamp_order: LeRobot timestamp is finite and strictly increasing within this episode
- Signal `action` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 118, min: Some(89.0), max: Some(420.0), mean: Some(259.6949152542373) }, ComponentSummary { component_index: 1, count: 118, min: Some(189.0), max: Some(389.0), mean: Some(262.364406779661) }]
- Signal `observation.state` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 118, min: Some(92.60137176513672), max: Some(417.64300537109375), mean: Some(263.80075040914244) }, ComponentSummary { component_index: 1, count: 118, min: Some(187.0), max: Some(387.37384033203125), mean: Some(260.6566625045518) }]
- Signal `timestamp` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 118, min: Some(0.0), max: Some(11.699999809265137), mean: Some(5.850000001805818) }]

## Episode 75

Rows: 98 / 98. Tasks: Push the T-shaped block onto the T-shaped target..

- **pass** — episode_row_boundaries: observed 98 global index values; expected ordered half-open range [9220, 9318)
- **pass** — episode_row_count: read 98 rows; metadata declares 98
- **pass** — numeric_validity:action: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:observation.state: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:timestamp: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — outcome_label_integrity:next.success: observed label counts {"false": 98}; null rows 0 are retained as unknown
- **pass** — timestamp_order: LeRobot timestamp is finite and strictly increasing within this episode
- Signal `action` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 98, min: Some(69.0), max: Some(311.0), mean: Some(171.4591836734694) }, ComponentSummary { component_index: 1, count: 98, min: Some(264.0), max: Some(441.0), mean: Some(343.7551020408163) }]
- Signal `observation.state` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 98, min: Some(69.52738189697266), max: Some(305.81341552734375), mean: Some(173.92469678606307) }, ComponentSummary { component_index: 1, count: 98, min: Some(264.03173828125), max: Some(440.4880065917969), mean: Some(347.56879845444035) }]
- Signal `timestamp` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 98, min: Some(0.0), max: Some(9.699999809265137), mean: Some(4.850000002174353) }]

## Episode 76

Rows: 89 / 89. Tasks: Push the T-shaped block onto the T-shaped target..

- **pass** — episode_row_boundaries: observed 89 global index values; expected ordered half-open range [9318, 9407)
- **pass** — episode_row_count: read 89 rows; metadata declares 89
- **pass** — numeric_validity:action: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:observation.state: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:timestamp: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — outcome_label_integrity:next.success: observed label counts {"false": 89}; null rows 0 are retained as unknown
- **pass** — timestamp_order: LeRobot timestamp is finite and strictly increasing within this episode
- Signal `action` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 89, min: Some(186.0), max: Some(449.0), mean: Some(336.5056179775281) }, ComponentSummary { component_index: 1, count: 89, min: Some(113.0), max: Some(457.0), mean: Some(220.47191011235955) }]
- Signal `observation.state` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 89, min: Some(201.21998596191406), max: Some(447.6981201171875), mean: Some(334.79441456312543) }, ComponentSummary { component_index: 1, count: 89, min: Some(113.47613525390625), max: Some(447.6021728515625), mean: Some(225.74715020683374) }]
- Signal `timestamp` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 89, min: Some(0.0), max: Some(8.800000190734863), mean: Some(4.40000000453732) }]

## Episode 77

Rows: 122 / 122. Tasks: Push the T-shaped block onto the T-shaped target..

- **pass** — episode_row_boundaries: observed 122 global index values; expected ordered half-open range [9407, 9529)
- **pass** — episode_row_count: read 122 rows; metadata declares 122
- **pass** — numeric_validity:action: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:observation.state: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:timestamp: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — outcome_label_integrity:next.success: observed label counts {"false": 122}; null rows 0 are retained as unknown
- **pass** — timestamp_order: LeRobot timestamp is finite and strictly increasing within this episode
- Signal `action` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 122, min: Some(74.0), max: Some(315.0), mean: Some(167.0737704918033) }, ComponentSummary { component_index: 1, count: 122, min: Some(156.0), max: Some(468.0), mean: Some(357.5409836065574) }]
- Signal `observation.state` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 122, min: Some(75.86498260498047), max: Some(313.3735656738281), mean: Some(169.2199513794946) }, ComponentSummary { component_index: 1, count: 122, min: Some(145.0), max: Some(466.9485778808594), mean: Some(353.4015728059362) }]
- Signal `timestamp` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 122, min: Some(0.0), max: Some(12.100000381469727), mean: Some(6.050000003310012) }]

## Episode 78

Rows: 176 / 176. Tasks: Push the T-shaped block onto the T-shaped target..

- **pass** — episode_row_boundaries: observed 176 global index values; expected ordered half-open range [9529, 9705)
- **pass** — episode_row_count: read 176 rows; metadata declares 176
- **pass** — numeric_validity:action: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:observation.state: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:timestamp: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — outcome_label_integrity:next.success: observed label counts {"false": 176}; null rows 0 are retained as unknown
- **pass** — timestamp_order: LeRobot timestamp is finite and strictly increasing within this episode
- Signal `action` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 176, min: Some(132.0), max: Some(367.0), mean: Some(251.19886363636363) }, ComponentSummary { component_index: 1, count: 176, min: Some(97.0), max: Some(466.0), mean: Some(312.39204545454544) }]
- Signal `observation.state` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 176, min: Some(132.96670532226563), max: Some(358.7943115234375), mean: Some(251.74506386843595) }, ComponentSummary { component_index: 1, count: 176, min: Some(90.0), max: Some(464.433349609375), mean: Some(308.7525668144226) }]
- Signal `timestamp` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 176, min: Some(0.0), max: Some(17.5), mean: Some(8.750000000126999) }]

## Episode 79

Rows: 70 / 70. Tasks: Push the T-shaped block onto the T-shaped target..

- **pass** — episode_row_boundaries: observed 70 global index values; expected ordered half-open range [9705, 9775)
- **pass** — episode_row_count: read 70 rows; metadata declares 70
- **pass** — numeric_validity:action: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:observation.state: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:timestamp: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — outcome_label_integrity:next.success: observed label counts {"false": 70}; null rows 0 are retained as unknown
- **pass** — timestamp_order: LeRobot timestamp is finite and strictly increasing within this episode
- Signal `action` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 70, min: Some(84.0), max: Some(411.0), mean: Some(188.4142857142857) }, ComponentSummary { component_index: 1, count: 70, min: Some(172.0), max: Some(426.0), mean: Some(314.4714285714286) }]
- Signal `observation.state` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 70, min: Some(86.5963134765625), max: Some(398.32208251953125), mean: Some(191.68210220336914) }, ComponentSummary { component_index: 1, count: 70, min: Some(174.2909393310547), max: Some(412.85357666015625), mean: Some(311.5260458809989) }]
- Signal `timestamp` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 70, min: Some(0.0), max: Some(6.900000095367432), mean: Some(3.4500000003193105) }]

## Episode 80

Rows: 117 / 117. Tasks: Push the T-shaped block onto the T-shaped target..

- **pass** — episode_row_boundaries: observed 117 global index values; expected ordered half-open range [9775, 9892)
- **pass** — episode_row_count: read 117 rows; metadata declares 117
- **pass** — numeric_validity:action: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:observation.state: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:timestamp: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — outcome_label_integrity:next.success: observed label counts {"false": 117}; null rows 0 are retained as unknown
- **pass** — timestamp_order: LeRobot timestamp is finite and strictly increasing within this episode
- Signal `action` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 117, min: Some(129.0), max: Some(393.0), mean: Some(266.0) }, ComponentSummary { component_index: 1, count: 117, min: Some(69.0), max: Some(414.0), mean: Some(261.9145299145299) }]
- Signal `observation.state` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 117, min: Some(132.26026916503906), max: Some(388.0770568847656), mean: Some(267.5905035296057) }, ComponentSummary { component_index: 1, count: 117, min: Some(71.61874389648438), max: Some(409.9968566894531), mean: Some(259.66621659759784) }]
- Signal `timestamp` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 117, min: Some(0.0), max: Some(11.600000381469727), mean: Some(5.800000003451466) }]

## Episode 81

Rows: 113 / 113. Tasks: Push the T-shaped block onto the T-shaped target..

- **pass** — episode_row_boundaries: observed 113 global index values; expected ordered half-open range [9892, 10005)
- **pass** — episode_row_count: read 113 rows; metadata declares 113
- **pass** — numeric_validity:action: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:observation.state: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:timestamp: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — outcome_label_integrity:next.success: observed label counts {"false": 113}; null rows 0 are retained as unknown
- **pass** — timestamp_order: LeRobot timestamp is finite and strictly increasing within this episode
- Signal `action` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 113, min: Some(27.0), max: Some(370.0), mean: Some(127.50442477876106) }, ComponentSummary { component_index: 1, count: 113, min: Some(237.0), max: Some(476.0), mean: Some(367.60176991150445) }]
- Signal `observation.state` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 113, min: Some(30.948148727416992), max: Some(373.0), mean: Some(132.14426926806965) }, ComponentSummary { component_index: 1, count: 113, min: Some(240.31936645507813), max: Some(471.15313720703125), mean: Some(365.16987663876694) }]
- Signal `timestamp` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 113, min: Some(0.0), max: Some(11.199999809265137), mean: Some(5.600000001885722) }]

## Episode 82

Rows: 94 / 94. Tasks: Push the T-shaped block onto the T-shaped target..

- **pass** — episode_row_boundaries: observed 94 global index values; expected ordered half-open range [10005, 10099)
- **pass** — episode_row_count: read 94 rows; metadata declares 94
- **pass** — numeric_validity:action: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:observation.state: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:timestamp: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — outcome_label_integrity:next.success: observed label counts {"false": 94}; null rows 0 are retained as unknown
- **pass** — timestamp_order: LeRobot timestamp is finite and strictly increasing within this episode
- Signal `action` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 94, min: Some(64.0), max: Some(207.0), mean: Some(128.90425531914894) }, ComponentSummary { component_index: 1, count: 94, min: Some(162.0), max: Some(376.0), mean: Some(258.1595744680851) }]
- Signal `observation.state` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 94, min: Some(66.30720520019531), max: Some(188.68746948242188), mean: Some(129.48111586875103) }, ComponentSummary { component_index: 1, count: 94, min: Some(162.80633544921875), max: Some(373.8142395019531), mean: Some(253.6804161883415) }]
- Signal `timestamp` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 94, min: Some(0.0), max: Some(9.300000190734863), mean: Some(4.650000004295973) }]

## Episode 83

Rows: 139 / 139. Tasks: Push the T-shaped block onto the T-shaped target..

- **pass** — episode_row_boundaries: observed 139 global index values; expected ordered half-open range [10099, 10238)
- **pass** — episode_row_count: read 139 rows; metadata declares 139
- **pass** — numeric_validity:action: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:observation.state: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:timestamp: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — outcome_label_integrity:next.success: observed label counts {"false": 139}; null rows 0 are retained as unknown
- **pass** — timestamp_order: LeRobot timestamp is finite and strictly increasing within this episode
- Signal `action` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 139, min: Some(104.0), max: Some(476.0), mean: Some(345.45323741007195) }, ComponentSummary { component_index: 1, count: 139, min: Some(55.0), max: Some(481.0), mean: Some(309.431654676259) }]
- Signal `observation.state` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 139, min: Some(120.9636001586914), max: Some(474.5119934082031), mean: Some(343.0555107610689) }, ComponentSummary { component_index: 1, count: 139, min: Some(61.50312423706055), max: Some(478.0234375), mean: Some(306.4019364555963) }]
- Signal `timestamp` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 139, min: Some(0.0), max: Some(13.800000190734863), mean: Some(6.90000000290519) }]

## Episode 84

Rows: 80 / 80. Tasks: Push the T-shaped block onto the T-shaped target..

- **pass** — episode_row_boundaries: observed 80 global index values; expected ordered half-open range [10238, 10318)
- **pass** — episode_row_count: read 80 rows; metadata declares 80
- **pass** — numeric_validity:action: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:observation.state: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:timestamp: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — outcome_label_integrity:next.success: observed label counts {"false": 80}; null rows 0 are retained as unknown
- **pass** — timestamp_order: LeRobot timestamp is finite and strictly increasing within this episode
- Signal `action` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 80, min: Some(237.0), max: Some(395.0), mean: Some(311.1125) }, ComponentSummary { component_index: 1, count: 80, min: Some(185.0), max: Some(391.0), mean: Some(282.5125) }]
- Signal `observation.state` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 80, min: Some(237.7686309814453), max: Some(392.15069580078125), mean: Some(311.63605918884275) }, ComponentSummary { component_index: 1, count: 80, min: Some(189.40194702148438), max: Some(395.0), mean: Some(287.0403299331665) }]
- Signal `timestamp` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 80, min: Some(0.0), max: Some(7.900000095367432), mean: Some(3.9500000002793967) }]

## Episode 85

Rows: 111 / 111. Tasks: Push the T-shaped block onto the T-shaped target..

- **pass** — episode_row_boundaries: observed 111 global index values; expected ordered half-open range [10318, 10429)
- **pass** — episode_row_count: read 111 rows; metadata declares 111
- **pass** — numeric_validity:action: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:observation.state: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:timestamp: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — outcome_label_integrity:next.success: observed label counts {"false": 111}; null rows 0 are retained as unknown
- **pass** — timestamp_order: LeRobot timestamp is finite and strictly increasing within this episode
- Signal `action` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 111, min: Some(237.0), max: Some(410.0), mean: Some(321.43243243243245) }, ComponentSummary { component_index: 1, count: 111, min: Some(89.0), max: Some(355.0), mean: Some(238.97297297297297) }]
- Signal `observation.state` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 111, min: Some(239.16079711914063), max: Some(412.0), mean: Some(325.2830638713665) }, ComponentSummary { component_index: 1, count: 111, min: Some(90.91168975830078), max: Some(348.4540100097656), mean: Some(236.48640510627814) }]
- Signal `timestamp` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 111, min: Some(0.0), max: Some(11.0), mean: Some(5.500000000201367) }]

## Episode 86

Rows: 104 / 104. Tasks: Push the T-shaped block onto the T-shaped target..

- **pass** — episode_row_boundaries: observed 104 global index values; expected ordered half-open range [10429, 10533)
- **pass** — episode_row_count: read 104 rows; metadata declares 104
- **pass** — numeric_validity:action: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:observation.state: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:timestamp: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — outcome_label_integrity:next.success: observed label counts {"false": 104}; null rows 0 are retained as unknown
- **pass** — timestamp_order: LeRobot timestamp is finite and strictly increasing within this episode
- Signal `action` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 104, min: Some(210.0), max: Some(487.0), mean: Some(342.0673076923077) }, ComponentSummary { component_index: 1, count: 104, min: Some(185.0), max: Some(414.0), mean: Some(290.4326923076923) }]
- Signal `observation.state` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 104, min: Some(198.0), max: Some(484.1187438964844), mean: Some(340.4568989093487) }, ComponentSummary { component_index: 1, count: 104, min: Some(189.45669555664063), max: Some(411.46051025390625), mean: Some(294.2405260526217) }]
- Signal `timestamp` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 104, min: Some(0.0), max: Some(10.300000190734863), mean: Some(5.150000003882899) }]

## Episode 87

Rows: 115 / 115. Tasks: Push the T-shaped block onto the T-shaped target..

- **pass** — episode_row_boundaries: observed 115 global index values; expected ordered half-open range [10533, 10648)
- **pass** — episode_row_count: read 115 rows; metadata declares 115
- **pass** — numeric_validity:action: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:observation.state: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:timestamp: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — outcome_label_integrity:next.success: observed label counts {"false": 115}; null rows 0 are retained as unknown
- **pass** — timestamp_order: LeRobot timestamp is finite and strictly increasing within this episode
- Signal `action` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 115, min: Some(128.0), max: Some(377.0), mean: Some(237.4695652173913) }, ComponentSummary { component_index: 1, count: 115, min: Some(240.0), max: Some(488.0), mean: Some(398.1478260869565) }]
- Signal `observation.state` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 115, min: Some(129.4481964111328), max: Some(383.0), mean: Some(242.14707429305366) }, ComponentSummary { component_index: 1, count: 115, min: Some(237.0), max: Some(486.5975341796875), mean: Some(395.62694662342903) }]
- Signal `timestamp` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 115, min: Some(0.0), max: Some(11.399999618530273), mean: Some(5.700000000194363) }]

## Episode 88

Rows: 81 / 81. Tasks: Push the T-shaped block onto the T-shaped target..

- **pass** — episode_row_boundaries: observed 81 global index values; expected ordered half-open range [10648, 10729)
- **pass** — episode_row_count: read 81 rows; metadata declares 81
- **pass** — numeric_validity:action: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:observation.state: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:timestamp: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — outcome_label_integrity:next.success: observed label counts {"false": 81}; null rows 0 are retained as unknown
- **pass** — timestamp_order: LeRobot timestamp is finite and strictly increasing within this episode
- Signal `action` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 81, min: Some(45.0), max: Some(346.0), mean: Some(142.1851851851852) }, ComponentSummary { component_index: 1, count: 81, min: Some(152.0), max: Some(440.0), mean: Some(294.55555555555554) }]
- Signal `observation.state` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 81, min: Some(50.75048828125), max: Some(345.14129638671875), mean: Some(147.83548755410277) }, ComponentSummary { component_index: 1, count: 81, min: Some(155.7418670654297), max: Some(424.2190856933594), mean: Some(296.62157204710405) }]
- Signal `timestamp` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 81, min: Some(0.0), max: Some(8.0), mean: Some(4.000000000275947) }]

## Episode 89

Rows: 138 / 138. Tasks: Push the T-shaped block onto the T-shaped target..

- **pass** — episode_row_boundaries: observed 138 global index values; expected ordered half-open range [10729, 10867)
- **pass** — episode_row_count: read 138 rows; metadata declares 138
- **pass** — numeric_validity:action: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:observation.state: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:timestamp: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — outcome_label_integrity:next.success: observed label counts {"false": 138}; null rows 0 are retained as unknown
- **pass** — timestamp_order: LeRobot timestamp is finite and strictly increasing within this episode
- Signal `action` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 138, min: Some(20.0), max: Some(325.0), mean: Some(135.90579710144928) }, ComponentSummary { component_index: 1, count: 138, min: Some(182.0), max: Some(504.0), mean: Some(341.05797101449275) }]
- Signal `observation.state` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 138, min: Some(22.717824935913086), max: Some(336.0), mean: Some(139.0623425193455) }, ComponentSummary { component_index: 1, count: 138, min: Some(182.0), max: Some(495.8260192871094), mean: Some(338.05037180582684) }]
- Signal `timestamp` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 138, min: Some(0.0), max: Some(13.699999809265137), mean: Some(6.850000001544106) }]

## Episode 90

Rows: 109 / 109. Tasks: Push the T-shaped block onto the T-shaped target..

- **pass** — episode_row_boundaries: observed 109 global index values; expected ordered half-open range [10867, 10976)
- **pass** — episode_row_count: read 109 rows; metadata declares 109
- **pass** — numeric_validity:action: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:observation.state: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:timestamp: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — outcome_label_integrity:next.success: observed label counts {"false": 109}; null rows 0 are retained as unknown
- **pass** — timestamp_order: LeRobot timestamp is finite and strictly increasing within this episode
- Signal `action` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 109, min: Some(67.0), max: Some(408.0), mean: Some(167.9816513761468) }, ComponentSummary { component_index: 1, count: 109, min: Some(214.0), max: Some(402.0), mean: Some(341.35779816513764) }]
- Signal `observation.state` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 109, min: Some(67.59783935546875), max: Some(403.1244812011719), mean: Some(173.46634121116148) }, ComponentSummary { component_index: 1, count: 109, min: Some(207.0), max: Some(397.3067626953125), mean: Some(338.2159352433791) }]
- Signal `timestamp` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 109, min: Some(0.0), max: Some(10.800000190734863), mean: Some(5.400000003704784) }]

## Episode 91

Rows: 101 / 101. Tasks: Push the T-shaped block onto the T-shaped target..

- **pass** — episode_row_boundaries: observed 101 global index values; expected ordered half-open range [10976, 11077)
- **pass** — episode_row_count: read 101 rows; metadata declares 101
- **pass** — numeric_validity:action: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:observation.state: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:timestamp: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — outcome_label_integrity:next.success: observed label counts {"false": 101}; null rows 0 are retained as unknown
- **pass** — timestamp_order: LeRobot timestamp is finite and strictly increasing within this episode
- Signal `action` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 101, min: Some(129.0), max: Some(405.0), mean: Some(287.41584158415844) }, ComponentSummary { component_index: 1, count: 101, min: Some(131.0), max: Some(358.0), mean: Some(229.13861386138615) }]
- Signal `observation.state` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 101, min: Some(134.23049926757813), max: Some(403.6296081542969), mean: Some(288.06361162544476) }, ComponentSummary { component_index: 1, count: 101, min: Some(139.7011260986328), max: Some(352.4776306152344), mean: Some(228.19915197391322) }]
- Signal `timestamp` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 101, min: Some(0.0), max: Some(10.0), mean: Some(5.000000000221305) }]

## Episode 92

Rows: 78 / 78. Tasks: Push the T-shaped block onto the T-shaped target..

- **pass** — episode_row_boundaries: observed 78 global index values; expected ordered half-open range [11077, 11155)
- **pass** — episode_row_count: read 78 rows; metadata declares 78
- **pass** — numeric_validity:action: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:observation.state: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:timestamp: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — outcome_label_integrity:next.success: observed label counts {"false": 78}; null rows 0 are retained as unknown
- **pass** — timestamp_order: LeRobot timestamp is finite and strictly increasing within this episode
- Signal `action` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 78, min: Some(32.0), max: Some(181.0), mean: Some(95.6923076923077) }, ComponentSummary { component_index: 1, count: 78, min: Some(100.0), max: Some(431.0), mean: Some(319.4871794871795) }]
- Signal `observation.state` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 78, min: Some(33.64335250854492), max: Some(175.17782592773438), mean: Some(96.22830552321214) }, ComponentSummary { component_index: 1, count: 78, min: Some(92.0), max: Some(427.20062255859375), mean: Some(311.311712705172) }]
- Signal `timestamp` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 78, min: Some(0.0), max: Some(7.699999809265137), mean: Some(3.8499999966185827) }]

## Episode 93

Rows: 64 / 64. Tasks: Push the T-shaped block onto the T-shaped target..

- **pass** — episode_row_boundaries: observed 64 global index values; expected ordered half-open range [11155, 11219)
- **pass** — episode_row_count: read 64 rows; metadata declares 64
- **pass** — numeric_validity:action: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:observation.state: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:timestamp: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — outcome_label_integrity:next.success: observed label counts {"false": 64}; null rows 0 are retained as unknown
- **pass** — timestamp_order: LeRobot timestamp is finite and strictly increasing within this episode
- Signal `action` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 64, min: Some(143.0), max: Some(390.0), mean: Some(258.0) }, ComponentSummary { component_index: 1, count: 64, min: Some(323.0), max: Some(456.0), mean: Some(371.5625) }]
- Signal `observation.state` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 64, min: Some(145.12841796875), max: Some(397.0), mean: Some(267.25202083587646) }, ComponentSummary { component_index: 1, count: 64, min: Some(323.5322265625), max: Some(448.6607666015625), mean: Some(375.08181953430176) }]
- Signal `timestamp` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 64, min: Some(0.0), max: Some(6.300000190734863), mean: Some(3.14999999885913) }]

## Episode 94

Rows: 67 / 67. Tasks: Push the T-shaped block onto the T-shaped target..

- **pass** — episode_row_boundaries: observed 67 global index values; expected ordered half-open range [11219, 11286)
- **pass** — episode_row_count: read 67 rows; metadata declares 67
- **pass** — numeric_validity:action: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:observation.state: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:timestamp: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — outcome_label_integrity:next.success: observed label counts {"false": 67}; null rows 0 are retained as unknown
- **pass** — timestamp_order: LeRobot timestamp is finite and strictly increasing within this episode
- Signal `action` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 67, min: Some(213.0), max: Some(370.0), mean: Some(286.5074626865672) }, ComponentSummary { component_index: 1, count: 67, min: Some(231.0), max: Some(456.0), mean: Some(328.7014925373134) }]
- Signal `observation.state` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 67, min: Some(217.61892700195313), max: Some(361.5509948730469), mean: Some(285.3712798161293) }, ComponentSummary { component_index: 1, count: 67, min: Some(233.2704315185547), max: Some(446.61285400390625), mean: Some(333.7930664517986) }]
- Signal `timestamp` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 67, min: Some(0.0), max: Some(6.599999904632568), mean: Some(3.299999998910214) }]

## Episode 95

Rows: 107 / 107. Tasks: Push the T-shaped block onto the T-shaped target..

- **pass** — episode_row_boundaries: observed 107 global index values; expected ordered half-open range [11286, 11393)
- **pass** — episode_row_count: read 107 rows; metadata declares 107
- **pass** — numeric_validity:action: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:observation.state: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:timestamp: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — outcome_label_integrity:next.success: observed label counts {"false": 107}; null rows 0 are retained as unknown
- **pass** — timestamp_order: LeRobot timestamp is finite and strictly increasing within this episode
- Signal `action` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 107, min: Some(87.0), max: Some(370.0), mean: Some(182.94392523364485) }, ComponentSummary { component_index: 1, count: 107, min: Some(81.0), max: Some(480.0), mean: Some(313.4392523364486) }]
- Signal `observation.state` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 107, min: Some(94.08280181884766), max: Some(367.5730285644531), mean: Some(187.44255522255585) }, ComponentSummary { component_index: 1, count: 107, min: Some(69.0), max: Some(474.6112060546875), mean: Some(307.0680961252373) }]
- Signal `timestamp` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 107, min: Some(0.0), max: Some(10.600000381469727), mean: Some(5.3000000037740325) }]

## Episode 96

Rows: 190 / 190. Tasks: Push the T-shaped block onto the T-shaped target..

- **pass** — episode_row_boundaries: observed 190 global index values; expected ordered half-open range [11393, 11583)
- **pass** — episode_row_count: read 190 rows; metadata declares 190
- **pass** — numeric_validity:action: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:observation.state: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:timestamp: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — outcome_label_integrity:next.success: observed label counts {"false": 190}; null rows 0 are retained as unknown
- **pass** — timestamp_order: LeRobot timestamp is finite and strictly increasing within this episode
- Signal `action` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 190, min: Some(92.0), max: Some(358.0), mean: Some(220.31578947368422) }, ComponentSummary { component_index: 1, count: 190, min: Some(167.0), max: Some(427.0), mean: Some(293.89473684210526) }]
- Signal `observation.state` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 190, min: Some(100.972900390625), max: Some(351.8777770996094), mean: Some(218.86866700021844) }, ComponentSummary { component_index: 1, count: 190, min: Some(171.73397827148438), max: Some(419.3457946777344), mean: Some(295.1707839162726) }]
- Signal `timestamp` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 190, min: Some(0.0), max: Some(18.899999618530273), mean: Some(9.45000000011764) }]

## Episode 97

Rows: 111 / 111. Tasks: Push the T-shaped block onto the T-shaped target..

- **pass** — episode_row_boundaries: observed 111 global index values; expected ordered half-open range [11583, 11694)
- **pass** — episode_row_count: read 111 rows; metadata declares 111
- **pass** — numeric_validity:action: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:observation.state: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:timestamp: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — outcome_label_integrity:next.success: observed label counts {"false": 111}; null rows 0 are retained as unknown
- **pass** — timestamp_order: LeRobot timestamp is finite and strictly increasing within this episode
- Signal `action` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 111, min: Some(89.0), max: Some(407.0), mean: Some(224.4144144144144) }, ComponentSummary { component_index: 1, count: 111, min: Some(143.0), max: Some(478.0), mean: Some(324.85585585585585) }]
- Signal `observation.state` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 111, min: Some(98.0868911743164), max: Some(404.91357421875), mean: Some(223.95650784604183) }, ComponentSummary { component_index: 1, count: 111, min: Some(155.0), max: Some(461.4219665527344), mean: Some(320.5007713249138) }]
- Signal `timestamp` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 111, min: Some(0.0), max: Some(11.0), mean: Some(5.500000000201367) }]

## Episode 98

Rows: 68 / 68. Tasks: Push the T-shaped block onto the T-shaped target..

- **pass** — episode_row_boundaries: observed 68 global index values; expected ordered half-open range [11694, 11762)
- **pass** — episode_row_count: read 68 rows; metadata declares 68
- **pass** — numeric_validity:action: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:observation.state: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:timestamp: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — outcome_label_integrity:next.success: observed label counts {"false": 68}; null rows 0 are retained as unknown
- **pass** — timestamp_order: LeRobot timestamp is finite and strictly increasing within this episode
- Signal `action` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 68, min: Some(89.0), max: Some(315.0), mean: Some(214.0735294117647) }, ComponentSummary { component_index: 1, count: 68, min: Some(123.0), max: Some(256.0), mean: Some(183.13235294117646) }]
- Signal `observation.state` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 68, min: Some(90.951171875), max: Some(312.8542785644531), mean: Some(207.25918511783377) }, ComponentSummary { component_index: 1, count: 68, min: Some(131.6401824951172), max: Some(251.99636840820313), mean: Some(182.2497412737678) }]
- Signal `timestamp` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 68, min: Some(0.0), max: Some(6.699999809265137), mean: Some(3.3499999961213156) }]

## Episode 99

Rows: 82 / 82. Tasks: Push the T-shaped block onto the T-shaped target..

- **pass** — episode_row_boundaries: observed 82 global index values; expected ordered half-open range [11762, 11844)
- **pass** — episode_row_count: read 82 rows; metadata declares 82
- **pass** — numeric_validity:action: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:observation.state: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:timestamp: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — outcome_label_integrity:next.success: observed label counts {"false": 82}; null rows 0 are retained as unknown
- **pass** — timestamp_order: LeRobot timestamp is finite and strictly increasing within this episode
- Signal `action` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 82, min: Some(103.0), max: Some(366.0), mean: Some(225.8048780487805) }, ComponentSummary { component_index: 1, count: 82, min: Some(89.0), max: Some(423.0), mean: Some(343.2926829268293) }]
- Signal `observation.state` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 82, min: Some(105.99542236328125), max: Some(362.9800109863281), mean: Some(226.29042481213082) }, ComponentSummary { component_index: 1, count: 82, min: Some(85.0), max: Some(418.48614501953125), mean: Some(335.2186588194312) }]
- Signal `timestamp` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 82, min: Some(0.0), max: Some(8.100000381469727), mean: Some(4.050000004924652) }]

## Episode 100

Rows: 117 / 117. Tasks: Push the T-shaped block onto the T-shaped target..

- **pass** — episode_row_boundaries: observed 117 global index values; expected ordered half-open range [11844, 11961)
- **pass** — episode_row_count: read 117 rows; metadata declares 117
- **pass** — numeric_validity:action: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:observation.state: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:timestamp: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — outcome_label_integrity:next.success: observed label counts {"false": 117}; null rows 0 are retained as unknown
- **pass** — timestamp_order: LeRobot timestamp is finite and strictly increasing within this episode
- Signal `action` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 117, min: Some(45.0), max: Some(322.0), mean: Some(156.10256410256412) }, ComponentSummary { component_index: 1, count: 117, min: Some(137.0), max: Some(406.0), mean: Some(273.88034188034186) }]
- Signal `observation.state` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 117, min: Some(47.3111572265625), max: Some(311.4114685058594), mean: Some(152.19053310818143) }, ComponentSummary { component_index: 1, count: 117, min: Some(137.76275634765625), max: Some(398.98138427734375), mean: Some(274.1690753382495) }]
- Signal `timestamp` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 117, min: Some(0.0), max: Some(11.600000381469727), mean: Some(5.800000003451466) }]

## Episode 101

Rows: 92 / 92. Tasks: Push the T-shaped block onto the T-shaped target..

- **pass** — episode_row_boundaries: observed 92 global index values; expected ordered half-open range [11961, 12053)
- **pass** — episode_row_count: read 92 rows; metadata declares 92
- **pass** — numeric_validity:action: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:observation.state: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:timestamp: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — outcome_label_integrity:next.success: observed label counts {"false": 92}; null rows 0 are retained as unknown
- **pass** — timestamp_order: LeRobot timestamp is finite and strictly increasing within this episode
- Signal `action` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 92, min: Some(71.0), max: Some(415.0), mean: Some(190.3804347826087) }, ComponentSummary { component_index: 1, count: 92, min: Some(40.0), max: Some(262.0), mean: Some(187.30434782608697) }]
- Signal `observation.state` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 92, min: Some(74.68790435791016), max: Some(405.139404296875), mean: Some(193.94781684875488) }, ComponentSummary { component_index: 1, count: 92, min: Some(44.60939025878906), max: Some(261.1174011230469), mean: Some(182.45903251482093) }]
- Signal `timestamp` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 92, min: Some(0.0), max: Some(9.100000381469727), mean: Some(4.550000004389363) }]

## Episode 102

Rows: 114 / 114. Tasks: Push the T-shaped block onto the T-shaped target..

- **pass** — episode_row_boundaries: observed 114 global index values; expected ordered half-open range [12053, 12167)
- **pass** — episode_row_count: read 114 rows; metadata declares 114
- **pass** — numeric_validity:action: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:observation.state: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:timestamp: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — outcome_label_integrity:next.success: observed label counts {"false": 114}; null rows 0 are retained as unknown
- **pass** — timestamp_order: LeRobot timestamp is finite and strictly increasing within this episode
- Signal `action` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 114, min: Some(45.0), max: Some(308.0), mean: Some(165.2982456140351) }, ComponentSummary { component_index: 1, count: 114, min: Some(148.0), max: Some(479.0), mean: Some(345.13157894736844) }]
- Signal `observation.state` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 114, min: Some(46.27150344848633), max: Some(306.53045654296875), mean: Some(168.48178619250916) }, ComponentSummary { component_index: 1, count: 114, min: Some(159.1973419189453), max: Some(477.4343566894531), mean: Some(343.91268760279604) }]
- Signal `timestamp` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 114, min: Some(0.0), max: Some(11.300000190734863), mean: Some(5.650000003542294) }]

## Episode 103

Rows: 141 / 141. Tasks: Push the T-shaped block onto the T-shaped target..

- **pass** — episode_row_boundaries: observed 141 global index values; expected ordered half-open range [12167, 12308)
- **pass** — episode_row_count: read 141 rows; metadata declares 141
- **pass** — numeric_validity:action: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:observation.state: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:timestamp: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — outcome_label_integrity:next.success: observed label counts {"false": 141}; null rows 0 are retained as unknown
- **pass** — timestamp_order: LeRobot timestamp is finite and strictly increasing within this episode
- Signal `action` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 141, min: Some(230.0), max: Some(457.0), mean: Some(312.78723404255317) }, ComponentSummary { component_index: 1, count: 141, min: Some(113.0), max: Some(435.0), mean: Some(313.1063829787234) }]
- Signal `observation.state` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 141, min: Some(231.7333984375), max: Some(455.45806884765625), mean: Some(313.97032501004264) }, ComponentSummary { component_index: 1, count: 141, min: Some(118.34859466552734), max: Some(433.6385498046875), mean: Some(309.8188587486321) }]
- Signal `timestamp` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 141, min: Some(0.0), max: Some(14.0), mean: Some(7.000000000158523) }]

## Episode 104

Rows: 137 / 137. Tasks: Push the T-shaped block onto the T-shaped target..

- **pass** — episode_row_boundaries: observed 137 global index values; expected ordered half-open range [12308, 12445)
- **pass** — episode_row_count: read 137 rows; metadata declares 137
- **pass** — numeric_validity:action: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:observation.state: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:timestamp: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — outcome_label_integrity:next.success: observed label counts {"false": 137}; null rows 0 are retained as unknown
- **pass** — timestamp_order: LeRobot timestamp is finite and strictly increasing within this episode
- Signal `action` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 137, min: Some(108.0), max: Some(409.0), mean: Some(290.64233576642334) }, ComponentSummary { component_index: 1, count: 137, min: Some(181.0), max: Some(461.0), mean: Some(330.0875912408759) }]
- Signal `observation.state` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 137, min: Some(110.57905578613281), max: Some(398.16021728515625), mean: Some(287.8781171924006) }, ComponentSummary { component_index: 1, count: 137, min: Some(190.06024169921875), max: Some(458.21875), mean: Some(330.00642005196454) }]
- Signal `timestamp` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 137, min: Some(0.0), max: Some(13.600000381469727), mean: Some(6.800000002947602) }]

## Episode 105

Rows: 75 / 75. Tasks: Push the T-shaped block onto the T-shaped target..

- **pass** — episode_row_boundaries: observed 75 global index values; expected ordered half-open range [12445, 12520)
- **pass** — episode_row_count: read 75 rows; metadata declares 75
- **pass** — numeric_validity:action: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:observation.state: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:timestamp: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — outcome_label_integrity:next.success: observed label counts {"false": 75}; null rows 0 are retained as unknown
- **pass** — timestamp_order: LeRobot timestamp is finite and strictly increasing within this episode
- Signal `action` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 75, min: Some(245.0), max: Some(426.0), mean: Some(324.58666666666664) }, ComponentSummary { component_index: 1, count: 75, min: Some(77.0), max: Some(393.0), mean: Some(250.30666666666667) }]
- Signal `observation.state` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 75, min: Some(242.0), max: Some(424.09130859375), mean: Some(323.89088846842446) }, ComponentSummary { component_index: 1, count: 75, min: Some(80.70635986328125), max: Some(371.0007629394531), mean: Some(247.9501508585612) }]
- Signal `timestamp` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 75, min: Some(0.0), max: Some(7.400000095367432), mean: Some(3.700000000298023) }]

## Episode 106

Rows: 126 / 126. Tasks: Push the T-shaped block onto the T-shaped target..

- **pass** — episode_row_boundaries: observed 126 global index values; expected ordered half-open range [12520, 12646)
- **pass** — episode_row_count: read 126 rows; metadata declares 126
- **pass** — numeric_validity:action: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:observation.state: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:timestamp: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — outcome_label_integrity:next.success: observed label counts {"false": 126}; null rows 0 are retained as unknown
- **pass** — timestamp_order: LeRobot timestamp is finite and strictly increasing within this episode
- Signal `action` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 126, min: Some(42.0), max: Some(400.0), mean: Some(189.6904761904762) }, ComponentSummary { component_index: 1, count: 126, min: Some(87.0), max: Some(399.0), mean: Some(222.53968253968253) }]
- Signal `observation.state` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 126, min: Some(43.87763214111328), max: Some(416.0), mean: Some(192.57482368227036) }, ComponentSummary { component_index: 1, count: 126, min: Some(90.61572265625), max: Some(394.0067443847656), mean: Some(224.45121383666992) }]
- Signal `timestamp` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 126, min: Some(0.0), max: Some(12.5), mean: Some(6.250000000177395) }]

## Episode 107

Rows: 197 / 197. Tasks: Push the T-shaped block onto the T-shaped target..

- **pass** — episode_row_boundaries: observed 197 global index values; expected ordered half-open range [12646, 12843)
- **pass** — episode_row_count: read 197 rows; metadata declares 197
- **pass** — numeric_validity:action: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:observation.state: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:timestamp: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — outcome_label_integrity:next.success: observed label counts {"false": 197}; null rows 0 are retained as unknown
- **pass** — timestamp_order: LeRobot timestamp is finite and strictly increasing within this episode
- Signal `action` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 197, min: Some(39.0), max: Some(400.0), mean: Some(202.24365482233503) }, ComponentSummary { component_index: 1, count: 197, min: Some(112.0), max: Some(440.0), mean: Some(248.65989847715736) }]
- Signal `observation.state` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 197, min: Some(39.947723388671875), max: Some(393.5341796875), mean: Some(200.34258636242242) }, ComponentSummary { component_index: 1, count: 197, min: Some(118.0579833984375), max: Some(438.1275939941406), mean: Some(248.4783706665039) }]
- Signal `timestamp` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 197, min: Some(0.0), max: Some(19.600000381469727), mean: Some(9.800000002049854) }]

## Episode 108

Rows: 112 / 112. Tasks: Push the T-shaped block onto the T-shaped target..

- **pass** — episode_row_boundaries: observed 112 global index values; expected ordered half-open range [12843, 12955)
- **pass** — episode_row_count: read 112 rows; metadata declares 112
- **pass** — numeric_validity:action: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:observation.state: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:timestamp: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — outcome_label_integrity:next.success: observed label counts {"false": 112}; null rows 0 are retained as unknown
- **pass** — timestamp_order: LeRobot timestamp is finite and strictly increasing within this episode
- Signal `action` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 112, min: Some(78.0), max: Some(343.0), mean: Some(219.08035714285714) }, ComponentSummary { component_index: 1, count: 112, min: Some(139.0), max: Some(388.0), mean: Some(244.70535714285714) }]
- Signal `observation.state` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 112, min: Some(79.5505599975586), max: Some(338.5798645019531), mean: Some(216.51450504575456) }, ComponentSummary { component_index: 1, count: 112, min: Some(141.73748779296875), max: Some(378.6640319824219), mean: Some(246.6611977985927) }]
- Signal `timestamp` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 112, min: Some(0.0), max: Some(11.100000381469727), mean: Some(5.550000003605549) }]

## Episode 109

Rows: 145 / 145. Tasks: Push the T-shaped block onto the T-shaped target..

- **pass** — episode_row_boundaries: observed 145 global index values; expected ordered half-open range [12955, 13100)
- **pass** — episode_row_count: read 145 rows; metadata declares 145
- **pass** — numeric_validity:action: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:observation.state: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:timestamp: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — outcome_label_integrity:next.success: observed label counts {"false": 145}; null rows 0 are retained as unknown
- **pass** — timestamp_order: LeRobot timestamp is finite and strictly increasing within this episode
- Signal `action` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 145, min: Some(201.0), max: Some(427.0), mean: Some(311.4206896551724) }, ComponentSummary { component_index: 1, count: 145, min: Some(98.0), max: Some(399.0), mean: Some(243.4896551724138) }]
- Signal `observation.state` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 145, min: Some(213.21682739257813), max: Some(421.9601745605469), mean: Some(312.5816837705415) }, ComponentSummary { component_index: 1, count: 145, min: Some(100.17316436767578), max: Some(391.6692199707031), mean: Some(243.23780696474273) }]
- Signal `timestamp` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 145, min: Some(0.0), max: Some(14.399999618530273), mean: Some(7.20000000015415) }]

## Episode 110

Rows: 131 / 131. Tasks: Push the T-shaped block onto the T-shaped target..

- **pass** — episode_row_boundaries: observed 131 global index values; expected ordered half-open range [13100, 13231)
- **pass** — episode_row_count: read 131 rows; metadata declares 131
- **pass** — numeric_validity:action: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:observation.state: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:timestamp: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — outcome_label_integrity:next.success: observed label counts {"false": 131}; null rows 0 are retained as unknown
- **pass** — timestamp_order: LeRobot timestamp is finite and strictly increasing within this episode
- Signal `action` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 131, min: Some(37.0), max: Some(205.0), mean: Some(119.64885496183206) }, ComponentSummary { component_index: 1, count: 131, min: Some(263.0), max: Some(477.0), mean: Some(358.41984732824426) }]
- Signal `observation.state` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 131, min: Some(44.02045440673828), max: Some(196.37045288085938), mean: Some(119.2642149597634) }, ComponentSummary { component_index: 1, count: 131, min: Some(263.2316589355469), max: Some(473.01092529296875), mean: Some(358.56583573436006) }]
- Signal `timestamp` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 131, min: Some(0.0), max: Some(13.0), mean: Some(6.500000000170624) }]

## Episode 111

Rows: 98 / 98. Tasks: Push the T-shaped block onto the T-shaped target..

- **pass** — episode_row_boundaries: observed 98 global index values; expected ordered half-open range [13231, 13329)
- **pass** — episode_row_count: read 98 rows; metadata declares 98
- **pass** — numeric_validity:action: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:observation.state: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:timestamp: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — outcome_label_integrity:next.success: observed label counts {"false": 98}; null rows 0 are retained as unknown
- **pass** — timestamp_order: LeRobot timestamp is finite and strictly increasing within this episode
- Signal `action` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 98, min: Some(290.0), max: Some(428.0), mean: Some(354.61224489795916) }, ComponentSummary { component_index: 1, count: 98, min: Some(177.0), max: Some(436.0), mean: Some(274.09183673469386) }]
- Signal `observation.state` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 98, min: Some(290.891845703125), max: Some(426.5188293457031), mean: Some(356.8834751674107) }, ComponentSummary { component_index: 1, count: 98, min: Some(178.53746032714844), max: Some(423.1149597167969), mean: Some(276.4486202317841) }]
- Signal `timestamp` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 98, min: Some(0.0), max: Some(9.699999809265137), mean: Some(4.850000002174353) }]

## Episode 112

Rows: 71 / 71. Tasks: Push the T-shaped block onto the T-shaped target..

- **pass** — episode_row_boundaries: observed 71 global index values; expected ordered half-open range [13329, 13400)
- **pass** — episode_row_count: read 71 rows; metadata declares 71
- **pass** — numeric_validity:action: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:observation.state: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:timestamp: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — outcome_label_integrity:next.success: observed label counts {"false": 71}; null rows 0 are retained as unknown
- **pass** — timestamp_order: LeRobot timestamp is finite and strictly increasing within this episode
- Signal `action` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 71, min: Some(155.0), max: Some(417.0), mean: Some(310.4366197183099) }, ComponentSummary { component_index: 1, count: 71, min: Some(193.0), max: Some(423.0), mean: Some(318.09859154929575) }]
- Signal `observation.state` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 71, min: Some(150.0), max: Some(412.7590637207031), mean: Some(307.0260508362676) }, ComponentSummary { component_index: 1, count: 71, min: Some(196.7031707763672), max: Some(418.94427490234375), mean: Some(317.17396223041374) }]
- Signal `timestamp` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 71, min: Some(0.0), max: Some(7.0), mean: Some(3.500000000314813) }]

## Episode 113

Rows: 149 / 149. Tasks: Push the T-shaped block onto the T-shaped target..

- **pass** — episode_row_boundaries: observed 149 global index values; expected ordered half-open range [13400, 13549)
- **pass** — episode_row_count: read 149 rows; metadata declares 149
- **pass** — numeric_validity:action: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:observation.state: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:timestamp: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — outcome_label_integrity:next.success: observed label counts {"false": 149}; null rows 0 are retained as unknown
- **pass** — timestamp_order: LeRobot timestamp is finite and strictly increasing within this episode
- Signal `action` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 149, min: Some(108.0), max: Some(370.0), mean: Some(195.10738255033556) }, ComponentSummary { component_index: 1, count: 149, min: Some(100.0), max: Some(413.0), mean: Some(254.20805369127515) }]
- Signal `observation.state` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 149, min: Some(111.7196044921875), max: Some(358.6987609863281), mean: Some(193.83238527438783) }, ComponentSummary { component_index: 1, count: 149, min: Some(103.64337158203125), max: Some(404.65362548828125), mean: Some(253.23261890795408) }]
- Signal `timestamp` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 149, min: Some(0.0), max: Some(14.800000190734863), mean: Some(7.400000002710211) }]

## Episode 114

Rows: 165 / 165. Tasks: Push the T-shaped block onto the T-shaped target..

- **pass** — episode_row_boundaries: observed 165 global index values; expected ordered half-open range [13549, 13714)
- **pass** — episode_row_count: read 165 rows; metadata declares 165
- **pass** — numeric_validity:action: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:observation.state: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:timestamp: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — outcome_label_integrity:next.success: observed label counts {"false": 165}; null rows 0 are retained as unknown
- **pass** — timestamp_order: LeRobot timestamp is finite and strictly increasing within this episode
- Signal `action` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 165, min: Some(97.0), max: Some(463.0), mean: Some(316.0969696969697) }, ComponentSummary { component_index: 1, count: 165, min: Some(99.0), max: Some(448.0), mean: Some(253.84242424242424) }]
- Signal `observation.state` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 165, min: Some(102.86408233642578), max: Some(456.6141052246094), mean: Some(313.95768765536224) }, ComponentSummary { component_index: 1, count: 165, min: Some(101.31073760986328), max: Some(442.6666564941406), mean: Some(255.08516193736682) }]
- Signal `timestamp` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 165, min: Some(0.0), max: Some(16.399999618530273), mean: Some(8.200000000135464) }]

## Episode 115

Rows: 97 / 97. Tasks: Push the T-shaped block onto the T-shaped target..

- **pass** — episode_row_boundaries: observed 97 global index values; expected ordered half-open range [13714, 13811)
- **pass** — episode_row_count: read 97 rows; metadata declares 97
- **pass** — numeric_validity:action: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:observation.state: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:timestamp: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — outcome_label_integrity:next.success: observed label counts {"false": 97}; null rows 0 are retained as unknown
- **pass** — timestamp_order: LeRobot timestamp is finite and strictly increasing within this episode
- Signal `action` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 97, min: Some(70.0), max: Some(353.0), mean: Some(178.46391752577318) }, ComponentSummary { component_index: 1, count: 97, min: Some(152.0), max: Some(443.0), mean: Some(311.12371134020617) }]
- Signal `observation.state` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 97, min: Some(73.23020935058594), max: Some(337.42633056640625), mean: Some(182.7899477457263) }, ComponentSummary { component_index: 1, count: 97, min: Some(161.1654052734375), max: Some(441.7858581542969), mean: Some(313.6032054153914) }]
- Signal `timestamp` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 97, min: Some(0.0), max: Some(9.600000381469727), mean: Some(4.800000004163108) }]

## Episode 116

Rows: 178 / 178. Tasks: Push the T-shaped block onto the T-shaped target..

- **pass** — episode_row_boundaries: observed 178 global index values; expected ordered half-open range [13811, 13989)
- **pass** — episode_row_count: read 178 rows; metadata declares 178
- **pass** — numeric_validity:action: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:observation.state: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:timestamp: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — outcome_label_integrity:next.success: observed label counts {"false": 178}; null rows 0 are retained as unknown
- **pass** — timestamp_order: LeRobot timestamp is finite and strictly increasing within this episode
- Signal `action` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 178, min: Some(85.0), max: Some(371.0), mean: Some(213.58426966292134) }, ComponentSummary { component_index: 1, count: 178, min: Some(74.0), max: Some(428.0), mean: Some(278.314606741573) }]
- Signal `observation.state` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 178, min: Some(88.15263366699219), max: Some(362.6875305175781), mean: Some(214.38398704100192) }, ComponentSummary { component_index: 1, count: 178, min: Some(80.81877899169922), max: Some(430.0), mean: Some(280.46093441395277) }]
- Signal `timestamp` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 178, min: Some(0.0), max: Some(17.700000762939453), mean: Some(8.850000006554836) }]

## Episode 117

Rows: 116 / 116. Tasks: Push the T-shaped block onto the T-shaped target..

- **pass** — episode_row_boundaries: observed 116 global index values; expected ordered half-open range [13989, 14105)
- **pass** — episode_row_count: read 116 rows; metadata declares 116
- **pass** — numeric_validity:action: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:observation.state: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:timestamp: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — outcome_label_integrity:next.success: observed label counts {"false": 116}; null rows 0 are retained as unknown
- **pass** — timestamp_order: LeRobot timestamp is finite and strictly increasing within this episode
- Signal `action` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 116, min: Some(31.0), max: Some(278.0), mean: Some(159.81034482758622) }, ComponentSummary { component_index: 1, count: 116, min: Some(131.0), max: Some(491.0), mean: Some(373.9568965517241) }]
- Signal `observation.state` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 116, min: Some(33.646018981933594), max: Some(276.4645690917969), mean: Some(159.7460744463164) }, ComponentSummary { component_index: 1, count: 116, min: Some(130.0), max: Some(488.5544128417969), mean: Some(369.1334070666083) }]
- Signal `timestamp` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 116, min: Some(0.0), max: Some(11.5), mean: Some(5.750000000192688) }]

## Episode 118

Rows: 102 / 102. Tasks: Push the T-shaped block onto the T-shaped target..

- **pass** — episode_row_boundaries: observed 102 global index values; expected ordered half-open range [14105, 14207)
- **pass** — episode_row_count: read 102 rows; metadata declares 102
- **pass** — numeric_validity:action: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:observation.state: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:timestamp: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — outcome_label_integrity:next.success: observed label counts {"false": 102}; null rows 0 are retained as unknown
- **pass** — timestamp_order: LeRobot timestamp is finite and strictly increasing within this episode
- Signal `action` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 102, min: Some(69.0), max: Some(337.0), mean: Some(218.05882352941177) }, ComponentSummary { component_index: 1, count: 102, min: Some(74.0), max: Some(358.0), mean: Some(190.84313725490196) }]
- Signal `observation.state` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 102, min: Some(72.61614227294922), max: Some(334.1194152832031), mean: Some(219.20783555273917) }, ComponentSummary { component_index: 1, count: 102, min: Some(80.4620361328125), max: Some(345.798828125), mean: Some(187.40894003475412) }]
- Signal `timestamp` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 102, min: Some(0.0), max: Some(10.100000381469727), mean: Some(5.050000003959034) }]

## Episode 119

Rows: 121 / 121. Tasks: Push the T-shaped block onto the T-shaped target..

- **pass** — episode_row_boundaries: observed 121 global index values; expected ordered half-open range [14207, 14328)
- **pass** — episode_row_count: read 121 rows; metadata declares 121
- **pass** — numeric_validity:action: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:observation.state: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:timestamp: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — outcome_label_integrity:next.success: observed label counts {"false": 121}; null rows 0 are retained as unknown
- **pass** — timestamp_order: LeRobot timestamp is finite and strictly increasing within this episode
- Signal `action` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 121, min: Some(74.0), max: Some(442.0), mean: Some(321.900826446281) }, ComponentSummary { component_index: 1, count: 121, min: Some(76.0), max: Some(421.0), mean: Some(266.91735537190084) }]
- Signal `observation.state` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 121, min: Some(76.0), max: Some(439.6236877441406), mean: Some(318.01580325039953) }, ComponentSummary { component_index: 1, count: 121, min: Some(78.6530532836914), max: Some(418.03961181640625), mean: Some(266.71248513213857) }]
- Signal `timestamp` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 121, min: Some(0.0), max: Some(12.0), mean: Some(6.000000000184725) }]

## Episode 120

Rows: 65 / 65. Tasks: Push the T-shaped block onto the T-shaped target..

- **pass** — episode_row_boundaries: observed 65 global index values; expected ordered half-open range [14328, 14393)
- **pass** — episode_row_count: read 65 rows; metadata declares 65
- **pass** — numeric_validity:action: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:observation.state: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:timestamp: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — outcome_label_integrity:next.success: observed label counts {"false": 65}; null rows 0 are retained as unknown
- **pass** — timestamp_order: LeRobot timestamp is finite and strictly increasing within this episode
- Signal `action` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 65, min: Some(220.0), max: Some(410.0), mean: Some(275.5076923076923) }, ComponentSummary { component_index: 1, count: 65, min: Some(246.0), max: Some(468.0), mean: Some(350.4153846153846) }]
- Signal `observation.state` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 65, min: Some(217.0), max: Some(405.30035400390625), mean: Some(274.4362415020282) }, ComponentSummary { component_index: 1, count: 65, min: Some(261.2867431640625), max: Some(462.90679931640625), mean: Some(350.2106238731971) }]
- Signal `timestamp` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 65, min: Some(0.0), max: Some(6.400000095367432), mean: Some(3.200000000343873) }]

## Episode 121

Rows: 137 / 137. Tasks: Push the T-shaped block onto the T-shaped target..

- **pass** — episode_row_boundaries: observed 137 global index values; expected ordered half-open range [14393, 14530)
- **pass** — episode_row_count: read 137 rows; metadata declares 137
- **pass** — numeric_validity:action: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:observation.state: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:timestamp: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — outcome_label_integrity:next.success: observed label counts {"false": 137}; null rows 0 are retained as unknown
- **pass** — timestamp_order: LeRobot timestamp is finite and strictly increasing within this episode
- Signal `action` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 137, min: Some(94.0), max: Some(369.0), mean: Some(229.45255474452554) }, ComponentSummary { component_index: 1, count: 137, min: Some(84.0), max: Some(416.0), mean: Some(254.64963503649636) }]
- Signal `observation.state` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 137, min: Some(100.20793151855469), max: Some(372.0), mean: Some(233.07919150025305) }, ComponentSummary { component_index: 1, count: 137, min: Some(86.15632629394531), max: Some(406.17657470703125), mean: Some(255.9936782391402) }]
- Signal `timestamp` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 137, min: Some(0.0), max: Some(13.600000381469727), mean: Some(6.800000002947602) }]

## Episode 122

Rows: 119 / 119. Tasks: Push the T-shaped block onto the T-shaped target..

- **pass** — episode_row_boundaries: observed 119 global index values; expected ordered half-open range [14530, 14649)
- **pass** — episode_row_count: read 119 rows; metadata declares 119
- **pass** — numeric_validity:action: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:observation.state: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:timestamp: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — outcome_label_integrity:next.success: observed label counts {"false": 119}; null rows 0 are retained as unknown
- **pass** — timestamp_order: LeRobot timestamp is finite and strictly increasing within this episode
- Signal `action` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 119, min: Some(113.0), max: Some(468.0), mean: Some(257.5042016806723) }, ComponentSummary { component_index: 1, count: 119, min: Some(244.0), max: Some(451.0), mean: Some(351.5126050420168) }]
- Signal `observation.state` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 119, min: Some(114.04292297363281), max: Some(467.73931884765625), mean: Some(262.5297485479788) }, ComponentSummary { component_index: 1, count: 119, min: Some(244.59764099121094), max: Some(450.4621887207031), mean: Some(353.9710552311745) }]
- Signal `timestamp` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 119, min: Some(0.0), max: Some(11.800000190734863), mean: Some(5.900000003393457) }]

## Episode 123

Rows: 205 / 205. Tasks: Push the T-shaped block onto the T-shaped target..

- **pass** — episode_row_boundaries: observed 205 global index values; expected ordered half-open range [14649, 14854)
- **pass** — episode_row_count: read 205 rows; metadata declares 205
- **pass** — numeric_validity:action: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:observation.state: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:timestamp: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — outcome_label_integrity:next.success: observed label counts {"false": 205}; null rows 0 are retained as unknown
- **pass** — timestamp_order: LeRobot timestamp is finite and strictly increasing within this episode
- Signal `action` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 205, min: Some(103.0), max: Some(442.0), mean: Some(227.15121951219513) }, ComponentSummary { component_index: 1, count: 205, min: Some(159.0), max: Some(459.0), mean: Some(324.6341463414634) }]
- Signal `observation.state` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 205, min: Some(107.27950286865234), max: Some(428.08154296875), mean: Some(229.7143564735971) }, ComponentSummary { component_index: 1, count: 205, min: Some(163.46820068359375), max: Some(458.9208679199219), mean: Some(326.6443873707841) }]
- Signal `timestamp` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 205, min: Some(0.0), max: Some(20.399999618530273), mean: Some(10.200000000109032) }]

## Episode 124

Rows: 148 / 148. Tasks: Push the T-shaped block onto the T-shaped target..

- **pass** — episode_row_boundaries: observed 148 global index values; expected ordered half-open range [14854, 15002)
- **pass** — episode_row_count: read 148 rows; metadata declares 148
- **pass** — numeric_validity:action: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:observation.state: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:timestamp: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — outcome_label_integrity:next.success: observed label counts {"false": 148}; null rows 0 are retained as unknown
- **pass** — timestamp_order: LeRobot timestamp is finite and strictly increasing within this episode
- Signal `action` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 148, min: Some(91.0), max: Some(356.0), mean: Some(235.69594594594594) }, ComponentSummary { component_index: 1, count: 148, min: Some(70.0), max: Some(436.0), mean: Some(276.44594594594594) }]
- Signal `observation.state` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 148, min: Some(94.80962371826172), max: Some(354.1646728515625), mean: Some(234.7152925439783) }, ComponentSummary { component_index: 1, count: 148, min: Some(67.0), max: Some(433.6602783203125), mean: Some(273.5289107142268) }]
- Signal `timestamp` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 148, min: Some(0.0), max: Some(14.699999809265137), mean: Some(7.350000001439774) }]

## Episode 125

Rows: 159 / 159. Tasks: Push the T-shaped block onto the T-shaped target..

- **pass** — episode_row_boundaries: observed 159 global index values; expected ordered half-open range [15002, 15161)
- **pass** — episode_row_count: read 159 rows; metadata declares 159
- **pass** — numeric_validity:action: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:observation.state: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:timestamp: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — outcome_label_integrity:next.success: observed label counts {"false": 159}; null rows 0 are retained as unknown
- **pass** — timestamp_order: LeRobot timestamp is finite and strictly increasing within this episode
- Signal `action` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 159, min: Some(168.0), max: Some(453.0), mean: Some(307.0125786163522) }, ComponentSummary { component_index: 1, count: 159, min: Some(185.0), max: Some(463.0), mean: Some(306.3018867924528) }]
- Signal `observation.state` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 159, min: Some(176.1376953125), max: Some(449.1813659667969), mean: Some(306.152546432783) }, ComponentSummary { component_index: 1, count: 159, min: Some(186.00018310546875), max: Some(458.70953369140625), mean: Some(306.81428403074636) }]
- Signal `timestamp` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 159, min: Some(0.0), max: Some(15.800000190734863), mean: Some(7.900000002539758) }]

## Episode 126

Rows: 171 / 171. Tasks: Push the T-shaped block onto the T-shaped target..

- **pass** — episode_row_boundaries: observed 171 global index values; expected ordered half-open range [15161, 15332)
- **pass** — episode_row_count: read 171 rows; metadata declares 171
- **pass** — numeric_validity:action: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:observation.state: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:timestamp: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — outcome_label_integrity:next.success: observed label counts {"false": 171}; null rows 0 are retained as unknown
- **pass** — timestamp_order: LeRobot timestamp is finite and strictly increasing within this episode
- Signal `action` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 171, min: Some(38.0), max: Some(416.0), mean: Some(203.54970760233917) }, ComponentSummary { component_index: 1, count: 171, min: Some(147.0), max: Some(461.0), mean: Some(363.2573099415205) }]
- Signal `observation.state` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 171, min: Some(41.87323760986328), max: Some(415.6883239746094), mean: Some(206.75698272526614) }, ComponentSummary { component_index: 1, count: 171, min: Some(156.5166473388672), max: Some(458.7531433105469), mean: Some(362.4422359355012) }]
- Signal `timestamp` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 171, min: Some(0.0), max: Some(17.0), mean: Some(8.500000000130711) }]

## Episode 127

Rows: 141 / 141. Tasks: Push the T-shaped block onto the T-shaped target..

- **pass** — episode_row_boundaries: observed 141 global index values; expected ordered half-open range [15332, 15473)
- **pass** — episode_row_count: read 141 rows; metadata declares 141
- **pass** — numeric_validity:action: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:observation.state: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:timestamp: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — outcome_label_integrity:next.success: observed label counts {"false": 141}; null rows 0 are retained as unknown
- **pass** — timestamp_order: LeRobot timestamp is finite and strictly increasing within this episode
- Signal `action` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 141, min: Some(86.0), max: Some(271.0), mean: Some(156.31914893617022) }, ComponentSummary { component_index: 1, count: 141, min: Some(114.0), max: Some(403.0), mean: Some(274.822695035461) }]
- Signal `observation.state` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 141, min: Some(87.50663757324219), max: Some(260.65716552734375), mean: Some(156.47939506151997) }, ComponentSummary { component_index: 1, count: 141, min: Some(110.0), max: Some(393.830078125), mean: Some(271.2691927429632) }]
- Signal `timestamp` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 141, min: Some(0.0), max: Some(14.0), mean: Some(7.000000000158523) }]

## Episode 128

Rows: 96 / 96. Tasks: Push the T-shaped block onto the T-shaped target..

- **pass** — episode_row_boundaries: observed 96 global index values; expected ordered half-open range [15473, 15569)
- **pass** — episode_row_count: read 96 rows; metadata declares 96
- **pass** — numeric_validity:action: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:observation.state: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:timestamp: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — outcome_label_integrity:next.success: observed label counts {"false": 96}; null rows 0 are retained as unknown
- **pass** — timestamp_order: LeRobot timestamp is finite and strictly increasing within this episode
- Signal `action` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 96, min: Some(47.0), max: Some(343.0), mean: Some(212.47916666666666) }, ComponentSummary { component_index: 1, count: 96, min: Some(115.0), max: Some(394.0), mean: Some(236.5) }]
- Signal `observation.state` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 96, min: Some(50.63637924194336), max: Some(337.0026550292969), mean: Some(212.21151204903921) }, ComponentSummary { component_index: 1, count: 96, min: Some(116.60384368896484), max: Some(387.0137023925781), mean: Some(233.43332044283548) }]
- Signal `timestamp` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 96, min: Some(0.0), max: Some(9.5), mean: Some(4.750000000232831) }]

## Episode 129

Rows: 156 / 156. Tasks: Push the T-shaped block onto the T-shaped target..

- **pass** — episode_row_boundaries: observed 156 global index values; expected ordered half-open range [15569, 15725)
- **pass** — episode_row_count: read 156 rows; metadata declares 156
- **pass** — numeric_validity:action: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:observation.state: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:timestamp: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — outcome_label_integrity:next.success: observed label counts {"false": 156}; null rows 0 are retained as unknown
- **pass** — timestamp_order: LeRobot timestamp is finite and strictly increasing within this episode
- Signal `action` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 156, min: Some(90.0), max: Some(297.0), mean: Some(201.10897435897436) }, ComponentSummary { component_index: 1, count: 156, min: Some(88.0), max: Some(446.0), mean: Some(242.74358974358975) }]
- Signal `observation.state` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 156, min: Some(91.48249053955078), max: Some(295.6200256347656), mean: Some(199.22941066057254) }, ComponentSummary { component_index: 1, count: 156, min: Some(95.72512817382813), max: Some(443.4670104980469), mean: Some(243.37333860152808) }]
- Signal `timestamp` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 156, min: Some(0.0), max: Some(15.5), mean: Some(7.75000000014328) }]

## Episode 130

Rows: 152 / 152. Tasks: Push the T-shaped block onto the T-shaped target..

- **pass** — episode_row_boundaries: observed 152 global index values; expected ordered half-open range [15725, 15877)
- **pass** — episode_row_count: read 152 rows; metadata declares 152
- **pass** — numeric_validity:action: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:observation.state: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:timestamp: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — outcome_label_integrity:next.success: observed label counts {"false": 152}; null rows 0 are retained as unknown
- **pass** — timestamp_order: LeRobot timestamp is finite and strictly increasing within this episode
- Signal `action` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 152, min: Some(143.0), max: Some(456.0), mean: Some(303.0394736842105) }, ComponentSummary { component_index: 1, count: 152, min: Some(106.0), max: Some(359.0), mean: Some(220.375) }]
- Signal `observation.state` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 152, min: Some(145.3947296142578), max: Some(453.30615234375), mean: Some(303.0245808049252) }, ComponentSummary { component_index: 1, count: 152, min: Some(109.32902526855469), max: Some(351.4296569824219), mean: Some(221.03017621291312) }]
- Signal `timestamp` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 152, min: Some(0.0), max: Some(15.100000381469727), mean: Some(7.55000000265672) }]

## Episode 131

Rows: 183 / 183. Tasks: Push the T-shaped block onto the T-shaped target..

- **pass** — episode_row_boundaries: observed 183 global index values; expected ordered half-open range [15877, 16060)
- **pass** — episode_row_count: read 183 rows; metadata declares 183
- **pass** — numeric_validity:action: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:observation.state: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:timestamp: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — outcome_label_integrity:next.success: observed label counts {"false": 183}; null rows 0 are retained as unknown
- **pass** — timestamp_order: LeRobot timestamp is finite and strictly increasing within this episode
- Signal `action` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 183, min: Some(48.0), max: Some(412.0), mean: Some(206.9016393442623) }, ComponentSummary { component_index: 1, count: 183, min: Some(114.0), max: Some(418.0), mean: Some(289.4808743169399) }]
- Signal `observation.state` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 183, min: Some(56.667083740234375), max: Some(421.0), mean: Some(209.30275563724706) }, ComponentSummary { component_index: 1, count: 183, min: Some(117.38136291503906), max: Some(408.8861999511719), mean: Some(288.94786588741783) }]
- Signal `timestamp` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 183, min: Some(0.0), max: Some(18.200000762939453), mean: Some(9.100000006375742) }]

## Episode 132

Rows: 155 / 155. Tasks: Push the T-shaped block onto the T-shaped target..

- **pass** — episode_row_boundaries: observed 155 global index values; expected ordered half-open range [16060, 16215)
- **pass** — episode_row_count: read 155 rows; metadata declares 155
- **pass** — numeric_validity:action: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:observation.state: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:timestamp: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — outcome_label_integrity:next.success: observed label counts {"false": 155}; null rows 0 are retained as unknown
- **pass** — timestamp_order: LeRobot timestamp is finite and strictly increasing within this episode
- Signal `action` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 155, min: Some(61.0), max: Some(404.0), mean: Some(171.36129032258066) }, ComponentSummary { component_index: 1, count: 155, min: Some(171.0), max: Some(481.0), mean: Some(335.6516129032258) }]
- Signal `observation.state` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 155, min: Some(65.44334411621094), max: Some(403.0), mean: Some(173.00399898406) }, ComponentSummary { component_index: 1, count: 155, min: Some(174.2809295654297), max: Some(473.8541259765625), mean: Some(336.29482983004664) }]
- Signal `timestamp` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 155, min: Some(0.0), max: Some(15.399999618530273), mean: Some(7.700000000144205) }]

## Episode 133

Rows: 131 / 131. Tasks: Push the T-shaped block onto the T-shaped target..

- **pass** — episode_row_boundaries: observed 131 global index values; expected ordered half-open range [16215, 16346)
- **pass** — episode_row_count: read 131 rows; metadata declares 131
- **pass** — numeric_validity:action: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:observation.state: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:timestamp: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — outcome_label_integrity:next.success: observed label counts {"false": 131}; null rows 0 are retained as unknown
- **pass** — timestamp_order: LeRobot timestamp is finite and strictly increasing within this episode
- Signal `action` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 131, min: Some(52.0), max: Some(328.0), mean: Some(203.73282442748092) }, ComponentSummary { component_index: 1, count: 131, min: Some(117.0), max: Some(440.0), mean: Some(201.33587786259542) }]
- Signal `observation.state` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 131, min: Some(54.14609909057617), max: Some(321.89959716796875), mean: Some(201.89702355770663) }, ComponentSummary { component_index: 1, count: 131, min: Some(119.43121337890625), max: Some(442.0), mean: Some(204.36211709757796) }]
- Signal `timestamp` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 131, min: Some(0.0), max: Some(13.0), mean: Some(6.500000000170624) }]

## Episode 134

Rows: 123 / 123. Tasks: Push the T-shaped block onto the T-shaped target..

- **pass** — episode_row_boundaries: observed 123 global index values; expected ordered half-open range [16346, 16469)
- **pass** — episode_row_count: read 123 rows; metadata declares 123
- **pass** — numeric_validity:action: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:observation.state: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:timestamp: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — outcome_label_integrity:next.success: observed label counts {"false": 123}; null rows 0 are retained as unknown
- **pass** — timestamp_order: LeRobot timestamp is finite and strictly increasing within this episode
- Signal `action` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 123, min: Some(42.0), max: Some(341.0), mean: Some(153.79674796747966) }, ComponentSummary { component_index: 1, count: 123, min: Some(264.0), max: Some(456.0), mean: Some(371.0) }]
- Signal `observation.state` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 123, min: Some(45.82853698730469), max: Some(332.9308776855469), mean: Some(152.26218243730747) }, ComponentSummary { component_index: 1, count: 123, min: Some(264.36785888671875), max: Some(451.7845764160156), mean: Some(372.50720661442455) }]
- Signal `timestamp` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 123, min: Some(0.0), max: Some(12.199999809265137), mean: Some(6.100000001732411) }]

## Episode 135

Rows: 103 / 103. Tasks: Push the T-shaped block onto the T-shaped target..

- **pass** — episode_row_boundaries: observed 103 global index values; expected ordered half-open range [16469, 16572)
- **pass** — episode_row_count: read 103 rows; metadata declares 103
- **pass** — numeric_validity:action: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:observation.state: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:timestamp: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — outcome_label_integrity:next.success: observed label counts {"false": 103}; null rows 0 are retained as unknown
- **pass** — timestamp_order: LeRobot timestamp is finite and strictly increasing within this episode
- Signal `action` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 103, min: Some(113.0), max: Some(401.0), mean: Some(253.6601941747573) }, ComponentSummary { component_index: 1, count: 103, min: Some(199.0), max: Some(445.0), mean: Some(359.1456310679612) }]
- Signal `observation.state` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 103, min: Some(118.8058090209961), max: Some(398.77447509765625), mean: Some(254.8634333193881) }, ComponentSummary { component_index: 1, count: 103, min: Some(202.08441162109375), max: Some(441.7912292480469), mean: Some(356.4800149862049) }]
- Signal `timestamp` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 103, min: Some(0.0), max: Some(10.199999809265137), mean: Some(5.100000002068802) }]

## Episode 136

Rows: 125 / 125. Tasks: Push the T-shaped block onto the T-shaped target..

- **pass** — episode_row_boundaries: observed 125 global index values; expected ordered half-open range [16572, 16697)
- **pass** — episode_row_count: read 125 rows; metadata declares 125
- **pass** — numeric_validity:action: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:observation.state: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:timestamp: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — outcome_label_integrity:next.success: observed label counts {"false": 125}; null rows 0 are retained as unknown
- **pass** — timestamp_order: LeRobot timestamp is finite and strictly increasing within this episode
- Signal `action` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 125, min: Some(140.0), max: Some(380.0), mean: Some(267.072) }, ComponentSummary { component_index: 1, count: 125, min: Some(64.0), max: Some(433.0), mean: Some(269.024) }]
- Signal `observation.state` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 125, min: Some(143.48065185546875), max: Some(375.6806335449219), mean: Some(269.383896484375) }, ComponentSummary { component_index: 1, count: 125, min: Some(66.6282958984375), max: Some(428.32867431640625), mean: Some(267.74985498046874) }]
- Signal `timestamp` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 125, min: Some(0.0), max: Some(12.399999618530273), mean: Some(6.200000000178814) }]

## Episode 137

Rows: 92 / 92. Tasks: Push the T-shaped block onto the T-shaped target..

- **pass** — episode_row_boundaries: observed 92 global index values; expected ordered half-open range [16697, 16789)
- **pass** — episode_row_count: read 92 rows; metadata declares 92
- **pass** — numeric_validity:action: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:observation.state: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:timestamp: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — outcome_label_integrity:next.success: observed label counts {"false": 92}; null rows 0 are retained as unknown
- **pass** — timestamp_order: LeRobot timestamp is finite and strictly increasing within this episode
- Signal `action` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 92, min: Some(13.0), max: Some(285.0), mean: Some(117.57608695652173) }, ComponentSummary { component_index: 1, count: 92, min: Some(203.0), max: Some(472.0), mean: Some(341.82608695652175) }]
- Signal `observation.state` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 92, min: Some(13.45642375946045), max: Some(279.7642822265625), mean: Some(120.52862342544223) }, ComponentSummary { component_index: 1, count: 92, min: Some(204.17510986328125), max: Some(469.5742492675781), mean: Some(341.5392767864725) }]
- Signal `timestamp` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 92, min: Some(0.0), max: Some(9.100000381469727), mean: Some(4.550000004389363) }]

## Episode 138

Rows: 186 / 186. Tasks: Push the T-shaped block onto the T-shaped target..

- **pass** — episode_row_boundaries: observed 186 global index values; expected ordered half-open range [16789, 16975)
- **pass** — episode_row_count: read 186 rows; metadata declares 186
- **pass** — numeric_validity:action: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:observation.state: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:timestamp: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — outcome_label_integrity:next.success: observed label counts {"false": 186}; null rows 0 are retained as unknown
- **pass** — timestamp_order: LeRobot timestamp is finite and strictly increasing within this episode
- Signal `action` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 186, min: Some(13.0), max: Some(366.0), mean: Some(191.28494623655914) }, ComponentSummary { component_index: 1, count: 186, min: Some(230.0), max: Some(497.0), mean: Some(379.5806451612903) }]
- Signal `observation.state` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 186, min: Some(14.014595985412598), max: Some(358.22979736328125), mean: Some(191.79129963536417) }, ComponentSummary { component_index: 1, count: 186, min: Some(233.62399291992188), max: Some(492.1775207519531), mean: Some(381.9484444895098) }]
- Signal `timestamp` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 186, min: Some(0.0), max: Some(18.5), mean: Some(9.25000000012017) }]

## Episode 139

Rows: 105 / 105. Tasks: Push the T-shaped block onto the T-shaped target..

- **pass** — episode_row_boundaries: observed 105 global index values; expected ordered half-open range [16975, 17080)
- **pass** — episode_row_count: read 105 rows; metadata declares 105
- **pass** — numeric_validity:action: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:observation.state: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:timestamp: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — outcome_label_integrity:next.success: observed label counts {"false": 105}; null rows 0 are retained as unknown
- **pass** — timestamp_order: LeRobot timestamp is finite and strictly increasing within this episode
- Signal `action` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 105, min: Some(52.0), max: Some(358.0), mean: Some(208.41904761904763) }, ComponentSummary { component_index: 1, count: 105, min: Some(154.0), max: Some(415.0), mean: Some(285.85714285714283) }]
- Signal `observation.state` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 105, min: Some(53.18748474121094), max: Some(355.8345031738281), mean: Some(203.9987593877883) }, ComponentSummary { component_index: 1, count: 105, min: Some(157.65794372558594), max: Some(407.889892578125), mean: Some(287.49547337123323) }]
- Signal `timestamp` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 105, min: Some(0.0), max: Some(10.399999618530273), mean: Some(5.2000000002128735) }]

## Episode 140

Rows: 112 / 112. Tasks: Push the T-shaped block onto the T-shaped target..

- **pass** — episode_row_boundaries: observed 112 global index values; expected ordered half-open range [17080, 17192)
- **pass** — episode_row_count: read 112 rows; metadata declares 112
- **pass** — numeric_validity:action: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:observation.state: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:timestamp: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — outcome_label_integrity:next.success: observed label counts {"false": 112}; null rows 0 are retained as unknown
- **pass** — timestamp_order: LeRobot timestamp is finite and strictly increasing within this episode
- Signal `action` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 112, min: Some(133.0), max: Some(382.0), mean: Some(264.4017857142857) }, ComponentSummary { component_index: 1, count: 112, min: Some(144.0), max: Some(430.0), mean: Some(315.875) }]
- Signal `observation.state` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 112, min: Some(141.8936004638672), max: Some(377.9378967285156), mean: Some(264.365338734218) }, ComponentSummary { component_index: 1, count: 112, min: Some(146.10321044921875), max: Some(427.80426025390625), mean: Some(312.9858143670218) }]
- Signal `timestamp` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 112, min: Some(0.0), max: Some(11.100000381469727), mean: Some(5.550000003605549) }]

## Episode 141

Rows: 186 / 186. Tasks: Push the T-shaped block onto the T-shaped target..

- **pass** — episode_row_boundaries: observed 186 global index values; expected ordered half-open range [17192, 17378)
- **pass** — episode_row_count: read 186 rows; metadata declares 186
- **pass** — numeric_validity:action: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:observation.state: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:timestamp: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — outcome_label_integrity:next.success: observed label counts {"false": 186}; null rows 0 are retained as unknown
- **pass** — timestamp_order: LeRobot timestamp is finite and strictly increasing within this episode
- Signal `action` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 186, min: Some(62.0), max: Some(352.0), mean: Some(184.7688172043011) }, ComponentSummary { component_index: 1, count: 186, min: Some(103.0), max: Some(448.0), mean: Some(299.01075268817203) }]
- Signal `observation.state` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 186, min: Some(62.99433517456055), max: Some(350.0657043457031), mean: Some(183.48234966237058) }, ComponentSummary { component_index: 1, count: 186, min: Some(99.0), max: Some(444.75238037109375), mean: Some(297.14025825582524) }]
- Signal `timestamp` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 186, min: Some(0.0), max: Some(18.5), mean: Some(9.25000000012017) }]

## Episode 142

Rows: 122 / 122. Tasks: Push the T-shaped block onto the T-shaped target..

- **pass** — episode_row_boundaries: observed 122 global index values; expected ordered half-open range [17378, 17500)
- **pass** — episode_row_count: read 122 rows; metadata declares 122
- **pass** — numeric_validity:action: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:observation.state: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:timestamp: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — outcome_label_integrity:next.success: observed label counts {"false": 122}; null rows 0 are retained as unknown
- **pass** — timestamp_order: LeRobot timestamp is finite and strictly increasing within this episode
- Signal `action` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 122, min: Some(69.0), max: Some(428.0), mean: Some(284.78688524590166) }, ComponentSummary { component_index: 1, count: 122, min: Some(57.0), max: Some(416.0), mean: Some(227.62295081967213) }]
- Signal `observation.state` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 122, min: Some(74.37018585205078), max: Some(426.71636962890625), mean: Some(288.1181478656706) }, ComponentSummary { component_index: 1, count: 122, min: Some(58.626461029052734), max: Some(412.24542236328125), mean: Some(226.51020819241884) }]
- Signal `timestamp` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 122, min: Some(0.0), max: Some(12.100000381469727), mean: Some(6.050000003310012) }]

## Episode 143

Rows: 146 / 146. Tasks: Push the T-shaped block onto the T-shaped target..

- **pass** — episode_row_boundaries: observed 146 global index values; expected ordered half-open range [17500, 17646)
- **pass** — episode_row_count: read 146 rows; metadata declares 146
- **pass** — numeric_validity:action: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:observation.state: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:timestamp: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — outcome_label_integrity:next.success: observed label counts {"false": 146}; null rows 0 are retained as unknown
- **pass** — timestamp_order: LeRobot timestamp is finite and strictly increasing within this episode
- Signal `action` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 146, min: Some(18.0), max: Some(374.0), mean: Some(185.24657534246575) }, ComponentSummary { component_index: 1, count: 146, min: Some(69.0), max: Some(371.0), mean: Some(225.73287671232876) }]
- Signal `observation.state` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 146, min: Some(22.493940353393555), max: Some(371.9892578125), mean: Some(183.30277420723274) }, ComponentSummary { component_index: 1, count: 146, min: Some(72.56781005859375), max: Some(369.17596435546875), mean: Some(223.82699825339122) }]
- Signal `timestamp` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 146, min: Some(0.0), max: Some(14.5), mean: Some(7.250000000153094) }]

## Episode 144

Rows: 133 / 133. Tasks: Push the T-shaped block onto the T-shaped target..

- **pass** — episode_row_boundaries: observed 133 global index values; expected ordered half-open range [17646, 17779)
- **pass** — episode_row_count: read 133 rows; metadata declares 133
- **pass** — numeric_validity:action: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:observation.state: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:timestamp: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — outcome_label_integrity:next.success: observed label counts {"false": 133}; null rows 0 are retained as unknown
- **pass** — timestamp_order: LeRobot timestamp is finite and strictly increasing within this episode
- Signal `action` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 133, min: Some(96.0), max: Some(437.0), mean: Some(261.3383458646617) }, ComponentSummary { component_index: 1, count: 133, min: Some(176.0), max: Some(443.0), mean: Some(338.96992481203006) }]
- Signal `observation.state` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 133, min: Some(101.62283325195313), max: Some(433.60687255859375), mean: Some(266.0820919983369) }, ComponentSummary { component_index: 1, count: 133, min: Some(178.24473571777344), max: Some(432.8035888671875), mean: Some(341.0963602854793) }]
- Signal `timestamp` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 133, min: Some(0.0), max: Some(13.199999809265137), mean: Some(6.6000000016021545) }]

## Episode 145

Rows: 167 / 167. Tasks: Push the T-shaped block onto the T-shaped target..

- **pass** — episode_row_boundaries: observed 167 global index values; expected ordered half-open range [17779, 17946)
- **pass** — episode_row_count: read 167 rows; metadata declares 167
- **pass** — numeric_validity:action: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:observation.state: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:timestamp: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — outcome_label_integrity:next.success: observed label counts {"false": 167}; null rows 0 are retained as unknown
- **pass** — timestamp_order: LeRobot timestamp is finite and strictly increasing within this episode
- Signal `action` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 167, min: Some(76.0), max: Some(329.0), mean: Some(210.0) }, ComponentSummary { component_index: 1, count: 167, min: Some(99.0), max: Some(428.0), mean: Some(307.4011976047904) }]
- Signal `observation.state` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 167, min: Some(81.99900817871094), max: Some(323.6542663574219), mean: Some(206.97417660102158) }, ComponentSummary { component_index: 1, count: 167, min: Some(103.83939361572266), max: Some(416.7762756347656), mean: Some(304.87814372171187) }]
- Signal `timestamp` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 167, min: Some(0.0), max: Some(16.600000381469727), mean: Some(8.300000002418093) }]

## Episode 146

Rows: 103 / 103. Tasks: Push the T-shaped block onto the T-shaped target..

- **pass** — episode_row_boundaries: observed 103 global index values; expected ordered half-open range [17946, 18049)
- **pass** — episode_row_count: read 103 rows; metadata declares 103
- **pass** — numeric_validity:action: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:observation.state: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:timestamp: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — outcome_label_integrity:next.success: observed label counts {"false": 103}; null rows 0 are retained as unknown
- **pass** — timestamp_order: LeRobot timestamp is finite and strictly increasing within this episode
- Signal `action` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 103, min: Some(257.0), max: Some(481.0), mean: Some(341.81553398058253) }, ComponentSummary { component_index: 1, count: 103, min: Some(201.0), max: Some(444.0), mean: Some(324.84466019417476) }]
- Signal `observation.state` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 103, min: Some(260.578125), max: Some(480.52508544921875), mean: Some(345.28451034397756) }, ComponentSummary { component_index: 1, count: 103, min: Some(203.122802734375), max: Some(442.20123291015625), mean: Some(326.52639281633986) }]
- Signal `timestamp` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 103, min: Some(0.0), max: Some(10.199999809265137), mean: Some(5.100000002068802) }]

## Episode 147

Rows: 162 / 162. Tasks: Push the T-shaped block onto the T-shaped target..

- **pass** — episode_row_boundaries: observed 162 global index values; expected ordered half-open range [18049, 18211)
- **pass** — episode_row_count: read 162 rows; metadata declares 162
- **pass** — numeric_validity:action: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:observation.state: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:timestamp: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — outcome_label_integrity:next.success: observed label counts {"false": 162}; null rows 0 are retained as unknown
- **pass** — timestamp_order: LeRobot timestamp is finite and strictly increasing within this episode
- Signal `action` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 162, min: Some(105.0), max: Some(460.0), mean: Some(256.44444444444446) }, ComponentSummary { component_index: 1, count: 162, min: Some(75.0), max: Some(449.0), mean: Some(305.5987654320988) }]
- Signal `observation.state` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 162, min: Some(106.86953735351563), max: Some(454.1883544921875), mean: Some(257.9800026976032) }, ComponentSummary { component_index: 1, count: 162, min: Some(75.29261779785156), max: Some(447.54681396484375), mean: Some(304.4728227780189) }]
- Signal `timestamp` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 162, min: Some(0.0), max: Some(16.100000381469727), mean: Some(8.050000002492725) }]

## Episode 148

Rows: 78 / 78. Tasks: Push the T-shaped block onto the T-shaped target..

- **pass** — episode_row_boundaries: observed 78 global index values; expected ordered half-open range [18211, 18289)
- **pass** — episode_row_count: read 78 rows; metadata declares 78
- **pass** — numeric_validity:action: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:observation.state: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:timestamp: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — outcome_label_integrity:next.success: observed label counts {"false": 78}; null rows 0 are retained as unknown
- **pass** — timestamp_order: LeRobot timestamp is finite and strictly increasing within this episode
- Signal `action` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 78, min: Some(83.0), max: Some(357.0), mean: Some(203.43589743589743) }, ComponentSummary { component_index: 1, count: 78, min: Some(27.0), max: Some(462.0), mean: Some(344.34615384615387) }]
- Signal `observation.state` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 78, min: Some(85.38323974609375), max: Some(352.25762939453125), mean: Some(202.5218728872446) }, ComponentSummary { component_index: 1, count: 78, min: Some(36.49280548095703), max: Some(459.1548767089844), mean: Some(335.42477304507526) }]
- Signal `timestamp` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 78, min: Some(0.0), max: Some(7.699999809265137), mean: Some(3.8499999966185827) }]

## Episode 149

Rows: 137 / 137. Tasks: Push the T-shaped block onto the T-shaped target..

- **pass** — episode_row_boundaries: observed 137 global index values; expected ordered half-open range [18289, 18426)
- **pass** — episode_row_count: read 137 rows; metadata declares 137
- **pass** — numeric_validity:action: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:observation.state: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:timestamp: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — outcome_label_integrity:next.success: observed label counts {"false": 137}; null rows 0 are retained as unknown
- **pass** — timestamp_order: LeRobot timestamp is finite and strictly increasing within this episode
- Signal `action` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 137, min: Some(45.0), max: Some(456.0), mean: Some(223.23357664233578) }, ComponentSummary { component_index: 1, count: 137, min: Some(68.0), max: Some(502.0), mean: Some(362.8321167883212) }]
- Signal `observation.state` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 137, min: Some(51.10053634643555), max: Some(454.1611022949219), mean: Some(226.7782396469673) }, ComponentSummary { component_index: 1, count: 137, min: Some(72.86478424072266), max: Some(498.40447998046875), mean: Some(358.06553766849265) }]
- Signal `timestamp` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 137, min: Some(0.0), max: Some(13.600000381469727), mean: Some(6.800000002947602) }]

## Episode 150

Rows: 113 / 113. Tasks: Push the T-shaped block onto the T-shaped target..

- **pass** — episode_row_boundaries: observed 113 global index values; expected ordered half-open range [18426, 18539)
- **pass** — episode_row_count: read 113 rows; metadata declares 113
- **pass** — numeric_validity:action: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:observation.state: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:timestamp: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — outcome_label_integrity:next.success: observed label counts {"false": 113}; null rows 0 are retained as unknown
- **pass** — timestamp_order: LeRobot timestamp is finite and strictly increasing within this episode
- Signal `action` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 113, min: Some(111.0), max: Some(447.0), mean: Some(291.6371681415929) }, ComponentSummary { component_index: 1, count: 113, min: Some(58.0), max: Some(381.0), mean: Some(213.7433628318584) }]
- Signal `observation.state` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 113, min: Some(116.70964050292969), max: Some(445.8417053222656), mean: Some(293.2688468325455) }, ComponentSummary { component_index: 1, count: 113, min: Some(64.66852569580078), max: Some(376.3699951171875), mean: Some(209.64887278058887) }]
- Signal `timestamp` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 113, min: Some(0.0), max: Some(11.199999809265137), mean: Some(5.600000001885722) }]

## Episode 151

Rows: 152 / 152. Tasks: Push the T-shaped block onto the T-shaped target..

- **pass** — episode_row_boundaries: observed 152 global index values; expected ordered half-open range [18539, 18691)
- **pass** — episode_row_count: read 152 rows; metadata declares 152
- **pass** — numeric_validity:action: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:observation.state: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:timestamp: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — outcome_label_integrity:next.success: observed label counts {"false": 152}; null rows 0 are retained as unknown
- **pass** — timestamp_order: LeRobot timestamp is finite and strictly increasing within this episode
- Signal `action` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 152, min: Some(81.0), max: Some(324.0), mean: Some(200.4671052631579) }, ComponentSummary { component_index: 1, count: 152, min: Some(50.0), max: Some(424.0), mean: Some(201.26315789473685) }]
- Signal `observation.state` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 152, min: Some(81.95081329345703), max: Some(319.2027893066406), mean: Some(199.99809877496017) }, ComponentSummary { component_index: 1, count: 152, min: Some(53.769447326660156), max: Some(423.0), mean: Some(203.6125222256309) }]
- Signal `timestamp` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 152, min: Some(0.0), max: Some(15.100000381469727), mean: Some(7.55000000265672) }]

## Episode 152

Rows: 154 / 154. Tasks: Push the T-shaped block onto the T-shaped target..

- **pass** — episode_row_boundaries: observed 154 global index values; expected ordered half-open range [18691, 18845)
- **pass** — episode_row_count: read 154 rows; metadata declares 154
- **pass** — numeric_validity:action: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:observation.state: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:timestamp: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — outcome_label_integrity:next.success: observed label counts {"false": 154}; null rows 0 are retained as unknown
- **pass** — timestamp_order: LeRobot timestamp is finite and strictly increasing within this episode
- Signal `action` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 154, min: Some(77.0), max: Some(401.0), mean: Some(235.4090909090909) }, ComponentSummary { component_index: 1, count: 154, min: Some(183.0), max: Some(400.0), mean: Some(314.7402597402597) }]
- Signal `observation.state` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 154, min: Some(78.84642791748047), max: Some(396.8211975097656), mean: Some(236.44635287198153) }, ComponentSummary { component_index: 1, count: 154, min: Some(185.10438537597656), max: Some(399.8035888671875), mean: Some(314.37517230541675) }]
- Signal `timestamp` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 154, min: Some(0.0), max: Some(15.300000190734863), mean: Some(7.6500000026222175) }]

## Episode 153

Rows: 97 / 97. Tasks: Push the T-shaped block onto the T-shaped target..

- **pass** — episode_row_boundaries: observed 97 global index values; expected ordered half-open range [18845, 18942)
- **pass** — episode_row_count: read 97 rows; metadata declares 97
- **pass** — numeric_validity:action: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:observation.state: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:timestamp: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — outcome_label_integrity:next.success: observed label counts {"false": 97}; null rows 0 are retained as unknown
- **pass** — timestamp_order: LeRobot timestamp is finite and strictly increasing within this episode
- Signal `action` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 97, min: Some(88.0), max: Some(434.0), mean: Some(268.0103092783505) }, ComponentSummary { component_index: 1, count: 97, min: Some(180.0), max: Some(441.0), mean: Some(337.1546391752577) }]
- Signal `observation.state` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 97, min: Some(94.70726013183594), max: Some(431.0833435058594), mean: Some(267.47367158870105) }, ComponentSummary { component_index: 1, count: 97, min: Some(183.24937438964844), max: Some(439.0688781738281), mean: Some(334.70562445257127) }]
- Signal `timestamp` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 97, min: Some(0.0), max: Some(9.600000381469727), mean: Some(4.800000004163108) }]

## Episode 154

Rows: 99 / 99. Tasks: Push the T-shaped block onto the T-shaped target..

- **pass** — episode_row_boundaries: observed 99 global index values; expected ordered half-open range [18942, 19041)
- **pass** — episode_row_count: read 99 rows; metadata declares 99
- **pass** — numeric_validity:action: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:observation.state: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:timestamp: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — outcome_label_integrity:next.success: observed label counts {"false": 99}; null rows 0 are retained as unknown
- **pass** — timestamp_order: LeRobot timestamp is finite and strictly increasing within this episode
- Signal `action` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 99, min: Some(60.0), max: Some(383.0), mean: Some(239.25252525252526) }, ComponentSummary { component_index: 1, count: 99, min: Some(64.0), max: Some(349.0), mean: Some(171.02020202020202) }]
- Signal `observation.state` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 99, min: Some(70.0089111328125), max: Some(379.8323059082031), mean: Some(242.11556683164653) }, ComponentSummary { component_index: 1, count: 99, min: Some(68.82024383544922), max: Some(336.1149597167969), mean: Some(173.02101597641453) }]
- Signal `timestamp` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 99, min: Some(0.0), max: Some(9.800000190734863), mean: Some(4.900000004079005) }]

## Episode 155

Rows: 94 / 94. Tasks: Push the T-shaped block onto the T-shaped target..

- **pass** — episode_row_boundaries: observed 94 global index values; expected ordered half-open range [19041, 19135)
- **pass** — episode_row_count: read 94 rows; metadata declares 94
- **pass** — numeric_validity:action: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:observation.state: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:timestamp: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — outcome_label_integrity:next.success: observed label counts {"false": 94}; null rows 0 are retained as unknown
- **pass** — timestamp_order: LeRobot timestamp is finite and strictly increasing within this episode
- Signal `action` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 94, min: Some(85.0), max: Some(425.0), mean: Some(223.0531914893617) }, ComponentSummary { component_index: 1, count: 94, min: Some(174.0), max: Some(463.0), mean: Some(323.1489361702128) }]
- Signal `observation.state` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 94, min: Some(91.80252838134766), max: Some(427.0), mean: Some(229.93095438531105) }, ComponentSummary { component_index: 1, count: 94, min: Some(175.6279754638672), max: Some(457.1260986328125), mean: Some(321.9434885877244) }]
- Signal `timestamp` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 94, min: Some(0.0), max: Some(9.300000190734863), mean: Some(4.650000004295973) }]

## Episode 156

Rows: 90 / 90. Tasks: Push the T-shaped block onto the T-shaped target..

- **pass** — episode_row_boundaries: observed 90 global index values; expected ordered half-open range [19135, 19225)
- **pass** — episode_row_count: read 90 rows; metadata declares 90
- **pass** — numeric_validity:action: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:observation.state: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:timestamp: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — outcome_label_integrity:next.success: observed label counts {"false": 90}; null rows 0 are retained as unknown
- **pass** — timestamp_order: LeRobot timestamp is finite and strictly increasing within this episode
- Signal `action` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 90, min: Some(39.0), max: Some(300.0), mean: Some(165.32222222222222) }, ComponentSummary { component_index: 1, count: 90, min: Some(251.0), max: Some(501.0), mean: Some(392.2111111111111) }]
- Signal `observation.state` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 90, min: Some(44.69730758666992), max: Some(295.0046691894531), mean: Some(163.5800737169054) }, ComponentSummary { component_index: 1, count: 90, min: Some(252.1522674560547), max: Some(498.9048156738281), mean: Some(390.7873043484158) }]
- Signal `timestamp` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 90, min: Some(0.0), max: Some(8.899999618530273), mean: Some(4.450000000248353) }]

## Episode 157

Rows: 114 / 114. Tasks: Push the T-shaped block onto the T-shaped target..

- **pass** — episode_row_boundaries: observed 114 global index values; expected ordered half-open range [19225, 19339)
- **pass** — episode_row_count: read 114 rows; metadata declares 114
- **pass** — numeric_validity:action: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:observation.state: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:timestamp: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — outcome_label_integrity:next.success: observed label counts {"false": 114}; null rows 0 are retained as unknown
- **pass** — timestamp_order: LeRobot timestamp is finite and strictly increasing within this episode
- Signal `action` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 114, min: Some(118.0), max: Some(487.0), mean: Some(317.3070175438597) }, ComponentSummary { component_index: 1, count: 114, min: Some(80.0), max: Some(274.0), mean: Some(179.7719298245614) }]
- Signal `observation.state` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 114, min: Some(122.5363998413086), max: Some(486.4609680175781), mean: Some(317.63069420530087) }, ComponentSummary { component_index: 1, count: 114, min: Some(82.94068908691406), max: Some(270.1866455078125), mean: Some(176.25876235961914) }]
- Signal `timestamp` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 114, min: Some(0.0), max: Some(11.300000190734863), mean: Some(5.650000003542294) }]

## Episode 158

Rows: 105 / 105. Tasks: Push the T-shaped block onto the T-shaped target..

- **pass** — episode_row_boundaries: observed 105 global index values; expected ordered half-open range [19339, 19444)
- **pass** — episode_row_count: read 105 rows; metadata declares 105
- **pass** — numeric_validity:action: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:observation.state: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:timestamp: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — outcome_label_integrity:next.success: observed label counts {"false": 105}; null rows 0 are retained as unknown
- **pass** — timestamp_order: LeRobot timestamp is finite and strictly increasing within this episode
- Signal `action` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 105, min: Some(236.0), max: Some(467.0), mean: Some(348.7047619047619) }, ComponentSummary { component_index: 1, count: 105, min: Some(218.0), max: Some(455.0), mean: Some(367.93333333333334) }]
- Signal `observation.state` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 105, min: Some(240.5725555419922), max: Some(464.8581237792969), mean: Some(347.7401191348121) }, ComponentSummary { component_index: 1, count: 105, min: Some(222.12872314453125), max: Some(453.6094665527344), mean: Some(370.2489788237072) }]
- Signal `timestamp` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 105, min: Some(0.0), max: Some(10.399999618530273), mean: Some(5.2000000002128735) }]

## Episode 159

Rows: 94 / 94. Tasks: Push the T-shaped block onto the T-shaped target..

- **pass** — episode_row_boundaries: observed 94 global index values; expected ordered half-open range [19444, 19538)
- **pass** — episode_row_count: read 94 rows; metadata declares 94
- **pass** — numeric_validity:action: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:observation.state: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:timestamp: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — outcome_label_integrity:next.success: observed label counts {"false": 94}; null rows 0 are retained as unknown
- **pass** — timestamp_order: LeRobot timestamp is finite and strictly increasing within this episode
- Signal `action` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 94, min: Some(56.0), max: Some(482.0), mean: Some(332.97872340425533) }, ComponentSummary { component_index: 1, count: 94, min: Some(145.0), max: Some(463.0), mean: Some(298.6914893617021) }]
- Signal `observation.state` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 94, min: Some(58.51178741455078), max: Some(469.3237609863281), mean: Some(327.5041955988458) }, ComponentSummary { component_index: 1, count: 94, min: Some(148.11996459960938), max: Some(461.3454284667969), mean: Some(302.40699881695684) }]
- Signal `timestamp` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 94, min: Some(0.0), max: Some(9.300000190734863), mean: Some(4.650000004295973) }]

## Episode 160

Rows: 147 / 147. Tasks: Push the T-shaped block onto the T-shaped target..

- **pass** — episode_row_boundaries: observed 147 global index values; expected ordered half-open range [19538, 19685)
- **pass** — episode_row_count: read 147 rows; metadata declares 147
- **pass** — numeric_validity:action: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:observation.state: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:timestamp: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — outcome_label_integrity:next.success: observed label counts {"false": 147}; null rows 0 are retained as unknown
- **pass** — timestamp_order: LeRobot timestamp is finite and strictly increasing within this episode
- Signal `action` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 147, min: Some(115.0), max: Some(413.0), mean: Some(268.3673469387755) }, ComponentSummary { component_index: 1, count: 147, min: Some(110.0), max: Some(372.0), mean: Some(231.72108843537416) }]
- Signal `observation.state` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 147, min: Some(117.24256134033203), max: Some(410.0), mean: Some(272.57545164977614) }, ComponentSummary { component_index: 1, count: 147, min: Some(112.18067169189453), max: Some(368.2394714355469), mean: Some(229.26953259941672) }]
- Signal `timestamp` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 147, min: Some(0.0), max: Some(14.600000381469727), mean: Some(7.300000002747085) }]

## Episode 161

Rows: 137 / 137. Tasks: Push the T-shaped block onto the T-shaped target..

- **pass** — episode_row_boundaries: observed 137 global index values; expected ordered half-open range [19685, 19822)
- **pass** — episode_row_count: read 137 rows; metadata declares 137
- **pass** — numeric_validity:action: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:observation.state: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:timestamp: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — outcome_label_integrity:next.success: observed label counts {"false": 137}; null rows 0 are retained as unknown
- **pass** — timestamp_order: LeRobot timestamp is finite and strictly increasing within this episode
- Signal `action` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 137, min: Some(94.0), max: Some(409.0), mean: Some(248.86861313868613) }, ComponentSummary { component_index: 1, count: 137, min: Some(25.0), max: Some(464.0), mean: Some(240.03649635036496) }]
- Signal `observation.state` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 137, min: Some(95.8591537475586), max: Some(395.8678283691406), mean: Some(246.92363894942903) }, ComponentSummary { component_index: 1, count: 137, min: Some(36.60818099975586), max: Some(456.9695129394531), mean: Some(242.29522103636805) }]
- Signal `timestamp` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 137, min: Some(0.0), max: Some(13.600000381469727), mean: Some(6.800000002947602) }]

## Episode 162

Rows: 161 / 161. Tasks: Push the T-shaped block onto the T-shaped target..

- **pass** — episode_row_boundaries: observed 161 global index values; expected ordered half-open range [19822, 19983)
- **pass** — episode_row_count: read 161 rows; metadata declares 161
- **pass** — numeric_validity:action: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:observation.state: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:timestamp: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — outcome_label_integrity:next.success: observed label counts {"false": 161}; null rows 0 are retained as unknown
- **pass** — timestamp_order: LeRobot timestamp is finite and strictly increasing within this episode
- Signal `action` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 161, min: Some(58.0), max: Some(384.0), mean: Some(159.8136645962733) }, ComponentSummary { component_index: 1, count: 161, min: Some(164.0), max: Some(485.0), mean: Some(338.360248447205) }]
- Signal `observation.state` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 161, min: Some(59.04842758178711), max: Some(382.4866943359375), mean: Some(161.1338851407448) }, ComponentSummary { component_index: 1, count: 161, min: Some(168.8983917236328), max: Some(484.1263122558594), mean: Some(339.36331470560583) }]
- Signal `timestamp` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 161, min: Some(0.0), max: Some(16.0), mean: Some(8.000000000138831) }]

## Episode 163

Rows: 76 / 76. Tasks: Push the T-shaped block onto the T-shaped target..

- **pass** — episode_row_boundaries: observed 76 global index values; expected ordered half-open range [19983, 20059)
- **pass** — episode_row_count: read 76 rows; metadata declares 76
- **pass** — numeric_validity:action: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:observation.state: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:timestamp: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — outcome_label_integrity:next.success: observed label counts {"false": 76}; null rows 0 are retained as unknown
- **pass** — timestamp_order: LeRobot timestamp is finite and strictly increasing within this episode
- Signal `action` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 76, min: Some(239.0), max: Some(413.0), mean: Some(311.86842105263156) }, ComponentSummary { component_index: 1, count: 76, min: Some(178.0), max: Some(362.0), mean: Some(295.44736842105266) }]
- Signal `observation.state` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 76, min: Some(239.79405212402344), max: Some(411.925048828125), mean: Some(316.37011297125565) }, ComponentSummary { component_index: 1, count: 76, min: Some(181.28468322753906), max: Some(361.7080383300781), mean: Some(293.90007661518297) }]
- Signal `timestamp` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 76, min: Some(0.0), max: Some(7.5), mean: Some(3.750000000294102) }]

## Episode 164

Rows: 126 / 126. Tasks: Push the T-shaped block onto the T-shaped target..

- **pass** — episode_row_boundaries: observed 126 global index values; expected ordered half-open range [20059, 20185)
- **pass** — episode_row_count: read 126 rows; metadata declares 126
- **pass** — numeric_validity:action: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:observation.state: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:timestamp: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — outcome_label_integrity:next.success: observed label counts {"false": 126}; null rows 0 are retained as unknown
- **pass** — timestamp_order: LeRobot timestamp is finite and strictly increasing within this episode
- Signal `action` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 126, min: Some(50.0), max: Some(316.0), mean: Some(144.36507936507937) }, ComponentSummary { component_index: 1, count: 126, min: Some(169.0), max: Some(424.0), mean: Some(301.1825396825397) }]
- Signal `observation.state` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 126, min: Some(51.60472869873047), max: Some(311.5320129394531), mean: Some(144.7043841831268) }, ComponentSummary { component_index: 1, count: 126, min: Some(169.57151794433594), max: Some(421.90185546875), mean: Some(300.3948509579613) }]
- Signal `timestamp` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 126, min: Some(0.0), max: Some(12.5), mean: Some(6.250000000177395) }]

## Episode 165

Rows: 193 / 193. Tasks: Push the T-shaped block onto the T-shaped target..

- **pass** — episode_row_boundaries: observed 193 global index values; expected ordered half-open range [20185, 20378)
- **pass** — episode_row_count: read 193 rows; metadata declares 193
- **pass** — numeric_validity:action: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:observation.state: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:timestamp: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — outcome_label_integrity:next.success: observed label counts {"false": 193}; null rows 0 are retained as unknown
- **pass** — timestamp_order: LeRobot timestamp is finite and strictly increasing within this episode
- Signal `action` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 193, min: Some(111.0), max: Some(428.0), mean: Some(242.9378238341969) }, ComponentSummary { component_index: 1, count: 193, min: Some(84.0), max: Some(435.0), mean: Some(236.93264248704662) }]
- Signal `observation.state` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 193, min: Some(111.58611297607422), max: Some(424.62939453125), mean: Some(243.90746769880383) }, ComponentSummary { component_index: 1, count: 193, min: Some(86.96714782714844), max: Some(433.8460693359375), mean: Some(238.67236126519236) }]
- Signal `timestamp` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 193, min: Some(0.0), max: Some(19.200000762939453), mean: Some(9.600000006045393) }]

## Episode 166

Rows: 105 / 105. Tasks: Push the T-shaped block onto the T-shaped target..

- **pass** — episode_row_boundaries: observed 105 global index values; expected ordered half-open range [20378, 20483)
- **pass** — episode_row_count: read 105 rows; metadata declares 105
- **pass** — numeric_validity:action: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:observation.state: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:timestamp: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — outcome_label_integrity:next.success: observed label counts {"false": 105}; null rows 0 are retained as unknown
- **pass** — timestamp_order: LeRobot timestamp is finite and strictly increasing within this episode
- Signal `action` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 105, min: Some(62.0), max: Some(345.0), mean: Some(244.83809523809524) }, ComponentSummary { component_index: 1, count: 105, min: Some(139.0), max: Some(395.0), mean: Some(273.9714285714286) }]
- Signal `observation.state` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 105, min: Some(55.0), max: Some(341.8828430175781), mean: Some(240.33978474934895) }, ComponentSummary { component_index: 1, count: 105, min: Some(144.81716918945313), max: Some(389.7070617675781), mean: Some(275.08313613164995) }]
- Signal `timestamp` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 105, min: Some(0.0), max: Some(10.399999618530273), mean: Some(5.2000000002128735) }]

## Episode 167

Rows: 140 / 140. Tasks: Push the T-shaped block onto the T-shaped target..

- **pass** — episode_row_boundaries: observed 140 global index values; expected ordered half-open range [20483, 20623)
- **pass** — episode_row_count: read 140 rows; metadata declares 140
- **pass** — numeric_validity:action: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:observation.state: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:timestamp: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — outcome_label_integrity:next.success: observed label counts {"false": 140}; null rows 0 are retained as unknown
- **pass** — timestamp_order: LeRobot timestamp is finite and strictly increasing within this episode
- Signal `action` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 140, min: Some(57.0), max: Some(371.0), mean: Some(174.61428571428573) }, ComponentSummary { component_index: 1, count: 140, min: Some(202.0), max: Some(458.0), mean: Some(351.64285714285717) }]
- Signal `observation.state` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 140, min: Some(58.75971221923828), max: Some(371.0), mean: Some(178.38386729104178) }, ComponentSummary { component_index: 1, count: 140, min: Some(203.4432373046875), max: Some(455.8827209472656), mean: Some(350.98117664882113) }]
- Signal `timestamp` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 140, min: Some(0.0), max: Some(13.899999618530273), mean: Some(6.950000000159656) }]

## Episode 168

Rows: 85 / 85. Tasks: Push the T-shaped block onto the T-shaped target..

- **pass** — episode_row_boundaries: observed 85 global index values; expected ordered half-open range [20623, 20708)
- **pass** — episode_row_count: read 85 rows; metadata declares 85
- **pass** — numeric_validity:action: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:observation.state: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:timestamp: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — outcome_label_integrity:next.success: observed label counts {"false": 85}; null rows 0 are retained as unknown
- **pass** — timestamp_order: LeRobot timestamp is finite and strictly increasing within this episode
- Signal `action` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 85, min: Some(230.0), max: Some(464.0), mean: Some(328.3411764705882) }, ComponentSummary { component_index: 1, count: 85, min: Some(278.0), max: Some(450.0), mean: Some(375.0470588235294) }]
- Signal `observation.state` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 85, min: Some(232.15220642089844), max: Some(458.8620910644531), mean: Some(327.52086540670956) }, ComponentSummary { component_index: 1, count: 85, min: Some(280.0489196777344), max: Some(447.96221923828125), mean: Some(374.4124791762408) }]
- Signal `timestamp` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 85, min: Some(0.0), max: Some(8.399999618530273), mean: Some(4.200000000262961) }]

## Episode 169

Rows: 134 / 134. Tasks: Push the T-shaped block onto the T-shaped target..

- **pass** — episode_row_boundaries: observed 134 global index values; expected ordered half-open range [20708, 20842)
- **pass** — episode_row_count: read 134 rows; metadata declares 134
- **pass** — numeric_validity:action: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:observation.state: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:timestamp: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — outcome_label_integrity:next.success: observed label counts {"false": 134}; null rows 0 are retained as unknown
- **pass** — timestamp_order: LeRobot timestamp is finite and strictly increasing within this episode
- Signal `action` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 134, min: Some(254.0), max: Some(455.0), mean: Some(359.0074626865672) }, ComponentSummary { component_index: 1, count: 134, min: Some(107.0), max: Some(438.0), mean: Some(284.17910447761193) }]
- Signal `observation.state` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 134, min: Some(254.58892822265625), max: Some(454.4342346191406), mean: Some(360.4589628532751) }, ComponentSummary { component_index: 1, count: 134, min: Some(99.0), max: Some(435.0107116699219), mean: Some(281.5693601352065) }]
- Signal `timestamp` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 134, min: Some(0.0), max: Some(13.300000190734863), mean: Some(6.650000003013593) }]

## Episode 170

Rows: 130 / 130. Tasks: Push the T-shaped block onto the T-shaped target..

- **pass** — episode_row_boundaries: observed 130 global index values; expected ordered half-open range [20842, 20972)
- **pass** — episode_row_count: read 130 rows; metadata declares 130
- **pass** — numeric_validity:action: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:observation.state: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:timestamp: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — outcome_label_integrity:next.success: observed label counts {"false": 130}; null rows 0 are retained as unknown
- **pass** — timestamp_order: LeRobot timestamp is finite and strictly increasing within this episode
- Signal `action` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 130, min: Some(48.0), max: Some(218.0), mean: Some(116.13076923076923) }, ComponentSummary { component_index: 1, count: 130, min: Some(216.0), max: Some(423.0), mean: Some(294.0076923076923) }]
- Signal `observation.state` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 130, min: Some(49.08789825439453), max: Some(211.4104766845703), mean: Some(113.93643273573656) }, ComponentSummary { component_index: 1, count: 130, min: Some(216.1803436279297), max: Some(413.095458984375), mean: Some(293.7404747596154) }]
- Signal `timestamp` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 130, min: Some(0.0), max: Some(12.899999618530273), mean: Some(6.450000000171936) }]

## Episode 171

Rows: 115 / 115. Tasks: Push the T-shaped block onto the T-shaped target..

- **pass** — episode_row_boundaries: observed 115 global index values; expected ordered half-open range [20972, 21087)
- **pass** — episode_row_count: read 115 rows; metadata declares 115
- **pass** — numeric_validity:action: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:observation.state: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:timestamp: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — outcome_label_integrity:next.success: observed label counts {"false": 115}; null rows 0 are retained as unknown
- **pass** — timestamp_order: LeRobot timestamp is finite and strictly increasing within this episode
- Signal `action` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 115, min: Some(50.0), max: Some(367.0), mean: Some(163.4608695652174) }, ComponentSummary { component_index: 1, count: 115, min: Some(74.0), max: Some(446.0), mean: Some(341.9130434782609) }]
- Signal `observation.state` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 115, min: Some(53.07923126220703), max: Some(362.18133544921875), mean: Some(167.6728360383407) }, ComponentSummary { component_index: 1, count: 115, min: Some(72.0), max: Some(439.4189453125), mean: Some(335.89559239926547) }]
- Signal `timestamp` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 115, min: Some(0.0), max: Some(11.399999618530273), mean: Some(5.700000000194363) }]

## Episode 172

Rows: 78 / 78. Tasks: Push the T-shaped block onto the T-shaped target..

- **pass** — episode_row_boundaries: observed 78 global index values; expected ordered half-open range [21087, 21165)
- **pass** — episode_row_count: read 78 rows; metadata declares 78
- **pass** — numeric_validity:action: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:observation.state: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:timestamp: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — outcome_label_integrity:next.success: observed label counts {"false": 78}; null rows 0 are retained as unknown
- **pass** — timestamp_order: LeRobot timestamp is finite and strictly increasing within this episode
- Signal `action` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 78, min: Some(142.0), max: Some(344.0), mean: Some(257.29487179487177) }, ComponentSummary { component_index: 1, count: 78, min: Some(129.0), max: Some(248.0), mean: Some(184.25641025641025) }]
- Signal `observation.state` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 78, min: Some(144.44094848632813), max: Some(337.9125671386719), mean: Some(259.4864828647711) }, ComponentSummary { component_index: 1, count: 78, min: Some(130.88417053222656), max: Some(245.8489227294922), mean: Some(183.66654831323868) }]
- Signal `timestamp` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 78, min: Some(0.0), max: Some(7.699999809265137), mean: Some(3.8499999966185827) }]

## Episode 173

Rows: 131 / 131. Tasks: Push the T-shaped block onto the T-shaped target..

- **pass** — episode_row_boundaries: observed 131 global index values; expected ordered half-open range [21165, 21296)
- **pass** — episode_row_count: read 131 rows; metadata declares 131
- **pass** — numeric_validity:action: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:observation.state: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:timestamp: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — outcome_label_integrity:next.success: observed label counts {"false": 131}; null rows 0 are retained as unknown
- **pass** — timestamp_order: LeRobot timestamp is finite and strictly increasing within this episode
- Signal `action` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 131, min: Some(107.0), max: Some(476.0), mean: Some(312.53435114503816) }, ComponentSummary { component_index: 1, count: 131, min: Some(71.0), max: Some(295.0), mean: Some(194.61068702290078) }]
- Signal `observation.state` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 131, min: Some(110.84352111816406), max: Some(475.05517578125), mean: Some(314.10500679307313) }, ComponentSummary { component_index: 1, count: 131, min: Some(77.09610748291016), max: Some(291.5309143066406), mean: Some(190.99241143146543) }]
- Signal `timestamp` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 131, min: Some(0.0), max: Some(13.0), mean: Some(6.500000000170624) }]

## Episode 174

Rows: 246 / 246. Tasks: Push the T-shaped block onto the T-shaped target..

- **pass** — episode_row_boundaries: observed 246 global index values; expected ordered half-open range [21296, 21542)
- **pass** — episode_row_count: read 246 rows; metadata declares 246
- **pass** — numeric_validity:action: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:observation.state: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:timestamp: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — outcome_label_integrity:next.success: observed label counts {"false": 246}; null rows 0 are retained as unknown
- **pass** — timestamp_order: LeRobot timestamp is finite and strictly increasing within this episode
- Signal `action` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 246, min: Some(52.0), max: Some(364.0), mean: Some(233.08943089430895) }, ComponentSummary { component_index: 1, count: 246, min: Some(120.0), max: Some(507.0), mean: Some(309.020325203252) }]
- Signal `observation.state` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 246, min: Some(60.018165588378906), max: Some(353.74298095703125), mean: Some(234.12852715282907) }, ComponentSummary { component_index: 1, count: 246, min: Some(118.0), max: Some(506.11895751953125), mean: Some(307.1171499112757) }]
- Signal `timestamp` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 246, min: Some(0.0), max: Some(24.5), mean: Some(12.25000000009086) }]

## Episode 175

Rows: 146 / 146. Tasks: Push the T-shaped block onto the T-shaped target..

- **pass** — episode_row_boundaries: observed 146 global index values; expected ordered half-open range [21542, 21688)
- **pass** — episode_row_count: read 146 rows; metadata declares 146
- **pass** — numeric_validity:action: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:observation.state: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:timestamp: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — outcome_label_integrity:next.success: observed label counts {"false": 146}; null rows 0 are retained as unknown
- **pass** — timestamp_order: LeRobot timestamp is finite and strictly increasing within this episode
- Signal `action` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 146, min: Some(23.0), max: Some(339.0), mean: Some(147.68493150684932) }, ComponentSummary { component_index: 1, count: 146, min: Some(139.0), max: Some(511.0), mean: Some(362.0) }]
- Signal `observation.state` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 146, min: Some(24.73926544189453), max: Some(335.4590148925781), mean: Some(149.98716837739292) }, ComponentSummary { component_index: 1, count: 146, min: Some(134.0), max: Some(507.89495849609375), mean: Some(360.74876811406386) }]
- Signal `timestamp` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 146, min: Some(0.0), max: Some(14.5), mean: Some(7.250000000153094) }]

## Episode 176

Rows: 89 / 89. Tasks: Push the T-shaped block onto the T-shaped target..

- **pass** — episode_row_boundaries: observed 89 global index values; expected ordered half-open range [21688, 21777)
- **pass** — episode_row_count: read 89 rows; metadata declares 89
- **pass** — numeric_validity:action: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:observation.state: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:timestamp: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — outcome_label_integrity:next.success: observed label counts {"false": 89}; null rows 0 are retained as unknown
- **pass** — timestamp_order: LeRobot timestamp is finite and strictly increasing within this episode
- Signal `action` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 89, min: Some(209.0), max: Some(404.0), mean: Some(306.3820224719101) }, ComponentSummary { component_index: 1, count: 89, min: Some(228.0), max: Some(372.0), mean: Some(306.561797752809) }]
- Signal `observation.state` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 89, min: Some(210.0528564453125), max: Some(401.4429016113281), mean: Some(309.1571303806948) }, ComponentSummary { component_index: 1, count: 89, min: Some(231.0771484375), max: Some(370.1728820800781), mean: Some(306.44681214750483) }]
- Signal `timestamp` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 89, min: Some(0.0), max: Some(8.800000190734863), mean: Some(4.40000000453732) }]

## Episode 177

Rows: 127 / 127. Tasks: Push the T-shaped block onto the T-shaped target..

- **pass** — episode_row_boundaries: observed 127 global index values; expected ordered half-open range [21777, 21904)
- **pass** — episode_row_count: read 127 rows; metadata declares 127
- **pass** — numeric_validity:action: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:observation.state: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:timestamp: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — outcome_label_integrity:next.success: observed label counts {"false": 127}; null rows 0 are retained as unknown
- **pass** — timestamp_order: LeRobot timestamp is finite and strictly increasing within this episode
- Signal `action` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 127, min: Some(72.0), max: Some(352.0), mean: Some(225.16535433070865) }, ComponentSummary { component_index: 1, count: 127, min: Some(117.0), max: Some(447.0), mean: Some(303.7244094488189) }]
- Signal `observation.state` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 127, min: Some(85.91846466064453), max: Some(350.983154296875), mean: Some(223.97879989503875) }, ComponentSummary { component_index: 1, count: 127, min: Some(124.03112030029297), max: Some(446.34637451171875), mean: Some(302.5985144667738) }]
- Signal `timestamp` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 127, min: Some(0.0), max: Some(12.600000381469727), mean: Some(6.300000003179696) }]

## Episode 178

Rows: 148 / 148. Tasks: Push the T-shaped block onto the T-shaped target..

- **pass** — episode_row_boundaries: observed 148 global index values; expected ordered half-open range [21904, 22052)
- **pass** — episode_row_count: read 148 rows; metadata declares 148
- **pass** — numeric_validity:action: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:observation.state: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:timestamp: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — outcome_label_integrity:next.success: observed label counts {"false": 148}; null rows 0 are retained as unknown
- **pass** — timestamp_order: LeRobot timestamp is finite and strictly increasing within this episode
- Signal `action` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 148, min: Some(22.0), max: Some(308.0), mean: Some(165.47297297297297) }, ComponentSummary { component_index: 1, count: 148, min: Some(57.0), max: Some(433.0), mean: Some(242.24324324324326) }]
- Signal `observation.state` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 148, min: Some(23.927642822265625), max: Some(303.7230529785156), mean: Some(166.68744507351437) }, ComponentSummary { component_index: 1, count: 148, min: Some(58.61631774902344), max: Some(425.1754150390625), mean: Some(240.89438428105535) }]
- Signal `timestamp` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 148, min: Some(0.0), max: Some(14.699999809265137), mean: Some(7.350000001439774) }]

## Episode 179

Rows: 155 / 155. Tasks: Push the T-shaped block onto the T-shaped target..

- **pass** — episode_row_boundaries: observed 155 global index values; expected ordered half-open range [22052, 22207)
- **pass** — episode_row_count: read 155 rows; metadata declares 155
- **pass** — numeric_validity:action: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:observation.state: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:timestamp: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — outcome_label_integrity:next.success: observed label counts {"false": 155}; null rows 0 are retained as unknown
- **pass** — timestamp_order: LeRobot timestamp is finite and strictly increasing within this episode
- Signal `action` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 155, min: Some(96.0), max: Some(434.0), mean: Some(264.4258064516129) }, ComponentSummary { component_index: 1, count: 155, min: Some(89.0), max: Some(511.0), mean: Some(355.7548387096774) }]
- Signal `observation.state` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 155, min: Some(103.59849548339844), max: Some(431.7708740234375), mean: Some(268.1409861410818) }, ComponentSummary { component_index: 1, count: 155, min: Some(73.0), max: Some(510.9578857421875), mean: Some(353.4831945603894) }]
- Signal `timestamp` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 155, min: Some(0.0), max: Some(15.399999618530273), mean: Some(7.700000000144205) }]

## Episode 180

Rows: 170 / 170. Tasks: Push the T-shaped block onto the T-shaped target..

- **pass** — episode_row_boundaries: observed 170 global index values; expected ordered half-open range [22207, 22377)
- **pass** — episode_row_count: read 170 rows; metadata declares 170
- **pass** — numeric_validity:action: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:observation.state: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:timestamp: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — outcome_label_integrity:next.success: observed label counts {"false": 170}; null rows 0 are retained as unknown
- **pass** — timestamp_order: LeRobot timestamp is finite and strictly increasing within this episode
- Signal `action` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 170, min: Some(61.0), max: Some(294.0), mean: Some(151.8470588235294) }, ComponentSummary { component_index: 1, count: 170, min: Some(57.0), max: Some(483.0), mean: Some(302.74117647058824) }]
- Signal `observation.state` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 170, min: Some(63.62165451049805), max: Some(292.49932861328125), mean: Some(153.80731097950655) }, ComponentSummary { component_index: 1, count: 170, min: Some(60.99149703979492), max: Some(480.1558837890625), mean: Some(302.45322332943186) }]
- Signal `timestamp` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 170, min: Some(0.0), max: Some(16.899999618530273), mean: Some(8.450000000131482) }]

## Episode 181

Rows: 107 / 107. Tasks: Push the T-shaped block onto the T-shaped target..

- **pass** — episode_row_boundaries: observed 107 global index values; expected ordered half-open range [22377, 22484)
- **pass** — episode_row_count: read 107 rows; metadata declares 107
- **pass** — numeric_validity:action: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:observation.state: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:timestamp: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — outcome_label_integrity:next.success: observed label counts {"false": 107}; null rows 0 are retained as unknown
- **pass** — timestamp_order: LeRobot timestamp is finite and strictly increasing within this episode
- Signal `action` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 107, min: Some(270.0), max: Some(441.0), mean: Some(350.6261682242991) }, ComponentSummary { component_index: 1, count: 107, min: Some(170.0), max: Some(480.0), mean: Some(304.42056074766356) }]
- Signal `observation.state` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 107, min: Some(275.4569091796875), max: Some(437.2427978515625), mean: Some(351.30890377436845) }, ComponentSummary { component_index: 1, count: 107, min: Some(171.4368133544922), max: Some(476.0596923828125), mean: Some(306.9824412693487) }]
- Signal `timestamp` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 107, min: Some(0.0), max: Some(10.600000381469727), mean: Some(5.3000000037740325) }]

## Episode 182

Rows: 56 / 56. Tasks: Push the T-shaped block onto the T-shaped target..

- **pass** — episode_row_boundaries: observed 56 global index values; expected ordered half-open range [22484, 22540)
- **pass** — episode_row_count: read 56 rows; metadata declares 56
- **pass** — numeric_validity:action: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:observation.state: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:timestamp: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — outcome_label_integrity:next.success: observed label counts {"false": 56}; null rows 0 are retained as unknown
- **pass** — timestamp_order: LeRobot timestamp is finite and strictly increasing within this episode
- Signal `action` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 56, min: Some(241.0), max: Some(423.0), mean: Some(317.10714285714283) }, ComponentSummary { component_index: 1, count: 56, min: Some(244.0), max: Some(411.0), mean: Some(313.94642857142856) }]
- Signal `observation.state` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 56, min: Some(247.85418701171875), max: Some(408.3094177246094), mean: Some(322.5057809012277) }, ComponentSummary { component_index: 1, count: 56, min: Some(240.0), max: Some(406.8450927734375), mean: Some(310.74284635271346) }]
- Signal `timestamp` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 56, min: Some(0.0), max: Some(5.5), mean: Some(2.750000000399138) }]

## Episode 183

Rows: 139 / 139. Tasks: Push the T-shaped block onto the T-shaped target..

- **pass** — episode_row_boundaries: observed 139 global index values; expected ordered half-open range [22540, 22679)
- **pass** — episode_row_count: read 139 rows; metadata declares 139
- **pass** — numeric_validity:action: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:observation.state: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:timestamp: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — outcome_label_integrity:next.success: observed label counts {"false": 139}; null rows 0 are retained as unknown
- **pass** — timestamp_order: LeRobot timestamp is finite and strictly increasing within this episode
- Signal `action` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 139, min: Some(105.0), max: Some(351.0), mean: Some(220.2158273381295) }, ComponentSummary { component_index: 1, count: 139, min: Some(146.0), max: Some(450.0), mean: Some(340.7482014388489) }]
- Signal `observation.state` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 139, min: Some(106.5285415649414), max: Some(347.9580078125), mean: Some(223.42975698786674) }, ComponentSummary { component_index: 1, count: 139, min: Some(148.09747314453125), max: Some(446.5334777832031), mean: Some(339.8390761999775) }]
- Signal `timestamp` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 139, min: Some(0.0), max: Some(13.800000190734863), mean: Some(6.90000000290519) }]

## Episode 184

Rows: 229 / 229. Tasks: Push the T-shaped block onto the T-shaped target..

- **pass** — episode_row_boundaries: observed 229 global index values; expected ordered half-open range [22679, 22908)
- **pass** — episode_row_count: read 229 rows; metadata declares 229
- **pass** — numeric_validity:action: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:observation.state: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:timestamp: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — outcome_label_integrity:next.success: observed label counts {"false": 229}; null rows 0 are retained as unknown
- **pass** — timestamp_order: LeRobot timestamp is finite and strictly increasing within this episode
- Signal `action` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 229, min: Some(28.0), max: Some(350.0), mean: Some(184.61572052401746) }, ComponentSummary { component_index: 1, count: 229, min: Some(213.0), max: Some(465.0), mean: Some(349.3711790393013) }]
- Signal `observation.state` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 229, min: Some(29.08551597595215), max: Some(343.6095275878906), mean: Some(185.19657539800787) }, ComponentSummary { component_index: 1, count: 229, min: Some(216.60247802734375), max: Some(460.3092956542969), mean: Some(349.2404721189274) }]
- Signal `timestamp` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 229, min: Some(0.0), max: Some(22.799999237060547), mean: Some(11.400000001763413) }]

## Episode 185

Rows: 64 / 64. Tasks: Push the T-shaped block onto the T-shaped target..

- **pass** — episode_row_boundaries: observed 64 global index values; expected ordered half-open range [22908, 22972)
- **pass** — episode_row_count: read 64 rows; metadata declares 64
- **pass** — numeric_validity:action: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:observation.state: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:timestamp: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — outcome_label_integrity:next.success: observed label counts {"false": 64}; null rows 0 are retained as unknown
- **pass** — timestamp_order: LeRobot timestamp is finite and strictly increasing within this episode
- Signal `action` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 64, min: Some(77.0), max: Some(323.0), mean: Some(156.296875) }, ComponentSummary { component_index: 1, count: 64, min: Some(230.0), max: Some(409.0), mean: Some(311.640625) }]
- Signal `observation.state` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 64, min: Some(80.54865264892578), max: Some(311.1484069824219), mean: Some(161.95837104320526) }, ComponentSummary { component_index: 1, count: 64, min: Some(232.0080108642578), max: Some(407.2308044433594), mean: Some(312.385372877121) }]
- Signal `timestamp` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 64, min: Some(0.0), max: Some(6.300000190734863), mean: Some(3.14999999885913) }]

## Episode 186

Rows: 92 / 92. Tasks: Push the T-shaped block onto the T-shaped target..

- **pass** — episode_row_boundaries: observed 92 global index values; expected ordered half-open range [22972, 23064)
- **pass** — episode_row_count: read 92 rows; metadata declares 92
- **pass** — numeric_validity:action: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:observation.state: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:timestamp: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — outcome_label_integrity:next.success: observed label counts {"false": 92}; null rows 0 are retained as unknown
- **pass** — timestamp_order: LeRobot timestamp is finite and strictly increasing within this episode
- Signal `action` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 92, min: Some(84.0), max: Some(248.0), mean: Some(182.18478260869566) }, ComponentSummary { component_index: 1, count: 92, min: Some(350.0), max: Some(467.0), mean: Some(418.75) }]
- Signal `observation.state` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 92, min: Some(85.76998901367188), max: Some(246.1639404296875), mean: Some(183.76675497967264) }, ComponentSummary { component_index: 1, count: 92, min: Some(355.4125061035156), max: Some(464.52349853515625), mean: Some(420.82236547055453) }]
- Signal `timestamp` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 92, min: Some(0.0), max: Some(9.100000381469727), mean: Some(4.550000004389363) }]

## Episode 187

Rows: 145 / 145. Tasks: Push the T-shaped block onto the T-shaped target..

- **pass** — episode_row_boundaries: observed 145 global index values; expected ordered half-open range [23064, 23209)
- **pass** — episode_row_count: read 145 rows; metadata declares 145
- **pass** — numeric_validity:action: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:observation.state: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:timestamp: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — outcome_label_integrity:next.success: observed label counts {"false": 145}; null rows 0 are retained as unknown
- **pass** — timestamp_order: LeRobot timestamp is finite and strictly increasing within this episode
- Signal `action` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 145, min: Some(18.0), max: Some(311.0), mean: Some(142.79310344827587) }, ComponentSummary { component_index: 1, count: 145, min: Some(219.0), max: Some(462.0), mean: Some(332.5241379310345) }]
- Signal `observation.state` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 145, min: Some(21.621150970458984), max: Some(308.35028076171875), mean: Some(140.40627974148455) }, ComponentSummary { component_index: 1, count: 145, min: Some(219.32928466796875), max: Some(456.0898742675781), mean: Some(332.71570887072335) }]
- Signal `timestamp` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 145, min: Some(0.0), max: Some(14.399999618530273), mean: Some(7.20000000015415) }]

## Episode 188

Rows: 105 / 105. Tasks: Push the T-shaped block onto the T-shaped target..

- **pass** — episode_row_boundaries: observed 105 global index values; expected ordered half-open range [23209, 23314)
- **pass** — episode_row_count: read 105 rows; metadata declares 105
- **pass** — numeric_validity:action: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:observation.state: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:timestamp: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — outcome_label_integrity:next.success: observed label counts {"false": 105}; null rows 0 are retained as unknown
- **pass** — timestamp_order: LeRobot timestamp is finite and strictly increasing within this episode
- Signal `action` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 105, min: Some(92.0), max: Some(370.0), mean: Some(253.04761904761904) }, ComponentSummary { component_index: 1, count: 105, min: Some(121.0), max: Some(483.0), mean: Some(296.9904761904762) }]
- Signal `observation.state` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 105, min: Some(95.91754913330078), max: Some(364.4310607910156), mean: Some(254.4445308866955) }, ComponentSummary { component_index: 1, count: 105, min: Some(108.0), max: Some(480.40826416015625), mean: Some(293.9218997047061) }]
- Signal `timestamp` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 105, min: Some(0.0), max: Some(10.399999618530273), mean: Some(5.2000000002128735) }]

## Episode 189

Rows: 160 / 160. Tasks: Push the T-shaped block onto the T-shaped target..

- **pass** — episode_row_boundaries: observed 160 global index values; expected ordered half-open range [23314, 23474)
- **pass** — episode_row_count: read 160 rows; metadata declares 160
- **pass** — numeric_validity:action: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:observation.state: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:timestamp: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — outcome_label_integrity:next.success: observed label counts {"false": 160}; null rows 0 are retained as unknown
- **pass** — timestamp_order: LeRobot timestamp is finite and strictly increasing within this episode
- Signal `action` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 160, min: Some(102.0), max: Some(358.0), mean: Some(247.8625) }, ComponentSummary { component_index: 1, count: 160, min: Some(119.0), max: Some(395.0), mean: Some(257.03125) }]
- Signal `observation.state` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 160, min: Some(109.8108139038086), max: Some(354.744873046875), mean: Some(245.5521218776703) }, ComponentSummary { component_index: 1, count: 160, min: Some(124.59727478027344), max: Some(391.8351745605469), mean: Some(259.0061783313751) }]
- Signal `timestamp` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 160, min: Some(0.0), max: Some(15.899999618530273), mean: Some(7.950000000139698) }]

## Episode 190

Rows: 204 / 204. Tasks: Push the T-shaped block onto the T-shaped target..

- **pass** — episode_row_boundaries: observed 204 global index values; expected ordered half-open range [23474, 23678)
- **pass** — episode_row_count: read 204 rows; metadata declares 204
- **pass** — numeric_validity:action: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:observation.state: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:timestamp: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — outcome_label_integrity:next.success: observed label counts {"false": 204}; null rows 0 are retained as unknown
- **pass** — timestamp_order: LeRobot timestamp is finite and strictly increasing within this episode
- Signal `action` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 204, min: Some(28.0), max: Some(497.0), mean: Some(211.9264705882353) }, ComponentSummary { component_index: 1, count: 204, min: Some(190.0), max: Some(479.0), mean: Some(386.38235294117646) }]
- Signal `observation.state` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 204, min: Some(29.401235580444336), max: Some(496.14617919921875), mean: Some(211.28709986630608) }, ComponentSummary { component_index: 1, count: 204, min: Some(192.52174377441406), max: Some(472.3013916015625), mean: Some(389.11096685072954) }]
- Signal `timestamp` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 204, min: Some(0.0), max: Some(20.299999237060547), mean: Some(10.150000001979517) }]

## Episode 191

Rows: 159 / 159. Tasks: Push the T-shaped block onto the T-shaped target..

- **pass** — episode_row_boundaries: observed 159 global index values; expected ordered half-open range [23678, 23837)
- **pass** — episode_row_count: read 159 rows; metadata declares 159
- **pass** — numeric_validity:action: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:observation.state: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:timestamp: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — outcome_label_integrity:next.success: observed label counts {"false": 159}; null rows 0 are retained as unknown
- **pass** — timestamp_order: LeRobot timestamp is finite and strictly increasing within this episode
- Signal `action` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 159, min: Some(33.0), max: Some(324.0), mean: Some(173.8930817610063) }, ComponentSummary { component_index: 1, count: 159, min: Some(168.0), max: Some(450.0), mean: Some(270.9685534591195) }]
- Signal `observation.state` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 159, min: Some(41.99688720703125), max: Some(321.15203857421875), mean: Some(170.52403220890454) }, ComponentSummary { component_index: 1, count: 159, min: Some(171.38967895507813), max: Some(445.7258605957031), mean: Some(269.8418766237655) }]
- Signal `timestamp` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 159, min: Some(0.0), max: Some(15.800000190734863), mean: Some(7.900000002539758) }]

## Episode 192

Rows: 185 / 185. Tasks: Push the T-shaped block onto the T-shaped target..

- **pass** — episode_row_boundaries: observed 185 global index values; expected ordered half-open range [23837, 24022)
- **pass** — episode_row_count: read 185 rows; metadata declares 185
- **pass** — numeric_validity:action: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:observation.state: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:timestamp: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — outcome_label_integrity:next.success: observed label counts {"false": 185}; null rows 0 are retained as unknown
- **pass** — timestamp_order: LeRobot timestamp is finite and strictly increasing within this episode
- Signal `action` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 185, min: Some(87.0), max: Some(386.0), mean: Some(194.93513513513514) }, ComponentSummary { component_index: 1, count: 185, min: Some(202.0), max: Some(482.0), mean: Some(368.5081081081081) }]
- Signal `observation.state` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 185, min: Some(92.45864868164063), max: Some(382.7808532714844), mean: Some(194.44347897091427) }, ComponentSummary { component_index: 1, count: 185, min: Some(202.82510375976563), max: Some(480.8380126953125), mean: Some(371.3347077240815) }]
- Signal `timestamp` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 185, min: Some(0.0), max: Some(18.399999618530273), mean: Some(9.20000000012082) }]

## Episode 193

Rows: 125 / 125. Tasks: Push the T-shaped block onto the T-shaped target..

- **pass** — episode_row_boundaries: observed 125 global index values; expected ordered half-open range [24022, 24147)
- **pass** — episode_row_count: read 125 rows; metadata declares 125
- **pass** — numeric_validity:action: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:observation.state: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:timestamp: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — outcome_label_integrity:next.success: observed label counts {"false": 125}; null rows 0 are retained as unknown
- **pass** — timestamp_order: LeRobot timestamp is finite and strictly increasing within this episode
- Signal `action` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 125, min: Some(233.0), max: Some(390.0), mean: Some(309.496) }, ComponentSummary { component_index: 1, count: 125, min: Some(191.0), max: Some(510.0), mean: Some(335.36) }]
- Signal `observation.state` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 125, min: Some(234.225830078125), max: Some(382.7075500488281), mean: Some(309.2322946777344) }, ComponentSummary { component_index: 1, count: 125, min: Some(192.40567016601563), max: Some(508.0608215332031), mean: Some(338.4717838134766) }]
- Signal `timestamp` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 125, min: Some(0.0), max: Some(12.399999618530273), mean: Some(6.200000000178814) }]

## Episode 194

Rows: 95 / 95. Tasks: Push the T-shaped block onto the T-shaped target..

- **pass** — episode_row_boundaries: observed 95 global index values; expected ordered half-open range [24147, 24242)
- **pass** — episode_row_count: read 95 rows; metadata declares 95
- **pass** — numeric_validity:action: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:observation.state: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:timestamp: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — outcome_label_integrity:next.success: observed label counts {"false": 95}; null rows 0 are retained as unknown
- **pass** — timestamp_order: LeRobot timestamp is finite and strictly increasing within this episode
- Signal `action` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 95, min: Some(126.0), max: Some(466.0), mean: Some(313.42105263157896) }, ComponentSummary { component_index: 1, count: 95, min: Some(206.0), max: Some(429.0), mean: Some(347.12631578947367) }]
- Signal `observation.state` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 95, min: Some(127.92754364013672), max: Some(461.07904052734375), mean: Some(316.3089974654348) }, ComponentSummary { component_index: 1, count: 95, min: Some(200.0), max: Some(425.8959045410156), mean: Some(343.1584532085218) }]
- Signal `timestamp` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 95, min: Some(0.0), max: Some(9.399999618530273), mean: Some(4.700000000235281) }]

## Episode 195

Rows: 100 / 100. Tasks: Push the T-shaped block onto the T-shaped target..

- **pass** — episode_row_boundaries: observed 100 global index values; expected ordered half-open range [24242, 24342)
- **pass** — episode_row_count: read 100 rows; metadata declares 100
- **pass** — numeric_validity:action: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:observation.state: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:timestamp: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — outcome_label_integrity:next.success: observed label counts {"false": 100}; null rows 0 are retained as unknown
- **pass** — timestamp_order: LeRobot timestamp is finite and strictly increasing within this episode
- Signal `action` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 100, min: Some(99.0), max: Some(399.0), mean: Some(241.93) }, ComponentSummary { component_index: 1, count: 100, min: Some(198.0), max: Some(495.0), mean: Some(395.31) }]
- Signal `observation.state` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 100, min: Some(102.11277770996094), max: Some(395.9075927734375), mean: Some(246.31492538452147) }, ComponentSummary { component_index: 1, count: 100, min: Some(200.2161102294922), max: Some(491.8663330078125), mean: Some(391.6251626586914) }]
- Signal `timestamp` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 100, min: Some(0.0), max: Some(9.899999618530273), mean: Some(4.950000000223517) }]

## Episode 196

Rows: 105 / 105. Tasks: Push the T-shaped block onto the T-shaped target..

- **pass** — episode_row_boundaries: observed 105 global index values; expected ordered half-open range [24342, 24447)
- **pass** — episode_row_count: read 105 rows; metadata declares 105
- **pass** — numeric_validity:action: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:observation.state: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:timestamp: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — outcome_label_integrity:next.success: observed label counts {"false": 105}; null rows 0 are retained as unknown
- **pass** — timestamp_order: LeRobot timestamp is finite and strictly increasing within this episode
- Signal `action` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 105, min: Some(83.0), max: Some(377.0), mean: Some(253.98095238095237) }, ComponentSummary { component_index: 1, count: 105, min: Some(75.0), max: Some(369.0), mean: Some(221.22857142857143) }]
- Signal `observation.state` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 105, min: Some(78.0), max: Some(373.78045654296875), mean: Some(251.02154221307663) }, ComponentSummary { component_index: 1, count: 105, min: Some(81.87047576904297), max: Some(378.0), mean: Some(221.7213369460333) }]
- Signal `timestamp` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 105, min: Some(0.0), max: Some(10.399999618530273), mean: Some(5.2000000002128735) }]

## Episode 197

Rows: 167 / 167. Tasks: Push the T-shaped block onto the T-shaped target..

- **pass** — episode_row_boundaries: observed 167 global index values; expected ordered half-open range [24447, 24614)
- **pass** — episode_row_count: read 167 rows; metadata declares 167
- **pass** — numeric_validity:action: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:observation.state: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:timestamp: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — outcome_label_integrity:next.success: observed label counts {"false": 167}; null rows 0 are retained as unknown
- **pass** — timestamp_order: LeRobot timestamp is finite and strictly increasing within this episode
- Signal `action` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 167, min: Some(34.0), max: Some(336.0), mean: Some(155.21556886227546) }, ComponentSummary { component_index: 1, count: 167, min: Some(159.0), max: Some(435.0), mean: Some(296.32335329341316) }]
- Signal `observation.state` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 167, min: Some(36.970848083496094), max: Some(328.9371337890625), mean: Some(157.07253701672582) }, ComponentSummary { component_index: 1, count: 167, min: Some(161.15391540527344), max: Some(431.09796142578125), mean: Some(297.7555414987895) }]
- Signal `timestamp` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 167, min: Some(0.0), max: Some(16.600000381469727), mean: Some(8.300000002418093) }]

## Episode 198

Rows: 125 / 125. Tasks: Push the T-shaped block onto the T-shaped target..

- **pass** — episode_row_boundaries: observed 125 global index values; expected ordered half-open range [24614, 24739)
- **pass** — episode_row_count: read 125 rows; metadata declares 125
- **pass** — numeric_validity:action: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:observation.state: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:timestamp: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — outcome_label_integrity:next.success: observed label counts {"false": 125}; null rows 0 are retained as unknown
- **pass** — timestamp_order: LeRobot timestamp is finite and strictly increasing within this episode
- Signal `action` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 125, min: Some(64.0), max: Some(323.0), mean: Some(197.4) }, ComponentSummary { component_index: 1, count: 125, min: Some(129.0), max: Some(426.0), mean: Some(326.312) }]
- Signal `observation.state` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 125, min: Some(65.02388763427734), max: Some(322.80926513671875), mean: Some(198.69198797607422) }, ComponentSummary { component_index: 1, count: 125, min: Some(121.0), max: Some(423.3089599609375), mean: Some(322.46121875) }]
- Signal `timestamp` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 125, min: Some(0.0), max: Some(12.399999618530273), mean: Some(6.200000000178814) }]

## Episode 199

Rows: 153 / 153. Tasks: Push the T-shaped block onto the T-shaped target..

- **pass** — episode_row_boundaries: observed 153 global index values; expected ordered half-open range [24739, 24892)
- **pass** — episode_row_count: read 153 rows; metadata declares 153
- **pass** — numeric_validity:action: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:observation.state: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:timestamp: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — outcome_label_integrity:next.success: observed label counts {"false": 153}; null rows 0 are retained as unknown
- **pass** — timestamp_order: LeRobot timestamp is finite and strictly increasing within this episode
- Signal `action` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 153, min: Some(43.0), max: Some(425.0), mean: Some(172.09803921568627) }, ComponentSummary { component_index: 1, count: 153, min: Some(183.0), max: Some(446.0), mean: Some(339.80392156862746) }]
- Signal `observation.state` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 153, min: Some(47.1850471496582), max: Some(424.2956848144531), mean: Some(175.74456460491504) }, ComponentSummary { component_index: 1, count: 153, min: Some(191.1142120361328), max: Some(439.46734619140625), mean: Some(339.37389448577284) }]
- Signal `timestamp` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 153, min: Some(0.0), max: Some(15.199999809265137), mean: Some(7.600000001392723) }]

## Episode 200

Rows: 167 / 167. Tasks: Push the T-shaped block onto the T-shaped target..

- **pass** — episode_row_boundaries: observed 167 global index values; expected ordered half-open range [24892, 25059)
- **pass** — episode_row_count: read 167 rows; metadata declares 167
- **pass** — numeric_validity:action: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:observation.state: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:timestamp: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — outcome_label_integrity:next.success: observed label counts {"false": 167}; null rows 0 are retained as unknown
- **pass** — timestamp_order: LeRobot timestamp is finite and strictly increasing within this episode
- Signal `action` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 167, min: Some(146.0), max: Some(462.0), mean: Some(301.4491017964072) }, ComponentSummary { component_index: 1, count: 167, min: Some(156.0), max: Some(473.0), mean: Some(344.49101796407183) }]
- Signal `observation.state` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 167, min: Some(149.0127410888672), max: Some(459.7168273925781), mean: Some(302.7619089823283) }, ComponentSummary { component_index: 1, count: 167, min: Some(155.0), max: Some(470.7698669433594), mean: Some(342.1698877026221) }]
- Signal `timestamp` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 167, min: Some(0.0), max: Some(16.600000381469727), mean: Some(8.300000002418093) }]

## Episode 201

Rows: 92 / 92. Tasks: Push the T-shaped block onto the T-shaped target..

- **pass** — episode_row_boundaries: observed 92 global index values; expected ordered half-open range [25059, 25151)
- **pass** — episode_row_count: read 92 rows; metadata declares 92
- **pass** — numeric_validity:action: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:observation.state: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:timestamp: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — outcome_label_integrity:next.success: observed label counts {"false": 92}; null rows 0 are retained as unknown
- **pass** — timestamp_order: LeRobot timestamp is finite and strictly increasing within this episode
- Signal `action` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 92, min: Some(21.0), max: Some(162.0), mean: Some(100.6086956521739) }, ComponentSummary { component_index: 1, count: 92, min: Some(95.0), max: Some(401.0), mean: Some(268.32608695652175) }]
- Signal `observation.state` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 92, min: Some(21.877851486206055), max: Some(155.33274841308594), mean: Some(97.7038260957469) }, ComponentSummary { component_index: 1, count: 92, min: Some(91.0), max: Some(396.1947021484375), mean: Some(261.33478347114897) }]
- Signal `timestamp` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 92, min: Some(0.0), max: Some(9.100000381469727), mean: Some(4.550000004389363) }]

## Episode 202

Rows: 167 / 167. Tasks: Push the T-shaped block onto the T-shaped target..

- **pass** — episode_row_boundaries: observed 167 global index values; expected ordered half-open range [25151, 25318)
- **pass** — episode_row_count: read 167 rows; metadata declares 167
- **pass** — numeric_validity:action: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:observation.state: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:timestamp: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — outcome_label_integrity:next.success: observed label counts {"false": 167}; null rows 0 are retained as unknown
- **pass** — timestamp_order: LeRobot timestamp is finite and strictly increasing within this episode
- Signal `action` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 167, min: Some(118.0), max: Some(470.0), mean: Some(286.7365269461078) }, ComponentSummary { component_index: 1, count: 167, min: Some(80.0), max: Some(390.0), mean: Some(274.97005988023955) }]
- Signal `observation.state` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 167, min: Some(122.36085510253906), max: Some(466.0038146972656), mean: Some(286.8318087183787) }, ComponentSummary { component_index: 1, count: 167, min: Some(85.00543212890625), max: Some(388.50836181640625), mean: Some(271.39361362114636) }]
- Signal `timestamp` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 167, min: Some(0.0), max: Some(16.600000381469727), mean: Some(8.300000002418093) }]

## Episode 203

Rows: 150 / 150. Tasks: Push the T-shaped block onto the T-shaped target..

- **pass** — episode_row_boundaries: observed 150 global index values; expected ordered half-open range [25318, 25468)
- **pass** — episode_row_count: read 150 rows; metadata declares 150
- **pass** — numeric_validity:action: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:observation.state: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:timestamp: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — outcome_label_integrity:next.success: observed label counts {"false": 150}; null rows 0 are retained as unknown
- **pass** — timestamp_order: LeRobot timestamp is finite and strictly increasing within this episode
- Signal `action` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 150, min: Some(163.0), max: Some(433.0), mean: Some(312.6933333333333) }, ComponentSummary { component_index: 1, count: 150, min: Some(226.0), max: Some(448.0), mean: Some(332.87333333333333) }]
- Signal `observation.state` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 150, min: Some(158.0), max: Some(428.9082946777344), mean: Some(310.8754853312175) }, ComponentSummary { component_index: 1, count: 150, min: Some(227.9468231201172), max: Some(444.8008117675781), mean: Some(336.0940826416016) }]
- Signal `timestamp` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 150, min: Some(0.0), max: Some(14.899999618530273), mean: Some(7.450000000149012) }]

## Episode 204

Rows: 133 / 133. Tasks: Push the T-shaped block onto the T-shaped target..

- **pass** — episode_row_boundaries: observed 133 global index values; expected ordered half-open range [25468, 25601)
- **pass** — episode_row_count: read 133 rows; metadata declares 133
- **pass** — numeric_validity:action: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:observation.state: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:timestamp: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — outcome_label_integrity:next.success: observed label counts {"false": 133}; null rows 0 are retained as unknown
- **pass** — timestamp_order: LeRobot timestamp is finite and strictly increasing within this episode
- Signal `action` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 133, min: Some(90.0), max: Some(465.0), mean: Some(231.58646616541353) }, ComponentSummary { component_index: 1, count: 133, min: Some(195.0), max: Some(481.0), mean: Some(343.85714285714283) }]
- Signal `observation.state` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 133, min: Some(104.33297729492188), max: Some(461.603271484375), mean: Some(230.48537163985404) }, ComponentSummary { component_index: 1, count: 133, min: Some(198.27037048339844), max: Some(480.1340026855469), mean: Some(345.2642883071326) }]
- Signal `timestamp` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 133, min: Some(0.0), max: Some(13.199999809265137), mean: Some(6.6000000016021545) }]

## Episode 205

Rows: 49 / 49. Tasks: Push the T-shaped block onto the T-shaped target..

- **pass** — episode_row_boundaries: observed 49 global index values; expected ordered half-open range [25601, 25650)
- **pass** — episode_row_count: read 49 rows; metadata declares 49
- **pass** — numeric_validity:action: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:observation.state: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — numeric_validity:timestamp: null_rows=0 non_finite_values=0 shape_errors=0
- **pass** — outcome_label_integrity:next.success: observed label counts {"false": 49}; null rows 0 are retained as unknown
- **pass** — timestamp_order: LeRobot timestamp is finite and strictly increasing within this episode
- Signal `action` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 49, min: Some(127.0), max: Some(401.0), mean: Some(271.9387755102041) }, ComponentSummary { component_index: 1, count: 49, min: Some(151.0), max: Some(349.0), mean: Some(242.6122448979592) }]
- Signal `observation.state` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 49, min: Some(131.4213104248047), max: Some(393.4656982421875), mean: Some(283.0138914147202) }, ComponentSummary { component_index: 1, count: 49, min: Some(157.70262145996094), max: Some(344.0697021484375), mean: Some(243.90621200872928) }]
- Signal `timestamp` unit=None null_rows=0 non_finite=0 components=[ComponentSummary { component_index: 0, count: 49, min: Some(0.0), max: Some(4.800000190734863), mean: Some(2.399999998509884) }]

This is recording QA and regression evidence for the declared checks. It does not establish the correctness of the dataset, arbitrary physical failure detection, camera synchronization, safety, or conformity.
