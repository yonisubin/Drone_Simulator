# Repo map

## modules

```mermaid
flowchart LR
  subgraph n32["programs"]
    n0["main.py"]
    n1["motors_to_positions.py"]
    n2["plot_flight.py"]
    n3["setup.py"]
  end
  subgraph n33["dronesim/control"]
    n4["keyboard.py"]
    n5["manual.py"]
    n6["mission.py"]
    n7["tuning.py"]
  end
  subgraph n34["dronesim/firmware"]
    n8["params.py"]
  end
  subgraph n35["dronesim/fleet"]
    n9["avoidance.py"]
    n10["config.py"]
    n11["coordinator.py"]
    n12["flight_log.py"]
    n13["formations.py"]
    n14["motor_log.py"]
    n15["roles.py"]
    n16["simulation.py"]
  end
  subgraph n36["dronesim"]
    n17["headless.py"]
    n18["plotting.py"]
    n19["replay.py"]
    n20["sim.py"]
    n21["telemetry.py"]
  end
  subgraph n37["dronesim/physics"]
    n22["payload.py"]
  end
  subgraph n38["dronesim/viz"]
    n23["app.py"]
    n24["drone_model.py"]
    n25["hud.py"]
    n26["terrain.py"]
    n27["transforms.py"]
  end
  subgraph n39["dronesim/web"]
    n28["app.py"]
    n29["flight.py"]
    n30["form.py"]
    n31["server.py"]
  end
  n0 --> n1
  n0 --> n5
  n0 --> n19
  n0 --> n23
  n0 --> n30
  n0 --> n31
  n1 --> n14
  n2 --> n18
  n5 --> n4
  n10 --> n9
  n10 --> n13
  n10 --> n15
  n10 --> n22
  n11 --> n10
  n11 --> n16
  n12 --> n10
  n12 --> n16
  n14 --> n11
  n14 --> n12
  n15 --> n6
  n16 --> n22
  n16 --> n20
  n17 --> n14
  n17 --> n21
  n18 --> n21
  n19 --> n21
  n21 --> n20
  n23 --> n7
  n23 --> n21
  n23 --> n24
  n23 --> n25
  n23 --> n26
  n24 --> n27
  n25 --> n20
  n28 --> n17
  n28 --> n29
  n29 --> n11
  n29 --> n12
  n30 --> n11
  n31 --> n28
```

## programs

```mermaid
flowchart LR
  subgraph n88["main.py"]
    n40(["vec3"])
    n41(["parse_args"])
    n42(["in_browser"])
    n43(["apply_overrides"])
    n44(["demo_simulation"])
    n45(["manual_simulation"])
    n46(["main"])
    n47(["fleet_config"])
    n48(["with_weather"])
    n49(["run_browser_app"])
    n50(["run_fleet"])
    n51(["mission_simulation"])
    n52(["run_mission"])
  end
  subgraph n89["motors_to_positions.py"]
    n53(["compute_positions"])
    n54(["write_position_csv"])
    n55(["main"])
  end
  subgraph n90["plot_flight.py"]
    n56(["main"])
  end
  subgraph n91["control/manual.py"]
    n57["ManualPilot"]
  end
  subgraph n92["control/mission.py"]
    n58["MissionRunner"]
    n59(["load_mission"])
  end
  subgraph n93["firmware/params.py"]
    n60(["firmware_params"])
  end
  subgraph n94["fleet/config.py"]
    n61(["load_fleet"])
  end
  subgraph n95["fleet/coordinator.py"]
    n62(["build_fleet"])
  end
  subgraph n96["fleet/flight_log.py"]
    n63["FlightLog"]
    n64(["default_log_path"])
    n65(["load_flight_log"])
    n66(["states_at"])
  end
  subgraph n97["fleet/motor_log.py"]
    n67["MotorLog"]
    n68["MotorLogRecorder"]
    n69["PositionRun"]
    n70(["load_log"])
    n71(["motor_log_path"])
    n72(["position_log_path"])
  end
  subgraph n98["headless.py"]
    n73["FleetRun"]
    n74(["fly_mission_headless"])
  end
  subgraph n99["plotting.py"]
    n75(["plot_flight"])
  end
  subgraph n100["replay.py"]
    n76["ReplayPilotUI"]
    n77["ReplaySimulation"]
  end
  subgraph n101["sim.py"]
    n78["Simulation"]
    n79["TimedCommandSequence"]
  end
  subgraph n102["telemetry.py"]
    n80["TelemetryRecorder"]
    n81(["fleet_recorders"])
    n82(["write_fleet_csvs"])
  end
  subgraph n103["viz/app.py"]
    n83["PassivePilotUI"]
    n84(["run_viewer"])
  end
  subgraph n104["web/app.py"]
    n85["FleetApp"]
  end
  subgraph n105["web/form.py"]
    n86(["default_fleet"])
  end
  subgraph n106["web/server.py"]
    n87(["serve"])
  end
  n44 ==> n78
  n44 ==> n79
  n46 ==> n76
  n46 ==> n77
  n46 ==> n83
  n45 ==> n57
  n45 ==> n78
  n51 ==> n58
  n51 ==> n78
  n49 ==> n85
  n50 ==> n68
  n50 ==> n73
  n52 ==> n80
  n53 ==> n69
  n46 --> n43
  n46 --> n44
  n46 --> n42
  n46 --> n45
  n46 --> n41
  n46 --> n49
  n46 --> n50
  n46 --> n52
  n46 --> n65
  n46 --> n84
  n45 --> n60
  n51 --> n60
  n41 --> n42
  n41 --> n40
  n49 --> n47
  n49 --> n48
  n49 --> n62
  n49 --> n86
  n49 --> n87
  n50 --> n47
  n50 --> n49
  n50 --> n48
  n50 --> n55
  n50 --> n61
  n50 --> n62
  n50 --> n64
  n50 --> n67
  n50 --> n71
  n50 --> n81
  n50 --> n82
  n52 --> n43
  n52 --> n51
  n52 --> n59
  n52 --> n74
  n52 --> n84
  n55 --> n53
  n55 --> n54
  n55 --> n63
  n55 --> n66
  n55 --> n70
  n55 --> n72
  n54 --> n66
  n56 --> n75
```

## simulation loop

```mermaid
flowchart LR
  subgraph n116["headless.py"]
    n107["HeadlessResult"]
    n73["FleetRun"]
    n74(["fly_mission_headless"])
    n108(["fly_fleet_headless"])
  end
  subgraph n117["plotting.py"]
    n109(["step_boundaries"])
    n75(["plot_flight"])
  end
  subgraph n118["replay.py"]
    n77["ReplaySimulation"]
    n76["ReplayPilotUI"]
  end
  subgraph n119["sim.py"]
    n110["CommandSource"]
    n79["TimedCommandSequence"]
    n111["FixedStepLoop"]
    n78["Simulation"]
  end
  subgraph n120["telemetry.py"]
    n80["TelemetryRecorder"]
    n81(["fleet_recorders"])
    n82(["write_fleet_csvs"])
    n112(["load_telemetry"])
  end
  subgraph n121["control/keyboard.py"]
    n113["RawKeyboardControl"]
  end
  subgraph n122["control/manual.py"]
    n57["ManualPilot"]
  end
  subgraph n123["control/mission.py"]
    n58["MissionRunner"]
  end
  subgraph n124["fleet/coordinator.py"]
    n114["Coordinator"]
  end
  subgraph n125["fleet/motor_log.py"]
    n68["MotorLogRecorder"]
    n115["_RecordedPower"]
  end
  n77 -.-> n78
  n78 -.-> n111
  n73 ==> n107
  n108 ==> n73
  n74 ==> n107
  n77 ==> n79
  n81 ==> n80
  n73 --> n114
  n73 --> n68
  n73 --> n111
  n73 --> n80
  n74 --> n111
  n74 --> n80
  n75 --> n109
  n75 --> n112
  n76 --> n77
  n77 --> n112
  n78 --> n113
  n78 --> n57
  n78 --> n58
  n78 --> n115
  n78 --> n110
  n78 --> n79
```

## physics

```mermaid
flowchart LR
  subgraph n131["payload.py"]
    n126["Marker"]
    n127["MovingMarker"]
    n128(["footprint_radius"])
    n129(["visible_markers"])
    n130(["link_matrix"])
  end
  n127 --> n126
  n129 --> n126
  n129 --> n127
  n129 --> n128
```

## firmware

```mermaid
flowchart LR
  subgraph n134["params.py"]
    n132["AirframeParams"]
    n133["FirmwareParams"]
    n60(["firmware_params"])
  end
  n60 ==> n132
  n60 ==> n133
```

## control

```mermaid
flowchart LR
  subgraph n157["keyboard.py"]
    n135["RawKeymap"]
    n113["RawKeyboardControl"]
  end
  subgraph n158["manual.py"]
    n136["StickKeymap"]
    n137["StickRates"]
    n57["ManualPilot"]
  end
  subgraph n159["mission.py"]
    n138["Step"]
    n139["Arm"]
    n140["Disarm"]
    n141["Takeoff"]
    n142["Hover"]
    n143["Goto"]
    n144["Yaw"]
    n145["Circle"]
    n146["Flip"]
    n147["Motors"]
    n148["Land"]
    n149["Mission"]
    n150["MissionBuilder"]
    n151["StepRecord"]
    n58["MissionRunner"]
    n152(["make_step"])
    n153(["mission_from_dict"])
    n59(["load_mission"])
  end
  subgraph n160["tuning.py"]
    n154["Param"]
    n155["TuningPanel"]
    n156(["build_tuning_params"])
  end
  n139 -.-> n138
  n145 -.-> n138
  n140 -.-> n138
  n146 -.-> n138
  n143 -.-> n138
  n142 -.-> n138
  n148 -.-> n138
  n147 -.-> n138
  n141 -.-> n138
  n144 -.-> n138
  n113 ==> n135
  n57 ==> n113
  n57 ==> n136
  n57 ==> n137
  n150 ==> n143
  n150 ==> n142
  n150 ==> n148
  n150 ==> n141
  n150 ==> n144
  n58 ==> n151
  n59 ==> n149
  n59 ==> n150
  n152 ==> n145
  n152 ==> n146
  n152 ==> n143
  n152 ==> n142
  n152 ==> n148
  n152 ==> n147
  n152 ==> n141
  n152 ==> n144
  n153 ==> n149
  n156 ==> n154
  n146 --> n58
  n58 --> n138
  n59 --> n153
  n153 --> n152
  n155 --> n154
```

## fleet: files and roles

```mermaid
flowchart LR
  subgraph n182["config.py"]
    n161["FormationConfig"]
    n162["DroneSpec"]
    n163["FleetConfig"]
    n164(["fleet_from_dict"])
    n165(["fleet_to_dict"])
    n61(["load_fleet"])
    n166(["save_fleet"])
  end
  subgraph n183["roles.py"]
    n167["RoleContext"]
    n168["Role"]
    n169["_Leg"]
    n170["Survey"]
    n171["Search"]
    n172["_Sighted"]
    n173["Track"]
    n174["_Follow"]
    n175["Patrol"]
    n176["_HoldUntil"]
    n177["Relay"]
    n178["_Begin"]
    n179["WaitClear"]
    n180["Script"]
    n181(["make_role"])
  end
  subgraph n184["control/mission.py"]
    n145["Circle"]
    n146["Flip"]
    n143["Goto"]
    n142["Hover"]
    n138["Step"]
    n144["Yaw"]
  end
  subgraph n185["physics/payload.py"]
    n128(["footprint_radius"])
  end
  n175 -.-> n168
  n177 -.-> n168
  n180 -.-> n168
  n171 -.-> n168
  n170 -.-> n168
  n173 -.-> n171
  n179 -.-> n138
  n178 -.-> n138
  n174 -.-> n138
  n176 -.-> n138
  n169 -.-> n143
  n163 ==> n167
  n164 ==> n163
  n164 ==> n161
  n177 ==> n176
  n168 ==> n169
  n180 ==> n145
  n180 ==> n146
  n180 ==> n143
  n180 ==> n142
  n180 ==> n144
  n180 ==> n179
  n180 ==> n178
  n173 ==> n174
  n173 ==> n172
  n181 ==> n168
  n163 --> n168
  n163 --> n128
  n61 --> n164
  n166 --> n165
  n180 --> n175
  n180 --> n177
  n180 --> n167
  n180 --> n171
  n180 --> n170
  n180 --> n181
  n173 --> n168
  n174 --> n172
  n169 --> n173
```

## fleet: coordinator

```mermaid
flowchart LR
  subgraph n198["avoidance.py"]
    n186["Beacons"]
  end
  subgraph n199["coordinator.py"]
    n187["SpeedProfile"]
    n188["Phase"]
    n189["Sync"]
    n190["FormationMove"]
    n191["FleetRunner"]
    n192["Handover"]
    n193["Layout"]
    n114["Coordinator"]
    n194(["fleet_layout"])
    n62(["build_fleet"])
  end
  subgraph n200["formations.py"]
    n195(["slot_offsets"])
    n196(["assign_slots"])
  end
  subgraph n201["control/mission.py"]
    n139["Arm"]
    n140["Disarm"]
    n143["Goto"]
    n148["Land"]
    n149["Mission"]
    n58["MissionRunner"]
    n138["Step"]
    n141["Takeoff"]
  end
  subgraph n202["firmware/params.py"]
    n60(["firmware_params"])
  end
  subgraph n203["fleet/config.py"]
    n163["FleetConfig"]
  end
  subgraph n204["fleet/roles.py"]
    n168["Role"]
    n179["WaitClear"]
  end
  subgraph n205["fleet/simulation.py"]
    n197["FleetSimulation"]
  end
  subgraph n206["physics/payload.py"]
    n128(["footprint_radius"])
  end
  n191 -.-> n58
  n190 -.-> n138
  n188 -.-> n138
  n189 -.-> n138
  n114 ==> n139
  n114 ==> n140
  n114 ==> n143
  n114 ==> n148
  n114 ==> n149
  n114 ==> n141
  n114 ==> n186
  n114 ==> n191
  n114 ==> n190
  n114 ==> n192
  n114 ==> n188
  n114 ==> n189
  n114 ==> n179
  n190 ==> n187
  n62 ==> n114
  n62 ==> n197
  n194 ==> n193
  n114 --> n138
  n114 --> n60
  n114 --> n163
  n114 --> n194
  n114 --> n168
  n114 --> n128
  n191 --> n138
  n191 --> n186
  n191 --> n114
  n190 --> n114
  n188 --> n114
  n189 --> n114
  n194 --> n196
  n194 --> n195
```

## fleet: simulation and logs

```mermaid
flowchart LR
  subgraph n212["flight_log.py"]
    n63["FlightLog"]
    n207(["write_npz"])
    n208(["read_npz"])
    n64(["default_log_path"])
    n65(["load_flight_log"])
    n209(["sample_states"])
    n66(["states_at"])
  end
  subgraph n213["motor_log.py"]
    n67["MotorLog"]
    n68["MotorLogRecorder"]
    n115["_RecordedPower"]
    n69["PositionRun"]
    n71(["motor_log_path"])
    n72(["position_log_path"])
    n70(["load_log"])
  end
  subgraph n214["simulation.py"]
    n210["FleetObservation"]
    n211["FleetListener"]
    n197["FleetSimulation"]
  end
  subgraph n215["fleet/config.py"]
    n164(["fleet_from_dict"])
    n165(["fleet_to_dict"])
  end
  subgraph n216["fleet/coordinator.py"]
    n114["Coordinator"]
  end
  subgraph n217["physics/payload.py"]
    n127["MovingMarker"]
    n130(["link_matrix"])
    n129(["visible_markers"])
  end
  subgraph n218["sim.py"]
    n111["FixedStepLoop"]
    n78["Simulation"]
  end
  n197 -.-> n111
  n65 ==> n63
  n68 ==> n67
  n69 ==> n63
  n69 ==> n115
  n69 ==> n197
  n70 ==> n67
  n197 ==> n210
  n197 ==> n127
  n197 ==> n78
  n63 --> n165
  n63 --> n207
  n65 --> n164
  n65 --> n208
  n67 --> n165
  n67 --> n207
  n68 --> n114
  n69 --> n209
  n70 --> n164
  n70 --> n65
  n70 --> n208
  n197 --> n114
  n197 --> n211
  n197 --> n130
  n197 --> n129
```

## viz: one drone

```mermaid
flowchart LR
  subgraph n239["app.py"]
    n219["PilotUI"]
    n83["PassivePilotUI"]
    n220["KeyScript"]
    n221["CameraRig"]
    n222["LineEntity"]
    n223["DroneViewer"]
    n224(["open_window"])
    n225(["build_scene"])
    n226(["handle_clock_key"])
    n227(["finish_auto_exit"])
    n84(["run_viewer"])
  end
  subgraph n240["drone_model.py"]
    n228["DroneModel"]
    n229(["set_local_transform"])
    n230(["disc_mesh"])
  end
  subgraph n241["hud.py"]
    n231["MotorBars"]
    n232["Backdrop"]
    n233["Hud"]
  end
  subgraph n242["transforms.py"]
    n234(["to_ursina"])
    n235(["rotation_to_ursina"])
    n236(["panda_matrix_rows"])
    n237(["rot_z"])
  end
  subgraph n243["control/manual.py"]
    n57["ManualPilot"]
  end
  subgraph n244["control/tuning.py"]
    n155["TuningPanel"]
    n156(["build_tuning_params"])
  end
  subgraph n245["replay.py"]
    n76["ReplayPilotUI"]
  end
  subgraph n246["sim.py"]
    n111["FixedStepLoop"]
  end
  subgraph n247["telemetry.py"]
    n80["TelemetryRecorder"]
  end
  subgraph n248["viz/terrain.py"]
    n238["Terrain"]
  end
  n223 ==> n221
  n223 ==> n222
  n223 ==> n228
  n223 ==> n232
  n223 ==> n233
  n225 ==> n238
  n84 ==> n155
  n84 ==> n80
  n84 ==> n223
  n84 ==> n220
  n233 ==> n232
  n233 ==> n231
  n221 --> n234
  n223 --> n57
  n223 --> n155
  n223 --> n76
  n223 --> n111
  n223 --> n80
  n223 --> n220
  n223 --> n83
  n223 --> n219
  n223 --> n225
  n223 --> n227
  n223 --> n226
  n223 --> n230
  n223 --> n229
  n223 --> n238
  n222 --> n234
  n225 --> n229
  n84 --> n156
  n84 --> n224
  n228 --> n230
  n228 --> n229
  n228 --> n237
  n230 --> n234
  n229 --> n236
  n236 --> n235
  n236 --> n234
```

## viz: terrain

```mermaid
flowchart LR
  subgraph n264["terrain.py"]
    n249["Sky"]
    n238["Terrain"]
    n250(["value_noise"])
    n251(["fractal_noise"])
    n252(["smoothstep"])
    n253(["land_height"])
    n254(["haze"])
    n255(["land_colors"])
    n256(["land_grid"])
    n257(["tree_positions"])
    n258(["tree_faces"])
    n259(["tree_shadows"])
    n260(["grass_faces"])
    n261(["ground_image"])
    n262(["leaf_image"])
    n263(["sky_image"])
  end
  n238 ==> n249
  n249 --> n263
  n238 --> n260
  n238 --> n261
  n238 --> n256
  n238 --> n262
  n238 --> n258
  n238 --> n259
  n251 --> n250
  n255 --> n251
  n255 --> n254
  n255 --> n252
  n256 --> n255
  n256 --> n253
  n253 --> n251
  n253 --> n252
  n263 --> n251
  n263 --> n252
  n258 --> n251
  n258 --> n254
  n258 --> n253
  n258 --> n257
  n257 --> n251
  n257 --> n252
  n259 --> n257
```

## web: fleets

```mermaid
flowchart LR
  subgraph n281["app.py"]
    n265["Refused"]
    n266["Job"]
    n85["FleetApp"]
  end
  subgraph n282["flight.py"]
    n267(["flight_area"])
    n268(["describe_flight"])
    n269(["flight_states"])
  end
  subgraph n283["form.py"]
    n86(["default_fleet"])
    n270(["to_text"])
    n271(["from_text"])
    n272(["step_text"])
    n273(["to_form"])
    n274(["to_fleet"])
    n275(["with_drone_count"])
    n276(["choices"])
    n277(["map_data"])
  end
  subgraph n284["server.py"]
    n278["Handler"]
    n279["Server"]
    n280(["make_server"])
    n87(["serve"])
  end
  subgraph n285["fleet/config.py"]
    n164(["fleet_from_dict"])
    n165(["fleet_to_dict"])
    n61(["load_fleet"])
    n166(["save_fleet"])
  end
  subgraph n286["fleet/coordinator.py"]
    n194(["fleet_layout"])
  end
  subgraph n287["fleet/flight_log.py"]
    n63["FlightLog"]
    n64(["default_log_path"])
    n65(["load_flight_log"])
  end
  subgraph n288["fleet/motor_log.py"]
    n67["MotorLog"]
    n68["MotorLogRecorder"]
    n69["PositionRun"]
    n71(["motor_log_path"])
  end
  subgraph n289["fleet/roles.py"]
    n168["Role"]
  end
  subgraph n290["headless.py"]
    n73["FleetRun"]
  end
  subgraph n291["telemetry.py"]
    n81(["fleet_recorders"])
    n82(["write_fleet_csvs"])
  end
  n85 ==> n266
  n85 ==> n265
  n266 ==> n68
  n266 ==> n69
  n266 ==> n73
  n280 ==> n279
  n85 --> n61
  n85 --> n166
  n85 --> n194
  n85 --> n64
  n85 --> n65
  n85 --> n268
  n85 --> n269
  n85 --> n276
  n85 --> n86
  n85 --> n277
  n85 --> n274
  n85 --> n273
  n85 --> n275
  n266 --> n63
  n266 --> n67
  n266 --> n71
  n266 --> n81
  n266 --> n82
  n268 --> n168
  n268 --> n267
  n267 --> n194
  n267 --> n168
  n276 --> n270
  n86 --> n164
  n277 --> n168
  n274 --> n164
  n274 --> n271
  n273 --> n165
  n273 --> n270
  n275 --> n271
  n275 --> n270
  n87 --> n280
```
