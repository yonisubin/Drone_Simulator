# Repo map

## modules

```mermaid
flowchart LR
  subgraph n38["programs"]
    n0["main.py"]
    n1["motors_to_positions.py"]
    n2["plot_flight.py"]
  end
  subgraph n39["dronesim/control"]
    n3["keyboard.py"]
    n4["manual.py"]
    n5["mission.py"]
    n6["tuning.py"]
  end
  subgraph n40["dronesim/firmware"]
    n7["params.py"]
  end
  subgraph n41["dronesim/fleet"]
    n8["avoidance.py"]
    n9["config.py"]
    n10["coordinator.py"]
    n11["flight_log.py"]
    n12["formations.py"]
    n13["motor_log.py"]
    n14["roles.py"]
    n15["simulation.py"]
  end
  subgraph n42["dronesim"]
    n16["headless.py"]
    n17["plotting.py"]
    n18["replay.py"]
    n19["sim.py"]
    n20["telemetry.py"]
  end
  subgraph n43["dronesim/physics"]
    n21["battery.py"]
    n22["drone.py"]
    n23["environment.py"]
    n24["motor.py"]
    n25["payload.py"]
    n26["rigid_body.py"]
    n27["sensors.py"]
    n28["world.py"]
  end
  subgraph n44["dronesim/viz"]
    n29["app.py"]
    n30["drone_model.py"]
    n31["hud.py"]
    n32["terrain.py"]
    n33["transforms.py"]
  end
  subgraph n45["dronesim/web"]
    n34["app.py"]
    n35["flight.py"]
    n36["form.py"]
    n37["server.py"]
  end
  n0 --> n1
  n0 --> n4
  n0 --> n18
  n0 --> n29
  n0 --> n36
  n0 --> n37
  n1 --> n13
  n2 --> n17
  n4 --> n3
  n9 --> n8
  n9 --> n12
  n9 --> n14
  n9 --> n25
  n10 --> n9
  n10 --> n15
  n11 --> n9
  n11 --> n15
  n13 --> n10
  n13 --> n11
  n14 --> n5
  n15 --> n25
  n15 --> n19
  n16 --> n13
  n16 --> n20
  n22 --> n21
  n22 --> n24
  n22 --> n26
  n27 --> n28
  n28 --> n22
  n28 --> n23
  n17 --> n20
  n18 --> n20
  n19 --> n27
  n20 --> n19
  n29 --> n6
  n29 --> n20
  n29 --> n30
  n29 --> n31
  n29 --> n32
  n30 --> n33
  n31 --> n19
  n34 --> n16
  n34 --> n35
  n35 --> n10
  n35 --> n11
  n36 --> n10
  n37 --> n34
```

## programs

```mermaid
flowchart LR
  subgraph n96["main.py"]
    n46(["vec3"])
    n47(["parse_args"])
    n48(["in_browser"])
    n49(["apply_overrides"])
    n50(["demo_simulation"])
    n51(["manual_simulation"])
    n52(["main"])
    n53(["fleet_config"])
    n54(["with_weather"])
    n55(["run_browser_app"])
    n56(["run_fleet"])
    n57(["mission_simulation"])
    n58(["run_mission"])
  end
  subgraph n97["motors_to_positions.py"]
    n59(["compute_positions"])
    n60(["write_position_csv"])
    n61(["main"])
  end
  subgraph n98["plot_flight.py"]
    n62(["main"])
  end
  subgraph n99["control/manual.py"]
    n63["ManualPilot"]
  end
  subgraph n100["control/mission.py"]
    n64["MissionRunner"]
    n65(["load_mission"])
  end
  subgraph n101["firmware/params.py"]
    n66(["firmware_params"])
  end
  subgraph n102["fleet/config.py"]
    n67(["load_fleet"])
  end
  subgraph n103["fleet/coordinator.py"]
    n68(["build_fleet"])
  end
  subgraph n104["fleet/flight_log.py"]
    n69["FlightLog"]
    n70(["default_log_path"])
    n71(["load_flight_log"])
    n72(["states_at"])
  end
  subgraph n105["fleet/motor_log.py"]
    n73["MotorLog"]
    n74["MotorLogRecorder"]
    n75["PositionRun"]
    n76(["load_log"])
    n77(["motor_log_path"])
    n78(["position_log_path"])
  end
  subgraph n106["headless.py"]
    n79["FleetRun"]
    n80(["fly_mission_headless"])
  end
  subgraph n107["physics/rigid_body.py"]
    n81["RigidBodyState"]
  end
  subgraph n108["physics/world.py"]
    n82["PhysicsWorld"]
  end
  subgraph n109["plotting.py"]
    n83(["plot_flight"])
  end
  subgraph n110["replay.py"]
    n84["ReplayPilotUI"]
    n85["ReplaySimulation"]
  end
  subgraph n111["sim.py"]
    n86["Simulation"]
    n87["TimedCommandSequence"]
  end
  subgraph n112["telemetry.py"]
    n88["TelemetryRecorder"]
    n89(["fleet_recorders"])
    n90(["write_fleet_csvs"])
  end
  subgraph n113["viz/app.py"]
    n91["PassivePilotUI"]
    n92(["run_viewer"])
  end
  subgraph n114["web/app.py"]
    n93["FleetApp"]
  end
  subgraph n115["web/form.py"]
    n94(["default_fleet"])
  end
  subgraph n116["web/server.py"]
    n95(["serve"])
  end
  n50 ==> n81
  n50 ==> n82
  n50 ==> n86
  n50 ==> n87
  n52 ==> n84
  n52 ==> n85
  n52 ==> n91
  n51 ==> n63
  n51 ==> n81
  n51 ==> n86
  n57 ==> n64
  n57 ==> n81
  n57 ==> n86
  n55 ==> n93
  n56 ==> n74
  n56 ==> n79
  n58 ==> n88
  n59 ==> n75
  n52 --> n49
  n52 --> n50
  n52 --> n48
  n52 --> n51
  n52 --> n47
  n52 --> n55
  n52 --> n56
  n52 --> n58
  n52 --> n71
  n52 --> n92
  n51 --> n66
  n51 --> n82
  n57 --> n66
  n47 --> n48
  n47 --> n46
  n55 --> n53
  n55 --> n54
  n55 --> n68
  n55 --> n94
  n55 --> n95
  n56 --> n53
  n56 --> n55
  n56 --> n54
  n56 --> n61
  n56 --> n67
  n56 --> n68
  n56 --> n70
  n56 --> n73
  n56 --> n77
  n56 --> n89
  n56 --> n90
  n58 --> n49
  n58 --> n57
  n58 --> n65
  n58 --> n80
  n58 --> n92
  n61 --> n59
  n61 --> n60
  n61 --> n69
  n61 --> n72
  n61 --> n76
  n61 --> n78
  n60 --> n72
  n62 --> n83
```

## simulation loop

```mermaid
flowchart LR
  subgraph n127["headless.py"]
    n117["HeadlessResult"]
    n79["FleetRun"]
    n80(["fly_mission_headless"])
    n118(["fly_fleet_headless"])
  end
  subgraph n128["plotting.py"]
    n119(["step_boundaries"])
    n83(["plot_flight"])
  end
  subgraph n129["replay.py"]
    n85["ReplaySimulation"]
    n84["ReplayPilotUI"]
  end
  subgraph n130["sim.py"]
    n120["CommandSource"]
    n87["TimedCommandSequence"]
    n121["FixedStepLoop"]
    n86["Simulation"]
  end
  subgraph n131["telemetry.py"]
    n88["TelemetryRecorder"]
    n89(["fleet_recorders"])
    n90(["write_fleet_csvs"])
    n122(["load_telemetry"])
  end
  subgraph n132["control/keyboard.py"]
    n123["RawKeyboardControl"]
  end
  subgraph n133["control/manual.py"]
    n63["ManualPilot"]
  end
  subgraph n134["control/mission.py"]
    n64["MissionRunner"]
  end
  subgraph n135["fleet/coordinator.py"]
    n124["Coordinator"]
  end
  subgraph n136["fleet/motor_log.py"]
    n74["MotorLogRecorder"]
    n125["_RecordedPower"]
  end
  subgraph n137["physics/rigid_body.py"]
    n81["RigidBodyState"]
  end
  subgraph n138["physics/sensors.py"]
    n126["SensorSuite"]
  end
  subgraph n139["physics/world.py"]
    n82["PhysicsWorld"]
  end
  n85 -.-> n86
  n86 -.-> n121
  n79 ==> n117
  n118 ==> n79
  n80 ==> n117
  n85 ==> n81
  n85 ==> n87
  n86 ==> n81
  n86 ==> n126
  n86 ==> n82
  n89 ==> n88
  n79 --> n124
  n79 --> n74
  n79 --> n121
  n79 --> n88
  n80 --> n121
  n80 --> n88
  n83 --> n119
  n83 --> n122
  n84 --> n85
  n85 --> n82
  n85 --> n122
  n86 --> n123
  n86 --> n63
  n86 --> n64
  n86 --> n125
  n86 --> n120
  n86 --> n87
```

## physics

```mermaid
flowchart LR
  subgraph n154["battery.py"]
    n140["Battery"]
  end
  subgraph n155["drone.py"]
    n141["DronePhysics"]
  end
  subgraph n156["environment.py"]
    n142["Wind"]
    n143["Environment"]
    n144(["isa_temperature"])
    n145(["isa_pressure"])
    n146(["isa_density"])
  end
  subgraph n157["motor.py"]
    n147["MotorArray"]
  end
  subgraph n158["payload.py"]
    n148["Marker"]
    n149["MovingMarker"]
    n150(["footprint_radius"])
    n151(["visible_markers"])
    n152(["link_matrix"])
  end
  subgraph n159["rigid_body.py"]
    n81["RigidBodyState"]
    n153["RigidBody"]
  end
  subgraph n160["sensors.py"]
    n126["SensorSuite"]
  end
  subgraph n161["world.py"]
    n82["PhysicsWorld"]
  end
  n141 ==> n140
  n141 ==> n147
  n141 ==> n153
  n143 ==> n142
  n153 ==> n81
  n82 ==> n141
  n82 ==> n143
  n143 --> n146
  n146 --> n145
  n146 --> n144
  n145 --> n144
  n149 --> n148
  n151 --> n148
  n151 --> n149
  n151 --> n150
  n126 --> n143
  n82 --> n142
  n82 --> n147
```

## firmware

```mermaid
flowchart LR
  subgraph n164["params.py"]
    n162["AirframeParams"]
    n163["FirmwareParams"]
    n66(["firmware_params"])
  end
  n66 ==> n162
  n66 ==> n163
```

## control

```mermaid
flowchart LR
  subgraph n187["keyboard.py"]
    n165["RawKeymap"]
    n123["RawKeyboardControl"]
  end
  subgraph n188["manual.py"]
    n166["StickKeymap"]
    n167["StickRates"]
    n63["ManualPilot"]
  end
  subgraph n189["mission.py"]
    n168["Step"]
    n169["Arm"]
    n170["Disarm"]
    n171["Takeoff"]
    n172["Hover"]
    n173["Goto"]
    n174["Yaw"]
    n175["Circle"]
    n176["Flip"]
    n177["Motors"]
    n178["Land"]
    n179["Mission"]
    n180["MissionBuilder"]
    n181["StepRecord"]
    n64["MissionRunner"]
    n182(["make_step"])
    n183(["mission_from_dict"])
    n65(["load_mission"])
  end
  subgraph n190["tuning.py"]
    n184["Param"]
    n185["TuningPanel"]
    n186(["build_tuning_params"])
  end
  subgraph n191["physics/world.py"]
    n82["PhysicsWorld"]
  end
  n169 -.-> n168
  n175 -.-> n168
  n170 -.-> n168
  n176 -.-> n168
  n173 -.-> n168
  n172 -.-> n168
  n178 -.-> n168
  n177 -.-> n168
  n171 -.-> n168
  n174 -.-> n168
  n123 ==> n165
  n63 ==> n123
  n63 ==> n166
  n63 ==> n167
  n180 ==> n173
  n180 ==> n172
  n180 ==> n178
  n180 ==> n171
  n180 ==> n174
  n64 ==> n181
  n65 ==> n179
  n65 ==> n180
  n182 ==> n175
  n182 ==> n176
  n182 ==> n173
  n182 ==> n172
  n182 ==> n178
  n182 ==> n177
  n182 ==> n171
  n182 ==> n174
  n183 ==> n179
  n186 ==> n184
  n123 --> n82
  n176 --> n64
  n64 --> n168
  n65 --> n183
  n183 --> n182
  n185 --> n184
```

## fleet: files and roles

```mermaid
flowchart LR
  subgraph n213["config.py"]
    n192["FormationConfig"]
    n193["DroneSpec"]
    n194["FleetConfig"]
    n195(["fleet_from_dict"])
    n196(["fleet_to_dict"])
    n67(["load_fleet"])
    n197(["save_fleet"])
  end
  subgraph n214["roles.py"]
    n198["RoleContext"]
    n199["Role"]
    n200["_Leg"]
    n201["Survey"]
    n202["Search"]
    n203["_Sighted"]
    n204["Track"]
    n205["_Follow"]
    n206["Patrol"]
    n207["_HoldUntil"]
    n208["Relay"]
    n209["_Begin"]
    n210["WaitClear"]
    n211["Script"]
    n212(["make_role"])
  end
  subgraph n215["control/mission.py"]
    n175["Circle"]
    n176["Flip"]
    n173["Goto"]
    n172["Hover"]
    n168["Step"]
    n174["Yaw"]
  end
  subgraph n216["physics/payload.py"]
    n150(["footprint_radius"])
  end
  n206 -.-> n199
  n208 -.-> n199
  n211 -.-> n199
  n202 -.-> n199
  n201 -.-> n199
  n204 -.-> n202
  n210 -.-> n168
  n209 -.-> n168
  n205 -.-> n168
  n207 -.-> n168
  n200 -.-> n173
  n194 ==> n198
  n195 ==> n194
  n195 ==> n192
  n208 ==> n207
  n199 ==> n200
  n211 ==> n175
  n211 ==> n176
  n211 ==> n173
  n211 ==> n172
  n211 ==> n174
  n211 ==> n210
  n211 ==> n209
  n204 ==> n205
  n204 ==> n203
  n212 ==> n199
  n194 --> n199
  n194 --> n150
  n67 --> n195
  n197 --> n196
  n211 --> n206
  n211 --> n208
  n211 --> n198
  n211 --> n202
  n211 --> n201
  n211 --> n212
  n204 --> n199
  n205 --> n203
  n200 --> n204
```

## fleet: coordinator

```mermaid
flowchart LR
  subgraph n229["avoidance.py"]
    n217["Beacons"]
  end
  subgraph n230["coordinator.py"]
    n218["SpeedProfile"]
    n219["Phase"]
    n220["Sync"]
    n221["FormationMove"]
    n222["FleetRunner"]
    n223["Handover"]
    n224["Layout"]
    n124["Coordinator"]
    n225(["fleet_layout"])
    n68(["build_fleet"])
  end
  subgraph n231["formations.py"]
    n226(["slot_offsets"])
    n227(["assign_slots"])
  end
  subgraph n232["control/mission.py"]
    n169["Arm"]
    n170["Disarm"]
    n173["Goto"]
    n178["Land"]
    n179["Mission"]
    n64["MissionRunner"]
    n168["Step"]
    n171["Takeoff"]
  end
  subgraph n233["firmware/params.py"]
    n66(["firmware_params"])
  end
  subgraph n234["fleet/config.py"]
    n194["FleetConfig"]
  end
  subgraph n235["fleet/roles.py"]
    n199["Role"]
    n210["WaitClear"]
  end
  subgraph n236["fleet/simulation.py"]
    n228["FleetSimulation"]
  end
  subgraph n237["physics/payload.py"]
    n150(["footprint_radius"])
  end
  n222 -.-> n64
  n221 -.-> n168
  n219 -.-> n168
  n220 -.-> n168
  n124 ==> n169
  n124 ==> n170
  n124 ==> n173
  n124 ==> n178
  n124 ==> n179
  n124 ==> n171
  n124 ==> n217
  n124 ==> n222
  n124 ==> n221
  n124 ==> n223
  n124 ==> n219
  n124 ==> n220
  n124 ==> n210
  n221 ==> n218
  n68 ==> n124
  n68 ==> n228
  n225 ==> n224
  n124 --> n168
  n124 --> n66
  n124 --> n194
  n124 --> n225
  n124 --> n199
  n124 --> n150
  n222 --> n168
  n222 --> n217
  n222 --> n124
  n221 --> n124
  n219 --> n124
  n220 --> n124
  n225 --> n227
  n225 --> n226
```

## fleet: simulation and logs

```mermaid
flowchart LR
  subgraph n243["flight_log.py"]
    n69["FlightLog"]
    n238(["write_npz"])
    n239(["read_npz"])
    n70(["default_log_path"])
    n71(["load_flight_log"])
    n240(["sample_states"])
    n72(["states_at"])
  end
  subgraph n244["motor_log.py"]
    n73["MotorLog"]
    n74["MotorLogRecorder"]
    n125["_RecordedPower"]
    n75["PositionRun"]
    n77(["motor_log_path"])
    n78(["position_log_path"])
    n76(["load_log"])
  end
  subgraph n245["simulation.py"]
    n241["FleetObservation"]
    n242["FleetListener"]
    n228["FleetSimulation"]
  end
  subgraph n246["fleet/config.py"]
    n195(["fleet_from_dict"])
    n196(["fleet_to_dict"])
  end
  subgraph n247["fleet/coordinator.py"]
    n124["Coordinator"]
  end
  subgraph n248["physics/payload.py"]
    n149["MovingMarker"]
    n152(["link_matrix"])
    n151(["visible_markers"])
  end
  subgraph n249["physics/rigid_body.py"]
    n81["RigidBodyState"]
  end
  subgraph n250["sim.py"]
    n121["FixedStepLoop"]
    n86["Simulation"]
  end
  n228 -.-> n121
  n71 ==> n69
  n74 ==> n73
  n75 ==> n69
  n75 ==> n125
  n75 ==> n228
  n76 ==> n73
  n228 ==> n241
  n228 ==> n149
  n228 ==> n81
  n228 ==> n86
  n69 --> n196
  n69 --> n238
  n71 --> n195
  n71 --> n239
  n73 --> n196
  n73 --> n238
  n74 --> n124
  n75 --> n240
  n76 --> n195
  n76 --> n71
  n76 --> n239
  n228 --> n124
  n228 --> n74
  n228 --> n242
  n228 --> n152
  n228 --> n151
```

## viz: one drone

```mermaid
flowchart LR
  subgraph n271["app.py"]
    n251["PilotUI"]
    n91["PassivePilotUI"]
    n252["KeyScript"]
    n253["CameraRig"]
    n254["LineEntity"]
    n255["DroneViewer"]
    n256(["open_window"])
    n257(["build_scene"])
    n258(["handle_clock_key"])
    n259(["finish_auto_exit"])
    n92(["run_viewer"])
  end
  subgraph n272["drone_model.py"]
    n260["DroneModel"]
    n261(["set_local_transform"])
    n262(["disc_mesh"])
  end
  subgraph n273["hud.py"]
    n263["MotorBars"]
    n264["Backdrop"]
    n265["Hud"]
  end
  subgraph n274["transforms.py"]
    n266(["to_ursina"])
    n267(["rotation_to_ursina"])
    n268(["panda_matrix_rows"])
    n269(["rot_z"])
  end
  subgraph n275["control/manual.py"]
    n63["ManualPilot"]
  end
  subgraph n276["control/tuning.py"]
    n185["TuningPanel"]
    n186(["build_tuning_params"])
  end
  subgraph n277["physics/environment.py"]
    n143["Environment"]
  end
  subgraph n278["physics/world.py"]
    n82["PhysicsWorld"]
  end
  subgraph n279["replay.py"]
    n84["ReplayPilotUI"]
  end
  subgraph n280["sim.py"]
    n121["FixedStepLoop"]
  end
  subgraph n281["telemetry.py"]
    n88["TelemetryRecorder"]
  end
  subgraph n282["viz/terrain.py"]
    n270["Terrain"]
  end
  n255 ==> n253
  n255 ==> n254
  n255 ==> n260
  n255 ==> n264
  n255 ==> n265
  n257 ==> n270
  n92 ==> n185
  n92 ==> n88
  n92 ==> n255
  n92 ==> n252
  n265 ==> n264
  n265 ==> n263
  n253 --> n266
  n255 --> n63
  n255 --> n185
  n255 --> n84
  n255 --> n121
  n255 --> n88
  n255 --> n252
  n255 --> n91
  n255 --> n251
  n255 --> n257
  n255 --> n259
  n255 --> n258
  n255 --> n262
  n255 --> n261
  n255 --> n270
  n254 --> n266
  n257 --> n261
  n92 --> n186
  n92 --> n256
  n260 --> n262
  n260 --> n261
  n260 --> n269
  n262 --> n266
  n261 --> n268
  n265 --> n143
  n265 --> n82
  n268 --> n267
  n268 --> n266
```

## viz: terrain

```mermaid
flowchart LR
  subgraph n298["terrain.py"]
    n283["Sky"]
    n270["Terrain"]
    n284(["value_noise"])
    n285(["fractal_noise"])
    n286(["smoothstep"])
    n287(["land_height"])
    n288(["haze"])
    n289(["land_colors"])
    n290(["land_grid"])
    n291(["tree_positions"])
    n292(["tree_faces"])
    n293(["tree_shadows"])
    n294(["grass_faces"])
    n295(["ground_image"])
    n296(["leaf_image"])
    n297(["sky_image"])
  end
  n270 ==> n283
  n283 --> n297
  n270 --> n294
  n270 --> n295
  n270 --> n290
  n270 --> n296
  n270 --> n292
  n270 --> n293
  n285 --> n284
  n289 --> n285
  n289 --> n288
  n289 --> n286
  n290 --> n289
  n290 --> n287
  n287 --> n285
  n287 --> n286
  n297 --> n285
  n297 --> n286
  n292 --> n285
  n292 --> n288
  n292 --> n287
  n292 --> n291
  n291 --> n285
  n291 --> n286
  n293 --> n291
```

## web: fleets

```mermaid
flowchart LR
  subgraph n315["app.py"]
    n299["Refused"]
    n300["Job"]
    n93["FleetApp"]
  end
  subgraph n316["flight.py"]
    n301(["flight_area"])
    n302(["describe_flight"])
    n303(["flight_states"])
  end
  subgraph n317["form.py"]
    n94(["default_fleet"])
    n304(["to_text"])
    n305(["from_text"])
    n306(["step_text"])
    n307(["to_form"])
    n308(["to_fleet"])
    n309(["with_drone_count"])
    n310(["choices"])
    n311(["map_data"])
  end
  subgraph n318["server.py"]
    n312["Handler"]
    n313["Server"]
    n314(["make_server"])
    n95(["serve"])
  end
  subgraph n319["fleet/config.py"]
    n195(["fleet_from_dict"])
    n196(["fleet_to_dict"])
    n67(["load_fleet"])
    n197(["save_fleet"])
  end
  subgraph n320["fleet/coordinator.py"]
    n225(["fleet_layout"])
  end
  subgraph n321["fleet/flight_log.py"]
    n69["FlightLog"]
    n70(["default_log_path"])
    n71(["load_flight_log"])
  end
  subgraph n322["fleet/motor_log.py"]
    n73["MotorLog"]
    n74["MotorLogRecorder"]
    n75["PositionRun"]
    n77(["motor_log_path"])
  end
  subgraph n323["fleet/roles.py"]
    n199["Role"]
  end
  subgraph n324["headless.py"]
    n79["FleetRun"]
  end
  subgraph n325["telemetry.py"]
    n89(["fleet_recorders"])
    n90(["write_fleet_csvs"])
  end
  n93 ==> n300
  n93 ==> n299
  n300 ==> n74
  n300 ==> n75
  n300 ==> n79
  n314 ==> n313
  n93 --> n67
  n93 --> n197
  n93 --> n225
  n93 --> n70
  n93 --> n71
  n93 --> n302
  n93 --> n303
  n93 --> n310
  n93 --> n94
  n93 --> n311
  n93 --> n308
  n93 --> n307
  n93 --> n309
  n300 --> n69
  n300 --> n73
  n300 --> n77
  n300 --> n89
  n300 --> n90
  n302 --> n199
  n302 --> n301
  n301 --> n225
  n301 --> n199
  n310 --> n304
  n94 --> n195
  n311 --> n199
  n308 --> n195
  n308 --> n305
  n307 --> n196
  n307 --> n304
  n309 --> n305
  n309 --> n304
  n95 --> n314
```
