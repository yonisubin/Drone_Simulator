# Repo map

## modules

```mermaid
flowchart TB
  subgraph n41["programs"]
    n0["main.py"]
    n1["motors_to_positions.py"]
    n2["plot_flight.py"]
  end
  subgraph n42["dronesim/control"]
    n3["fleet_setup.py"]
    n4["keyboard.py"]
    n5["manual.py"]
    n6["mission.py"]
    n7["tuning.py"]
  end
  subgraph n43["dronesim/firmware"]
    n8["estimator.py"]
    n9["flight_controller.py"]
    n10["mixer.py"]
    n11["params.py"]
    n12["pid.py"]
  end
  subgraph n44["dronesim/fleet"]
    n13["avoidance.py"]
    n14["config.py"]
    n15["coordinator.py"]
    n16["flight_log.py"]
    n17["formations.py"]
    n18["motor_log.py"]
    n19["roles.py"]
    n20["simulation.py"]
  end
  subgraph n45["dronesim"]
    n21["headless.py"]
    n22["plotting.py"]
    n23["replay.py"]
    n24["sim.py"]
    n25["telemetry.py"]
  end
  subgraph n46["dronesim/physics"]
    n26["battery.py"]
    n27["drone.py"]
    n28["environment.py"]
    n29["motor.py"]
    n30["payload.py"]
    n31["rigid_body.py"]
    n32["sensors.py"]
    n33["world.py"]
  end
  subgraph n47["dronesim/viz"]
    n34["app.py"]
    n35["drone_model.py"]
    n36["fleet_app.py"]
    n37["hud.py"]
    n38["setup_screen.py"]
    n39["terrain.py"]
    n40["transforms.py"]
  end
  n0 --> n1
  n0 --> n5
  n0 --> n23
  n0 --> n36
  n1 --> n18
  n2 --> n22
  n3 --> n15
  n5 --> n4
  n5 --> n9
  n6 --> n9
  n9 --> n8
  n9 --> n10
  n9 --> n12
  n10 --> n11
  n14 --> n13
  n14 --> n17
  n14 --> n19
  n14 --> n30
  n15 --> n14
  n15 --> n20
  n16 --> n14
  n16 --> n20
  n18 --> n15
  n18 --> n16
  n19 --> n6
  n20 --> n30
  n20 --> n24
  n21 --> n18
  n21 --> n25
  n27 --> n26
  n27 --> n29
  n27 --> n31
  n32 --> n33
  n33 --> n27
  n33 --> n28
  n22 --> n25
  n23 --> n25
  n24 --> n32
  n25 --> n24
  n34 --> n7
  n34 --> n25
  n34 --> n35
  n34 --> n37
  n34 --> n39
  n35 --> n40
  n36 --> n21
  n36 --> n34
  n36 --> n38
  n37 --> n24
  n38 --> n3
```

## programs

```mermaid
flowchart LR
  subgraph n96["main.py"]
    n48(["vec3"])
    n49(["parse_args"])
    n50(["apply_overrides"])
    n51(["demo_simulation"])
    n52(["manual_simulation"])
    n53(["main"])
    n54(["run_fleet"])
    n55(["mission_simulation"])
    n56(["run_mission"])
  end
  subgraph n97["motors_to_positions.py"]
    n57(["compute_positions"])
    n58(["write_position_csv"])
    n59(["main"])
  end
  subgraph n98["plot_flight.py"]
    n60(["main"])
  end
  subgraph n99["control/fleet_setup.py"]
    n61(["default_fleet"])
  end
  subgraph n100["control/manual.py"]
    n62["ManualPilot"]
  end
  subgraph n101["control/mission.py"]
    n63["MissionRunner"]
    n64(["load_mission"])
  end
  subgraph n102["firmware/flight_controller.py"]
    n65["FlightController"]
  end
  subgraph n103["firmware/params.py"]
    n66(["firmware_params"])
  end
  subgraph n104["fleet/config.py"]
    n67(["fleet_from_dict"])
    n68(["load_fleet"])
  end
  subgraph n105["fleet/coordinator.py"]
    n69(["build_fleet"])
  end
  subgraph n106["fleet/flight_log.py"]
    n70["FlightLog"]
    n71(["default_log_path"])
    n72(["load_flight_log"])
    n73(["states_at"])
  end
  subgraph n107["fleet/motor_log.py"]
    n74["MotorLog"]
    n75["MotorLogRecorder"]
    n76["PositionRun"]
    n77(["load_log"])
    n78(["motor_log_path"])
    n79(["position_log_path"])
  end
  subgraph n108["headless.py"]
    n80["FleetRun"]
    n81(["fly_mission_headless"])
  end
  subgraph n109["physics/rigid_body.py"]
    n82["RigidBodyState"]
  end
  subgraph n110["physics/world.py"]
    n83["PhysicsWorld"]
  end
  subgraph n111["plotting.py"]
    n84(["plot_flight"])
  end
  subgraph n112["replay.py"]
    n85["ReplayPilotUI"]
    n86["ReplaySimulation"]
  end
  subgraph n113["sim.py"]
    n87["Simulation"]
    n88["TimedCommandSequence"]
  end
  subgraph n114["telemetry.py"]
    n89["TelemetryRecorder"]
    n90(["fleet_recorders"])
    n91(["write_fleet_csvs"])
  end
  subgraph n115["viz/app.py"]
    n92["PassivePilotUI"]
    n93(["run_viewer"])
  end
  subgraph n116["viz/fleet_app.py"]
    n94(["run_fleet_replay"])
    n95(["run_fleet_viewer"])
  end
  n51 ==> n82
  n51 ==> n83
  n51 ==> n87
  n51 ==> n88
  n53 ==> n85
  n53 ==> n86
  n53 ==> n92
  n52 ==> n62
  n52 ==> n65
  n52 ==> n82
  n52 ==> n87
  n55 ==> n63
  n55 ==> n65
  n55 ==> n82
  n55 ==> n87
  n54 ==> n75
  n54 ==> n80
  n56 ==> n89
  n57 ==> n76
  n53 --> n50
  n53 --> n51
  n53 --> n52
  n53 --> n49
  n53 --> n54
  n53 --> n56
  n53 --> n72
  n53 --> n93
  n53 --> n94
  n52 --> n66
  n52 --> n83
  n55 --> n66
  n49 --> n48
  n54 --> n50
  n54 --> n59
  n54 --> n61
  n54 --> n67
  n54 --> n68
  n54 --> n69
  n54 --> n71
  n54 --> n74
  n54 --> n78
  n54 --> n90
  n54 --> n91
  n54 --> n95
  n56 --> n50
  n56 --> n55
  n56 --> n64
  n56 --> n81
  n56 --> n93
  n59 --> n57
  n59 --> n58
  n59 --> n70
  n59 --> n73
  n59 --> n77
  n59 --> n79
  n58 --> n73
  n60 --> n84
```

## simulation loop

```mermaid
flowchart LR
  subgraph n127["headless.py"]
    n117["HeadlessResult"]
    n80["FleetRun"]
    n81(["fly_mission_headless"])
    n118(["fly_fleet_headless"])
  end
  subgraph n128["plotting.py"]
    n119(["step_boundaries"])
    n84(["plot_flight"])
  end
  subgraph n129["replay.py"]
    n86["ReplaySimulation"]
    n85["ReplayPilotUI"]
  end
  subgraph n130["sim.py"]
    n120["CommandSource"]
    n88["TimedCommandSequence"]
    n121["FixedStepLoop"]
    n87["Simulation"]
  end
  subgraph n131["telemetry.py"]
    n89["TelemetryRecorder"]
    n90(["fleet_recorders"])
    n91(["write_fleet_csvs"])
    n122(["load_telemetry"])
  end
  subgraph n132["control/keyboard.py"]
    n123["RawKeyboardControl"]
  end
  subgraph n133["control/manual.py"]
    n62["ManualPilot"]
  end
  subgraph n134["control/mission.py"]
    n63["MissionRunner"]
  end
  subgraph n135["fleet/coordinator.py"]
    n124["Coordinator"]
  end
  subgraph n136["fleet/motor_log.py"]
    n75["MotorLogRecorder"]
    n125["_RecordedPower"]
  end
  subgraph n137["physics/rigid_body.py"]
    n82["RigidBodyState"]
  end
  subgraph n138["physics/sensors.py"]
    n126["SensorSuite"]
  end
  subgraph n139["physics/world.py"]
    n83["PhysicsWorld"]
  end
  n86 -.-> n87
  n87 -.-> n121
  n80 ==> n117
  n118 ==> n80
  n81 ==> n117
  n86 ==> n82
  n86 ==> n88
  n87 ==> n82
  n87 ==> n126
  n87 ==> n83
  n90 ==> n89
  n80 --> n124
  n80 --> n75
  n80 --> n121
  n80 --> n89
  n81 --> n121
  n81 --> n89
  n84 --> n119
  n84 --> n122
  n85 --> n86
  n86 --> n83
  n86 --> n122
  n87 --> n123
  n87 --> n62
  n87 --> n63
  n87 --> n125
  n87 --> n120
  n87 --> n88
```

## physics

```mermaid
flowchart TB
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
    n82["RigidBodyState"]
    n153["RigidBody"]
  end
  subgraph n160["sensors.py"]
    n126["SensorSuite"]
  end
  subgraph n161["world.py"]
    n83["PhysicsWorld"]
  end
  n141 ==> n140
  n141 ==> n147
  n141 ==> n153
  n143 ==> n142
  n153 ==> n82
  n83 ==> n141
  n83 ==> n143
  n143 --> n146
  n146 --> n145
  n146 --> n144
  n145 --> n144
  n149 --> n148
  n151 --> n148
  n151 --> n149
  n151 --> n150
  n126 --> n143
  n83 --> n142
  n83 --> n147
```

## firmware

```mermaid
flowchart LR
  subgraph n171["estimator.py"]
    n162["RunningMean"]
    n163["AxisKalman"]
    n164["Estimate"]
    n165["Estimator"]
  end
  subgraph n172["flight_controller.py"]
    n166["Setpoint"]
    n65["FlightController"]
  end
  subgraph n173["mixer.py"]
    n167["Mixer"]
  end
  subgraph n174["params.py"]
    n168["AirframeParams"]
    n169["FirmwareParams"]
    n66(["firmware_params"])
  end
  subgraph n175["pid.py"]
    n170["Pid"]
  end
  n165 ==> n163
  n165 ==> n164
  n165 ==> n162
  n65 ==> n165
  n65 ==> n166
  n65 ==> n167
  n65 ==> n170
  n66 ==> n168
  n66 ==> n169
  n65 --> n168
```

## control

```mermaid
flowchart LR
  subgraph n206["fleet_setup.py"]
    n176["Row"]
    n177["SetupForm"]
    n61(["default_fleet"])
    n178(["to_text"])
    n179(["from_text"])
  end
  subgraph n207["keyboard.py"]
    n180["RawKeymap"]
    n123["RawKeyboardControl"]
  end
  subgraph n208["manual.py"]
    n181["StickKeymap"]
    n182["StickRates"]
    n62["ManualPilot"]
  end
  subgraph n209["mission.py"]
    n183["Step"]
    n184["Arm"]
    n185["Disarm"]
    n186["Takeoff"]
    n187["Hover"]
    n188["Goto"]
    n189["Yaw"]
    n190["Circle"]
    n191["Flip"]
    n192["Motors"]
    n193["Land"]
    n194["Mission"]
    n195["MissionBuilder"]
    n196["StepRecord"]
    n63["MissionRunner"]
    n197(["make_step"])
    n198(["mission_from_dict"])
    n64(["load_mission"])
  end
  subgraph n210["tuning.py"]
    n199["Param"]
    n200["TuningPanel"]
    n201(["build_tuning_params"])
  end
  subgraph n211["firmware/estimator.py"]
    n165["Estimator"]
  end
  subgraph n212["firmware/flight_controller.py"]
    n65["FlightController"]
    n166["Setpoint"]
  end
  subgraph n213["fleet/config.py"]
    n67(["fleet_from_dict"])
    n202(["fleet_to_dict"])
    n68(["load_fleet"])
    n203(["save_fleet"])
  end
  subgraph n214["fleet/coordinator.py"]
    n204(["fleet_layout"])
  end
  subgraph n215["fleet/roles.py"]
    n205["Role"]
  end
  subgraph n216["physics/world.py"]
    n83["PhysicsWorld"]
  end
  n184 -.-> n183
  n190 -.-> n183
  n185 -.-> n183
  n191 -.-> n183
  n188 -.-> n183
  n187 -.-> n183
  n193 -.-> n183
  n192 -.-> n183
  n186 -.-> n183
  n189 -.-> n183
  n177 ==> n176
  n123 ==> n180
  n62 ==> n123
  n62 ==> n181
  n62 ==> n182
  n62 ==> n166
  n190 ==> n166
  n191 ==> n166
  n195 ==> n188
  n195 ==> n187
  n195 ==> n193
  n195 ==> n186
  n195 ==> n189
  n63 ==> n196
  n64 ==> n194
  n64 ==> n195
  n197 ==> n190
  n197 ==> n191
  n197 ==> n188
  n197 ==> n187
  n197 ==> n193
  n197 ==> n192
  n197 ==> n186
  n197 ==> n189
  n198 ==> n194
  n201 ==> n199
  n177 --> n61
  n177 --> n179
  n177 --> n178
  n177 --> n67
  n177 --> n202
  n177 --> n68
  n177 --> n203
  n177 --> n204
  n177 --> n205
  n61 --> n67
  n61 --> n202
  n123 --> n83
  n62 --> n65
  n184 --> n165
  n184 --> n65
  n185 --> n65
  n191 --> n63
  n191 --> n65
  n63 --> n183
  n63 --> n65
  n192 --> n65
  n64 --> n198
  n198 --> n197
  n200 --> n199
```

## fleet: files and roles

```mermaid
flowchart TB
  subgraph n234["config.py"]
    n217["FormationConfig"]
    n218["DroneSpec"]
    n219["FleetConfig"]
    n67(["fleet_from_dict"])
    n202(["fleet_to_dict"])
    n68(["load_fleet"])
    n203(["save_fleet"])
  end
  subgraph n235["roles.py"]
    n220["RoleContext"]
    n205["Role"]
    n221["_Leg"]
    n222["Survey"]
    n223["Search"]
    n224["_Sighted"]
    n225["Track"]
    n226["_Follow"]
    n227["Patrol"]
    n228["_HoldUntil"]
    n229["Relay"]
    n230["_Begin"]
    n231["WaitClear"]
    n232["Script"]
    n233(["make_role"])
  end
  subgraph n236["control/mission.py"]
    n190["Circle"]
    n191["Flip"]
    n188["Goto"]
    n187["Hover"]
    n183["Step"]
    n189["Yaw"]
  end
  subgraph n237["firmware/flight_controller.py"]
    n166["Setpoint"]
  end
  subgraph n238["physics/payload.py"]
    n150(["footprint_radius"])
  end
  n227 -.-> n205
  n229 -.-> n205
  n232 -.-> n205
  n223 -.-> n205
  n222 -.-> n205
  n225 -.-> n223
  n231 -.-> n183
  n230 -.-> n183
  n226 -.-> n183
  n228 -.-> n183
  n221 -.-> n188
  n219 ==> n220
  n67 ==> n219
  n67 ==> n217
  n229 ==> n228
  n205 ==> n221
  n232 ==> n190
  n232 ==> n191
  n232 ==> n188
  n232 ==> n187
  n232 ==> n189
  n232 ==> n231
  n232 ==> n230
  n225 ==> n226
  n225 ==> n224
  n226 ==> n166
  n233 ==> n205
  n219 --> n205
  n219 --> n150
  n68 --> n67
  n203 --> n202
  n232 --> n220
  n232 --> n223
  n232 --> n222
  n232 --> n233
  n225 --> n205
  n226 --> n224
  n221 --> n225
```

## fleet: coordinator

```mermaid
flowchart LR
  subgraph n255["avoidance.py"]
    n239["Rank"]
    n240["Beacons"]
    n241(["share_of_detour"])
    n242(["orca_plane"])
    n243(["nearest_allowed"])
    n244(["safe_velocity"])
  end
  subgraph n256["coordinator.py"]
    n245["SpeedProfile"]
    n246["Phase"]
    n247["Sync"]
    n248["FormationMove"]
    n249["FleetRunner"]
    n250["Handover"]
    n251["Layout"]
    n124["Coordinator"]
    n204(["fleet_layout"])
    n69(["build_fleet"])
  end
  subgraph n257["formations.py"]
    n252(["slot_offsets"])
    n253(["assign_slots"])
  end
  subgraph n258["control/mission.py"]
    n184["Arm"]
    n185["Disarm"]
    n188["Goto"]
    n193["Land"]
    n194["Mission"]
    n63["MissionRunner"]
    n183["Step"]
    n186["Takeoff"]
  end
  subgraph n259["firmware/flight_controller.py"]
    n65["FlightController"]
    n166["Setpoint"]
  end
  subgraph n260["firmware/params.py"]
    n66(["firmware_params"])
  end
  subgraph n261["fleet/config.py"]
    n219["FleetConfig"]
  end
  subgraph n262["fleet/roles.py"]
    n205["Role"]
    n231["WaitClear"]
  end
  subgraph n263["fleet/simulation.py"]
    n254["FleetSimulation"]
  end
  subgraph n264["physics/payload.py"]
    n150(["footprint_radius"])
  end
  n249 -.-> n63
  n248 -.-> n183
  n246 -.-> n183
  n247 -.-> n183
  n124 ==> n184
  n124 ==> n185
  n124 ==> n188
  n124 ==> n193
  n124 ==> n194
  n124 ==> n186
  n124 ==> n65
  n124 ==> n240
  n124 ==> n249
  n124 ==> n248
  n124 ==> n250
  n124 ==> n246
  n124 ==> n247
  n124 ==> n231
  n249 ==> n166
  n248 ==> n166
  n248 ==> n245
  n69 ==> n124
  n69 ==> n254
  n204 ==> n251
  n244 --> n243
  n244 --> n242
  n244 --> n241
  n124 --> n183
  n124 --> n66
  n124 --> n219
  n124 --> n204
  n124 --> n205
  n124 --> n150
  n249 --> n183
  n249 --> n65
  n249 --> n240
  n249 --> n244
  n249 --> n124
  n248 --> n124
  n246 --> n124
  n247 --> n124
  n204 --> n253
  n204 --> n252
```

## fleet: simulation and logs

```mermaid
flowchart LR
  subgraph n274["flight_log.py"]
    n70["FlightLog"]
    n265["_ReplayDrone"]
    n266["FleetReplay"]
    n267["ReplayCoordinator"]
    n268(["write_npz"])
    n269(["read_npz"])
    n71(["default_log_path"])
    n72(["load_flight_log"])
    n270(["sample_states"])
    n271(["targets_at"])
    n73(["states_at"])
  end
  subgraph n275["motor_log.py"]
    n74["MotorLog"]
    n75["MotorLogRecorder"]
    n125["_RecordedPower"]
    n76["PositionRun"]
    n78(["motor_log_path"])
    n79(["position_log_path"])
    n77(["load_log"])
  end
  subgraph n276["simulation.py"]
    n272["FleetObservation"]
    n273["FleetListener"]
    n254["FleetSimulation"]
  end
  subgraph n277["fleet/config.py"]
    n67(["fleet_from_dict"])
    n202(["fleet_to_dict"])
  end
  subgraph n278["fleet/coordinator.py"]
    n124["Coordinator"]
  end
  subgraph n279["physics/payload.py"]
    n149["MovingMarker"]
    n152(["link_matrix"])
    n151(["visible_markers"])
  end
  subgraph n280["physics/rigid_body.py"]
    n82["RigidBodyState"]
  end
  subgraph n281["physics/world.py"]
    n83["PhysicsWorld"]
  end
  subgraph n282["sim.py"]
    n121["FixedStepLoop"]
    n87["Simulation"]
  end
  n254 -.-> n121
  n266 ==> n265
  n265 ==> n82
  n265 ==> n83
  n72 ==> n70
  n75 ==> n74
  n76 ==> n70
  n76 ==> n125
  n76 ==> n254
  n77 ==> n74
  n254 ==> n272
  n254 ==> n149
  n254 ==> n82
  n254 ==> n87
  n266 --> n73
  n266 --> n271
  n70 --> n202
  n70 --> n268
  n72 --> n67
  n72 --> n269
  n74 --> n202
  n74 --> n268
  n75 --> n124
  n76 --> n270
  n77 --> n67
  n77 --> n72
  n77 --> n269
  n254 --> n124
  n254 --> n75
  n254 --> n273
  n254 --> n152
  n254 --> n151
```

## viz: one drone

```mermaid
flowchart LR
  subgraph n304["app.py"]
    n283["PilotUI"]
    n92["PassivePilotUI"]
    n284["KeyScript"]
    n285["CameraRig"]
    n286["LineEntity"]
    n287["DroneViewer"]
    n288(["open_window"])
    n289(["build_scene"])
    n290(["handle_clock_key"])
    n291(["finish_auto_exit"])
    n93(["run_viewer"])
  end
  subgraph n305["drone_model.py"]
    n292["SimpleDroneModel"]
    n293["DroneModel"]
    n294(["set_local_transform"])
    n295(["disc_mesh"])
  end
  subgraph n306["hud.py"]
    n296["MotorBars"]
    n297["Backdrop"]
    n298["Hud"]
  end
  subgraph n307["transforms.py"]
    n299(["to_ursina"])
    n300(["rotation_to_ursina"])
    n301(["panda_matrix_rows"])
    n302(["rot_z"])
  end
  subgraph n308["control/manual.py"]
    n62["ManualPilot"]
  end
  subgraph n309["control/tuning.py"]
    n200["TuningPanel"]
    n201(["build_tuning_params"])
  end
  subgraph n310["fleet/flight_log.py"]
    n265["_ReplayDrone"]
  end
  subgraph n311["physics/environment.py"]
    n143["Environment"]
  end
  subgraph n312["physics/world.py"]
    n83["PhysicsWorld"]
  end
  subgraph n313["replay.py"]
    n85["ReplayPilotUI"]
  end
  subgraph n314["sim.py"]
    n121["FixedStepLoop"]
  end
  subgraph n315["telemetry.py"]
    n89["TelemetryRecorder"]
  end
  subgraph n316["viz/terrain.py"]
    n303["Terrain"]
  end
  n287 ==> n285
  n287 ==> n286
  n287 ==> n293
  n287 ==> n297
  n287 ==> n298
  n289 ==> n303
  n93 ==> n200
  n93 ==> n89
  n93 ==> n287
  n93 ==> n284
  n298 ==> n297
  n298 ==> n296
  n285 --> n299
  n287 --> n62
  n287 --> n200
  n287 --> n85
  n287 --> n121
  n287 --> n89
  n287 --> n284
  n287 --> n92
  n287 --> n283
  n287 --> n289
  n287 --> n291
  n287 --> n290
  n287 --> n295
  n287 --> n294
  n287 --> n303
  n286 --> n299
  n289 --> n294
  n93 --> n201
  n93 --> n288
  n293 --> n295
  n293 --> n294
  n293 --> n302
  n292 --> n294
  n292 --> n302
  n292 --> n299
  n295 --> n299
  n294 --> n301
  n298 --> n265
  n298 --> n143
  n298 --> n83
  n301 --> n300
  n301 --> n299
```

## viz: terrain

```mermaid
flowchart LR
  subgraph n332["terrain.py"]
    n317["Sky"]
    n303["Terrain"]
    n318(["value_noise"])
    n319(["fractal_noise"])
    n320(["smoothstep"])
    n321(["land_height"])
    n322(["haze"])
    n323(["land_colors"])
    n324(["land_grid"])
    n325(["tree_positions"])
    n326(["tree_faces"])
    n327(["tree_shadows"])
    n328(["grass_faces"])
    n329(["ground_image"])
    n330(["leaf_image"])
    n331(["sky_image"])
  end
  n303 ==> n317
  n317 --> n331
  n303 --> n328
  n303 --> n329
  n303 --> n324
  n303 --> n330
  n303 --> n326
  n303 --> n327
  n319 --> n318
  n323 --> n319
  n323 --> n322
  n323 --> n320
  n324 --> n323
  n324 --> n321
  n321 --> n319
  n321 --> n320
  n331 --> n319
  n331 --> n320
  n326 --> n319
  n326 --> n322
  n326 --> n321
  n326 --> n325
  n325 --> n319
  n325 --> n320
  n327 --> n325
```

## viz: fleets

```mermaid
flowchart LR
  subgraph n338["fleet_app.py"]
    n333["FleetViewer"]
    n334["ComputeScreen"]
    n335["FleetApp"]
    n95(["run_fleet_viewer"])
    n94(["run_fleet_replay"])
  end
  subgraph n339["setup_screen.py"]
    n336["_RowView"]
    n337["SetupScreen"]
  end
  subgraph n340["control/fleet_setup.py"]
    n177["SetupForm"]
  end
  subgraph n341["fleet/flight_log.py"]
    n266["FleetReplay"]
    n70["FlightLog"]
    n267["ReplayCoordinator"]
    n71(["default_log_path"])
  end
  subgraph n342["fleet/motor_log.py"]
    n74["MotorLog"]
    n75["MotorLogRecorder"]
    n76["PositionRun"]
    n78(["motor_log_path"])
  end
  subgraph n343["fleet/roles.py"]
    n205["Role"]
  end
  subgraph n344["headless.py"]
    n80["FleetRun"]
  end
  subgraph n345["physics/drone.py"]
    n141["DronePhysics"]
  end
  subgraph n346["telemetry.py"]
    n90(["fleet_recorders"])
    n91(["write_fleet_csvs"])
  end
  subgraph n347["viz/app.py"]
    n285["CameraRig"]
    n284["KeyScript"]
    n286["LineEntity"]
    n289(["build_scene"])
    n291(["finish_auto_exit"])
    n290(["handle_clock_key"])
    n288(["open_window"])
  end
  subgraph n348["viz/drone_model.py"]
    n293["DroneModel"]
    n295(["disc_mesh"])
    n294(["set_local_transform"])
  end
  subgraph n349["viz/hud.py"]
    n297["Backdrop"]
    n298["Hud"]
  end
  subgraph n350["viz/transforms.py"]
    n299(["to_ursina"])
  end
  n334 ==> n75
  n334 ==> n76
  n334 ==> n80
  n335 ==> n266
  n335 ==> n267
  n335 ==> n284
  n335 ==> n334
  n335 ==> n333
  n335 ==> n337
  n333 ==> n285
  n333 ==> n286
  n333 ==> n297
  n333 ==> n298
  n94 ==> n335
  n95 ==> n177
  n95 ==> n335
  n337 ==> n336
  n334 --> n74
  n334 --> n78
  n334 --> n90
  n335 --> n70
  n335 --> n71
  n335 --> n76
  n335 --> n91
  n335 --> n291
  n333 --> n266
  n333 --> n267
  n333 --> n205
  n333 --> n141
  n333 --> n289
  n333 --> n290
  n333 --> n293
  n333 --> n295
  n333 --> n294
  n333 --> n299
  n94 --> n288
  n95 --> n288
  n337 --> n177
  n336 --> n177
  n336 --> n337
```
