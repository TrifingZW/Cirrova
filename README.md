English | [简体中文](README.zh-CN.md)

<!-- PROJECT LOGO -->
<br />
<div align="center">
  <a href="https://github.com/TrifingZW/Cirrova">
    <img src="Resources/Icon.png" alt="Logo" width="128" height="128">
  </a>

  <h1 align="center">Cirrova</h1>
</div>

## About

Cirrova is a C++ vehicle simulation plugin for Unreal Engine 5. It addresses parts by typed roles, and a programmable, fine-grained, typed multi-domain port graph describes vehicle topology. A part's physical execution, gameplay behavior and presentation are defined separately; the rules stay local, while the behavior of the whole vehicle emerges from how parts are composed.

Tire friction and brake torque enter the Chaos solver as constraint rows. Suspension uses native Chaos suspension constraints. Force-based fallbacks remain available for tires and suspension. The [Vehicle Physics Routes Report](Docs/vehicle-physics-routes.md) compares these approaches.

Cirrova began as the Unreal Engine 5 implementation of liminal. This repository now maintains the port graph container and simulation runtime. Cirrova no longer depends on liminal, which is frozen.

## Philosophy

Cirrova rests on a design axiom: **a single set of simulation rules should drive vehicles its authors never imagined.** Animation Blueprints offer a way to reconcile two demands: the same logic must work across different forms and still drive each part precisely. Cirrova's **Typed Role Contract** separates a part's logical identity from its concrete representation. A role names a responsibility. Its type specifies the capabilities required to fulfill it and the results it exposes. Reusing vehicle logic therefore requires compatible contracts, not identical assemblies.

A module is the basic unit of vehicle design and reuse. Cirrova describes its role in the vehicle along four dimensions: **topology defines relationships, physical execution implements the laws of motion, gameplay behavior gives them meaning, and presentation outputs shape what players perceive.** Consider a shaft-driven water pump:

| **Topology**                                                           | **Physical execution**                                                               | **Gameplay behavior**                                                | **Presentation outputs**                                                                         |
| :--------------------------------------------------------------------- | :----------------------------------------------------------------------------------- | :------------------------------------------------------------------- | :----------------------------------------------------------------------------------------------- |
| What does it connect to?                                               | What physical mechanism governs it?                                                  | What does it do, and when?                                           | What does the player see and hear?                                                               |
| The pump shaft connects to the drivetrain and the outlet feeds a tank. | The pump draws shaft power. Its operating conditions determine flow and load torque. | Store the water actually pumped and let players draw drinking water. | The pump shaft spins, the sound follows the flow rate, and a gauge shows the volume in the tank. |

These dimensions can be combined as needed. They are not four successive stages. An **effector** is an execution class for modules that act on the physical system. An **executor** is the runtime object that implements a module's physical behavior. **Gameplay behavior** determines when to invoke existing capabilities and how to use their results. The physical model determines the load the pump places on the shaft. Whether players use the water for drinking or firefighting is a gameplay rule that can change without altering the pump model.

A stable contract leaves room for behavior to vary with the assembly, inputs and environment. Assemblies share the rules of interaction, while the behavior of the whole vehicle **emerges** from local interactions and shared constraints. For developers, the benefit is **locality of change**, Cirrova's measure of API ergonomics: as long as the contract holds, replacing an assembly requires no rewrite of the logic, and restructuring the internal graph requires no changes to existing bindings.

## Use cases

- If you just want to build a conventional vehicle, you should use Cirrova instead of ChaosVehicles. Cirrova simulates vehicle dynamics through constraints directly in the native Chaos solver for a more tactile driving experience. It also gives you a cleaner, simpler way to configure your vehicle.
- If you want to build a vehicle from modular parts, you have even more reason to use Cirrova. Compared with ChaosModularVehicle, Cirrova gives you more freedom to combine modules and lets you add as many new module types as you like. You can combine physical mechanisms, gameplay behaviors and presentation rules in a single module. A water pump, for example, can draw power from a shaft and fill a tank with drinking water. The flow rate drives the sound of running water, while the volume in the tank drives the gauge.
- If you want to go beyond modular assembly and freely define how the modules connect, Cirrova is your only choice. Cirrova describes vehicle topology with a **programmable, fine-grained, typed multi-domain port graph**, giving you control over connections between modules down to individual ports.
- If you’re a thinker looking for a more modern vehicle system with a deeper design philosophy, you should still choose Cirrova. Cirrova follows a design axiom: **a single set of simulation rules should drive vehicles its authors never imagined.** Its approach to API ergonomics also aligns with **emergentism**.

## Cirrova in practice

**The Actor Blueprint defines the assembly. The Vehicle Blueprint defines its behavior.** In an ordinary Actor Blueprint, assemble the vehicle from mesh components, add `UCirrovaVehicleComponent`, assign a Vehicle Blueprint and provide mounting references and presentation targets. The Vehicle Blueprint contains the module graph, input contract, gameplay behaviors and reusable presentation rules. Roles are declared by module-definition role slots and bound to role names on module instances; the compiler derives role declarations and providers from those bindings. Each Actor supplies its own mounting geometry and bindings.

Consider two four-wheel vehicles with rear-mounted propellers. Both share one Vehicle Blueprint:

```text
                 Vehicle Blueprint: 4WD and propeller drive
                                      │
                             Typed Role Contract
                                      │
                 ┌────────────────────┴────────────────────┐
                 ▼                                         ▼
            Off-roader                                  Hauler
  Short wheelbase, exposed shaft            Long wheelbase, enclosed shaft
        One exhaust outlet                        Two exhaust outlets
```

### Bind parts by role

An Animation Blueprint addresses parts by bone name. Ordinary mesh components have no shared skeleton. The **Typed Role Contract** gives them a common vocabulary. Module definitions declare role slots and their types; module instances bind role names to those slots, and the compiler derives role declarations and providers from those bindings. The Actor supplies mounting references and presentation targets in the Cirrova component's binding table.

For the front-left wheel, `FrontLeft` is the role name and `Wheel` is its type. Arrows point to the receiver of each value.

```text
                               Chassis socket
                                      │  Suspension mount pose
                                      ▼
                          ┌───────────────────────┐
                          │   FrontLeft : Wheel   │
                          └───────────┬───────────┘
            ┌─────────────────────────┼─────────────────────────┐
            ▼                         ▼                         ▼
 Travel, steering angle    Travel, steering angle    Contact flag and point
     and spin angle                   │                  and slip ratio
            ▼                         ▼                         ▼
        Tire mesh            Brake caliper mesh            Dust effect
```

The tire and caliper rise and steer together. Only the tire spins. Dust emission stops when the wheel leaves the ground, even if it keeps spinning. One role can drive several targets without a custom mesh subclass or a component hierarchy that mirrors the simulation graph.

The binding identifies each component's purpose. Component tags can suggest matches. The Cirrova component checks types and counts for each role and reports missing or ambiguous required bindings. Omitting an optional presentation target does not affect the solve.

### Connect power and control ports

The scene tree determines where the blades attach. The port graph determines what drives the propeller. Here, the engine drives both the wheels and the propeller through a power take-off (PTO).

```text
                  ┌──▶ Clutch ──▶ Gearbox ──▶ Differential ──▶ Wheels
                  │
Engine ──▶ PTO ───┤
                  │
                  └──▶ Pto1 ──▶ Propeller.Shaft
```

The built-in propeller accepts two mutually exclusive wiring patterns. The compiler selects the execution mode from the connected ports and host capabilities.

```text
Signal drive · SignalScalar

[ Control signal ] ───────────────▶ [ Propeller.Trigger ]

Shaft drive · Rotational1D

┌──────────┐                        ┌───────────────────┐
│          ├─── Angular velocity ──▶│                   │
│   Pto1   │                        │  Propeller.Shaft  │
│          │◀──── Load torque ──────┤                   │
└──────────┘                        └───────────────────┘
```

With only `Trigger` connected, the propeller produces constant thrust when triggered and places no load on the shaft. With only `Shaft` connected, thrust varies with shaft speed and the propeller can feed a resisting torque back to that same shaft. **Reading speed transfers information. Applying a resisting torque draws power from the rotating shaft.**

### Distinguish mechanical coupling from observation

A shaft can drive a water pump and a generator while supplying speed readings to an overspeed guard and a tachometer. The first pair draws power through mechanical coupling. The second pair uses **observation**, a read-only data dependency.

```text
                              Driveshaft
                                   │
               ┌───────────────────┴───────────────────┐
               ▼                                       ▼
      Mechanical coupling                    Read-only observation
               │                                       │
       ┌───────┴───────┐                       ┌───────┴───────┐
       ▼               ▼                       ▼               ▼
  Water pump       Generator            Overspeed guard   Tachometer
       │               │                       │               │
       ▼               ▼                       ▼               ▼
  Shaft load      Shaft load               Gameplay      Presentation
```

When the pump and wheels share a power source, running the pump uses some of the available torque. On a steep climb, the player can disengage the pump to leave more torque for the wheels. Adding another tachometer has no effect on torque distribution.

**Observation implies no physical action. Actions must be explicit.** An overspeed guard can request braking based on a speed reading, but reading the speed and requesting the brake are separate operations. The binding also determines which shaft to observe. With the clutch disengaged, engine speed is no substitute for the speed of a shaft downstream of the clutch.

### Distinguish thrust from shaft load

Both modes use the `FPropellerModule` executor. In signal drive, the module acts solely as an effector. In shaft drive, it also participates in the 1D drivetrain solve. The executor computes thrust and load torque on the physics thread and submits both through a single command buffer. The runtime routes each command to its destination.

```text
                            PTO angular velocity
                                      │
                                      ▼
                         FPropellerModule::PreSolve
                                      │
                 ┌────────────────────┴────────────────────┐
                 ▼                                         ▼
   Thrust and application point                       Load torque
             AddForce                               AddShaftTorque
                 │                                         │
                 ▼                                         ▼
       ┌─────────────────────────────────────────────────────────────┐
       │                    FCirrovaCommandBuffer                    │
       └─────────┬─────────────────────────────────────────┬─────────┘
                 ▼                                         ▼
        Chaos chassis body                            Shaft port
                 │                                         │
                 ▼                                         ▼
          Vehicle motion                          1D drivetrain solve
```

The command buffer is the common interface for physical actions by modules. The graph has no general force output port. Tire friction and brake lockup must be solved together, whereas propeller thrust can be computed independently and applied as an external force. The propeller model computes thrust and load separately. With a zero load coefficient, it can produce thrust without drawing shaft power.

### Compose gameplay behaviors

**Defining a physical mechanism and invoking an existing physics capability are different levels of extension.** A new contact constraint must participate in the solve. Making an overheated engine explode only requires a gameplay rule that decides when to detonate and calls existing damage and radial impulse APIs.

**Behavior composition** lets developers add, remove or replace gameplay behaviors independently on the same module. For example, replacing an engine's overheat protection policy requires no changes to its fuel consumption rules or its physics executor.

Authors can implement gameplay behaviors in Blueprint or C++ as instanced `UObject` strategies. The vehicle component manages their lifetimes. On the game thread, behaviors respond to control signals, player interactions, timers and simulation results. They can call existing game functions and components without occupying a place in the scene tree.

```text
                                Engine
                                   │
               ┌───────────────────┴───────────────────┐
               ▼                                       ▼
       Physics executor                       Gameplay behaviors
               │                                       │
               │                          ┌────────────┼────────────┐
               ▼                          ▼            ▼            ▼
        Engine dynamics               Fuel use      Overheat   Detonation
                                                   protection
```

For example, a project supplies an engine temperature reading. The gauge and steam effect can read it directly. A gameplay behavior decides whether to detonate based on how long the engine has been hot, any cooling measures and the protection system.

```text
                          Engine temperature
                                   │
                  ┌────────────────┴────────────────┐
                  ▼                                 ▼
     Gameplay: check conditions       Presentation: gauge and steam
                  │ Conditions met
                  ▼
              Detonate
                  │
      ┌───────────┼───────────────┬─────────────────┐
      ▼           ▼               ▼                 ▼
 Part damage  Area damage  Radial impulse   Detonation event
                              request               │
                                                    ▼
                                         Fire, sound and rumble
```

Crossing the temperature threshold does not mean the engine exploded. Explosion effects respond to the detonation event rather than testing the temperature again. Removing every presentation target leaves the damage and impulse requests intact.

### Map simulation and gameplay results to presentation

**Physics commands request actions. Simulation outputs describe results.** The physics thread publishes a read-only snapshot after the solve. On the game thread, gameplay behaviors and presentation rules can read the same results by role. Presentation rules can also consume data and events from gameplay behaviors.

| Concept                   | Responsibility                                                | Water pump example                                         |
| :------------------------ | :------------------------------------------------------------ | :--------------------------------------------------------- |
| **Simulation outputs**    | Expose results computed by the physical model.                | Pump speed, flow rate and volume pumped this step.         |
| **Gameplay outputs**      | Expose data and events produced by gameplay rules.            | Volume stored and the tank-full event.                     |
| **Presentation bindings** | Map either kind of output to targets the player can perceive. | Shaft animation, running water sounds and the level gauge. |

```text
            One pump model computes both flow and shaft load
                                   │
          ┌────────────────────────┼────────────────────────┐
          ▼                        ▼                        ▼
     Pump speed                Flow rate             Volume pumped
          │                        │                        │
          │                        │                        ▼
          │                        │  Draw request ──▶ Water tank
          │                        │                        │ Stored volume
          ▼                        ▼                        ▼
     Shaft spin             Running water sound        Water level
```

The tank credits the volume actually pumped and deducts the volume players draw. When the pump stops, the sound stops but the gauge still shows the remaining water. Hiding the gauge does not change how much water a player can take.

The same mapping applies to wheels, propellers and engines. One simulation output can drive several presentation targets:

```text
                     Physics thread: simulation results
                                      │  Read-only output snapshot
                                      ▼
              Game thread: role bindings and presentation rules
                                      │
            ┌─────────────────────────┼───────────────────┬─────────────┐
            ▼                         ▼                   ▼             ▼
     Propeller speed            Engine speed          Throttle     Bottom-out
         (rad/s)                    (RPM)                 │             │
     ┌──────┴──────┐           ┌──────┴──────┐            │             │
     ▼             ▼           ▼             ▼            ▼             ▼
 Integrate     Magnitude   Normalize    Dial scale     Niagara      One pulse
     ▼             ▼           ▼             ▼            ▼             ▼
Blade spin       Pitch   Engine audio   Tachometer   Exhaust FX      Rumble
```

The hauler can omit the driveshaft animation and use the same throttle value for both exhaust outlets. To change the appearance of the blades, replace the visual binding. To move the point of thrust, adjust the mount pose. To change what powers the propeller, rewire the ports.

### Use, program and extend

| **Use**                                                             | **Program**                                                                                            | **Extend**                                                                           |
| :------------------------------------------------------------------ | :----------------------------------------------------------------------------------------------------- | :----------------------------------------------------------------------------------- |
| Select modules, configure parameters, connect ports and bind roles. | Combine existing capabilities in Blueprint or C++ to define gameplay behaviors and presentation rules. | Implement physics executors, constraints, physical domains or solvers in native C++. |
| No code required.                                                   | No knowledge of Chaos internals required.                                                              | Direct access to the underlying simulation mechanisms.                               |

All three levels share the same contracts. As long as those contracts remain compatible, authors can move from configuring modules to extending the physics without replacing existing assemblies or bindings.

**Developers give modules their behaviors. The runtime provides the mechanisms to execute them.**

Further reading (in Chinese): [Module form specification](Docs/模块形态规范.md) · [API ergonomics](Docs/api-ergonomics.md) · [Vehicle physics routes](Docs/vehicle-physics-routes.md) · [The significance of API ergonomics](<Docs/API 人体工学的意义.md>)

## Features

- **Port graph container** (`CirrovaContainer`): typed ports with physical domain, direction and connection capacity; generational node, port and edge IDs; connection validation; dirty tracking and dynamic topology edits. The domains are `Rotational1D`, `Spatial6DoF` and `SignalScalar`. Fluid and fuel domains are not implemented.
- **Graph compilation**: flattens the authoring graph into a signal instruction sequence, rotational islands and velocity-level constraints, a spatial kinematic tree with rest poses and joint descriptors, and a compiled module list. Signal cycles, spatial cycles, disconnected spatial components, duplicate stable IDs and unresolved or ambiguous execution modes are compile errors.
- **1D drivetrain solver**: connected rotational bodies with rigid or ratio couplings, effective inertia query, engine torque curve, idle control and engine braking; gearbox, open differential with optional friction limited slip, clutch, brake, wheel friction and open-differential constraints; sequential impulse solving.
- **Tire and suspension models** (`CirrovaEngine`): longitudinal impulse alignment with a friction ellipse, independent longitudinal and lateral friction coefficients, load-sensitive friction, static friction scaling, low-speed lateral damping, rolling resistance, push-only suspension normal force and anti-roll force.
- **Vehicle runtime** (`Cirrova`): wheel configuration, drivetrain layout (`RWD`, `FWD`, `AWD`), configurable axles and center differential, native Chaos suspension constraints with force-based fallback, tire constraints integrated into the Chaos solver with an explicit substep fallback, ABS, TCS, Ackermann steering and steering rate limiting, handbrake, torque vectoring, engine braking curve, aerodynamics, anti-rollover, static hold, and per-wheel telemetry. Extended options include motor prime movers, clutch, manual/automatic transmission state machine (shift time, hysteresis, dynamic shift points, reverse handling), transmission efficiency compensation, per-wheel tire/slot configuration, slip graphs, slip-angle limiting, slip modifier, force application points, per-wheel brake/assist controls, automatic handbrake, steering dynamics, suspension force effect, wheel rotation limits, wheel angle accumulation and vehicle events.
- **Modern simulation baseline (JoltPhysics-informed)**: versioned immutable resolved settings with binary/JSON export, validation aggregation and rebuild from runtime; spring modes with particle-inertia effective mass and geometry compensation; pitch/roll stability constraint container, solver-side anti-roll bar and two-body dynamic-ground tire constraints; tire μ curves, friction combine policies and custom max-impulse policy; implicit 1D island solve, gearbox shift phases/up-shift gates and speed-ratio LSD; wheel/prime-mover angular damping; sleep gating; contact LOD and prediction; true convex-hull cylinder probe; suspension force-point modes; gravity override with effective world up; lean assist with angular torque and linear impulse compensation; tracked vehicles (`FTrack`/`FTrackPair`, shared wheel-end DOF groups and tracked drivetrain runtime); step hooks (`ICirrovaVehicleStepHook` phases and shaft-torque commands); and full persistent state records (tire-friction warm-start/group state, stability state, 1D solver rows; settings schema 8). The Chaos private-header boundary is isolated in `FCirrovaPhysicsAdapter` plus the two custom constraint containers.
- **Inputs, recording and determinism**: default/playback/random input producers, typed named channels with buffer actions, control gates, smoothing, quantization, input recording and playback, gear request state machine with one-shot pulses, time-dilation input, and multi-substep pulse consumption semantics.
- **Topology lifecycle and physical roots**: physics-state lifecycle management, Cluster Union physical roots (falling back to ray-spring suspension when the ground is not a supported single-particle proxy), runtime topology rebuilds, wheel enable/disable, part snapshot application, part reparenting, in-place wheel speed limit updates, optional Cluster Union part tracker, state snapshot save/restore, reset and teleport APIs, and visual collision suppression lifecycle.
- **Network physics prediction**: optional UE 5.9 Chaos Network Physics prediction integration: runtime creation/reuse of `UNetworkPhysicsComponent`, bounded USTRUCT network inputs/state with StructOps `NetSerialize`, bounded delta serialization and validation/fuzz hardening, self-describing state records, input override during resimulation, resimulated-output suppression and an optional ground-plane resimulation cache (`Cirrova.Net.ResimRaycastCache`). Named snapshot `Channels`/`States` are mapped into the effective physics-thread input for remote and resimulated frames, including `LeftTrackRatio`/`RightTrackRatio` derivation with finite/range sanitization; frames without snapshot channels clear current-frame channel state instead of inheriting GT-frame inputs.
- **Presentation and feedback**: non-skeletal component animation, skeletal animation helpers, sound component, widget component, ignition component and gates, socket queries, telemetry/view interfaces, performance measurements (0-30/0-60/quarter mile/braking), events and debug HUD/cvar tooling.
- **Contact probes**: ray, sphere sweep and cylinder modes. The cylinder mode sweeps a true convex hull built from `CylinderConvexSides` and `CylinderConvexRadiusFraction`; if the hull cannot be built it falls back to a double-sphere sweep and reports `bCylinderProbeApproximate` and `CylinderProbeFallbackCount`. Per-wheel probe overrides, maximum slope angle and contact filtering are supported. Wheel contact is resolved by probing against blocking objects; wheels are not rigid bodies in the physics world.
- **Modules** (`CirrovaModules`): type registry with port declarations, execution modes, host capability requirements and parameter schemas; strict bounded JSON graph documents; a per-physics-step command buffer with a budget; built-in `Firework`, `Thruster`, `Balloon`, `Umbrella` and `Propeller` effectors. The propeller has a signal-driven mode and a shaft-driven mode.
- **Module definitions and modular topology**: `UCirrovaModuleDefinition` (`BlueprintType, Blueprintable` DataAsset) declares module identity, topology binding, ports/modes, typed parameters, outputs, physics executor reference, role slots, default gameplay behaviors and default presentation rules; `FCirrovaModuleCatalog` resolves asset definitions, transient registrations (restoring shadowed asset entries on unregister) and built-in synthesized defaults for 16 types (`Firework`, `Thruster`, `Balloon`, `Umbrella`, `Propeller`, `Aerofoil`, `Chassis`, `Engine`, `Motor`, `Driveshaft`, `PtoTap`, `Clutch`, `Gearbox`, `Axle`, `Differential`, `Wheel`). Vehicle assets hold only the module graph (input sources, module instances with role-slot bindings, generic edges), node-level parameter/definition overrides, typed input contract and editor view state; the module graph is always the sole source of topology, with no presets, fixed wheel/axle/drive layout or `bUseModularTopology` switch. `Chassis` is the spatial root; `Engine`/`Motor` are power sources; `Driveshaft`/`Axle`/`Differential`/`Gearbox`/`Clutch`/`PtoTap` form the drivetrain; `Wheel` modules generate suspension/knuckle/wheel spatial subgraphs, providers and observations. `Primary` is optional: when none is checked, the enabled power source with the smallest StableId is used; when exactly one is checked, it is used; more than one checked raises `Topology.AmbiguousPrimarySource`. The control channel is derived from the source→`Throttle` edge (default `Throttle`, enable `EngineEnabled`), with no implicit global `Cockpit` reuse. Roles are declared by module-definition role slots and bound on module instances; the compiler derives role declarations and providers from those bindings. Presentation rules support `ModuleOutput`, `ModuleAnimation`, `GameplayValue` and `Event` sources, including `RuleId + SkeletalBone` bindings; authoring snapshots carry `snapshotVersion=3` and reject unknown versions as a whole. Module definition assets use a dedicated details customization (resolved overview/validation and built-in template fill); optional `UCirrovaPresentationHandler` instances are created per module on the game thread and evaluated with the presentation layer. Runtime module-graph edits rebuild definition-derived behavior/presentation/handler bindings with handler lifecycle and rejected-edit atomicity; module definition catalog changes hot-recompile only referenced definitions (revision advances on success; failures keep the accepted plan and emit diagnostics). Gameplay behaviors expose BlueprintNativeEvent lifecycle/subscription entries plus the Blueprint-callable `UCirrovaGameplayBehaviorBlueprintLibrary`. The new vehicle definition factory defaults to an empty module graph with `AssemblyId=1` and pre-populates 17 built-in input-contract entries; module definition assets are created through the native asset creation flow and edited with a dedicated details customization (resolved overview/validation and built-in template fill applied in a transaction with a module catalog refresh); the node palette is limited to a search box and category tree (input sources / modules) with no module definition library entry; the asset-settings analysis (`CirrovaAssetSettingsAnalysis`) remains pure analysis code used only by editor self-tests/diagnostics.
- **External modules**: the host can register module types and add instances with stable IDs, ports and modes. Executors run on the physics thread and submit forces or shaft torques through the command buffer; they do not access UObject, UWorld or Blueprints.
- **Input contract and module graph**: input-contract entries are the module graph's input sources; source ports connect to module scalar inputs. There is no separate control graph. Runtime module-graph edits through `TrySetModuleGraph` or JSON compile a candidate on the game thread and publish a plan revision; failures leave the accepted plan and inputs untouched.
- **API ergonomics and workflow (M0–M8 evidence)**: stable typed roles (`FrontLeft : Wheel`) and provider mappings; saveable `UCirrovaVehicleDefinition` assets, instance bindings and diagnostics; programmable typed topology and read-only observations with GT plans, sampling phases and module output schemas; declarative GT gameplay behaviors with lifecycle, subscriptions, resource write claims, control actions and one-shot project calls; presentation bindings plus separate collision suppression bindings; an authoring/validation layer (shared graph validation, connection suggestions, inspection text, asset editing sessions, pre-cook validation and canonical snapshot round-trip); an Editor module (`CirrovaEditor`) providing the per-asset `FCirrovaVehicleDefinitionEditor` (`FAssetEditorToolkit`) with a single EdGraph-projected `SGraphEditor` graph and tabs for node palette (search box plus category tree), graph outline, graph, inspector (native Details), compile results and input contract, plus a native Compile button (F7) on the toolbar, plus asset factory/type actions, commands and a `UEditorValidatorBase` validator; and the shaft-driven pump/tank resource example in the test extension (`T135`–`T139`). Read-only GT runtime diagnostics (`GetRuntimeStats`/`ResetRuntimeStats`) expose stage timings, gameplay/PT queue peaks, hot-path container reallocation counts, per-vehicle serialized network payload bytes and revision retention; indexed integer-key module-output subscriptions and cached active-order reuse keep stable steps free of per-subscriber full scans and string-key lookup (`T149`). The test-extension tank/quota ledger also provides versioned in-memory snapshot save/restore (`FCirrovaPumpTankOwner::SaveState`/`RestoreState`) with strict validation, all-or-nothing failure semantics, restored resend/extraction idempotency and conservation (`T151`); no network protocol or serialization change was made. The editor asset self-test Commandlet passes 120 checks, including `EditorData` persistence across reload without changing the canonical hash, built-in module-template creation/duplicate rejection and module catalog entry data sources. Headless tests verify the runtime, authoring, validation and editor editing/persistence paths; real editor GUI interaction (palette and input-contract drag/connect feel, inspector parameter and role-slot editing, compile-results jumps and toolbar compile status), the Cook commandlet, packaged Development/Shipping runs and creating/running Blueprint behavior assets in a real editor remain unverified.
- **Validation**: `-CirrovaTest=ALL` runs 156 Unreal automation scenarios plus the `CORE` self-test as one list item, 157 items in total; the test runner enforces a fixed 60 Hz logical frame rate (`-ExecCmds="t.MaxFPS 60"` is still recommended). In the current headless environment (measured 2026-12-31) the full suite passes **157/157**, and `CORE` passes its 5327 checks. `T110` is a multi-vehicle LOD/stress benchmark configurable with `-CirrovaStressVehicles=N` (default 16) or `-CirrovaStressAll=1`; historical 64/225-vehicle metrics are summarized in the verification log §8.1. Ergonomics scenarios include `T115`–`T121` (roles/presentation), `T122`–`T130` (topology/observation/revisions), `T131`–`T134` (behaviors), `T135`–`T139` (pump/tank resources), `T140`–`T141` and `T143`–`T144` (authoring/diagnostics/Cook/persistence), `T145`–`T148` (revision identity/idempotency, join/reconnect, performance comparison and hot-path invariants), `T149` (GT stage/queue/allocation/network-byte/revision stats and indexed subscriptions), `T151` (tank/quota ledger versioned snapshot save/restore), `T153` (asset-level editing: input contract/module roles/diagnostic jumps), `T154`–`T158` (module definition assets/catalog and typed parameters, behavior defaults/overrides and module-output presentation rules, input contract and direct source wiring, extended role contract and module providers, authoring snapshot/session extensions), `T159` (authoring snapshot version rejection and input-contract source static validation), `T160` (modular topology: two engines → axle → four wheels, shared throttle and primary-source rollback), `T161` (presentation handler instantiation, evaluation pause/resume and teardown release), `T162` (runtime module-graph edit definition-derived binding refresh, handler lifecycle and rejected-edit atomicity), `T163` (module definition catalog hot update, revision advance, failure retention and unrelated-TypeId isolation), `T164` (BlueprintNativeEvent behavior entry dispatch, request paths and migration), `T165` (topology node to effector module shaft wiring) and `T166` (node-level definition overrides in authoring validation, connection suggestions and pre-cook checks); the legacy control-graph scenario `T152` and preset-path scenarios were removed with the refactor. Network prediction data/snapshot tests run single-process; two-client latency/packet-loss behavior requires manual PIE verification (see the implementation roadmap §4.3 and §6).

## Behavior

1. **Authoring and plan publishing**: `UCirrovaVehicleComponent` reads the module graph, node-level overrides and input contract from its `UCirrovaVehicleDefinition` asset, derives the vehicle topology from the module graph when play begins and registers the runtime with `UCirrovaSchedulerSubsystem`. Module edits through `TrySetModuleGraph` or JSON compile a candidate on the game thread and publish it as a plan revision. A failed compile leaves the accepted plan and inputs untouched.
2. **Compilation**: the container compiler (`CompileWithCapabilities`) turns the graph into the flat runtime plan. External module modes are selected from connected ports and host capability bits; specificity takes precedence over priority, and ties or missing matches fail compilation. The physics thread switches plans only at a physics step boundary and inherits shared port payloads from the previous plan when possible.
3. **Physics step**: on the Chaos pre-simulate phase, the scheduler gathers inputs, the component snapshots input-contract trigger levels, blocking objects and the current plan. The physics callback resolves wheel contact, suspension loads and module commands, writes tire constraint settings or fallback forces, and applies command-buffer forces. In the post-solve phase it consumes tire impulses, feeds wheel torque back into the 1D domain, advances the drivetrain and produces vehicle output.
4. **Suspension and tire paths**: native suspension constraints are created for supported single-particle ground proxies. Unsupported or forced-fallback paths apply raycast spring forces instead. When the shared tire friction constraint container and solver are available, tire friction and brake torque are solved as Chaos constraints; otherwise the fallback path integrates tire forces with explicit substeps targeting 2.5 ms and capped at 32 steps, marking a budget exceedance when the step is too large.
5. **Modules and input**: module effectors run during `PreSolve` with the current module context and write only to `FCirrovaCommandBuffer`. The input contract maps to module-graph trigger levels on the game thread; it does not directly edit the vehicle graph or access the physics thread.
6. **Telemetry and diagnostics**: the game thread receives per-wheel telemetry snapshots after each physics step, including contact, suspension, tire and impulse state. `UCirrovaDiagnostics` exposes registered vehicle count, active wheel constraint count, physics step timings, resimulated frame count and network serialization rejection count.
7. **Topology and state changes**: topology rebuilds compile a candidate plan on the game thread, carry over per-wheel/drivetrain state by stable identity, and switch only at a physics step boundary. `ResetVehicleState` clears inputs/run state at the physics boundary without rebuilding physical constraints; `TeleportVehicle` moves the root and refreshes the next contact solve.
8. **Network prediction and replay**: when Physics Prediction is enabled in project settings, `UCirrovaVehicleComponent` creates or reuses a `UNetworkPhysicsComponent` on the owner, registers a `FCirrovaNetworkPhysicsTraits` data history and bridges PT/GT data through a locked `FCirrovaNetworkBridge`. Inputs are captured as bounded snapshots, states as self-describing keyed records; resimulated frames consume historical inputs/state, update the state mirror, and suppress GT-visible output/events until normal simulation resumes. State snapshots can be saved and queued for restore in process; when prediction is disabled this path performs no work beyond maintaining the bridge for snapshots.

## Limitations

- **Maturity**: Cirrova is beta/experimental software at version `0.0.1`. It is not production-ready and its APIs, serialization formats and behavior may change.
- **Platform and engine coupling**: only UE 5.9 on Win64 has been built and tested here; Development Editor/Game and Game Shipping builds compile successfully (2026-12-28), while explicit LTO configurations and non-Win64 platforms have not been verified. Chaos private headers are included only by `Private/CirrovaPhysicsAdapter.*`, `Private/CirrovaWheelFrictionConstraints.*` and `Private/CirrovaVehicleStabilityConstraints.*`; the rest of the plugin accesses Chaos through `FCirrovaPhysicsAdapter` and opaque handles. Changes in Chaos internals or those headers can still require changes in the adapter and re-validation.
- **Simulation scope**: only `Rotational1D`, `Spatial6DoF` and `SignalScalar` domains exist. Fluid/fuel, electrical systems, tire wear, thermal models and soft-body vehicles are not implemented.
- **Wheel contact**: wheels are contact probes, not collision shapes. Probe quality depends on the selected mode and blocking-object set; native suspension constraints require a supported single-particle ground proxy. Unsupported grounds (including Cluster Union child-particle grounds) fall back to force-based suspension, and tire force fallback has a fixed substep budget.
- **Stability assists**: when `MaxPitchRollAngle > 0`, pitch/roll limiting runs as a solver constraint container and the anti-roll bar enters the suspension target/length calculation; the legacy post-process correction and explicit anti-roll force remain only as engine-capability fallback when the constraint container is unavailable. Static hold and anti-rollover remain explicit runtime behaviors that modify velocity or rotation to suppress drift.
- **Networking and persistence**: only the Chaos Network Physics prediction path is supported; legacy RPC replication and non-predicted networking are not implemented, and NetToken/Iris compression is not implemented. Network physics requires the engine's Physics Prediction project setting and is validated automatically only single-process plus deterministic replay/snapshot checks; two-client latency/packet-loss behavior must be verified manually in PIE. Resimulation ground caching covers static ground planes and approximates dynamic ground velocity as zero during cached resim frames; dynamic/moving ground invalidates the cache. Settings records use schema version 8 in both binary and JSON form; older or unknown schema versions are rejected as a whole. State records include tire-friction persistent slots (warm-start, last impulses and shared-group state), the stability constraint slot and 1D solver rows in addition to the existing fields; per-step solved impulses are recorded, while only cross-step persistent fields are expected to remain invariant when comparing snapshots taken at different times. Named network `Channels`/`States` resolve through the local channel-name registry with fallback for built-in input channels; unknown channel hashes without a local name are ignored. Per-vehicle network state is capped at 64 records; configurations exceeding the cap deterministically omit trailing records (including module or persistent constraint records). Runtime vehicle/module state is not persisted across process restarts; state snapshots and module state continuation on replacement are in-process only.
- **Tracked vehicles**: tracked mode is a deliberate D4 design choice rather than a missing feature. It uses `FTrack`, `FTrackPair` and `FWheel` container units with shared wheel-end DOF groups and group brakes, and intentionally does not create container engine/clutch/gearbox nodes. Engine, clutch and gearbox state lives in `FCirrovaTrackedDrivetrainRuntime` and track torque is injected at drive ports; there is no PTO anchor or cockpit input node, and reverse/left-right ratio requests use named input channels.
- **Step hooks and extensions**: `ICirrovaVehicleStepHook` callbacks registered before the next topology rebuild are frozen into resolved settings. Hooks must not throw because UE builds disable C++ exceptions by default; hook and module commands are sanitized and budgeted (64 entries per hook by default), and `OnPostSolve`/`OnVehicleReset` receive read-only command pointers.
- **API ergonomics boundaries**: network settlement for gameplay resources remains local, non-rollback authoritative GT only (`SetNetworkSettlementEnabled(true)` is explicitly rejected); no network protocol/serialization change was made for gameplay resources or prediction-compatible gameplay commands (M8 item 2 remains unchecked: dedicated server, two-client PIE with latency/packet loss, client prediction authority and networked settlement are unverified; runtime inventory and committed-cursor snapshot recovery is covered by test-extension `T151`). Packed Development/Shipping executables, Cook commandlet and real editor interaction remain unverified. Performance comparison metrics (`T147`, `T148`, `T149`) are single-run headless measurements without fixed-percentage pass thresholds; per-vehicle network byte counters measure serialized payload bytes on the `NetSerialize` save path (validated against `T80`'s `99/32/151/31`) rather than transport-layer bandwidth, container-reallocation counts cover 9 GT hot-path scratch containers rather than global allocator counts, and PT command-queue peaks cover the module command buffer only (excluding step-hook buffers).
- **Manual verification**: the headless agent environment cannot verify visual/interactive targets. Items M-1..M-5 of the test plan §4.6 remain unverified: visual debug drawing (M-1), modern-default handling and tuning in editor PIE (M-2), two-client network prediction with latency/packet loss (M-3), target-hardware/Shipping profiler performance (M-4), and the existing presentation/audio/animation binding checklist (M-5). T110 stress/LOD metrics are recorded, but they are not a substitute for M-4.
- **Sleep gating test boundary**: automated T99 coverage validates resolved sleep-gating configuration, `bAllowPhysicsSleep` preservation and wake response; the test harness wakes physics bodies every tick to keep static-force measurements deterministic, so actual Chaos Sleeping state is not asserted by automation.
- **Shared tire-constraint slots**: the shared wheel-friction constraint container grows and reuses slots on demand without a fixed runtime capacity; persistent state capture is bounded to 1024 slots. If a wheel has no constraint slot (`TireConstraintIndex == INDEX_NONE`), constraint-coupling mode currently has no per-wheel explicit-force fallback.
- **Topology rebuild registration**: topology rebuild performs a read-only registration pre-check before unregistering the old runtime, so foreseeable failures keep the old runtime, module assembly and metadata untouched. If registration still fails unexpectedly after preflight (for example due to an external scheduler state change), physics is torn down safely and waits for reinitialization rather than rolling back the old runtime.
- **Presentation and interfaces**: automated scenarios cover only the logic/data layers of visual animation transforms, sound parameter/trigger seams, ignition state logic and telemetry; view/widget callback wiring, audio rendering (including MetaSound output), skeletal animation rendering/AnimNode behavior, Widget viewport/UMG interaction and ignition replication/RPC behavior require manual PIE verification (see the implementation roadmap §6).
- **Configuration limits**: module graphs have fixed size, fan-out, parameter and edge limits; validation rejects documents that exceed them.
- **Modules**: only the listed built-in module types are provided. External module executors are physics-thread code and must follow the command-buffer and thread-safety rules; the plugin does not automatically make arbitrary Blueprint logic safe on the physics thread. `UCirrovaClusterUnionPartTracker` is an optional convenience helper and maps only wheel-tagged/prefix-matched cluster child components to wheel part snapshots; it does not perform module-role mapping and is not required for the core simulation path. Per-power-source throttle routing is local GT/authoritative input only: network/replay input override clears per-source throttles and falls back to the global throttle. Module definition assets open through the generic object editor with a dedicated details customization (resolved overview/validation, built-in template fill and categorized properties); real GUI interaction, the Cook commandlet and packaged builds remain unverified. Template assets decision: v1 does not ship `Content/Modules` binary assets; templates are provided by built-in synthesized defaults plus the module definition details template fill. `UCirrovaPresentationHandler` instances are managed per module on the game thread and evaluated with the presentation layer while presentation is enabled and not resimulating; runtime module-graph edits rebuild definition-derived behavior/presentation/handler bindings, and module definition catalog changes hot-recompile only referenced definitions. Blueprint-native gameplay behaviors use BlueprintNativeEvent entries plus `UCirrovaGameplayBehaviorBlueprintLibrary`; creating and running Blueprint behavior assets in a real editor still requires manual PIE verification.

## Contributing

Improvements are welcome. Feature suggestions, issue reports, and code changes can all be raised through Issues or Pull Requests; please read the repository's [`CODE_OF_CONDUCT.md`](CODE_OF_CONDUCT.md) before participating.

1. Fork this repository
2. Create a feature branch (`git checkout -b feature/your-feature`)
3. Commit your changes (`git commit -m 'Add your feature'`)
4. Push the branch (`git push origin feature/your-feature`)
5. Open a Pull Request

If you only want to make a suggestion, you can also open an Issue with the `enhancement` label.

### Contributors

<a href="https://github.com/TrifingZW/Cirrova/graphs/contributors">
  <img src="https://contrib.rocks/image?repo=TrifingZW/Cirrova" alt="Contributors" />
</a>

## License

This project is licensed under the MIT License. [`LICENSE.md`](LICENSE.md) in the repository root contains the license text.

## Contact

Maintainer: TrifingZW

- Email: <TrifingZW@gmail.com>
- Repository: [https://github.com/TrifingZW/Cirrova](https://github.com/TrifingZW/Cirrova)
- Feedback: please use the repository's Issues
