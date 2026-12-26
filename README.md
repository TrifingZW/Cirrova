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

Cirrova is a C++ vehicle simulation plugin for Unreal Engine 5. It describes vehicle structure with a typed multi-domain port graph, solves the 1D drivetrain and implements tire and suspension models, and builds the vehicle dynamics on Chaos through its contact queries, constraint system and rigid-body integration.

Cirrova began as the Unreal Engine 5 implementation of liminal; the port graph container and simulation runtime formerly provided by liminal are now maintained in this repository, the plugin has no runtime dependency on liminal, and liminal is frozen.

The comparison of vehicle simulation routes and their trade-offs is in the [Vehicle Physics Routes Report](Docs/vehicle-physics-routes.md). Cirrova follows Route 2, in-solver constraints (impulse-driven): tire friction and brake torque enter the Chaos solver as constraint rows, and suspension uses native Chaos suspension constraints. Route 1, force application, remains as the fallback path.

## Philosophy

A vehicle is not constrained to a fixed car topology. It is an assembly of units and modules connected by a typed multi-domain port graph: chassis, wheels and suspension are units; tracks, propellers, thrusters, lift surfaces and theme-specific parts can be units or modules as well. The graph records which parts are connected and what relationship they share; it does not enumerate vehicle types. A standard car is one preset assembled from the same graph, not a separate code path.

Composition and solving are separated by coupling boundary. Relationships that must be solved together to share state, conserve energy or compete for a constraint (drivetrain speed and torque balance, friction and lockup, hard kinematic constraints) go to centralized solvers: the 1D solver in `CirrovaContainer` and Chaos constraints in the Unreal runtime. Parts that can be evaluated independently and applied as effects are distributed modules: fireworks, thrusters, balloons and umbrellas keep their own state and submit forces, torques or shaft torque through the command buffer. Relationships that only carry information use the signal domain and control graph. The graph remains the single source of truth for composition and relationships, and connections determine execution: a module connected to a shaft enters the 1D solve; the same module connected only to a trigger acts as an effector; an unwired module stays inert. Module contracts expose ports, capabilities and execution modes; the compiler selects a mode from actual connections and host capabilities, and module-originated physical changes pass through a single command buffer.

New themes extend vehicles by adding units, modules or effectors with new ports and modes, not by adding branches to a central vehicle class or raising numbers. Theme-specific rules stay inside their module executors and do not alter core semantics. The current implementation covers the container, 1D drivetrain, tire and suspension models, module registry and effectors, and control graph. Turning the standard car into a fully graph-assembled preset and expanding general graph simulation remain work in progress.

## Features

- **Port graph container** (`CirrovaContainer`): typed ports with physical domain, direction and connection capacity; generational node, port and edge IDs; connection validation; dirty tracking and dynamic topology edits. The domains are `Rotational1D`, `Spatial6DoF` and `SignalScalar`. Fluid and fuel domains are not implemented.
- **Graph compilation**: flattens the authoring graph into a signal instruction sequence, rotational islands and velocity-level constraints, a spatial kinematic tree with rest poses and joint descriptors, and a compiled module list. Signal cycles, spatial cycles, disconnected spatial components, duplicate stable IDs and unresolved or ambiguous execution modes are compile errors.
- **1D drivetrain solver**: connected rotational bodies with rigid or ratio couplings, effective inertia query, engine torque curve, idle control and engine braking; gearbox, open differential with optional friction limited slip, clutch, brake, wheel friction and open-differential constraints; sequential impulse solving.
- **Tire and suspension models** (`CirrovaEngine`): longitudinal impulse alignment with a friction ellipse, independent longitudinal and lateral friction coefficients, load-sensitive friction, static friction scaling, low-speed lateral damping, rolling resistance, push-only suspension normal force and anti-roll force.
- **Vehicle runtime** (`Cirrova`): wheel configuration, drivetrain layout (`RWD`, `FWD`, `AWD`), axle and center differentials, native Chaos suspension constraints with force-based fallback, tire constraints integrated into the Chaos solver with an explicit substep fallback, ABS, TCS, Ackermann steering and steering rate limiting, handbrake, torque vectoring, engine braking curve, aerodynamics, anti-rollover, static hold, and per-wheel telemetry.
- **Contact probes**: ray, sphere sweep and cylinder envelope modes. Wheel contact is resolved by probing against blocking objects; wheels are not rigid bodies in the physics world.
- **Modules** (`CirrovaModules`): type registry with port declarations, execution modes, host capability requirements and parameter schemas; strict bounded JSON graph documents; a per-physics-step command buffer with a budget; built-in `Firework`, `Thruster`, `Balloon`, `Umbrella` and `Propeller` effectors. The propeller has a signal-driven mode and a shaft-driven mode.
- **External modules**: the host can register module types and add instances with stable IDs, ports and modes. Executors run on the physics thread and submit forces or shaft torques through the command buffer; they do not access UObject, UWorld or Blueprints.
- **Control graph**: a separate game-thread finite dataflow graph with input, constant, math, logic, control and output nodes. Feedback cycles must pass through `Delay` or `Memory`. A document can be validated, compiled, serialized to JSON and migrated when replaced in place.
- **Validation**: core self-tests plus 35 Unreal automation scenarios and the `CORE` scenario, selectable by command line.

## Behavior

1. **Authoring and plan publishing**: `UCirrovaVehicleComponent` builds the fixed vehicle topology from wheel and drivetrain settings when play begins and registers the runtime with `UCirrovaSchedulerSubsystem`. Module edits through `TrySetModules`, `TrySetModuleGraph` or JSON fork the base graph, compile a candidate on the game thread and publish it as a plan revision. A failed compile leaves the accepted plan and inputs untouched.
2. **Compilation**: the container compiler (`CompileWithCapabilities`) turns the graph into the flat runtime plan. External module modes are selected from connected ports and host capability bits; specificity takes precedence over priority, and ties or missing matches fail compilation. The physics thread switches plans only at a physics step boundary and inherits shared port payloads from the previous plan when possible.
3. **Physics step**: on the Chaos pre-simulate phase, the scheduler gathers inputs, the component evaluates the control graph and snapshots trigger levels, blocking objects and the current plan. The physics callback resolves wheel contact, suspension loads and module commands, writes tire constraint settings or fallback forces, and applies command-buffer forces. In the post-solve phase it consumes tire impulses, feeds wheel torque back into the 1D domain, advances the drivetrain and produces vehicle output.
4. **Suspension and tire paths**: native suspension constraints are created for supported single-particle ground proxies. Unsupported or forced-fallback paths apply raycast spring forces instead. When the shared tire friction constraint container and solver are available, tire friction and brake torque are solved as Chaos constraints; otherwise the fallback path integrates tire forces with explicit substeps targeting 2.5 ms and capped at 32 steps, marking a budget exceedance when the step is too large.
5. **Modules and control**: module effectors run during `PreSolve` with the current module context and write only to `FCirrovaCommandBuffer`. The control graph runs on the game thread and maps output channels to trigger levels; it does not directly edit the vehicle graph or access the physics thread.
6. **Telemetry and diagnostics**: the game thread receives per-wheel telemetry snapshots after each physics step, including contact, suspension, tire and impulse state. `UCirrovaDiagnostics` exposes registered vehicle count, active wheel constraint count and physics step timings.

## Limitations

- **Maturity**: Cirrova is beta/experimental software at version `0.0.1`. It is not production-ready and its APIs, serialization formats and behavior may change.
- **Platform and engine coupling**: only UE 5.9 on Win64 Development has been built and tested here. `Cirrova` depends on Chaos constraint containers, suspension constraints, async callbacks and private engine headers; changes in Chaos or those headers can require source changes and re-validation.
- **Simulation scope**: only `Rotational1D`, `Spatial6DoF` and `SignalScalar` domains exist. Fluid/fuel, electrical systems, tire wear, thermal models and soft-body vehicles are not implemented.
- **Wheel contact**: wheels are contact probes, not collision shapes. Probe quality depends on the selected mode and blocking-object set; native suspension constraints require a supported single-particle ground proxy. Unsupported ground falls back to force-based suspension, and tire force fallback has a fixed substep budget.
- **Stability assists**: static hold and anti-rollover are explicit runtime behaviors that modify velocity or rotation to suppress drift. They are part of the current vehicle behavior, not a general-purpose physics constraint.
- **Networking and persistence**: there is no network replication, prediction, rollback or replay support. Vehicle/module/control-graph runtime state is not saved or restored across process restarts; module and control-graph state migration applies only to in-process recompilation where the matching rules are satisfied.
- **Configuration limits**: module graphs and control graphs have fixed size, fan-out, parameter and transition limits; validation rejects documents that exceed them. Control graph feedback must pass through `Delay` or `Memory`, and control graphs run only on the game thread.
- **Modules**: only the listed built-in module types are provided. External module executors are physics-thread code and must follow the command-buffer and thread-safety rules; the plugin does not automatically make arbitrary Blueprint logic safe on the physics thread.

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
