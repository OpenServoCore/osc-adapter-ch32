# Hierarchical driver pattern

This document describes a design convention for organizing firmware that has more than two or three peripherals interacting with a protocol stack. It describes the convention in generic terms, so that any project can apply it. The examples are illustrative and are not tied to a specific codebase. The worked example is the bus engine of `osc-bus-controller` (the composite `BusController` in `src/engine/`, generic over the `RxRing`, `Deadline`, `TxWire` and `UsartBaud` interfaces of `src/traits.rs`), with its providers in `src/providers/` of this repository.

## 1. The problem it solves

Most embedded firmware starts the same way. Each peripheral gets a struct or a handful of globals, ISRs read and write those globals directly, and coordination between peripherals goes through shared atomics or ad-hoc flags. This works for a few peripherals. It collapses around the time the firmware has:

- Multiple ISRs reading and writing the same state.
- State machines whose transitions are scattered across ISRs and main-loop code.
- Cross-peripheral coordination (timer X drives DMA Y based on UART Z's state).
- A protocol layer above the peripherals that needs to issue commands and read status.
- A testing ceiling. Integration tests cover what fits on the bench, but the FSM and policy logic inside drivers can't be exercised in isolation, because every method touches registers directly.

The symptoms look like:

- A module of "statics" with dozens of `AtomicU32` / `SyncUnsafeCell` items at the top level. Each is referenced from three or four places. Ownership is implicit. Adding a new feature requires reading every file that touches the related atomics in order to understand the invariants.
- Hand-rolled seqlocks built out of multiple atomics that are conceptually one struct.
- ISRs that take several screens to read, alternating between hardware register polls, state machine transitions and statics manipulation.
- Multiple implicit state machines encoded as the *combination* of several boolean flags and counter values, with no single place that names the states or transitions.
- A protocol-level adapter ("this peripheral is a USB CDC", "this UART implements a custom protocol") that ends up holding peripheral state instead of just adapting it.
- Driver logic that can only be exercised by running the firmware end-to-end. A subtle FSM bug then needs a hardware repro, a logic analyzer and an afternoon, instead of a one-line unit test.

The pattern below is one way to keep the structure under control as the firmware grows past the "couple of peripherals" complexity ceiling.

## 2. The four-layer chip lib

The chip-specific firmware crate splits into four layers. Each layer has one reason to change, and dependencies run strictly downward.

| Layer | Location | Responsibility | Varies with |
| --- | --- | --- | --- |
| **Service** | `services/<name>.rs` | Adapt a protocol-side trait (defined in a chip-agnostic core) to driver method calls | The protocol stack above |
| **Driver** | `drivers/<name>/` | Own hardware state, expose a pure-method API, stay generic over its interface dependencies | Features and FSM logic |
| **Provider** | `provider/<role>.rs` (or `<role>/v<variant>.rs`) | Implement driver-defined interfaces over HAL primitives (production) or record calls (tests). Own per-peripheral init, including clock-gate enable | Role-to-peripheral allocation, chip variant (cfg-gated per project) |
| **HAL** | `hal/<peripheral>.rs` (or `<peripheral>/v<ip>.rs`) | Register access, peripheral primitives, chip-specific resource identifiers (pin enums, peripheral handles, configuration structs) | Peripheral IP version (multiple chips may share it, cfg-gated when they diverge) |

The dependency direction is strictly downward. Services depend on drivers, drivers depend on interfaces they define themselves, providers implement those interfaces and consume HAL, and HAL talks to the silicon. No layer reaches past the layer directly below it. A driver never imports HAL types or calls HAL functions directly, and a service never reaches past its bound driver.

Three small facades sit outside the stack:

- The **driver registry** owns static storage for installed driver *instances* and exposes typed accessors. Driver types themselves carry no statics. sec 9.1 covers it.
- The **provider facade** orchestrates hardware setup and deferred IRQ enable. Bringup goes through this single entry point. sec 9.4 covers it.
- The **IRQ vector binding** is a thin dispatcher that reads an interrupt-source flag, classifies it into a logical event, and calls a driver method through the registry. sec 8 covers it.

None of them is a layer of its own. They are orchestration surfaces over the four-layer stack.

### 2.1 Why the layers exist

Each layer corresponds to a thing that varies independently:

- **Chip variant** changes ripple into the provider's variant-specific files (the peripheral choice differs per chip) and may ripple into HAL when the peripheral IP version differs. Driver interfaces and driver logic stay unchanged across chip variants. That is the point of the provider seam (sec 5.6).
- **Protocol changes** ripple into services. Everything below stays unchanged.
- **Feature and FSM work** ripples into drivers. Providers and HAL stay unchanged.
- **Test substitution** ripples into providers only. Drivers are generic over their interfaces, so a test substitutes a fake provider without touching production code.

If a single change requires editing two layers at once, the layering is leaking. The typical cause is a chip-specific type in a driver method signature. The fix is to define a domain type at the driver layer (or hoist a shared primitive to a sibling location), so that the interface carries no HAL types.

### 2.2 Reading order

A system built this way reads top-down for orchestration or bottom-up for hardware:

- **Top-down**: service → top-level driver → composite routing → sub-drivers → interfaces → providers. This order follows "what the protocol asked for and how it became register writes."
- **Bottom-up**: HAL → providers → interfaces → driver methods → composite routing → service. This order follows "this register exists, so what consumes it?"

Each file can be read on its own. The IRQ vector binding file is read after the driver. It shows which hardware sources route to which driver methods.

### 2.3 Chip-agnostic drivers by construction

The four-layer split has a stronger consequence than "driver code stays unchanged across chip variants". Drivers are, by construction, unaware of any specific chip. Their imports name only their own trait surface (e.g., `drivers/traits.rs`) and Rust core. Chip-specific types never appear in a driver method signature, field or body. A second chip is a second provider set, and the entire `drivers/` tree compiles unchanged.

The unit-test seam (sec 6) shows this in the tree. `Driver<Fake>` and `Driver<Real>` are the same driver code with different providers, in the same way as `Driver<ChipA>` and `Driver<ChipB>` would be. The property generalizes from "swap a fake for a real provider" to "swap chip A's provider set for chip B's."

In hexagonal-architecture terms (sec 11), drivers are the **domain core** and providers are the bottom adapter ring. The convention makes drivers portable across chips for the same reason that hexagonal architecture makes the domain core portable across infrastructure. It is the same property, applied to portability across chips. In practice, this means that a mature multi-chip codebase can lift the entire `drivers/` tree into a chip-agnostic core crate next to the protocol stack, leaving only `provider/`, `hal/` and bringup in each chip-specific firmware crate. sec 2.4 describes that crate-level packaging.

### 2.4 Packaging across crates

The four-layer split is a module convention inside a single firmware crate, and that is enough for small projects. For projects with multi-chip support, long-term-support guarantees, or quality goals that benefit from machine-enforced layering, the same four layers map onto crates as well. In that form, the chip-family crate becomes an **orchestration crate**.

```
<project>-core            ← domain types, protocol stack, control loops - chip-agnostic
<project>-drivers         ← driver state machines + driver-trait surface - chip-agnostic
                            depends on <project>-core for domain types
<chip-family>             ← ORCHESTRATION CRATE
                            composes hal + providers + services + drivers (instantiated)
                            + ISRs + bringup into a running system
                            depends on <project>-core, <project>-drivers, <chip-family>-metapac
                            chip-variant feature flags forward to <chip-family>-metapac
boards/<board>            ← binary entry point
                            holds main() and the memory layout
                            depends on <chip-family>, pins one chip-variant feature flag
```

Two crate-level properties follow:

- **The driver crate is a pure library.** `<project>-drivers` defines driver types and their trait surfaces and nothing else. It has no registry, no concrete instances and no bringup. Drivers stay generic over their trait bounds, and the crate has no HAL dependency to import. Chip-agnosticity becomes a `cargo build` invariant.
- **The chip-family crate is the orchestration crate.** It holds everything that composes the system: HAL primitives, trait impls (providers), trait impls for core (services), the driver registry (`Drivers` struct holding concrete instances like `BusController<LinkEProviders>`), the bringup sequence, and the ISR vector binding. sec 2.5 covers its internal layout.

The consumer-owned-interface rule (sec 5.1) holds across crate boundaries. Driver traits are defined in `<project>-drivers`, not in `<chip-family>`. Providers in `<chip-family>` import the trait from `<project>-drivers` and implement it over local HAL primitives. This is dependency inversion across crates. The lower-level crate depends on the higher-level crate's interface.

The driver registry stays on the chip side and is not in `<project>-drivers`. Its cells hold concrete chip-side instantiations. In `osc-adapter-ch32`, the one cell holds `BusController<LinkEProviders>`, and `Pipe<Endpoints>` and `Led<DigitalOut>` are locals of the main loop, because no ISR reaches them. Putting the registry in the driver crate would force either a circular dependency (the driver crate names chip-side types) or an explosion of generic parameters (every accessor signature carries the full provider set). The orchestration crate therefore owns its registry. Each chip family has its own set of concrete driver instances, and that set belongs with the chip.

A second chip family is a new sibling orchestration crate with the same shape. It has its own HAL, providers, registry and bringup. `<project>-drivers` and `<project>-core` are unchanged. Board binaries select a chip family by depending on the corresponding orchestration crate.

The two forms compare as follows:

- **Single-crate firmware** has all four layers as modules in one crate. It has less ceremony. Chip-agnosticity is a code-review convention.
- **Multi-crate firmware** makes chip-agnosticity a build-time invariant. The driver crate cannot import HAL at all. Multi-chip support, layered review automation and long-term-support boundaries all become structural. This form is recommended when project longevity or quality discipline matters.

The split is mechanical once the role-shaped provider convention is in place. The cost is extra crate scaffolding (Cargo.toml, lib.rs entries). The gain is build-time enforcement of the architectural property that the convention is designed to provide.

### 2.5 Internal layout of the orchestration crate

Within the chip-family orchestration crate, files are grouped into top-level modules by shape. The split follows the layer model and adds an explicit module for the orchestration glue that the layer model leaves implicit. `osc-adapter-ch32` has three such modules. It has no service module (sec 7), because the protocol server of `osc-adapter-core` takes the engine as `&mut BusController<P>` and no protocol-side trait sits between them.

| Module | Shape | Contents | Reads from |
| --- | --- | --- | --- |
| `hal/` | Foundation | Peripheral IP primitives (register access) of the CH32V305: `dma`, `gpio`, `pfic`, `systick`, `usart`, `usbhs` and the rest | - |
| `providers/` | Impl (driver-facing) | Role-shaped impls of the `osc_bus_controller::traits` and `osc_adapter_core::traits` interfaces (`ring`, `deadline`, `tx_wire`, `usart_baud`, `frame_store`, `endpoints`, `digital_out`, `edges`) and the system providers (`clocks`, `pins`, `loader`) | `hal/` |
| `runtime/` | Orchestration | `registry.rs` (`Drivers` and the provider bundle `LinkEProviders`), `init.rs` (bringup sequence), `isr.rs` (handler bodies + `install_isrs!` macro), `run.rs` (main loop), `trap.rs` and `crash.rs` (vector-table backstops and the crash record) | All of the above |

Dependency flow (within the crate):

```
hal ── providers ── runtime::registry ── runtime::init
                                          runtime::isr
                                          runtime::run
```

The split rests on three observations:

- **Two shapes, kept apart.** Providers are *impls*. They fulfill the consumer-owned interfaces of the driver crates (`osc-bus-controller`, `osc-adapter-core`). Registry, init, isr and run are *orchestrators*. They hold, sequence or dispatch concrete instances. The two shapes never share a file. A provider file impls a trait for any consumer, and an ISR file names a specific driver to dispatch to.
- **One chip, one board, so the pin map is constants.** `providers/pins.rs` holds the pins as constants next to their rules. A crate that serves several boards would move the pin choices into a wiring schema typed with the HAL's pin types, with the values supplied by each board.
- **ISRs are peripheral-driver bindings, not role-shaped.** A handler names a specific peripheral *and* a specific dispatch target. That pairing is a one-off binding and not a reusable role. Therefore the ISRs are in `runtime/isr.rs` (next to `install_isrs!`) and not in provider files. A provider file impls `Deadline` for any consumer. The ISR file states "SysTick dispatches to `BusController::on_deadline` specifically." The target can also be a provider module when no driver logic is involved. The USART3 vector's break detection calls `RxRing::mark_break`, which records where the break lies in the receive ring. That is chip-side bookkeeping, and the engine only sees it as break positions in the ring.

**Chip-variant routing.** `osc-adapter-ch32` supports one chip variant, so its files stay flat (`hal/systick.rs`, `providers/deadline.rs`). A second variant splits each file that differs into a sub-directory with cfg-routed re-exports, at the HAL layer (`hal/<peripheral>/v<ip>.rs`) and at the provider layer (`providers/<role>/v<variant>.rs`, sec 5.6). The pattern is the same at both layers, so one mental model covers every chip-variant axis.

### 2.6 The role × abstraction grid

The crate stack of sec 2.4 describes one *bus role*. A project that ships both ends of a bus repeats the stack per role, and the crate names form a grid. The rows are the abstraction tiers (directories), and the columns are the roles (crate-name families). The roles are **servo** and **bus controller**. The servo is the bus device. The bus controller runs the wire and keeps the protocol timing. These are role names and not hardware kinds. A sensor node speaks the servo role without a motor, and products (`dev`, `adapter`) appear only at the board tier. The bus-controller column mirrors the servo column of [osc-servo-drivers](https://github.com/OpenServoCore/osc-servo-drivers/blob/main/docs/driver-pattern.md). It is spread over four repositories, and this one holds its chip lib and board bin:

| | bus controller |
|---|---|
| core lib (chip-agnostic) | `osc-bus-controller`, `osc-adapter-core`, `osc-adapter-protocol` |
| chip lib (orchestration) | `osc-adapter-ch32` |
| board bins | `osc-adapter-wchlinke`, a bin of `osc-adapter-ch32` (`boards/osc-adapter-wchlinke/`) |

`osc-adapter-protocol` holds the records that the protocol server of `osc-adapter-core` serves and that a client program builds and parses. It depends on no other crate of the column. It is the one crate of the column that a client depends on. A robot's main controller can run `osc-bus-controller` over its own chip lib, with no adapter crates.

Foundation crates, `osc-protocol` among them, belong to no column.

The grid has five laws:

1. **Depend downward only, within a column.** A board bin depends on its chip lib, and the chip lib on its core libs. Nothing depends sideways or upward.
2. **Never depend across columns.** The two ends meet only on the wire (`osc-protocol` encodes it) or inside a simulation that closes both ends. A bus-controller crate that imports a servo crate (or the other way around) is a layering bug.
3. **`hal::*` appears only in the `osc-*-ch32` orchestration crates.** This is the build-time invariant of sec 2.4, applied per role.
4. **Foundation crates stay end-neutral.** The shared row holds no servo-shaped or bus-controller-shaped types. Each end brings its own vocabulary.
5. **Roles compose on one die.** A limb gateway instantiates the servo stack toward its upstream bus and the bus-controller stack toward its downstream bus. The grid names roles and not chips, which is why the columns must never be merged.

## 3. The driver convention

A driver is a Rust type that owns hardware state. Its public surface is pure methods. There is no `handle(Command)` indirection and there are no per-driver `Event`/`Effect` enums. Operations are named for what they do, and signatures carry only the inputs and outputs they actually need.

The convention covers naming and role separation. It does not prescribe a shape:

- **Hardware events** are methods prefixed `on_*` (e.g. `on_idle`, `on_deadline`). They mutate state and may return an outcome value when something downstream needs to act on the transition. They never return `Result`, because a hardware event has already happened and can't be refused.
- **Software commands** are methods named for the operation (`arm`, `stage_baud`, `set`). They mutate state. They return `Result<T, E>` when the operation has a runtime failure mode that a caller might reasonably encounter and handle. Programmer-error invariants (call-order violations, double-install) become `debug_assert!`s and not `Error` variants.
- **Accessors** are methods named for what they expose (`window`, `last_tick`, `is_armed`). They take `&self` (or `&mut self` when truly necessary) and return primitives or small typed values. They have no transition coupling.

The driver is always fully valid after `new(...)`. The driver type itself carries no static storage and exposes no `install` / `get` methods. A separate registry handles the singleton lifecycle (sec 9.1). Tests construct drivers directly with fake providers. The registry exists only to give production code a place to keep installed instances.

The three categories are three different reasons to call into a driver, and they are kept distinct.

### 3.1 Events vs commands

The two differ in direction and not in shape:

- **Event** is something the hardware made happen. It originates in an ISR and is already true by the time the method runs. The method records the new state and may return an outcome for the composite or ISR to route elsewhere. Methods are named `on_*`.

  The `on_*` name describes the *logical event* and not the *peripheral that delivered it*. `on_tx_complete` is a logical event ("the transmission finished"), and `on_uart_tc` names the peripheral flag that signaled it. The same logical event may be delivered by a different mechanism on another chip variant (for example a timer compare-match instead of a USART status bit), and the driver's method should not change name when that happens. Naming events by the peripheral leaks chip variation into the driver's API.

- **Command** is something software wants. It originates in the main loop or a service. It may be rejected if it conflicts with the current state, and in that case the method returns `Result::Err`. Methods are named descriptively.

The same conceptual transition may originate from either direction. "Start transmitting" from a hardware compare-match is an event, and "start transmitting" from main-loop intent is a command. The driver's response often differs. The event has *already started* the transmission and the driver records that, while the command needs to verify that the state permits it before committing. Naming them differently keeps the distinction visible at every call site.

### 3.2 Accessors

Accessors are restricted to **stable observations**. A stable observation is a value that doesn't depend on a pending transition. Examples that qualify:

- A configuration scalar published by an earlier command.
- A monotonic counter incremented by an event.
- A bool capturing a long-lived state ("is the bus armed?").

Examples that *don't* qualify (return them from the relevant event method instead):

- "The most recent decoded packet" is a transition output.
- "What happened during the last IRQ" is also a transition output.
- "Internal byte buffer" leaks implementation. A command-style enqueue method or a named operation is preferred.

Before an accessor is added, the question is whether the value is *polled* (a stable observation, which is fine) or *consumed* (a transition output, which the event method returns).

### 3.3 Return values across drivers

When a method's return value is passed to another driver, particularly within a composite, it carries **primitives** and not driver-internal types. If two drivers need to exchange a value that is conceptually a struct, the struct is flattened into primitive fields at the source and reconstructed (or consumed field-by-field) at the receiver. This encapsulation rule keeps drivers independent. A downstream driver should never need to import an upstream driver's types.

## 4. Composite drivers

Drivers compose recursively. A top-level driver may contain sub-drivers as fields. Its method bodies route events to those sub-drivers and compose their return values:

```rust
pub struct Top {
    sub_a: SubA,
    sub_b: SubB,
    sub_c: SubC,
}

impl Top {
    pub fn on_external_trigger(&mut self) {
        // Decompose into the sub-driver event(s) this trigger affects.
        if let Some(value) = self.sub_a.on_triggered() {
            // Route a's outcome into b as an event.
            self.sub_b.on_data(value);
        }
    }

    pub fn do_work(&mut self, payload: Payload) -> Result<(), TopError> {
        self.sub_b.work(payload).map_err(TopError::SubB)
    }
}
```

The composite follows the same convention as its sub-drivers (`on_*` for hardware events, descriptive names for commands, accessors for observations), but its bodies route between children and do not mutate leaf state.

### 4.1 The composition rule

> **Sub-drivers are only reachable through their parent.** Sibling sub-drivers do not call each other directly. The parent owns the routing.

Without this rule, two sub-drivers acquire a hidden coupling that doesn't show up in either of their public surfaces. With it, all coupling is visible in the parent's method bodies.

### 4.2 The no-peer-to-peer rule for top-level drivers

> **Top-level drivers do not communicate with each other.**

If two top-level drivers would need to coordinate (for example, a motor driver consulting a sensor driver for thermal protection), they are not actually top-level. They become sub-drivers of a higher composite driver that coordinates them:

```
drivers/
  control/         ← new top-level
    mod.rs          composite: routes between motor and sensors
    motor.rs        was top-level, now sub-driver
    sensors.rs      was top-level, now sub-driver
```

The coordination is in the composite's method bodies. From the outside, `Control` exposes the same pure-method surface as any other driver.

A need for driver-to-driver calls means that two concerns belong together. The fix is either to compose them or to move the orchestration up to the protocol layer (see sec 7).

### 4.3 Sub-composites for disjoint borrows

The data-centric trait surface of sec 7.4 relies on the driver caching the request that drives the reply. When the cached request borrows one part of the driver's state and the reply path mutates another, the naive single-struct form runs into Rust's borrow checker. Returning `Item<'a>` from a method holds `&mut self` for as long as the item is held, and the reply call can't reborrow.

A **sub-composite** resolves this. Its job is to expose disjoint mutable halves:

```rust
pub struct Inner {
    a: HalfA,
    b: HalfB,
}

impl Inner {
    /// Disjoint borrow - both halves usable at once.
    pub fn split_mut(&mut self) -> (&mut HalfA, &mut HalfB) {
        (&mut self.a, &mut self.b)
    }

    // Forwarders for sequential single-half call sites.
    pub fn observe(&mut self) -> Option<Token> { self.a.observe() }
    pub fn act(&mut self, payload: Payload) -> Result<(), Error> { self.b.act(payload) }
}
```

The parent's hot path is closure-based. `split_mut` at the seam hands both halves to the dispatcher at once:

```rust
impl Top {
    pub fn poll<F>(&mut self, f: F)
    where
        F: for<'a> FnOnce(Item<'a>, &mut Handle<'_, /* ... */>),
    {
        let (a, b) = self.inner.split_mut();
        // ...derive context from a-side state...
        let item = a.materialize();
        f(item, &mut Handle::new(b, /* ... */));
    }
}
```

This is a different pattern from the coordinating composite that the rest of sec 4 describes. A coordinating composite owns the routing between sub-drivers in its method bodies (`Top::on_external_trigger → sub_a.on_triggered → sub_b.on_data` at the start of sec 4). A borrow-splitting sub-composite owns no routing, and the dispatcher closure does the routing. `split_mut` is the reason the type exists. The forwarder methods keep non-hot call sites compact.

A sub-composite fits when the cached context and the reply path of sec 7.4 split naturally into two halves of state. It does not fit when the borrow conflict can be reshaped away. Returning owned data instead of a borrow, or restructuring the trait method, often removes the need. Applied too widely, the pattern gives sub-composites that cost more than they help.

## 5. Interfaces and providers

A driver doesn't talk to hardware directly. It talks to one or more **interfaces** and is generic over the concrete type that implements each one. An interface is a Rust trait that describes what the driver needs done. The interfaces are defined next to the drivers. The implementations, called **providers**, are one layer below.

### 5.1 Drivers own their interfaces

The interface is a contract *written by the consumer*. It expresses what the driver wants done (set this output low, read the current tick count, apply this trim step to the clock) and not what the peripheral exposes. This direction has three consequences:

- **Driver-shaped methods, not peripheral-shaped.** An interface to "set a digital output" reads `fn set(&mut self, level: Level)`. The implementor is already bound to one specific output, and the driver issues a command. A peripheral-shaped equivalent, `fn set_level(pin: Pin, level: Level)`, makes the driver thread a pin identifier through every call and import a chip-specific `Pin` type just to compile. The driver-shaped form keeps the driver free of chip types entirely.
- **Narrow, per-driver interfaces.** Each interface declares only what one driver actually calls. A clock driver's "apply trim" interface doesn't expose the rest of the clock-controller registers. Reading the trait bounds on a driver shows exactly which hardware operations it depends on.
- **Domain types at the interface boundary.** A `Level` enum (high/low) is a domain concept. It has meaning at the driver layer and above. It is defined with the interface that uses it, not with the HAL. The HAL itself can take primitives (a `bool`), and the provider does the one-line translation.

The reverse direction, where HAL exposes traits and drivers consume them, is the conventional layered-HAL design. It works, but the trait surface ends up shaped by what the HAL chose to offer instead of by what the driver needs. That tends to produce wider traits than the consumer actually uses.

### 5.2 Providers implement interfaces over HAL or fakes

The provider layer holds the choice of *which peripheral plays each role*, and the bridge from the driver's trait surface to HAL primitives. Each interface has at least two implementations:

- **Production provider.** This is a small struct that holds whatever per-instance state is needed (often zero-sized for singleton peripherals) and dispatches each interface method into HAL functions. It is in `provider/`. The struct is thin on purpose. The production driver pays no size or speed cost (monomorphization plus `#[inline]` collapses the dispatch to a direct HAL call), and the file is the one place where the "this peripheral plays this role" decision is made.
- **Fake provider.** This is a test-only implementation that records calls into a log instead of touching hardware. Host-side unit tests use it. It is next to the production provider, gated `cfg(test)`.

Both satisfy the same interface, so they are interchangeable from the driver's perspective. Production code constructs the driver with the real provider, and tests construct it with the fake.

### 5.3 Naming

The provider layer is **role-shaped**. File names and type names both reflect the trait role and not the peripheral. This is the most useful sign of the convention. A directory listing of `provider/` reads as the catalog of driver-trait roles that the firmware fulfills.

- **Interface (trait)** - a capability-flavored name (`Monotonic`, `DigitalOut`, `DmaRing`, `UsartBaud`, `ClockTrim`). The name reads as something the driver wants done. The trait is defined in the drivers tree (e.g., `drivers/traits.rs`).
- **Provider module file** - `snake_case` of the trait name: `provider/monotonic.rs`, `provider/dma_ring.rs`. There is one file per role.
- **Provider type** - `PascalCase` of the trait name, the same word: `pub struct Monotonic;` inside `provider/monotonic.rs`. The fully-qualified path reads as a sentence. `provider::monotonic::Monotonic` says *"the Monotonic provider."* The peripheral choice (SysTick, TIM6, …) is in the file's *content* and not in its name.
- **Fake** - `pub struct Fake;` in the same file under `#[cfg(test)]`. It is resolved by path. `provider::monotonic::Fake` parses as *"the test fake for the Monotonic role."*

The trait and the provider type share a name, so the provider file imports the trait by fully-qualified path in the `impl` line and not with `use`:

```rust
// provider/monotonic.rs
pub struct Monotonic;

impl Monotonic {
    pub fn init() { /* claim and configure the peripheral */ }
}

impl crate::drivers::traits::Monotonic for Monotonic {
    const TICKS_PER_US: u32 = /* ... */;
    fn ticks(&self) -> u32 { /* HAL call */ }
}

#[cfg(test)]
pub struct Fake { /* recorded calls */ }
#[cfg(test)]
impl crate::drivers::traits::Monotonic for Fake { /* ... */ }
```

The verbosity stays in this one line per provider file. Every other call site reads `provider::monotonic::Monotonic` or imports the trait normally.

HAL is named along a different axis. HAL files are peripheral-IP-shaped (`hal/systick.rs`, `hal/timer/v3.rs`, `hal/usart/v1.rs`). A provider file imports HAL primitives by peripheral and calls them. The role-to-peripheral mapping is in the provider, and the peripheral primitives are in HAL.

### 5.4 Composition under interfaces

When a composite driver owns multiple sub-drivers, each sub-driver is generic over its own interfaces. The composite is generic over the union:

```rust
pub struct Top<I1, I2, I3>
where I1: InterfaceA, I2: InterfaceB, I3: InterfaceC,
{
    sub_a: SubA<I1>,
    sub_b: SubB<I2, I3>,
}

pub type ProdTop = Top<ProdA, ProdB, ProdC>;
```

The `pub type` alias keeps production call sites short. They say `ProdTop` instead of the generic form. Tests instantiate `Top<FakeA, FakeB, FakeC>` directly.

When the generic-parameter list grows past about four, a **super-interface** collapses them. The composite takes a single type parameter and reaches each leaf through an associated type:

```rust
pub trait Providers {
    type RoleA: InterfaceA;
    type RoleB: InterfaceB;
    type RoleC: InterfaceC;
}

pub struct Top<P: Providers> {
    sub_a: SubA<P::RoleA>,
    sub_b: SubB<P::RoleB, P::RoleC>,
}
```

Chip-side wiring is a single `impl Providers for ChipProviders { type RoleA = …; … }` block. The chip family keeps one ZST per role (one `providers/<role>.rs` file per leaf interface, sec 2.5), and the super-interface impl only names them. Tests follow the same shape, with one `TestProviders` ZST whose impl maps each associated type to its recording fake.

The role-shaped name (`Providers`, `Deps`, `Backend`, or whatever fits the project's vocabulary) is preferred over hardware-shaped names like `Chip`. The trait describes what the chip side provides to the driver and not the chip itself. Tests substitute it with no chip involved.

Leaves stay narrowly typed, so reading a leaf still shows exactly what hardware it depends on. The composite trades documentation-via-bounds for ergonomic call sites. The super-interface is introduced only when the parameter list actually hurts. It is an optimization and not the default shape.

The blanket-impl shape (`trait Chip: InterfaceA + InterfaceB {} + impl<T> Chip for T where T: InterfaceA + InterfaceB`) is an alternative, but it conflicts with the per-role provider files of sec 2.5, because it forces every leaf impl onto a single shared ZST. Associated types are preferred unless the chip family really has one ZST per peripheral group.

### 5.5 Provider categories and init responsibility

There are two kinds of providers:

- **Driver providers** implement a driver-trait and are consumed by generic drivers. Examples are `provider::monotonic::Monotonic` and `provider::dma_ring::DmaRing`. The driver holds one as a type parameter and calls trait methods.
- **System providers** are init-only bundles called once from the orchestrator. They expose no trait and are not consumed by drivers. They configure chip-wide preconditions that everything else depends on. Examples are `provider::clocks::Clocks` (clock tree setup), `provider::pins::Pins` (pin modes per board wiring) and `provider::interrupts::Interrupts` (interrupt-controller base config).

Both follow the same role-shaped naming convention (file = role, type = role).

**Init responsibility.** A driver provider owns *everything* required to make its claimed peripheral usable: the peripheral clock-gate enable (RCC ENR bit, or the chip's equivalent), peripheral mode/baud/IRQ-config writes, and any one-shot register setup. System providers own chip-wide preconditions (clock tree, pin modes, interrupt-controller base).

The cohesion rule is:

> The provider that decides to use peripheral X for its role is the one that enables X's clock gate and configures X.

This keeps the peripheral allocation decision and its setup code in the same file. A multi-chip swap (sec 5.6) then touches one file. The replacement provider enables whichever peripheral *it* picks. Conversely, no init code in bringup or other files reaches into a peripheral that "belongs" to a provider.

IRQ enable is the one exception. It is deferred to a separate facade phase, so that handlers are installed before vectors can fire. sec 9.4 has the contract.

### 5.6 Multi-chip variants

When a codebase supports more than one chip variant, the provider layer is the chip-variant boundary. Driver code stays variant-agnostic, because its trait bounds don't change, and the provider type keeps its role name at the import surface (`provider::monotonic::Monotonic`). The concrete chip-specific implementations are inside.

The convention extends to a sub-module per role:

```
provider/
  monotonic.rs            ← variant dispatcher (or monotonic/mod.rs)
  monotonic/
    v00x.rs               ← variant A impl
    v30x.rs               ← variant B impl
```

The dispatcher cfg-routes the re-export:

```rust
// provider/monotonic.rs
#[cfg(feature = "chip-v00x")] mod v00x;
#[cfg(feature = "chip-v00x")] pub use v00x::Monotonic;

#[cfg(feature = "chip-v30x")] mod v30x;
#[cfg(feature = "chip-v30x")] pub use v30x::Monotonic;
```

The gate uses whatever chip feature flags the project already has (typically the same flags exposed by the chip-support crate). A single-chip project uses the flat form (`provider/monotonic.rs`), and a multi-chip project uses sub-modules. Drivers, the registry and the `Provider` facade are unchanged either way. The variant axis is entirely inside each role module.

Two chips with the same IP for a peripheral can share a HAL file (`hal/timer/v3.rs`) but still differ at the provider. For example, one chip picks SysTick for `Monotonic` and the other picks a timer. The provider encodes the choice, and HAL provides the IP-shaped primitives.

System providers follow the same sub-module pattern when their setup is chip-specific (`provider/clocks/v00x.rs`, `provider/clocks/v30x.rs`). Clock tree, pin alternates and interrupt-controller base config typically vary more across chips than driver-trait providers do, so multi-chip projects often split system providers into sub-modules first.

The variant-routing pattern extends beyond providers to the HAL files. sec 2.5 covers it at both layers.

When variant counts grow large enough that the per-chip-family cfg gates become unwieldy, or when chips diverge enough that providers don't usefully share a file, the next step is to split chip families into separate crates. sec 2.4 describes that packaging.

## 6. Unit testing via provider swap

The interface/provider split exists mainly so that driver logic is unit-testable on the host, without an MCU, without a simulator and without writing integration-style harnesses. Tests construct a driver with fake providers, drive it through a scenario, and assert on the recorded calls and the driver's resulting state.

### 6.1 What this looks like

A leaf-driver test:

```rust
#[test]
fn arming_drives_output_low_then_high() {
    let fake = FakeDigitalOut::default();
    let mut driver = SomeDriver::new(fake);
    driver.arm();
    assert_eq!(driver.provider().ops(), &[Op::Set(Level::Low), Op::Set(Level::High)]);
}
```

The fake records every method call in order. The test asserts on the call sequence, the call arguments, or the resulting state of the driver, whichever the driver under test is responsible for.

For composite drivers, a single fake-host struct hands out per-resource fake providers that share an underlying log. The composite test constructs one host, asks it for each sub-driver's fake, and inspects the combined log:

```rust
#[test]
fn workflow_dispatches_to_both_sub_drivers() {
    let host = FakeHost::default();
    let mut top = Top::new(
        host.interface_a(),
        host.interface_b(),
    );
    top.do_workflow();
    assert_eq!(host.log(), &[expected_op_1, expected_op_2, expected_op_3]);
}
```

The host pattern keeps tests manageable even when a composite consumes several interfaces. There is still one fake to construct and one log to inspect.

### 6.2 What's testable at the driver layer

Most of what drivers actually do is testable there:

- **State machine transitions.** Every `on_*` method moves the driver through its FSM, and tests cover the transition graph and its edges.
- **Command rejection.** Methods return `Result::Err` when the state forbids them, and tests assert the rejection under each disallowed state.
- **Integrators, filters, schedulers.** Driver-owned math (drift correction, scheduling deadlines, retry counters, hysteresis) is pure, given a fake for the time source.
- **Composition routing.** A composite's `on_*` methods dispatch to children, and tests verify the routing with fakes that record receipt.

### 6.3 What's not testable at the driver layer

- **Actual peripheral behavior.** Register-write side effects, hardware-bounded timing, electrical signaling. These need integration tests on real hardware.
- **Provider correctness.** The production provider's translation from interface call to HAL function. It is tested at the provider layer (small surface, mostly mechanical) or by running the firmware on hardware.
- **ISR-priority races.** Any concurrency between ISRs sharing a driver. This is out of scope for host tests and needs hardware or a model checker.

The split is intentional. Driver-layer host tests catch the bugs that show up in FSM and policy logic, which are by far the largest class of bugs in firmware of this shape. Hardware-shaped tests catch hardware-shaped bugs, and the host tests do not try to replace them.

### 6.4 Fakes are providers too

Fake providers are in the same `provider/` layer as production providers, gated `cfg(test)`. They satisfy the same interfaces. The driver sees no difference between them. In the layering, the provider layer is the testability seam by design. The fakes are a second kind of provider, parallel to the production one, and not a separate "mock layer" added on top. That is why the interface/provider split is part of the architecture and is not added later, when tests get hard to write.

## 7. Services

Services are **adapters** between protocol-side traits (defined in a chip-agnostic core) and driver methods. They are thin:

```rust
// Protocol-side trait, defined in the chip-agnostic core:
pub trait SomeBus {
    fn send(&mut self, payload: Payload);
    fn poll(&mut self) -> Option<Request<'_>>;
}

// Chip-specific service:
pub struct SomeBusAdapter;

impl SomeBus for SomeBusAdapter {
    fn send(&mut self, payload: Payload) {
        let _ = unsafe { Drivers::top() }.send(|buf| serialize(payload, buf));
    }

    fn poll(&mut self) -> Option<Request<'_>> {
        unsafe { Drivers::top() }.poll()
    }
}
```

(`send` carries data and no scheduling, as sec 7.4 describes. The driver derives wire timing from the request it polled. `poll` returns decoded protocol-domain values and not raw bytes. Anything wire-shaped stays in the driver.)

The example is a complete service. Each method:

1. Acquires access to the driver.
2. Translates protocol-level arguments to driver method calls.
3. Translates the driver result back to the protocol-level return type.

(Services and providers both adapt between two type universes, which is what they share with hexagonal-architecture adapters. The two roles don't conflict. The **providers** of sec 5 bridge driver interfaces to HAL, and **services** bridge protocol traits to driver methods. The struct name `SomeBusAdapter` is the convention for service implementations. It is a name choice and does not identify a layer.)

### 7.1 The 1:1 rule

> **Each service binds to exactly one top-level driver.**

If a service needs to call methods on two different top-level drivers to fulfill its trait, the no-peer-to-peer rule (sec 4.2) applies, and those drivers are composed into a higher one. The 1:1 rule keeps services trivial. Every method has exactly one driver to delegate to.

### 7.2 Why services aren't drivers

Drivers could implement the protocol traits directly and skip the service layer. They don't, for these reasons:

- Drivers are in the chip-specific tree, which knows about registers, DMA channels and IRQ priorities.
- Protocol traits are in the chip-agnostic tree, which knows about packet formats and schedule semantics.
- Mixing them couples the driver to the protocol and defeats the chip-agnostic split.

The service layer is the *anti-corruption layer* between two type universes. It is thin because it only translates types. The work is in the driver, and the policy is in the protocol stack.

### 7.3 Cross-domain orchestration

> **Orchestration that spans multiple devices belongs to the protocol layer (or main loop), not to any driver.**

For example, a control-table Write touches a configuration field that should both be persisted to non-volatile storage *and* trigger a runtime reconfiguration. The protocol layer's Write handler does this:

```rust
self.persist.stage(addr, bytes)?;
if addr == BAUD_ADDR { self.events.send(Event::SetBaud(decode(bytes))); }
self.bus.send(Status::Empty { /* ack */ }, schedule);
```

These are three service calls. None of the underlying drivers knows that the others exist. The orchestration knowledge ("this address means persist and also signal") is protocol-level, so it belongs to the protocol layer.

This is the rule of sec 4.2, stated from the other direction. Drivers don't reach across, and the layer that knows about both concerns is responsible for the coordination.

### 7.4 Data-centric trait surfaces

Service traits should be **data-centric**. A data-centric method carries *what* to do and not *how to position it on the wire*. Scheduling, slot positioning, retry timing, framing details and any other "where/when on the wire" concern belong inside the driver whenever the driver has the cached request state to derive them.

The driver already holds the request that drives the response (the polled token, the parsed command, the wire-end tick). Extending that cache to derive positioning is natural and keeps the service trait shaped purely by the protocol. The dispatcher then reads as straight protocol logic. Every method call is "reply with this Status" or "reply with this slot," and nothing about timing or framing leaks into the protocol layer.

A trait method *should* take a scheduling parameter when the protocol really lets the consumer decide (a retry policy chosen by the caller, a deadline that originates above the driver, a deferred-send queue that the protocol layer manages). When the protocol determines the schedule from the *received request* (slot positioning, response delay, chain-CRC anchor), the driver derives it from cached state and the trait stays clean.

A symptom of the wrong split is a `Schedule` struct (or a similar record of "where on the wire") threaded through every send method. If the driver can compute that struct from state it already keeps for other reasons, the parameter is leaking driver knowledge into the service interface.

When the cached request and the reply path touch disjoint parts of driver state, sec 4.3 covers the implementation seam.

## 8. Hardware demultiplexing

The IRQ vector binding file is structurally minimal. Each ISR is a small dispatcher that reads the hardware status register, classifies it into logical events, and calls into one or more drivers.

```rust
// runtime/isr.rs - vector binding
pub fn on_some_peripheral() {
    let status = peripheral_status();
    let driver = unsafe { Drivers::top() };

    if status.condition_a() { driver.on_condition_a(); }
    if status.condition_b() { driver.on_condition_b(); }
    if status.condition_c() { driver.on_condition_c(status.detail()); }
}
```

The file does two things:

- Resolves the hardware vector to a driver.
- Splits a multi-source IRQ into discrete logical events.

It is **not** the place to:

- Mutate driver state.
- Make routing decisions between drivers.
- Hold its own state across invocations.

If an ISR is doing more than the dispatcher shape above, the work probably belongs inside the relevant `on_*` method on the driver. If routing complexity is creeping into the ISR (e.g., "if driver A's method returns X, then call driver B"), it belongs in the composite driver's `on_*` method and not in the ISR.

### 8.1 Single-source IRQs

When an IRQ has a single logical source (a dedicated timer compare match, a dedicated DMA channel), the ISR collapses to one line:

```rust
pub fn on_dedicated_timer() {
    unsafe { Drivers::top() }.on_deadline();
}
```

In hot-path cases where the dispatcher's overhead matters, the ISR can call the relevant sub-driver directly instead of going through the composite. This is a deliberate exception to the composition rule, and the call site gets a comment that says so. It is an optimization and not the default shape.

## 9. Registries and facades

Driver types are pure (no statics), and provider types are decision-free at the import site (the peripheral choice is hidden inside the file). Production firmware still needs two pieces of orchestration: a place to hold installed driver *instances* and reach them from ISRs (sec 9.1, the **driver registry**), and a single entry point for hardware setup + deferred IRQ enable (sec 9.4, the **provider facade**). sec 9.5 states the HAL access rule for both.

### 9.1 The driver registry

Driver types are pure. They own state, expose methods, and know nothing about being singletons. Production firmware still needs a place to hold installed driver *instances* and a way to reach them from ISRs and main-loop code. That place is the **registry**. The registry is a single facade type that owns one static cell per instance and exposes typed accessors.

```rust
use core::cell::SyncUnsafeCell;

struct Cells {
    top: SyncUnsafeCell<Option<Top>>,
    aux: SyncUnsafeCell<Option<Aux>>,
}

static CELLS: Cells = Cells {
    top: SyncUnsafeCell::new(None),
    aux: SyncUnsafeCell::new(None),
};

pub struct Drivers;

impl Drivers {
    /// # Safety
    ///
    /// Bringup-only, before any IRQ unmasks, and called exactly once.
    pub unsafe fn install(/* construction args */) {
        // SAFETY: no IRQ runs yet, so nothing else holds the cell.
        let top = unsafe { &mut *CELLS.top.get() };
        debug_assert!(top.is_none(), "Drivers: top already installed");
        *top = Some(Top::new(/* args */));

        // SAFETY: as above.
        let aux = unsafe { &mut *CELLS.aux.get() };
        debug_assert!(aux.is_none(), "Drivers: aux already installed");
        *aux = Some(Aux::new(/* args */));
    }

    /// # Safety
    ///
    /// Bringup installs `top` before any ISR runs. Access follows the
    /// driver's IRQ-priority contract documented at the call site.
    #[inline(always)]
    pub unsafe fn top() -> &'static mut Top {
        // SAFETY: the caller follows the IRQ-priority contract, so this is
        // the only live `&mut`.
        let cell = unsafe { &mut *CELLS.top.get() };
        debug_assert!(cell.is_some(), "Drivers::top() before install");
        // SAFETY: bringup ensures Some before any ISR fires.
        unsafe { cell.as_mut().unwrap_unchecked() }
    }

    // ...one accessor per instance.
}
```

The shape has three properties:

- **Driver types are decoupled from singleton lifecycle.** A driver named for its *mechanism* (a generic LED controller, a generic counter) can be instantiated as many times as the firmware needs. Adding a second instance is one cell + one accessor, and the driver type doesn't change. A driver that hosts its own static cell tends to absorb its usage into the type name ("status LED" instead of "LED"), because the type *is* the singleton.
- **Each instance has its own cell, not a shared `&mut Drivers`.** This preserves borrow independence. An ISR mutating one driver and the main loop mutating another don't pass through a shared mutable reference to the registry, so there is no aliasing UB, even at the conceptual level. The registry struct itself is a ZST, and the cells are the storage.
- **Tests bypass the registry entirely.** Unit tests construct driver types directly with fake providers, with no `install`, no `get` and no `unsafe`. The registry is a production-only artifact for singleton management, and the testability seam of sec 5-6 is unaffected by it.

The two-layer `Option<Driver>` inside each cell means that `Driver::new(...)` never returns a half-constructed object. The "is it installed?" question is asked once per access, at the registry accessor. It is `debug_assert`-checked in dev and uses `unwrap_unchecked` in release (sound because bringup must run before any IRQ).

### 9.2 Access discipline

The discipline beyond install depends on the runtime model. For a no-RTOS firmware where ISRs share a single priority level and don't preempt each other (or use cooperative scheduling), the rules are:

- **From an ISR at the shared priority**: `Drivers::foo()` is safe because no other code at the same priority can preempt.
- **From the main loop**: `Drivers::foo()` is safe only after disabling the relevant ISRs around the access, or if the access only touches state that the ISRs never mutate. Read-only accessors are usually safe without IRQ masking, and mutating commands typically need a masked critical section.

Every `unsafe { Drivers::foo() }` site makes a contract claim. The discipline is:

1. State the contract once, in the accessor's `# Safety` doc section.
2. Add site-level comments only when the call site deviates from the default discipline.
3. Restrict all mutation to driver methods (no raw field access from outside).

If the project uses RTIC, an async executor, or another framework that provides safer ownership patterns, those should be preferred. The registry with `SyncUnsafeCell<Option<Driver>>` cells is the floor. It works without runtime support but requires discipline.

### 9.3 Cross-cell coordination

Most coordination goes through the composite-driver routing of sec 4. The remaining cases are where two independent top-level drivers need to exchange a value, and per sec 4.2 that should be rare. When it does happen, the channel is one of:

- An atomic flag/counter, when the value is a scalar.
- A small lock-free queue or `SyncUnsafeCell<Option<T>>` with seqlock semantics, when the value is a struct.

These cross-cell channels sit next to the registry's instance cells but are not part of it. The registry holds driver instances and not communication channels. More than one or two such channels is a sign to reconsider whether the two drivers should be composed.

### 9.4 The provider facade

The provider facade mirrors the driver registry, but for *hardware setup* instead of *runtime access*. Bringup goes through a single entry point that orchestrates every provider's init in a fixed order, then runs `Drivers::install` to populate the cells, then enables IRQs last.

```rust
pub struct Provider;

impl Provider {
    /// Sets up hardware. Does NOT enable IRQs.
    ///
    /// # Safety
    ///
    /// Bringup-only, called exactly once before `Drivers::install`.
    pub unsafe fn init(/* wiring, defaults */) {
        // System providers - chip-wide preconditions
        clocks::Clocks::init();
        pins::Pins::init(/* wiring */);
        interrupts::Interrupts::init();

        // Driver providers - peripheral clock-gate enable + mode/config writes
        monotonic::Monotonic::init();
        dma_ring::DmaRing::init();
        usart_baud::UsartBaud::init(/* baud */);
        clock_trim::ClockTrim::init();
        // Multi-instance providers (e.g., digital_out per pin) are constructed
        // inside Drivers::install, not here.
    }

    /// # Safety
    ///
    /// Called AFTER `Drivers::install`. Cells must be populated before any
    /// vector unmasks.
    pub unsafe fn enable_irqs() {
        dma_ring::DmaRing::enable_irq();
        usart_baud::UsartBaud::enable_irq();
        // …one call per provider that fires an IRQ
    }
}
```

Bringup is three lines with a structural contract:

```rust
pub unsafe fn bringup(/* wiring, defaults */) {
    Provider::init(/* … */);          // hardware powered + configured
    Drivers::install(/* … */);        // handlers ready
    Provider::enable_irqs();          // IRQs hot
}
```

The contract is *hardware powered + configured → handlers ready → IRQs hot.*

The facade differs from the driver registry in three intentional ways:

- **No cells, no storage.** Provider types are zero-sized, so there is nothing to store. `Provider` is only a namespace + init entry point.
- **No accessors.** `Drivers::install` reaches directly into provider types (e.g., `provider::monotonic::Monotonic`) to construct driver instances. Routing those through `Provider::monotonic()` would only rename the same unit struct.
- **`init` vs `install` verb.** `install` implies storage (cells), and `init` implies setup. The layer names stay symmetric (`Provider` ↔ `Drivers`), and the method verbs differ because the work differs.

**Init-order discipline.** System providers run first. The clock tree must exist before any peripheral is configured, and pin modes must be set before any peripheral that drives those pins comes up. Driver providers follow. Each driver provider's `::init()` performs the clock-gate enable + peripheral configuration writes, and IRQs stay masked. After `Drivers::install` populates the cells, `Provider::enable_irqs` unmasks the vectors.

### 9.5 Chip-agnosticity boundary

Drivers stay chip-agnostic because they have no path to chip-specific types. The enforcement model differs by packaging.

**Single-crate firmware.** Chip-agnosticity is a code-review convention. `hal::*` imports are confined to the `provider/` layer, and a `use crate::hal::` outside `provider/*` is a layering violation. The rule can be checked with grep and enforced with a lint, but in the end it rests on review discipline.

**Multi-crate firmware (recommended for long-lived projects).** Chip-agnosticity is a `cargo build` invariant. The driver crate (`<project>-drivers`) has no dependency on the chip-family crate, so it cannot import HAL at all. Within the chip-family orchestration crate, HAL is an internal module, and providers, runtime and ISR bodies all use it as needed. There is no within-crate HAL access rule. The boundary that matters is the crate edge.

The multi-crate form is preferred where chip-agnosticity actually matters, because the invariant is structural instead of social. Review still catches local quality issues (provider ergonomics, leaky type signatures), but the foundational property (drivers cannot see HAL) holds without anyone having to check.

Three downstream properties hold under either form:

- **Drivers stay generic** over their trait bounds, so unit tests substitute `Fake` providers without touching driver code.
- **Chip variants are handled in providers** (sec 5.6) and in HAL files, and never in driver bodies. sec 2.5 covers the variant-routing pattern at both layers.
- **Bringup carries no chip knowledge of its own.** Its body names which providers exist and the order they init in, and not which registers they touch.

**ISR vector bodies** (sec 8) dispatch through `Drivers::*` to driver methods. In the multi-crate form, ISR bodies are in `runtime/isr.rs` inside the orchestration crate and import HAL directly to ack hardware flags (read NDTR, clear HT/TC, sample EXTI pin), with no restriction within the orchestration crate. In the single-crate form, ISR HAL access is typically routed through a provider method, which keeps the within-crate rule local. The ISR's job (dispatch to a driver) is the same either way. Only the location of the ack code differs.

## 10. Worked example - abstract UART bridge

The example is hypothetical. A chip implements a serial protocol over a UART, with a half-duplex direction-control GPIO, hardware-timed transmit triggering from a timer, and clock-drift calibration based on observed receive timing.

The hardware concerns are:

- UART RX and TX framing.
- A timer that schedules TX firing.
- A GPIO that gates the half-duplex direction.
- A clock-rate calibration loop based on RX byte arrival timing.

The protocol concerns, in a chip-agnostic core, are:

- Decode incoming packets, dispatch to handlers, emit replies.
- Decide when to persist configuration changes.

### 10.1 Mapping to drivers

The hardware concerns compose into one top-level driver because they share the UART's timing model:

```
drivers/
  bus/
    mod.rs       Bus composite - routes events between sub-drivers
    rx.rs        BusRx - RX byte buffer, IDLE detection, drift observation
    tx.rs        BusTx - TX buffer, fire scheduling, direction GPIO
    clock.rs     BusClock - rate constants, pending re-tune values
```

Each sub-driver exposes pure methods. The composite (`Bus`) has them too, but its bodies route between children and do not mutate leaf state:

```rust
impl Bus {
    pub fn on_uart_idle(&mut self) {
        if let Some(wire_end_tick) = self.rx.on_uart_idle() {
            // Wire-end is the input to TX's fire scheduling.
            self.tx.on_wire_end(wire_end_tick);
        }
    }

    pub fn on_timer_match(&mut self) {
        self.tx.on_fire_deadline();
    }

    pub fn on_uart_tc_completed(&mut self) {
        if self.tx.on_tc_completed().released() {
            self.clock.apply_pending();
        }
    }

    pub fn on_uart_rx_error(&mut self, flags: RxErrorFlags) {
        self.rx.on_error(flags);
    }

    pub fn send_reply<F>(&mut self, writer: F) -> Result<(), BusError>
    where
        F: FnOnce(&mut [u8]) -> usize,
    {
        // The Bus already cached the request that produced this reply
        // (`self.rx.last_request()`), so it derives wire-end tick + slot
        // offset + chain-CRC anchor internally. The caller hands data; the
        // bus places it. See sec 7.4 for the underlying principle.
        self.tx.arm(writer).map_err(BusError::Tx)
    }

    pub fn stage_baud(&mut self, rate: BaudRate) -> Result<(), BusError> {
        self.clock.stage_baud(rate).map_err(BusError::Clock)
    }

    pub fn rx_window(&self) -> Option<&[u8]> {
        self.rx.window()
    }
}
```

The wire diagram is one file of method bodies. Reading the `Bus` impl shows every cross-component interaction in the system. The sub-drivers stay independent and unaware of each other.

### 10.2 Mapping to providers

Each driver-trait that the `Bus` sub-drivers consume has a provider file under `provider/`:

```
provider/
  monotonic.rs      Monotonic    - tick source for fire scheduling
  usart_baud.rs     UsartBaud    - claims the UART and sets baud
  dma_ring.rs       DmaRing      - claims a DMA channel for the RX byte ring
  digital_out.rs    DigitalOut   - drives the TX-direction GPIO (multi-instance)
  clock_trim.rs     ClockTrim    - applies clock-rate trim steps
  clocks.rs         Clocks       - (system) clock tree
  pins.rs           Pins         - (system) pin modes per board wiring
  interrupts.rs     Interrupts   - (system) IRQ controller base
```

The orchestrator reduces bringup to three lines:

```rust
pub unsafe fn bringup(wiring: &Wiring, defaults: &Defaults) {
    Provider::init(wiring, defaults);   // hardware powered + configured
    Drivers::install(wiring, defaults); // handlers ready
    Provider::enable_irqs();            // IRQs hot
}
```

If the example were ported to a second chip variant where the UART is on a different peripheral block, only `provider/usart_baud.rs` (and possibly its `vNNx.rs` sub-files per sec 5.6) changes. `drivers/bus/*` is untouched.

### 10.3 Mapping to ISRs

```rust
// runtime/isr.rs
pub fn on_uart() {
    let status = uart_status();
    // SAFETY: see Drivers::bus.
    let bus = unsafe { Drivers::bus() };
    if status.has_rx_error() { bus.on_uart_rx_error(status.rx_flags()); }
    if status.idle()         { bus.on_uart_idle(); }
    if status.tc()           { bus.on_uart_tc_completed(); }
}

pub fn on_timer_compare() {
    unsafe { Drivers::bus() }.on_timer_match();
}
```

The two ISRs together are about a dozen lines. Each one does one thing.

### 10.4 Mapping to a service

```rust
// services/bus.rs
pub struct BusAdapter;

impl ProtocolBus for BusAdapter {
    fn rx_window(&mut self) -> Option<&[u8]> {
        unsafe { Drivers::bus() }.rx_window()
    }

    fn send(&mut self, packet: Packet<'_>, schedule: Schedule) {
        let _ = unsafe { Drivers::bus() }.arm_reply(
            |buf| serialize(packet, buf),
            schedule,
        );
    }
}
```

The protocol layer's dispatcher consumes `ProtocolBus` and knows nothing about UARTs, timers or GPIOs. The service only translates types. If the same protocol runs on a different chip with different peripherals, only the providers change (and possibly the driver, if the hardware concerns diverge enough). The protocol stack is identical.

## 11. Related patterns and origins

This convention is built from established patterns and is not a new design. The components map roughly as follows:

- **Command Query Responsibility Segregation (CQRS).** This is the mutating-command / read-only-query split. Commands here are pure methods instead of reified message objects, but the read/write separation is the same. CQRS is long established in distributed systems and DDD.
- **Domain events.** `on_*` methods are the *intake* of domain events, and their return values are the *output*. Mealy-machine outputs from event-sourced systems map directly.
- **Hexagonal architecture / Ports and Adapters.** Drivers are the domain core. The interface/provider split in sec 5 applies Cockburn's ports-and-adapters directly at the module level. The "interface" in this doc corresponds to a "port" in hexagonal vocabulary. What hexagonal calls an "adapter", this doc calls a **provider**. The rename stresses the role-shaped naming convention (the file and the type are both named for the role) and avoids a collision with the term used for services. Services play the analogous role one layer up, adapting protocol traits to driver methods.
- **DDD aggregates.** A composite driver is an aggregate root, and sub-drivers are entities reachable only through the aggregate. The "no sibling access" rule is the aggregate-boundary rule.
- **Active Object** (Samek, *Practical Statecharts in C/C++*). This is the most embedded-specific analog. Each active object is a state machine with an event queue, composed hierarchically, with no direct peer access. It is used heavily in safety-critical embedded systems.
- **Four-layer chip stack.** The services / drivers / providers / HAL split is more structured than the typical drivers-on-top-of-HAL embedded layering. The provider layer is the explicit dependency-inversion seam. Drivers depend on interfaces they define themselves and not on HAL. That is what makes driver logic testable without hardware *and* what makes drivers chip-agnostic by construction (the chip choice is in providers, not in drivers).

In actor-based frameworks (Erlang/OTP, Akka, Drogue Device), the same shape appears with asynchronous message passing instead of synchronous method calls. This pattern applies actor-style discipline *synchronously*, which fits firmware where the cost of queues and an executor outweighs their decoupling benefit.

The single reference that best captures the embedded version of this pattern is Miro Samek's *Practical UML Statecharts in C/C++*. It describes the active-object + hierarchical-state-machine + no-peer-access combination in C, with deep treatment of the embedded constraints (memory, latency, determinism).

## 12. When this pattern fits, and when it doesn't

### 12.1 Use it when

- The firmware has three or more peripherals that interact non-trivially.
- A protocol stack sits above the peripherals and needs to remain chip-agnostic.
- Multiple ISRs share state and the coordination is already painful or about to become so.
- The codebase has a multi-year lifetime, so discipline up front pays off over time.
- The project wants driver logic covered by host-side unit tests instead of relying only on hardware integration tests.
- The team will grow, or onboarding new contributors is a concern. The pattern is unusually self-documenting, because reading any one file gives a complete picture of one concern.

### 12.2 Don't use it when

- The firmware is small enough that a single struct with methods would do. For a blinker, a thermostat or a one-peripheral data logger, the ceremony costs more than it saves.
- The project uses a framework (RTIC, Embassy with async, Zephyr) that provides better ownership and scheduling primitives. Those primitives are the better choice. The pattern is the floor for "no framework available", and frameworks raise the floor.
- The hot path is so tight that even the dispatch overhead of `Top::on_event_x()` matters. (For most ISR work this isn't true, because the dispatch is a tail call. But cycle-budget-bound ISRs may need to inline directly into sub-drivers, breaking the composite-routing rule as a deliberate optimization.)
- The protocol layer is trivial or absent. The service-as-adapter benefit only pays off when there is a chip-agnostic protocol on the other side. Without one, services are pure overhead.

### 12.3 Trade-offs to accept

- **Translation boilerplate.** Return values pass between drivers as primitives, which means flattening structs at one boundary and rebuilding them (or consuming them field-by-field) at the next. Most of this is a few lines per transition.
- **Discipline-by-convention, not by compiler.** The contract is a naming convention. Rust can't enforce "no sibling sub-driver access," "services are 1:1 with top-level drivers," or "use `on_*` for hardware events." A doc comment per module stating the convention, plus code review, is the enforcement mechanism. A team that doesn't read the convention will erode it, and a team that does will find that the pattern reinforces itself.
- **Generic-parameter propagation.** Drivers carry one type parameter per interface they consume, and composites carry the union. A `pub type` alias hides the verbosity at production call sites, but compile errors and IDE hovers show the long form. The cost is verbosity at compile time and not at runtime. Production providers are typically zero-sized, so monomorphization plus `#[inline]` makes the provider dispatch identical to a direct HAL call.
- **One more layer of files.** The provider layer adds one file per driver-trait role (plus the fake alongside, cfg(test) in the same file). The cost is fixed, because providers don't grow per driver, and it buys the testability seam. It is still a real addition to the file tree.

## 13. Summary

The convention has six rules:

1. **Drivers own hardware state.** They expose pure methods: `on_*` for hardware events (named for the logical event, not the peripheral that delivered it), descriptive names for commands, accessors for stable observations. Programmer-error invariants are `debug_assert!`s, and runtime failures return `Result`.
2. **Composite drivers route between sub-drivers.** Sub-drivers are reachable only through the parent.
3. **Top-level drivers do not communicate with each other.** If two would need to, they are composed into a higher driver.
4. **Services adapt protocol traits to drivers.** Each service binds to exactly one top-level driver. Services are thin, and their trait surfaces stay **data-centric** (sec 7.4). Scheduling and wire-positioning info that the driver can derive stays inside the driver.
5. **Cross-domain orchestration belongs to the protocol layer**, never to drivers.
6. **Drivers are generic over driver-defined interfaces, and providers implement them.** Production providers wrap HAL calls, and fake providers record calls for tests. Driver logic is unit-testable on the host without hardware, and drivers are chip-agnostic by construction (the chip choice is in providers).

The four layers, top to bottom:

- **Services** - adapt protocol traits to driver method calls.
- **Drivers** - hierarchical pure types with pure-method APIs, generic over their interfaces. They have no statics and no `install` / `get` on the type. They are chip-agnostic.
- **Providers** - implement driver interfaces over HAL primitives (production) or recording stubs (test). File and type names are role-shaped. Each provider owns its per-peripheral init, including clock-gate enable.
- **HAL** - peripheral-IP-shaped register access and resource identifiers, cfg-gated when the IP version differs across chips.

Three facades sit outside the layers:

- **Driver registry** (sec 9.1) - owns one static cell per driver *instance* and exposes typed accessors. It is the only place that knows which type plays which singleton role.
- **Provider facade** (sec 9.4) - the single entry point for hardware setup (`Provider::init`) and deferred IRQ enable (`Provider::enable_irqs`). Bringup is three lines: `Provider::init → Drivers::install → Provider::enable_irqs`.
- **IRQ vector binding** - the hardware demux that routes interrupt sources to driver methods through the registry.

The result is firmware where reading any one file gives a complete picture of one concern, the wire diagram between concerns is in composite-driver method bodies, the protocol layer stays unaware of any specific peripheral, drivers are unaware of any specific chip, and driver logic can be exercised by host-side unit tests.

For projects with multi-chip support or quality goals that benefit from build-time enforcement of layering, the chip-family crate becomes an **orchestration crate** (sec 2.4) that composes HAL, providers, services, the driver registry, ISRs and bringup into a running system. Driver state machines and their trait surface are in a pure library crate, and chip-agnosticity becomes a `cargo build` invariant instead of a code-review convention. sec 2.5 covers the orchestration crate's internal module layout.
