---
name: simulink-diagram-design
description: General, project-independent rules for designing readable Simulink / Simscape diagrams — layout and signal flow, naming, signals and buses, algebraic loops, parameters, hierarchy, Simscape placement, appearance — based on the MAB modeling guidelines, plus an audit script (default names, unlabelled bus signals, hard-coded literals, overlaps, crossing lines, unconnected ports, descriptions, algebraic loops). Use whenever creating, editing, rearranging or reviewing any Simulink model, with the MathWorks building-simulink-models / arranging-simulink-layouts skills for the editing itself. A project may add its own conventions on top (e.g. conversores-simulink).
---

# Simulink diagram design (general)

This skill says *what a good diagram looks like*, for any Simulink model. It is project-agnostic:
project conventions (signal names, bus names, which block is central, where data lives) belong in
a project skill that builds on this one. The MathWorks skills (`building-simulink-models`,
`arranging-simulink-layouts`) say *how* to edit; load them too.

Rule IDs in brackets are MAB guidelines, summarized in `references/mab-rules.md`.
When an existing model breaks a rule, don't fix it silently in passing: list it and ask, unless
fixing it is the task.

## Workflow

1. Read the model before editing (`model_overview`, `model_read`). Note the files it shares with
   other models (subsystem references, model references, libraries): editing those changes every
   user.
2. For a design choice (new block, signal, subsystem, interface) explain what / where / why first.
3. Edit with `model_edit`; save after each structural edit. Layout: selective (only the blocks
   you touched); ask before a full re-layout of a hand-arranged diagram.
   **Validate first, prettify after.** While a new block structure or method is still being
   validated (does it work, is it accurate, is it fast enough), build it functional only: no time
   on layout, crossings, label placement or descriptions. Make it pretty (layout, no crossings,
   names, descriptions, the audit's style rules) only once it is accepted, and before committing.
4. Check:
   - `audit_simulink_model(model)` (`scripts/`, add the folder to the path) on the model and on
     every subsystem file you changed;
   - the `model_check` tool (physical ports, unconnected Simscape lines);
   - the algebraic-loop rule with the run's variables: `audit_simulink_model(model,
     SimulationInput=simIn)`, once per configuration you touched (variants, open / closed loop);
   - a short simulation. For an edit meant to change nothing in behaviour (renames, layout),
     simulate before and after and compare the logged signals: they must be identical.
   Fix new findings; report pre-existing ones instead of fixing them unasked.

## 1. Layout and signal flow

- **Signals flow left to right; parallel paths stack top to bottom** [db_0141]. The main signal
  path (reference → controller → actuator / modulator → plant → measurements → outputs) sits in
  one row.
- **The plant (or the block the model is about) is the central, largest block.**
- **Feedback runs right to left below the main path**, its blocks flipped. Only feedback blocks
  face left [jc_0110].
- **Utilities out of the signal flow, above the main path**: clocks, stop-time constants,
  progress printers.
- **Auxiliary blocks and subsystems as close as possible to where they are used**: a Clock,
  constant, mode parameter or helper subsystem sits right next to (above, or below for
  parameters) the block that consumes it, not gathered in a far corner, so its line is short and
  straight. When one utility feeds several blocks, place it near the first consumer and branch.
- **Outputs / logging at the right end**, below the main path.
- **Inside a subsystem**: inports on the left, outports on the right, both in port-number order
  top to bottom; a Bus Selector right after its inport, a Bus Creator right before its outport;
  constants and mode parameters below the computation; several sinks stacked at the right edge.
- Bus Creator / Bus Selector / Mux / Demux as tall as the ports they collect, right next to the
  block they serve, ports aligned so the lines are straight. To align, compute: for N evenly
  spaced ports with spacing s, make the bar N·s tall, starting s/2 above the first port.
- **Lines don't cross.** Order ports, stack parallel paths and place blocks so no two lines
  cross. If a crossing can't be avoided by rearranging, carry the signal in the bus already going
  there, or (inside one subsystem) a local Goto/From, rather than leaving the crossing.
- Lines straight where possible, few bends, at most two branches per branch point, never through
  a block or a label [db_0032]. No overlapping blocks; leave room for names below blocks.
- Blocks big enough to read the icon and port labels [jm_0002]; blocks with the same role the
  same size (e.g. identical channels or phases), and repeated structures laid out identically.
- Nothing unconnected: no dangling lines or stray blocks; terminate unused outputs [db_0081].

## 2. Naming

- **A block's name says what it does**, never a library default (`Constant1`, `Gain`,
  `Subsystem2`). Blocks whose icon says it all (a lone Ground, Solver Configuration, From/Goto,
  Connection Label, bus bars) get their name hidden (`ShowName off`) instead.
- Name quantities by what they physically are, consistently across the model, the scripts and
  the results: the signal name, the bus element, the logged field and the script variable are the
  same word.
- Along one connection the names match: Inport/Outport name, subsystem port label, signal name,
  Goto/From tag [jc_0602].
- File and folder names: letters, digits, single underscores; no spaces; no leading digit; unique
  on the path [ar_0001, ar_0002].
- Block names: no line breaks, and **no `/`** (it becomes `//` in block paths and breaks
  `get_param` / `set_param` in scripts).

## 3. Signals and buses

- Signals between subsystems travel on **named buses**, one per interface, not loose parallel
  lines.
- **Label every signal entering a Bus Creator / Mux or leaving a Bus Selector / Demux**: those
  names become the element names [na_0008]. Label at the origin, propagate downstream [na_0009];
  labels below / at the start of the line [db_0097]. Lines from a From or into a Goto need no
  label: the icon shows the tag.
- Prefer lines to Goto/From. Use Goto/From only inside one subsystem, local scope, to untangle a
  dense diagram, tagged by the signal they carry; never to hide the flow between subsystems
  [jc_0171].
- Sample times come from named parameters, not literals.

## 4. Algebraic loops

- **No algebraic loops.** Top models set Diagnostics → *Algebraic loop* and *Minimize algebraic
  loop occurrences* to `error`, so a loop stops the run instead of silently invoking the loop
  solver (slow, may not converge, changes results).
- Break a loop where the real system has the delay or filter (sensor dynamics without direct
  feedthrough, the sample-and-hold of a digital controller, a computation delay). Never insert a
  Memory / Unit Delay / IC block just to silence the error; if a delay is the right model, name it
  for what it represents and tell the user.
- Usual sources: direct feedthrough around a feedback path (measurement → controller → actuator
  → plant → measurement), MATLAB Function blocks whose output depends on the same-step input,
  atomic subsystems. A Simscape network is solved by its own solver; loops concern the Simulink
  signals that leave it (PS-S) and come back (S-PS).
- The audit's `loops` rule runs a zero-length simulation with the loop diagnostics set to error.
  It needs the run's variables (`SimulationInput=`), so the project's run function should be able
  to return its `Simulink.SimulationInput` without simulating. Subsystem files are checked through
  a parent model. Note: block reduction removes a loop that only feeds a Terminator, so a test
  fixture for this check must end in an Outport.

## 5. Parameters and data

- **No numeric literals for anything physical or tunable** in block dialogs: values come from data
  dictionaries or from the run's parameter variables. Exceptions: 0, ±1, 2, structural numbers
  (port counts, signs), option codes, solver settings, library defaults left untouched.
- No computation in block dialogs (expressions, indexing, unit conversions beyond a factor):
  compute it in the script and give the block the name [db_0110].
- Modes are Variant Subsystems driven by a workspace selector, not Manual Switches or commented-out
  blocks.
- Never hard-code a value to "make it work"; add it to the parameters and say so.

## 6. Hierarchy

- One subsystem per functional unit [db_0144]; the top level shows only those units plus
  utilities and physical terminals. Don't group blocks only to save space; don't nest deeper than
  needed for each diagram to read at 100 % zoom.
- A unit used by more than one model is a Subsystem Reference (own `.slx`) or a library block,
  never a copy.
- Every model and non-trivial subsystem has a **Description**: what it does, inputs/outputs with
  units, the conventions it follows (signs, which switch a duty refers to, ...). A diagram
  annotation only for a convention the reader must see while reading the diagram.

## 7. Simscape

- Physical blocks sit beside the physical ports they connect to, rotated / flipped so their ports
  face them. Check the port positions (`PortConnectivity`) after rotating: `Orientation` and
  `BlockMirror` don't combine intuitively.
- One Solver Configuration per network, beside the port or node it attaches to; one reference /
  ground per node where possible.
- Simulink-PS / PS-Simulink converters at the boundary, named by the quantity (or hidden, with the
  line labelled); the PS-Simulink output unit set explicitly.
- Connection Labels named after the node.
- Solver changes (global vs local, variable vs fixed step, tolerances) change results: only with a
  reason, and say so. Implicit variable-step solvers (ode23t, ode15s, daessc) suit stiff
  switching networks.

## 8. Appearance and logging

- Zoom 100 %, black on white, Inport/Outport icons show the port number [jc_0081], no
  sample-time colours saved on.
- Logged signals' names are the result field names. No Scopes left in committed models unless
  wanted.

## Tooling notes

- The `model_edit` full layout reorders blocks by connectivity: it can interleave repeated
  structures (e.g. mix the blocks of identical channels). For those, place blocks explicitly
  (`configure` `Position`, or a placement script: copy one instance's relative layout to the
  others) and reroute with `Simulink.BlockDiagram.routeLine`; then fix any odd route by setting
  the line's `Points`.
- Saving a top model whose subsystem references are dirty needs
  `save_system(model, 'SaveDirtyReferencedModels', 'on')`.
- After any edit, render the diagram (`print('-s<model>', '-dpng', ...)`) and look at it: the
  audit finds crossing and overlapping lines (`crossing`) and diagonal segments (`diagonal`), but not detours, odd routes or labels
  hidden under lines.
- On a machine with little RAM, keep as few models loaded as possible: work on one model at a
  time, `close_system` the others (after saving), and load a referenced file only when it is the
  one being edited. A project skill may make this stricter.

## Finish checklist

- [ ] Main path in one row left→right, feedback below right→left, utilities above, outputs right.
- [ ] No crossing or diagonal lines; auxiliary blocks next to the block that uses them.
- [ ] No default names, overlaps or unconnected ports (`audit_simulink_model`, `model_check`).
- [ ] Bus boundaries labelled; names consistent with the scripts.
- [ ] No algebraic loops in any configuration touched.
- [ ] No new literals or expressions in block dialogs.
- [ ] Descriptions on new models and subsystems.
- [ ] Rendered and looked at; saved; simulates (identical results for behaviour-neutral edits).
