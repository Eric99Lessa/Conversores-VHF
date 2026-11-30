# MAB guidelines used by this skill

Paraphrased from the MathWorks Advisory Board (MAB) Control Algorithm Modeling Guidelines v6
(https://www.mathworks.com/help/simulink/mab-modeling-guidelines.html). Only the readability rules
that fit a research simulation model are kept; code-generation and Stateflow rules are left out.
Rules that NA-MAAB does not recommend (JMAAB only) are marked *optional*.

## Naming
- **ar_0001 / ar_0002** – file / folder names: a-z, A-Z, 0-9, `_`; no leading digit, no leading,
  trailing or double underscore, not a MATLAB keyword, unique on the path.
- **jc_0201 / jc_0231 / jc_0211** – subsystem, block and port names: no line breaks, no
  double-byte characters. (MAB also forbids spaces; this project allows them in block names.)
- **jc_0602** *optional* – names along one connection match: Inport/Outport name, subsystem port
  label, Goto/From tag, signal name.
- **jc_0603** *optional* – each model / layer has a description in a consistent format.

## Diagram appearance
- **db_0141** – signals flow left to right, feedback right to left; parallel blocks top to bottom.
- **jc_0110** *optional* – blocks face right; only feedback blocks face left.
- **db_0032** – at most two branches per branch point; don't bend lines more than needed.
- **db_0081** – no unconnected lines, blocks or subsystems.
- **db_0097** – labels below the line, at the start of the connection.
- **jc_0171** *optional* – signal flow between subsystems visible as lines; Goto/From only with a
  line also connecting them; no routing-only pass-through signals.
- **jm_0002** – blocks sized so the icon is visible and recognizable.
- **jc_0081** – Inport/Outport icon display "Port number".
- **na_0004** *optional* – model appearance settings (zoom 100 %, black on white, ...) per project.
- **db_0140** *optional* – show the block parameters the project defines in block annotations.

## Signals
- **na_0008** – label signals leaving Inport, From, subsystem, Bus Selector, Demux, Selector,
  Constant, and entering Outport, Goto, Bus Creator, Mux, subsystem.
- **na_0009** – enter labels at their origin (root Inports, Bus Creator, Mux, Selector); propagate
  elsewhere.
- **db_0110** – no expressions, data-type conversions, index selection or MATLAB commands in block
  parameters.

## Hierarchy
- **db_0144** – subsystems group functional units, not blocks that merely fit together; virtual
  subsystems where execution order doesn't matter.
- **db_0143** – each level uses only the block types allowed for its layer (top level: units and
  interfaces, little computation).

## Other sources
- MathWorks, "Best Practices for Scaling Simulation Models": componentize with subsystem/model
  references, keep data in data dictionaries, define bus interfaces, use projects + source control.
- MathWorks, "Electrical modeling best practices": variable-step implicit solvers (ode23t, ode15s,
  daessc) for Simscape networks; Solver Profiler to find small steps / zero crossings; match model
  fidelity (switching vs averaged) to the question.
