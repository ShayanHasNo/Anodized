import { PortType } from './sim/blocks';
import { KIND_ACCENT } from './canvas/nodes';

const PORT_DOCS: { type: PortType; shape: string; name: string; desc: string }[] = [
  { type: 'rotational', shape: 'circle', name: 'Rotational', desc: 'Torque and angular velocity. The motor, gearbox, and most solids speak this.' },
  { type: 'linear', shape: 'square', name: 'Linear', desc: 'Force and linear velocity. Only appears after a drum converts rotation into travel.' },
  { type: 'electrical', shape: 'triangle', name: 'Electrical', desc: 'Voltage and current. Runs from the battery to every motor.' },
  { type: 'signal', shape: 'hexagon', name: 'Signal', desc: 'A read-only measurement tap. No cardinality limit — wire it to the plotter or into a controller\u2019s input.' },
  { type: 'control', shape: 'bar', name: 'Control', desc: 'A command written back into the physics. Closes a feedback loop — this is what a controller drives a motor\u2019s duty with.' },
  { type: 'sense', shape: 'pentagon', name: 'Sense', desc: 'Watches a solid. Every solid has one on its right edge; sensor blocks take it as input. Fan-out is free \u2014 several sensors can watch the same solid.' },
  { type: 'boolean', shape: 'diamond', name: 'Boolean', desc: 'Carries true or false through the programming layer. Sensors produce one, logic blocks combine them, and a state block has one per state \u2014 land a diamond on \u201cL4\u201d and that state runs when the condition is true.' },
  { type: 'mount', shape: 'bigsquare', name: 'Mount', desc: 'Not power, not a measurement — a structural claim about what\u2019s attached to what. Every solid has a tip (out) and a mount (in); a joint block sits between two solids\u2019 tip and mount to link them.' },
];

const BLOCK_DOCS: { kind: string; name: string; desc: string }[] = [
  { kind: 'battery', name: 'Battery', desc: 'Open-circuit voltage and internal resistance. Everything else\u2019s current draw sags this.' },
  { kind: 'motor', name: 'Motor', desc: 'Pick a model, set a count. Two motors is 2\u00d7 torque at the same speed, not a second block.' },
  { kind: 'gear', name: 'Gearbox', desc: 'Gearbox or belt (rotation in, rotation out), with an option to add a drum so the same block also converts to travel — or a standalone drum for pure conversion with no reduction.' },
  { kind: 'solid', name: 'Solid', desc: 'Mass and inertia, with a gravity mode: none (flywheel), constant (elevator), or angle-dependent (arm). One block, three mechanisms. Arms and elevators can have hard stops. An elevator can have several moving stages; see \u201cMulti-stage elevators\u201d below.' },
  { kind: 'joint', name: 'Joint', desc: 'Connects two solids into a multi-part mechanism — an arm carrying a wrist. See "Joints" below for how to wire one.' },
  { kind: 'pid', name: 'PID', desc: 'Classic proportional-integral-derivative control on a position or velocity channel, plus a constant feedforward.' },
  { kind: 'bangbang', name: 'Bang-bang', desc: 'Full output toward the target, nothing inside a deadband. Cheap and chattery \u2014 no in-between.' },
  { kind: 'voltage', name: 'Voltage', desc: 'Commands a fixed number of volts at the motor, open loop. Each step it divides that by the live bus voltage to get a duty, so the mechanism holds its voltage as the battery sags \u2014 unlike a raw duty, which quietly weakens under load. Saturates at full duty if you ask for more than the bus can give.' },
  { kind: 'lqr', name: 'LQR', desc: 'Full-state regulator. Derives its own plant from the attached chain and solves for gains \u2014 you only set costs, not gains.' },
  { kind: 'state', name: 'States', desc: 'Named target presets \u2014 \u201cstow\u201d, \u201cL4\u201d \u2014 for every controller on a mechanism at once. Wire a MECHANISM BOX\u2019s hex port into it, not a solid: the box is what holds one complete chain, so the states reach every controller inside it plus everything jointed below it.' },
  { kind: 'limitSwitch', name: 'Limit switch', desc: 'Fires when a solid passes a position threshold. Arms and elevators only \u2014 a spinning solid has no travel limit for a switch to sit at, so the compiler rejects it rather than accepting one that could never fire. Exports as a real DigitalInput, with the simulated trip point recorded as where it needs mounting.' },
  { kind: 'encoder', name: 'Encoder', desc: 'Fires when a solid\u2019s position or velocity passes a threshold. This is a CONDITION, not hardware: it reads state the mechanism already reports, so exported code compares against existing inputs and adds no second encoder to the robot.' },
  { kind: 'if', name: 'If', desc: 'Combines booleans \u2014 AND, OR, or NOT. NOT drops the B port. Exports as a parenthesised Java expression, brackets included at every level so a mixed and/or can\u2019t change meaning through operator precedence.' },
  { kind: 'waitUntil', name: 'Wait until', desc: 'Latches. Once its input has been true it stays true for the rest of the run \u2014 \u201cthe elevator reached the top at some point\u201d rather than \u201cit is at the top now\u201d. Sequencing needs the first one, or a mechanism that passes its trigger point and keeps going would un-fire whatever was waiting on it.' },
  { kind: 'while', name: 'While', desc: 'Holds its state only while the condition stays true. A plain condition fires once and the state sticks; a while block releases when the condition goes false. In exported 2027 code that becomes a transition in AND a transition back out.' },
  { kind: 'trigger', name: 'Trigger', desc: 'A boolean you flip by hand from the Motion tab. Stands in for anything the simulator can\u2019t model \u2014 an operator button, a beam break, a vision target \u2014 so a graph can be exercised before any of it exists. Exports as a settable field shaped like a sensor.' },
  { kind: 'plotter', name: 'Plotter', desc: 'Not part of the physics. Drag any hex port here to chart it against time.' },
];

interface JointDoc { title: string; desc: string; }
const JOINT_DOCS: JointDoc[] = [
  {
    title: 'What a joint does',
    desc: 'A joint attaches a second, fully independent mechanism to the first one\u2019s tip. The child keeps its own motor, gearbox, and solid — a joint doesn\u2019t supply torque, it just declares what\u2019s mounted on what, and how.',
  },
  {
    title: 'How to wire one',
    desc: 'Build the child exactly like any other mechanism (its own motor \u2192 gear \u2192 solid). Drag from the parent solid\u2019s tip port to the joint\u2019s parent input, then from the joint\u2019s child output to the child solid\u2019s mount input. Both ends use the large gray mount port — nothing else connects there.',
  },
  {
    title: 'Revolute vs. prismatic',
    desc: 'Revolute means the child pivots — pick this for a wrist, a hood, anything that rotates. It requires the child to be an arm or flywheel-type solid. Prismatic means the child slides — pick this for a telescoping stage. It requires the child to be an elevator-type solid. Wire the wrong pairing and the joint refuses to compile, naming exactly which solid is the problem.',
  },
  {
    title: 'What actually gets coupled',
    desc: 'Three effects, all recomputed every step from where the whole chain is right now. Weight: each body below loads the ones above it at its actual centre of mass, so an arm carries more with its wrist held out than folded back. Inertia: the same masses add inertia by the square of their distance. Reaction: accelerating a child pushes back on its parent, so snapping a wrist up kicks the arm down. This runs through every level, so a gripper on a wrist on an arm loads all three.',
  },
  {
    title: 'Directions',
    desc: 'A pivoting child\u2019s angle is measured from its parent, and a root arm\u2019s from level. An elevator slides vertically unless an arm sits above it in the chain; then it telescopes along that arm and only fights the part of gravity pointing along it.',
  },
  {
    title: 'What is left out',
    desc: 'Coriolis and centrifugal coupling between links, and wrists driven by two motors through a differential.',
  },
];

const ELEVATOR_DOCS: JointDoc[] = [
  {
    title: 'One block, several stages',
    desc: 'Set Moving stages on an elevator solid to model a multi-stage elevator without placing a solid per stage. The count includes the carriage. Mass is then the carriage, and each stage below it gets the lower-stage mass. Position is always the carriage height.',
  },
  {
    title: 'Cascade rigging',
    desc: 'Every stage extends at once. The carriage travels as many times the cable as there are stages, so it is fast, and the motor feels each stage\u2019s weight multiplied by how far up the stack it sits. A three-stage cascade carries its carriage at three times the load of a single stage.',
  },
  {
    title: 'Continuous rigging',
    desc: 'One cable run. The carriage travels the cable 1:1 and the stages lift in turn, carriage first, so the load steps up as each stage is picked up. This needs a travel per stage to know when that happens; without one the whole stack is treated as lifted from the start.',
  },
  {
    title: 'Travel and stops',
    desc: 'Travel per stage sets hard stops at zero and at the full height of the stack. Lower stop and Upper stop set them directly on any arm or elevator. A mechanism reaching a stop halts there and can drive back off it.',
  },
  {
    title: 'Starters',
    desc: 'The Starters section of the palette drops a wired cascade elevator, or an arm carrying a wrist, with controllers attached.',
  },
];

export function Library({ onClose }: { onClose: () => void }) {
  return (
    <div className="lib-overlay" onClick={onClose}>
      <div className="lib-panel" onClick={(e) => e.stopPropagation()}>
        <div className="lib-head">
          <h2 className="railhead" style={{ margin: 0 }}>Library</h2>
          <button className="iconbtn" aria-label="Close" onClick={onClose}>×</button>
        </div>

        <h3 className="railhead">Ports</h3>
        <div className="lib-grid">
          {PORT_DOCS.map((p) => (
            <div className="lib-row" key={p.type}>
              <span className={`port-icon ${p.shape}`} style={{ ['--h' as string]: `var(--${p.type})` }} />
              <div>
                <div className="lib-title">{p.name}</div>
                <div className="lib-desc">{p.desc}</div>
              </div>
            </div>
          ))}
        </div>

        <h3 className="railhead">Blocks</h3>
        <div className="lib-grid">
          {BLOCK_DOCS.map((b) => (
            <div className="lib-row" key={b.kind}>
              <span className="lib-dot" style={{ ['--acc' as string]: KIND_ACCENT[b.kind] ?? 'var(--ink-3)' }} />
              <div>
                <div className="lib-title">{b.name}</div>
                <div className="lib-desc">{b.desc}</div>
              </div>
            </div>
          ))}
        </div>

        <h3 className="railhead">Design and Programming</h3>
        <div className="lib-grid">
          {[
            ['One graph, two lenses', 'The switch at the top of the palette changes which half of the canvas is emphasised and what the palette offers \u2014 it does not change the graph. The inactive half stays visible but dimmed, because a condition is ABOUT a solid: hiding the mechanism while wiring logic would hide the thing the logic refers to. Dimmed blocks are still clickable.'],
            ['Wiring a condition', 'Drag from a solid\u2019s green pentagon into a sensor block, set its threshold, then run its teal diamond into logic blocks or straight onto a state\u2019s port. A state block shows one diamond per state, labelled \u2014 so a wire landing on \u201cL4\u201d says what drives that state without opening anything.'],
            ['What runs in the simulator', 'Conditions are evaluated every timestep, before the controllers, so a rule that fires changes what they\u2019re chasing on the same step rather than one late. Every condition is also a plottable channel: drag its hex port to a plotter to see exactly when it went true against the position trace that caused it.'],
            ['Rule precedence', 'Rules are evaluated in the order they were wired, last match winning. A \u201cwhile\u201d rule only applies while true; a plain rule fires and the state sticks. Exported code uses the same ordering, so what you saw in the simulator is what runs.'],
            ['Transition test mode', 'Under Run settings. A continuous run with no program attached, where flipping a trigger takes effect on the NEXT step instead of restarting \u2014 the mechanism keeps its position, its speed, and its latch memory, so it looks like an operator pressing a button mid-match. The program is left out on purpose: a running program writes the same controller targets the rules do, so leaving it in would mean watching two things fight without being able to tell which one moved the mechanism.'],
            ['Actions still work', 'Triggers and rules don\u2019t replace the Actions tab. Actions stay the way to say \u201crun this sequence now\u201d; the programming graph governs branching between states while things are running. Both can drive the same mechanism.'],
          ].map(([title, desc]) => (
            <div className="lib-row" key={title}>
              <span className="lib-dot" style={{ ['--acc' as string]: 'var(--boolean)' }} />
              <div>
                <div className="lib-title">{title}</div>
                <div className="lib-desc">{desc}</div>
              </div>
            </div>
          ))}
        </div>

        <h3 className="railhead">Canvas shortcuts</h3>
        <div className="lib-grid">
          {[
            ['Delete / Backspace', 'Removes every selected block and any wire touching it. Ignored while you\u2019re typing in a field.'],
            ['Drag on empty canvas', 'Draws a selection box. Anything it touches gets selected.'],
            ['Shift + click', 'Adds or removes a single block from the selection.'],
            ['Middle-drag or right-drag', 'Pans the canvas, since plain dragging now draws a selection box.'],
            ['Ctrl/Cmd + A', 'Selects everything.'],
            ['Ctrl/Cmd + C, then V', 'Copies the selection and pastes it offset, with fresh ids.'],
            ['Ctrl/Cmd + D', 'Duplicates the selection in one step.'],
            ['Escape', 'Clears the selection.'],
          ].map(([k, d]) => (
            <div className="lib-row" key={k}>
              <div>
                <div className="lib-title">{k}</div>
                <div className="lib-desc">{d}</div>
              </div>
            </div>
          ))}
          <div className="lib-row">
            <div>
              <div className="lib-title">What copying carries</div>
              <div className="lib-desc">
                Wires are copied only when both ends are inside the selection.
                Copy a motor, gear, and solid together and the copy is a
                working chain; copy just the gear and it arrives unwired,
                rather than silently re-attaching to the original\u2019s motor and
                giving one motor two chains.
              </div>
            </div>
          </div>
        </div>

        <h3 className="railhead">Multi-stage elevators</h3>
        <div className="lib-grid">
          {ELEVATOR_DOCS.map((j) => (
            <div className="lib-row" key={j.title}>
              <div>
                <div className="lib-title">{j.title}</div>
                <div className="lib-desc">{j.desc}</div>
              </div>
            </div>
          ))}
        </div>

        <h3 className="railhead">Joints</h3>
        <div className="lib-grid">
          {JOINT_DOCS.map((j) => (
            <div className="lib-row" key={j.title}>
              <div>
                <div className="lib-title">{j.title}</div>
                <div className="lib-desc">{j.desc}</div>
              </div>
            </div>
          ))}
          <div className="lib-row">
            <div>
              <div className="lib-title">Tip radius</div>
              <div className="lib-desc">
                The distance from a rotating solid\u2019s pivot to the point where
                the next mechanism mounts. It sets how hard a mounted child
                loads its parent, like moving a weight further out on a lever.
                Leave it unset and the solid is treated as a uniform rod, with
                its tip at twice the centre-of-gravity distance.
              </div>
            </div>
          </div>
        </div>
      </div>
    </div>
  );
}
