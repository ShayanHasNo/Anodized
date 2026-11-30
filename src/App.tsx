import { useCallback, useEffect, useMemo, useRef, useState } from 'react';
import {
  ReactFlow, Background, Controls, BackgroundVariant,
  useNodesState, useEdgesState, addEdge,
  SelectionMode,
  type Connection, type Node, type NodeChange, type Edge as RFEdge, type ReactFlowInstance,
} from '@xyflow/react';
import '@xyflow/react/dist/style.css';

import { Block, PROGRAMMING_KINDS, PORT_SHAPE, PortType, canConnect, portsFor, channelsFor, stageExtensions, Edge as SimEdge } from './sim/blocks';
import { compile, inertia, CompileError, type MechanismGroup } from './sim/compile';
import { simulate, createRun, type Run, type SimResult } from './sim/solver';
import { nodeTypes, TYPE_COLOR, KIND_LABEL } from './canvas/nodes';
import { edgeTypes } from './canvas/edges';
import { Inspector } from './Inspector';
import { Library } from './Library';
import { Menu } from './Menu';
import { ActionsView, compileProgram, programDuration, type Program, type Action } from './ActionsView';
import type { ResolvedStateGroup } from './sim/compile';
import { serialize, deserialize, highestIdSuffix, downloadJson, filenameFor } from './persist';
import { generateJava, type CodegenTarget } from './export/java';
import { makeZip, downloadBlob } from './export/zip';
import { dimensionOf, conversionFactor, unitLabel } from './sim/units';
import { MotionView, type MotionMech } from './motion/MotionView';
import { archetypeFor } from './motion/archetypes';
import { Chart, Series } from './Chart';

/* Trace colours follow unit family, using the same palette as the ports, so a
   colour means one thing across the canvas and the chart alike. */
const FAMILY_COLOR: Record<string, string> = {
  current: 'var(--electrical)',
  voltage: 'var(--linear)',
  torque: 'var(--rotational)',
  angle: 'var(--signal)',
  length: 'var(--signal)',
  angularRate: '#6fbf73',
  linearRate: '#6fbf73',
  time: 'var(--ink-2)',
  setpoint: 'var(--control)',
  error: '#e0834a',
  duty: 'var(--signal)',
};

/* Setpoint, error, and position are all in the same units, so they share an
   axis. Grouping happens here rather than in the channel definitions because a
   setpoint's units depend on whatever channel it is tracking. */
const AXIS_GROUP: Record<string, string> = {
  angle: 'position', length: 'position', setpoint: 'position', error: 'position',
  angularRate: 'rate', linearRate: 'rate',
  current: 'current', voltage: 'voltage', torque: 'torque', duty: 'duty',
};

const resolve = (v: string) =>
  v.startsWith('var(') ? getComputedStyle(document.documentElement)
    .getPropertyValue(v.slice(4, -1)).trim() : v;

/*
 * React Flow's <StoreUpdater> syncs several props (panOnDrag, defaultEdgeOptions,
 * proOptions among them) into its internal store by reference-comparing them
 * every render. An inline array or object literal is a NEW reference every
 * time, which the store reads as "this changed," triggers its own setState,
 * which re-renders this component, which recreates the literal -- an infinite
 * loop that surfaces as "Maximum update depth exceeded" with no stack trace
 * pointing at any code we wrote. Defining these once, outside the component,
 * is the fix: same reference every render, so the store only updates when the
 * VALUE genuinely changes (never, for any of these).
 */
const PAN_ON_DRAG = [1, 2];
/** Inspector width plus its margins: the strip of canvas it covers. */
const INSPECTOR_CLEARANCE = 296 + 12 + 24;
const PRO_OPTIONS = { hideAttribution: true };
const DEFAULT_EDGE_OPTIONS = { type: 'removable', style: { strokeWidth: 1.6 } };

let uid = 0;
const nextId = (kind: string) => `${kind}${++uid}`;
/** Raise the id counter above everything in a loaded file. */
const bumpUid = (n: number) => { uid = Math.max(uid, n); };

function makeBlock(kind: Block['kind']): Block {
  switch (kind) {
    case 'battery':
      return { kind, id: nextId('batt'), vOc: 12.6, rBatt: 0.018, rBranch: 0.002 };
    case 'motor':
      return { kind, id: nextId('motor'), motorId: 'krakenX60', count: 2, duty: 1, currentLimit: 60 };
    case 'gear':
      return { kind, id: nextId('gear'), flavor: 'gearbox', ratio: 60, efficiency: 0.95 };
    case 'solid':
      return {
        kind, id: nextId('solid'), gravityMode: 'angleDependent',
        mass: 6, inertia: inertia.rodAboutEnd(6, 0.9), cgRadius: 0.45,
        friction: 0.5, initialPosition: 0,
      };
    case 'limitSwitch':
      return {
        kind, id: nextId('limit'), label: 'Limit switch',
        position: 0, direction: 'below',
      };
    case 'encoder':
      return {
        kind, id: nextId('enc'), label: 'Encoder',
        mode: 'position', threshold: 0, direction: 'above',
      };
    case 'if':
      return { kind, id: nextId('if'), label: 'AND', op: 'and' };
    case 'waitUntil':
      return { kind, id: nextId('wait'), label: 'Wait until' };
    case 'while':
      return { kind, id: nextId('while'), label: 'While' };
    case 'trigger':
      return { kind, id: nextId('trig'), label: 'Trigger', initial: false };
    case 'pid':
      return {
        kind, id: nextId('pid'), source: null, target: 75,
        kP: 0.02, kI: 0, kD: 0.004, kF: 0,
      };
    case 'bangbang':
      return {
        kind, id: nextId('bb'), source: null, target: 75,
        output: 1, deadband: 2,
      };
    case 'lqr':
      return {
        kind, id: nextId('lqr'), qPos: 40, qVel: 4, r: 1,
        targetPos: 75, targetVel: 0, gravityFeedforward: true,
      };
    case 'voltage':
      return { kind, id: nextId('volts'), volts: 6 };
    case 'joint':
      return { kind, id: nextId('joint'), jointType: 'revolute' };
    case 'state':
      return { kind, id: nextId('states'), label: 'States', states: [] };
  }
}

/* A starter arm, already wired, so the canvas is never a blank page. */
function initialGraph(): { nodes: Node[]; edges: RFEdge[] } {
  const batt = makeBlock('battery');
  const motor = makeBlock('motor') as Extract<Block, { kind: 'motor' }>;
  const gear = makeBlock('gear');
  const solid = makeBlock('solid');
  const pid = makeBlock('pid') as Extract<Block, { kind: 'pid' }>;
  motor.duty = 0;
  motor.currentLimit = 40;
  pid.source = `${solid.id}.position`;
  const mk = (b: Block, x: number, y: number): Node =>
    ({ id: b.id, type: b.kind, position: { x, y }, data: { block: b } });

  const nodes: Node[] = [
    // The box goes first so it renders behind the blocks it holds. It wraps
    // the motor, gear, solid and controller -- but deliberately not the
    // battery, which is shared across every mechanism.
    { id: 'mech0', type: 'group', position: { x: 210, y: 55 },
      width: 700, height: 340,
      data: { label: 'Arm', moveContents: true }, zIndex: -1 },
    mk(batt, 20, 40), mk(motor, 250, 100), mk(gear, 480, 100), mk(solid, 710, 100),
    mk(pid, 250, 300),
    { id: 'plot1', type: 'plotter', position: { x: 620, y: 440 },
      data: { title: 'Position vs setpoint', seriesCount: 2 } },
  ];
  const edges: RFEdge[] = [
    edge(batt.id, 'out', motor.id, 'power', 'electrical'),
    edge(motor.id, 'out', gear.id, 'in', 'rotational'),
    edge(gear.id, 'out', solid.id, 'in', 'rotational'),
    edge(solid.id, 'signal', pid.id, 'measure', 'signal'),
    edge(pid.id, 'command', motor.id, 'command', 'control'),
    { ...edge(solid.id, 'signal', 'plot1', 'y', 'signal'), data: { channel: `${solid.id}.position` } },
    { ...edge(pid.id, 'signal', 'plot1', 'y', 'signal'), data: { channel: `${pid.id}.setpoint` } },
  ];
  return { nodes, edges };
}

function edge(s: string, sh: string, t: string, th: string, type: PortType): RFEdge {
  return {
    id: `${s}:${sh}->${t}:${th}`,
    source: s, sourceHandle: sh, target: t, targetHandle: th,
    style: { stroke: TYPE_COLOR[type], strokeWidth: 1.6 },
    animated: false,
  };
}

export default function App() {
  // useRef evaluates its argument on every render, so build the starter graph
  // lazily -- otherwise StrictMode's double render burns block ids.
  const startRef = useRef<{ nodes: Node[]; edges: RFEdge[] } | null>(null);
  if (!startRef.current) startRef.current = initialGraph();
  const start = startRef.current;

  const [nodes, setNodes, onNodesChange] = useNodesState(start.nodes);
  const [edges, setEdges, onEdgesChange] = useEdgesState(start.edges);
  const [selected, setSelected] = useState<string | null>(null);
  const [selectedIds, setSelectedIds] = useState<string[]>([]);
  /* Clipboard lives in a ref, not state -- copying should never trigger a
     re-render or a re-solve, and nothing on screen reflects its contents. */
  const clipboard = useRef<{ nodes: Node[]; edges: RFEdge[] } | null>(null);
  const [result, setResult] = useState<SimResult | null>(null);
  const [error, setError] = useState<string | null>(null);
  const [errorBlockId, setErrorBlockId] = useState<string | null>(null);
  const [showLibrary, setShowLibrary] = useState(false);
  /* Which half of the graph is being edited. One graph either way -- this only
     changes what the palette offers and which blocks are emphasised. */
  const [layer, setLayer] = useState<'design' | 'programming'>('design');
  /* Live positions of the manual triggers. Kept out of the blocks so flipping
     a switch to test something does not count as editing the design. */
  const [triggerValues, setTriggerValues] = useState<Record<string, boolean>>({});
  /* Mirrors triggerValues for the live-run effect to read without depending on
     it. A dependency here would rebuild the run on every flip. */
  const triggersRef = useRef<Record<string, boolean>>({});
  const [view, setView] = useState<'canvas' | 'graphs' | 'motion' | 'actions'>('canvas');
  const [programs, setPrograms] = useState<Program[]>([]);
  const [actions, setActions] = useState<Action[]>([]);
  const [activeProgram, setActiveProgram] = useState<string | null>(null);
  /* Resolved at compile time, so the Inspector and Actions tab both see the
     controllers a state block can actually reach rather than guessing. */
  const [stateGroups, setStateGroups] = useState<ResolvedStateGroup[]>([]);
  const [frame, setFrame] = useState(0);
  const [loadError, setLoadError] = useState<string | null>(null);
  const [exportNote, setExportNote] =
    useState<{ text: string; warnings: string[] } | null>(null);
  /* Whether the chart under the canvas is showing. Remembered, because it is a
     preference about screen space rather than anything about the design. */
  const [dockOpen, setDockOpen] = useState<boolean>(() => {
    try { return localStorage.getItem('anodized.dockOpen') !== '0'; } catch { return true; }
  });
  useEffect(() => {
    try { localStorage.setItem('anodized.dockOpen', dockOpen ? '1' : '0'); } catch { /* ignore */ }
  }, [dockOpen]);
  const fileRef = useRef<HTMLInputElement>(null);
  const flow = useRef<ReactFlowInstance | null>(null);
  const canvasRef = useRef<HTMLDivElement>(null);
  /* Stable identity: React Flow syncs this prop into its store by reference,
     so an inline arrow here re-triggers the store on every render. */
/* Also stable, and it keeps the previous array when the selection has not
     actually changed. React Flow re-invokes this whenever the handler's
     identity changes, so a fresh array each call re-rendered, made a new
     handler, and looped until React gave up. */
  const onSelectionChange = useCallback(({ nodes: n }: { nodes: Node[] }) => {
    setSelected(n[0]?.id ?? null);
    setSelectedIds((prev) => (
      prev.length === n.length && prev.every((id, i) => id === n[i].id) ? prev : n.map((x) => x.id)
    ));
  }, []);
    const onFlowInit = useCallback((inst: unknown) => { flow.current = inst as ReactFlowInstance; }, []);
  const [duration, setDuration] = useState(1.5);
  const [designName, setDesignName] = useState('Untitled design');
  const [runMode, setRunMode] = useState<'fixed' | 'live' | 'transition'>('fixed');
  const [liveRunning, setLiveRunning] = useState(false);
  const liveRun = useRef<Run | null>(null);
  const liveRaf = useRef<number | null>(null);
  interface CompiledMechanismInfo {
    motorId: string; solidId: string;
    ratio: number; efficiency: number; inertiaSolid: number; linear: boolean;
    lqr: { blockId: string; k1: number; k2: number } | null;
  }
  const [compiled, setCompiled] = useState<{ mechanisms: CompiledMechanismInfo[] } | null>(null);

  const blocks = useMemo(
    () => nodes
      .filter((n) => n.type !== 'plotter' && n.type !== 'group')
      .map((n) => (n.data as { block: Block }).block),
    [nodes],
  );

  /* Triggers surfaced to the Motion tab. Derived straight from the blocks
     rather than from a successful compile: a person drops a trigger and
     expects its switch immediately, and a design that does not compile yet is
     exactly when being able to flip one is most useful. */
  const compiledTriggers = useMemo(
    () => blocks.filter((b): b is Extract<Block, { kind: 'trigger' }> => b.kind === 'trigger')
      .map((b) => ({ blockId: b.id, label: b.label || b.id, initial: b.initial })),
    [blocks],
  );
  const blockById = useMemo(() => new Map(blocks.map((b) => [b.id, b])), [blocks]);
  const selectedBlock = selected ? blockById.get(selected) ?? null : null;

  /* A motor whose command port is driven has its duty field taken over. */
  const motorIsControlled = !!selectedBlock && selectedBlock.kind === 'motor'
    && edges.some((e) => e.target === selectedBlock.id && e.targetHandle === 'command');

  /* Error sources offered to a PID or bang-bang block are exactly the channels
     wired into its hex input, filtered to the ones readable at the top of a
     timestep. LQR does not use this -- it reads shaft state directly. */
  const controllerSources = useMemo(() => {
    if (!selectedBlock || (selectedBlock.kind !== 'pid' && selectedBlock.kind !== 'bangbang')) return [];
    const out: { key: string; label: string }[] = [];
    for (const e of edges) {
      if (e.target !== selectedBlock.id || e.targetHandle !== 'measure') continue;
      const src = blockById.get(e.source);
      if (!src) continue;
      for (const ch of channelsFor(src)) {
        if (ch.family === 'angle' || ch.family === 'length'
            || ch.family === 'angularRate' || ch.family === 'linearRate') {
          out.push({ key: ch.key, label: `${src.id} · ${ch.label}` });
        }
      }
    }
    return out;
  }, [selectedBlock, edges, blockById]);

  const controllerUnit = useMemo(() => {
    if (!selectedBlock || (selectedBlock.kind !== 'pid' && selectedBlock.kind !== 'bangbang')) return undefined;
    if (!selectedBlock.source) return undefined;
    for (const b of blocks) {
      const ch = channelsFor(b).find((c) => c.key === selectedBlock.source);
      if (ch) return ch.unit;
    }
    return undefined;
  }, [selectedBlock, blocks]);

  /* Port lookup drives both connection validation and edge colouring. */
  const portOf = useCallback((nodeId: string, handleId: string | null | undefined) => {
    const n = nodes.find((x) => x.id === nodeId);
    if (!n) return null;
    if (n.type === 'plotter') {
      return handleId === 'x' || handleId === 'y'
        ? { id: handleId, type: 'signal' as PortType, direction: 'in' as const }
        : null;
    }
    /* A mechanism box carries no block, but it does expose one port: the tap a
       state block attaches to. Without this branch the box has no ports at all
       and portsFor() would be handed an undefined block. */
    if (n.type === 'group') {
      return handleId === 'mechanism'
        ? { id: 'mechanism', type: 'signal' as PortType, direction: 'out' as const }
        : null;
    }
    const b = (n.data as { block: Block }).block;
    return portsFor(b).find((p) => p.id === handleId) ?? null;
  }, [nodes]);

  const isValidConnection = useCallback((c: Connection | RFEdge) => {
    const out = portOf(c.source!, c.sourceHandle);
    const inp = portOf(c.target!, c.targetHandle);
    if (!out || !inp) return false;
    const occupied = edges.some(
      (e) => e.target === c.target && e.targetHandle === c.targetHandle,
    );
    return canConnect(out, inp, occupied).ok;
  }, [portOf, edges]);

  const onConnect = useCallback((c: Connection) => {
    const out = portOf(c.source!, c.sourceHandle);
    if (!out) return;
    const src = blockById.get(c.source!);
    const first = src ? channelsFor(src)[0]?.key : undefined;
    setEdges((eds) => addEdge({
      ...c,
      id: `${c.source}:${c.sourceHandle}->${c.target}:${c.targetHandle}`,
      style: { stroke: TYPE_COLOR[out.type], strokeWidth: 1.6 },
      data: out.type === 'signal' ? { channel: first } : undefined,
    }, eds));
  }, [portOf, blockById, setEdges]);

  const addBlock = (kind: Block['kind']) => {
    const b = makeBlock(kind);
    setNodes((ns) => ns.concat({
      id: b.id, type: kind,
      position: { x: 120 + Math.random() * 180, y: 200 + Math.random() * 120 },
      data: { block: b },
    }));
    setSelected(b.id);
  };

  /**
   * Drops a complete, wired mechanism onto the canvas.
   *
   * These are the two shapes that take the most wiring to build by hand and
   * the most care to get right: a multi-stage elevator, and an arm carrying a
   * powered wrist. Each lands below whatever is already there, in its own
   * mechanism box, fed from the existing battery (or a new one).
   */
  const addStarter = (which: 'cascade' | 'wristArm') => {
    const mk = (b: Block, x: number, y: number): Node =>
      ({ id: b.id, type: b.kind, position: { x, y }, data: { block: b } });
    const top = nodes.reduce((m, n) => Math.max(m, n.position.y + (n.height ?? 120)), 0) + 80;
    const left = 210;

    const added: Node[] = [];
    const boxes: Node[] = [];
    const wires: RFEdge[] = [];
    let battery: Block | undefined = blocks.find((b) => b.kind === 'battery');
    if (!battery) {
      const fresh = makeBlock('battery');
      added.push(mk(fresh, 20, top + 40));
      battery = fresh;
    }
    const batteryId = battery.id;

    /** One motor -> gear -> solid chain with a PID, inside its own box. */
    const chain = (
      label: string, x: number, y: number,
      motor: Partial<Extract<Block, { kind: 'motor' }>>,
      gear: Partial<Extract<Block, { kind: 'gear' }>>,
      solid: Partial<Extract<Block, { kind: 'solid' }>>,
      pid: Partial<Extract<Block, { kind: 'pid' }>>,
    ) => {
      const m = { ...makeBlock('motor'), duty: 0, ...motor } as Block;
      const g = { ...makeBlock('gear'), ...gear } as Block;
      const s = { ...makeBlock('solid'), ...solid } as Block;
      const c = { ...makeBlock('pid'), source: `${s.id}.position`, ...pid } as Block;
      boxes.push({
        id: nextId('mech'), type: 'group', position: { x, y },
        width: 700, height: 340, data: { label, moveContents: true }, zIndex: -1,
      });
      added.push(mk(m, x + 40, y + 45), mk(g, x + 270, y + 45), mk(s, x + 500, y + 45), mk(c, x + 40, y + 245));
      const linear = (s as Extract<Block, { kind: 'solid' }>).gravityMode === 'constant';
      wires.push(
        edge(batteryId, 'out', m.id, 'power', 'electrical'),
        edge(m.id, 'out', g.id, 'in', 'rotational'),
        edge(g.id, 'out', s.id, 'in', linear ? 'linear' : 'rotational'),
        { ...edge(s.id, 'signal', c.id, 'measure', 'signal'), data: { channel: `${s.id}.position` } },
        edge(c.id, 'command', m.id, 'command', 'control'),
      );
      return s;
    };

    if (which === 'cascade') {
      chain('Elevator', left, top,
        { motorId: 'krakenX60', count: 2, currentLimit: 40 },
        { ratio: 12, efficiency: 0.9, linearOutput: true, radius: 0.022 },
        {
          gravityMode: 'constant', mass: 5, stages: 3, rigging: 'cascade',
          stageMass: 2, stageTravel: 0.5, friction: 0.3, inertia: undefined, cgRadius: undefined,
        },
        { target: 1.2, kP: 6, kI: 0, kD: 0.3, kF: 0.04 });
    } else {
      const arm = chain('Arm', left, top,
        { motorId: 'krakenX60', count: 2, currentLimit: 40 },
        { ratio: 80, efficiency: 0.9 },
        {
          gravityMode: 'angleDependent', mass: 5, inertia: inertia.rodAboutEnd(5, 0.8),
          cgRadius: 0.4, tipRadius: 0.8, friction: 0.5,
        },
        { target: 60, kP: 0.03, kI: 0, kD: 0.004, kF: 0 });
      const wrist = chain('Wrist', left, top + 400,
        { motorId: 'neo', count: 1, currentLimit: 30 },
        { ratio: 60, efficiency: 0.9 },
        {
          gravityMode: 'angleDependent', mass: 1.5, inertia: inertia.rodAboutEnd(1.5, 0.3),
          cgRadius: 0.15, tipRadius: 0.3, friction: 0.2,
        },
        { target: -45, kP: 0.02, kI: 0, kD: 0.002, kF: 0 });
      const joint = makeBlock('joint');
      added.push(mk(joint, left + 760, top + 230));
      wires.push(
        edge(arm.id, 'tip', joint.id, 'parent', 'mount'),
        edge(joint.id, 'child', wrist.id, 'mount', 'mount'),
      );
    }

    // Boxes go first so they render behind the blocks they hold.
    setNodes((ns) => [...boxes, ...ns, ...added]);
    setEdges((es) => es.concat(wires));
    setView('canvas');
    requestAnimationFrame(() => flow.current?.fitView({ duration: 300, padding: 0.15 }));
  };

  const updateBlock = (b: Block) =>
    setNodes((ns) => ns.map((n) => (n.id === b.id ? { ...n, data: { block: b } } : n)));

  /** Removes every selected node, plus any edge touching one of them. */
  const removeSelected = useCallback(() => {
    const ids = new Set(selectedIds.length ? selectedIds : (selected ? [selected] : []));
    if (ids.size === 0) return;
    setNodes((ns) => ns.filter((n) => !ids.has(n.id)));
    setEdges((es) => es.filter((e) => !ids.has(e.source) && !ids.has(e.target)));
    setSelected(null);
    setSelectedIds([]);
  }, [selectedIds, selected, setNodes, setEdges]);

  /* --- clipboard ---------------------------------------------------------- */

  /**
   * Clones a set of nodes with fresh ids, rewiring any edge whose BOTH ends are
   * inside the selection. Edges with only one end selected are dropped -- a
   * copied gearbox shouldn't silently re-attach to the original's motor, since
   * that would give one motor two chains and fail to compile.
   */
  const cloneNodes = useCallback((
    source: Node[], sourceEdges: RFEdge[], offset: number,
  ): { nodes: Node[]; edges: RFEdge[] } => {
    const idMap = new Map<string, string>();
    const cloned: Node[] = source.map((n) => {
      const prefix = n.type === 'group' ? 'mech'
        : n.type === 'plotter' ? 'plot'
        : ((n.data as { block?: Block }).block?.kind ?? 'node');
      const fresh = nextId(prefix === 'gear' ? 'gear' : prefix);
      idMap.set(n.id, fresh);
      // The block carries its own id, so it has to be rewritten too or the
      // solver would see two blocks claiming the same identity.
      const data = (n.data as { block?: Block }).block
        ? { ...n.data, block: { ...(n.data as { block: Block }).block, id: fresh } }
        : { ...n.data };
      return {
        ...n, id: fresh, data,
        position: { x: n.position.x + offset, y: n.position.y + offset },
        selected: true,
      };
    });
    const clonedEdges: RFEdge[] = sourceEdges
      .filter((e) => idMap.has(e.source) && idMap.has(e.target))
      .map((e) => {
        const s2 = idMap.get(e.source)!, t2 = idMap.get(e.target)!;
        return {
          ...e,
          id: `${s2}:${e.sourceHandle}->${t2}:${e.targetHandle}`,
          source: s2, target: t2,
        };
      });
    return { nodes: cloned, edges: clonedEdges };
  }, []);

  const copySelected = useCallback(() => {
    const ids = new Set(selectedIds);
    if (ids.size === 0) return;
    clipboard.current = {
      nodes: nodes.filter((n) => ids.has(n.id)),
      edges: edges.filter((e) => ids.has(e.source) && ids.has(e.target)),
    };
  }, [selectedIds, nodes, edges]);

  const pasteClipboard = useCallback(() => {
    const clip = clipboard.current;
    if (!clip || clip.nodes.length === 0) return;
    const { nodes: newNodes, edges: newEdges } = cloneNodes(clip.nodes, clip.edges, 40);
    setNodes((ns) => [...ns.map((n) => ({ ...n, selected: false })), ...newNodes]);
    setEdges((es) => es.concat(newEdges));
    setSelectedIds(newNodes.map((n) => n.id));
    setSelected(newNodes[0]?.id ?? null);
  }, [cloneNodes, setNodes, setEdges]);

  const duplicateSelected = useCallback(() => {
    const ids = new Set(selectedIds);
    if (ids.size === 0) return;
    const src = nodes.filter((n) => ids.has(n.id));
    const srcEdges = edges.filter((e) => ids.has(e.source) && ids.has(e.target));
    const { nodes: newNodes, edges: newEdges } = cloneNodes(src, srcEdges, 40);
    setNodes((ns) => [...ns.map((n) => ({ ...n, selected: false })), ...newNodes]);
    setEdges((es) => es.concat(newEdges));
    setSelectedIds(newNodes.map((n) => n.id));
    setSelected(newNodes[0]?.id ?? null);
  }, [selectedIds, nodes, edges, cloneNodes, setNodes, setEdges]);

  /* Keyboard shortcuts. Deliberately inert while a text field or dropdown has
     focus -- otherwise backspacing a typo out of the design-name box or a gain
     field would delete the selected blocks instead, which is unrecoverable. */
  useEffect(() => {
    const onKey = (e: KeyboardEvent) => {
      const t = e.target as HTMLElement | null;
      const typing = !!t && (
        t.tagName === 'INPUT' || t.tagName === 'TEXTAREA' || t.tagName === 'SELECT'
        || t.isContentEditable
      );
      if (typing) return;
      if (view !== 'canvas') return;

      const mod = e.metaKey || e.ctrlKey;
      if (!mod && (e.key === 'Delete' || e.key === 'Backspace')) {
        if (selectedIds.length || selected) { e.preventDefault(); removeSelected(); }
        return;
      }
      if (mod && e.key.toLowerCase() === 'c') { e.preventDefault(); copySelected(); return; }
      if (mod && e.key.toLowerCase() === 'v') { e.preventDefault(); pasteClipboard(); return; }
      if (mod && e.key.toLowerCase() === 'd') { e.preventDefault(); duplicateSelected(); return; }
      if (mod && e.key.toLowerCase() === 'a') {
        e.preventDefault();
        setNodes((ns) => ns.map((n) => ({ ...n, selected: true })));
        setSelectedIds(nodes.map((n) => n.id));
        return;
      }
      if (e.key === 'Escape') {
        setNodes((ns) => ns.map((n) => ({ ...n, selected: false })));
        setSelectedIds([]);
        setSelected(null);
      }
    };
    window.addEventListener('keydown', onKey);
    return () => window.removeEventListener('keydown', onKey);
  }, [view, selectedIds, selected, removeSelected, copySelected, pasteClipboard,
      duplicateSelected, nodes, setNodes]);

  /* --- run ---------------------------------------------------------------- */

  /* Membership is geometric: a block belongs to whichever box its centre sits
     inside. Deriving it from position rather than storing a parent link means
     dragging a block in or out just works, with no stale references to clean
     up when a box is deleted. */
  const groupNodes = useMemo(() => nodes.filter((n) => n.type === 'group'), [nodes]);

  const groups = useMemo((): MechanismGroup[] => groupNodes.map((g) => {
    const gx = g.position.x, gy = g.position.y;
    const gw = (g.width ?? (g.style?.width as number) ?? 420);
    const gh = (g.height ?? (g.style?.height as number) ?? 240);
    const memberIds = nodes
      .filter((n) => n.type !== 'group' && n.type !== 'plotter')
      .filter((n) => {
        const cx = n.position.x + (n.width ?? 172) / 2;
        const cy = n.position.y + (n.height ?? 80) / 2;
        return cx >= gx && cx <= gx + gw && cy >= gy && cy <= gy + gh;
      })
      .map((n) => n.id);
    return { id: g.id, label: ((g.data as Record<string, unknown>).label as string) || 'Mechanism', memberIds };
  }), [groupNodes, nodes]);

  /** Everything visually inside a box, plotters included -- used for dragging. */
  const visualMembers = useCallback((g: Node): string[] => {
    const gx = g.position.x, gy = g.position.y;
    const gw = (g.width ?? (g.style?.width as number) ?? 620);
    const gh = (g.height ?? (g.style?.height as number) ?? 210);
    return nodes
      .filter((n) => n.type !== 'group')
      .filter((n) => {
        const cx = n.position.x + (n.width ?? 172) / 2;
        const cy = n.position.y + (n.height ?? 80) / 2;
        return cx >= gx && cx <= gx + gw && cy >= gy && cy <= gy + gh;
      })
      .map((n) => n.id);
  }, [nodes]);

  const plotterNodes = useMemo(() => nodes.filter((n) => n.type === 'plotter'), [nodes]);
  const plotterIds = useMemo(() => new Set(plotterNodes.map((n) => n.id)), [plotterNodes]);
  const plotterEdges = useMemo(
    () => edges.filter((e) => plotterIds.has(e.target) && e.targetHandle === 'y'),
    [edges, plotterIds],
  );

  /* Edges handed to the compiler. A mechanism box is not a block, but it IS a
     legitimate edge SOURCE now that state blocks attach to boxes -- so the
     filter keeps group-sourced edges instead of dropping them as dangling.
     Every other compiler pass looks its endpoints up in the block map and
     skips what it does not find, so the extra edges are inert everywhere but
     the state-block resolution that wants them. */
  const toSimEdges = useCallback((): SimEdge[] => {
    const groupIds = new Set(groupNodes.map((g) => g.id));
    return edges
      .filter((e) => (blockById.has(e.source) || groupIds.has(e.source))
        && blockById.has(e.target))
      .map((e) => ({
        from: { blockId: e.source, portId: e.sourceHandle ?? 'out' },
        to: { blockId: e.target, portId: e.targetHandle ?? 'in' },
      }));
  }, [edges, blockById, groupNodes]);

  const run = useCallback(() => {
    try {
      const simEdges = toSimEdges();
      const sys = compile(blocks, simEdges, groups);
      // No global target any more: a controller block owns its own setpoint.
      const prog = programs.find((p) => p.id === activeProgram) ?? null;
      const schedule = prog ? compileProgram(prog, sys.stateGroups, actions) : undefined;
      // A program needs enough runway to actually finish; pad past its last
      // wait so the final state has time to settle.
      const runFor = prog ? Math.max(duration, programDuration(prog, actions) + 1) : duration;
      const r = simulate(sys, { duration: runFor, schedule, triggers: triggerValues });
      setResult(r);
      setStateGroups(sys.stateGroups);
      setFrame((f) => (f >= r.steps ? 0 : f));
      setError(null);
      setErrorBlockId(null);
      setCompiled({
        mechanisms: sys.mechanisms.map((m) => ({
          motorId: m.motorBlock.id, solidId: m.solid.id,
          ratio: m.ratio, efficiency: m.efficiency, inertiaSolid: m.inertiaSolid,
          linear: m.linearDisplay,
          lqr: (m.controller?.kind === 'lqr' && m.lqrGains)
            ? { blockId: m.controller.id, k1: m.lqrGains.k1, k2: m.lqrGains.k2 }
            : null,
        })),
      });
    } catch (e) {
      setError(e instanceof Error ? e.message : String(e));
      setErrorBlockId(e instanceof CompileError ? e.blockId ?? null : null);
      setResult(null);
    }
  }, [toSimEdges, blocks, duration, groups, programs, actions, activeProgram, triggerValues]);

  /* Live tuning: re-run automatically a beat after anything changes, rather
     than making the person click Run after every field edit. Debounced so a
     drag or a fast typed number does not trigger a solve on every keystroke;
     the button stays as an explicit, immediate re-run. */
  useEffect(() => {
    if (runMode === 'live') return;
    const t = setTimeout(run, 180);
    return () => clearTimeout(t);
  }, [run, runMode]);

  /* Live mode advances one shared Run against the wall clock instead of
     solving a fixed window up front. Same solver, same stepping -- the only
     difference is that nothing decides in advance when to stop. */
  useEffect(() => {
    if ((runMode !== 'live' && runMode !== 'transition') || !liveRunning) return;
    let cancelled = false;
    try {
      const sys = compile(blocks, toSimEdges(), groups);
      /* The schedule has to be built here too, not just in the fixed-duration
         path. A live run is the same solver stepping the same way -- the only
         thing that differs is who decides when to stop -- so dropping the
         program here meant the selected sequence silently did nothing in real
         time: every controller sat on its own typed-in target, the mechanism
         refused to move, and editing a setpoint by hand DID move it, which
         makes it look like the state block is broken rather than the schedule
         never having been handed over. */
      /* Transition mode deliberately runs WITHOUT the program.
         The point of the mode is to watch what the programming graph does on
         its own, and a running program writes the same controller targets the
         rules do -- so leaving it in would mean watching two things fight and
         not being able to tell which one moved the mechanism. */
      const prog = runMode === 'transition'
        ? null
        : programs.find((p) => p.id === activeProgram) ?? null;
      const schedule = prog ? compileProgram(prog, sys.stateGroups, actions) : undefined;
      /* triggersRef, not triggerValues: this effect must not re-run when a
         switch is flipped, or the run is rebuilt from rest and the animation
         snaps back to the start. The current values are read once here to seed
         the run, and every later change is pushed in through setTriggers. */
      const r = createRun(sys, { duration: 2, schedule, triggers: triggersRef.current });
      liveRun.current = r;
      setStateGroups(sys.stateGroups);
      setError(null);
      setErrorBlockId(null);
      setCompiled({
        mechanisms: sys.mechanisms.map((m) => ({
          motorId: m.motorBlock.id, solidId: m.solid.id,
          ratio: m.ratio, efficiency: m.efficiency, inertiaSolid: m.inertiaSolid,
          linear: m.linearDisplay,
          lqr: (m.controller?.kind === 'lqr' && m.lqrGains)
            ? { blockId: m.controller.id, k1: m.lqrGains.k1, k2: m.lqrGains.k2 }
            : null,
        })),
      });

      let last = performance.now();
      let carry = 0;
      const tick = (now: number) => {
        if (cancelled) return;
        carry += (now - last) / 1000;
        last = now;
        // Cap the catch-up so a backgrounded tab does not return and try to
        // simulate the entire time it was away in one frame.
        const advance = Math.min(Math.floor(carry / r.dt), Math.ceil(0.25 / r.dt));
        if (advance > 0) {
          carry -= advance * r.dt;
          r.advance(advance);
          const snap = r.snapshot();
          setResult(snap);
          setFrame(snap.steps - 1);
        }
        liveRaf.current = requestAnimationFrame(tick);
      };
      liveRaf.current = requestAnimationFrame(tick);
    } catch (e) {
      setError(e instanceof Error ? e.message : String(e));
      setErrorBlockId(e instanceof CompileError ? e.blockId ?? null : null);
      setLiveRunning(false);
    }
    return () => {
      cancelled = true;
      if (liveRaf.current !== null) cancelAnimationFrame(liveRaf.current);
    };
  }, [runMode, liveRunning, blocks, toSimEdges, groups, programs, actions, activeProgram]);

  /* Trigger changes are pushed into the RUNNING simulation rather than
     restarting it. This is the whole difference the transition mode buys: the
     mechanism keeps its position, its velocity, and its latch memory, so
     flipping a switch looks like an operator pressing a button mid-match
     instead of the match starting over. */
  useEffect(() => {
    triggersRef.current = triggerValues;
    liveRun.current?.setTriggers(triggerValues);
  }, [triggerValues]);

  /* Series are built per plotter, so each one gets its own independent pair of
     axes. Unit families are assigned to axes in the order they appear within
     that plotter; a third is refused, because a chart with three scales is a
     chart nobody reads. */
  const buildSeries = useCallback((plotterId: string): Series[] => {
    if (!result) return [];
    const families: string[] = [];
    const out: Series[] = [];
    for (const e of plotterEdges) {
      if (e.target !== plotterId) continue;
      const key = (e.data as { channel?: string } | undefined)?.channel;
      if (!key || !result.data[key]) continue;
      const ch = result.channels.find((c) => c.key === key)!;
      const group = AXIS_GROUP[ch.family] ?? ch.family;
      let ax = families.indexOf(group);
      if (ax === -1) {
        if (families.length >= 2) continue;
        families.push(group);
        ax = families.length - 1;
      }
      out.push({
        key, label: ch.label, unit: ch.unit, family: ch.family,
        color: resolve(FAMILY_COLOR[ch.family] ?? '#a3adb4'),
        data: result.data[key], axis: ax as 0 | 1,
      });
    }

    /* Two channels measuring the same physical dimension in different units --
       one mechanism reporting RPM, another deg/s -- would otherwise be drawn
       against a shared axis as if the numbers were comparable. Convert every
       such series onto the first one's unit so the axis means one thing. */
    const canonical = new Map<string, string>();
    for (const s of out) {
      const dim = dimensionOf(s.unit);
      if (dim && !canonical.has(dim)) canonical.set(dim, s.unit);
    }
    return out.map((s) => {
      const dim = dimensionOf(s.unit);
      if (!dim) return s;
      const target = canonical.get(dim)!;
      if (target === s.unit) return s;
      const f = conversionFactor(s.unit, target);
      const scaled = new Float64Array(s.data.length);
      for (let i = 0; i < s.data.length; i++) scaled[i] = s.data[i] * f;
      return { ...s, data: scaled, unit: target, label: `${s.label} (${unitLabel(s.unit)})` };
    });
  }, [result, plotterEdges]);

  const seriesByPlotter = useMemo(
    () => new Map(plotterNodes.map((p) => [p.id, buildSeries(p.id)])),
    [plotterNodes, buildSeries],
  );

  /* The bottom panel follows the selected plotter, or the first one otherwise,
     so clicking a plotter on the canvas focuses its chart below. */
  const focusedPlotterId = useMemo(() => {
    if (selected && plotterIds.has(selected)) return selected;
    return plotterNodes[0]?.id ?? null;
  }, [selected, plotterIds, plotterNodes]);

  const series = focusedPlotterId ? seriesByPlotter.get(focusedPlotterId) ?? [] : [];
  const focusedEdges = plotterEdges.filter((e) => e.target === focusedPlotterId);
  const droppedSeries = focusedEdges.length - series.length;

  /* One animatable entry per simulated mechanism. Position comes straight from
     the recorded trajectory, so the animation is the simulation -- not a
     re-derivation that could drift from it. */
  const motionMechs = useMemo((): MotionMech[] => {
    if (!result) return [];
    return result.mechanisms.map((m) => {
      const solid = blockById.get(m.solidId) as Extract<Block, { kind: 'solid' }> | undefined;
      const pos = result.data[`${m.solidId}.position`];
      const vel = result.data[`${m.solidId}.velocity`];
      if (!solid || !pos || !vel) return null;

      const chans = channelsFor(solid);
      const posUnit = chans.find((c) => c.key.endsWith('.position'))!.unit;
      const velUnit = chans.find((c) => c.key.endsWith('.velocity'))!.unit;
      const archetype = archetypeFor(solid);

      // Renderers work in SI -- radians for rotation, metres for travel.
      const toBase = archetype === 'elevator' ? 1 : conversionFactor(posUnit, 'rad');

      // A controller's setpoint only makes sense as a pose marker when it
      // tracks position; a velocity setpoint is shown as a readout instead.
      const ctrl = m.controllerId ? blockById.get(m.controllerId) : undefined;
      let setpoint: number | null = null;
      let velocitySetpoint: number | null = null;
      if (ctrl && (ctrl.kind === 'pid' || ctrl.kind === 'bangbang')) {
        if (ctrl.source?.endsWith('.velocity')) velocitySetpoint = ctrl.target;
        else setpoint = ctrl.target;
      } else if (ctrl && ctrl.kind === 'lqr') {
        setpoint = ctrl.targetPos;
      }

      let lo = Infinity, hi = -Infinity;
      for (let k = 0; k < pos.length; k++) {
        if (pos[k] < lo) lo = pos[k];
        if (pos[k] > hi) hi = pos[k];
      }
      if (setpoint !== null) { lo = Math.min(lo, setpoint); hi = Math.max(hi, setpoint); }

      // A revolute joint carries the parent's orientation into the child; a
      // prismatic one only carries position. The solver draws exactly the same
      // distinction, so the drawing and the physics agree by construction.
      const parentMech = m.parentSolidId
        ? result.mechanisms.find((x) => x.solidId === m.parentSolidId)
        : undefined;
      const inheritsParentAngle = !!parentMech && !parentMech.linearDisplay;

      return {
        id: m.solidId, label: m.solidId, archetype,
        position: pos, toBase, positionUnit: posUnit,
        velocity: vel, velocityUnit: velUnit,
        setpoint, velocitySetpoint, posMin: lo, posMax: hi,
        /* The POWERED carrier, not the immediate parent. A wrist bolted to the
           top stage of a cascade names that stage as its parent, but the stage
           has no mechanism of its own -- so grouping by it would leave the
           wrist looking parentless and give it a card of its own, floating
           beside the elevator instead of drawn riding on it. */
        parentId: m.parentOwnerSolidId ?? m.parentSolidId,
        inheritsParentAngle,
        /* A multi-stage elevator's own stages, as extensions relative to the
           stage below. The setpoint is split the same way the solver splits
           the position, so the marker lands where the carriage will. */
        ownStages: (() => {
          if (m.stageKeys.length < 2) return [];
          const toMetres = conversionFactor(posUnit, 'm');
          const targets = setpoint === null ? null
            : stageExtensions(solid, setpoint * toMetres).map((v) => v / toMetres);
          return m.stageKeys.map((key, k) => {
            const sdata = result.data[key] ?? new Float64Array();
            let smax = targets ? targets[k] : 0;
            for (let j = 0; j < sdata.length; j++) if (sdata[j] > smax) smax = sdata[j];
            if (solid.stageTravel && solid.stageTravel > 0) {
              smax = Math.max(smax, solid.stageTravel / toMetres);
            }
            return {
              label: k === m.stageKeys.length - 1 ? 'carriage' : `stage ${k + 1}`,
              position: sdata, min: 0, max: smax,
              setpoint: targets ? targets[k] : null,
            };
          });
        })(),
        passiveStages: m.passiveChildIds.map((pid) => {
          const pdata = result.data[`${pid}.position`];
          let plo = Infinity, phi = -Infinity;
          if (pdata) for (let k = 0; k < pdata.length; k++) {
            if (pdata[k] < plo) plo = pdata[k];
            if (pdata[k] > phi) phi = pdata[k];
          }
          return {
            id: pid,
            position: pdata ?? new Float64Array(),
            min: Number.isFinite(plo) ? plo : 0,
            max: Number.isFinite(phi) ? phi : 0,
          };
        }),
      } as MotionMech;
    }).filter((x): x is MotionMech => x !== null);
  }, [result, blockById]);

  /* Rendering-only merges: the failing block gets a red-flag, the LQR block
     gets its computed gains, and each plotter gets its live series count --
     without touching the nodes React Flow treats as source of truth for drag
     and selection. */
  const nodesForCanvas = useMemo(
    () => nodes.map((raw) => {
      /* Dim whichever layer is not being edited. Dimmed, not hidden: a
         condition is ABOUT a solid, so hiding the mechanism while wiring logic
         would remove the very thing the logic refers to, and the wire from a
         sensor to its solid would dangle in empty space. */
      const kind = raw.type === 'group' || raw.type === 'plotter'
        ? raw.type
        : (raw.data as { block?: Block }).block?.kind ?? raw.type;
      const isProgramming = PROGRAMMING_KINDS.has(String(kind));
      const dim = layer === 'programming' ? !isProgramming : isProgramming;
      const n = dim
        ? { ...raw, className: `${raw.className ?? ''} layer-dim`.trim() }
        : raw;

      if (n.id === errorBlockId) return { ...n, data: { ...n.data, hasError: true } };
      if (n.type === 'plotter') {
        const count = plotterEdges.filter((e) => e.target === n.id).length;
        return { ...n, data: { ...n.data, seriesCount: count } };
      }
      if (n.type === 'group') {
        const g = groups.find((x) => x.id === n.id);
        return { ...n, data: { ...n.data, memberCount: g?.memberIds.length ?? 0 } };
      }
      const lqrHere = compiled?.mechanisms.find((m) => m.lqr?.blockId === n.id)?.lqr;
      if (lqrHere) {
        return { ...n, data: { ...n.data, gains: { k1: lqrHere.k1, k2: lqrHere.k2 } } };
      }
      return n;
    }),
    [nodes, errorBlockId, compiled, plotterEdges, groups, layer],
  );

  /* --- plotters, save, load ------------------------------------------------ */

  const addPlotter = () => {
    const id = nextId('plot');
    setNodes((ns) => ns.concat({
      id, type: 'plotter',
      position: { x: 200 + Math.random() * 260, y: 300 + Math.random() * 120 },
      data: { title: 'Plotter', seriesCount: 0 },
    }));
    setSelected(id);
  };

  /* Dragging a box carries its contents. Membership is geometric, so it has to
     be snapshotted when the drag STARTS -- recomputing each frame would let
     blocks fall out of the box the moment it moved off them, and they would
     stop following partway through the drag. */
  const dragMembers = useRef<Map<string, string[]>>(new Map());

  const handleNodesChange = useCallback((changes: NodeChange[]) => {
    const extra: NodeChange[] = [];
    for (const c of changes) {
      if (c.type !== 'position') continue;
      const g = nodes.find((n) => n.id === c.id && n.type === 'group');
      if (!g) continue;

      if (c.dragging === false) { dragMembers.current.delete(c.id); continue; }
      if ((g.data as Record<string, unknown>).moveContents === false) continue;
      if (!c.position) continue;

      let members = dragMembers.current.get(c.id);
      if (!members) { members = visualMembers(g); dragMembers.current.set(c.id, members); }

      const dx = c.position.x - g.position.x;
      const dy = c.position.y - g.position.y;
      if (dx === 0 && dy === 0) continue;

      for (const id of members) {
        // Never fight an explicit change already in this batch.
        if (changes.some((cc) => cc.type === 'position' && cc.id === id)) continue;
        const n = nodes.find((nn) => nn.id === id);
        if (!n) continue;
        extra.push({
          type: 'position', id,
          position: { x: n.position.x + dx, y: n.position.y + dy },
          dragging: c.dragging,
        });
      }
    }
    onNodesChange(extra.length ? [...changes, ...extra] : changes);
  }, [nodes, visualMembers, onNodesChange]);

  const addGroup = () => {
    const id = nextId('mech');
    setNodes((ns) => [
      // Boxes go first in the array so they render behind the blocks they hold.
      { id, type: 'group',
        position: { x: 200 + Math.random() * 120, y: 60 + Math.random() * 80 },
        width: 620, height: 210,
        data: { label: 'Mechanism', moveContents: true },
        selectable: true, draggable: true, zIndex: -1 },
      ...ns,
    ]);
    setSelected(id);
  };

  const renameGroup = (id: string, label: string) =>
    setNodes((ns) => ns.map((n) => (n.id === id ? { ...n, data: { ...n.data, label } } : n)));

  const renamePlotter = (id: string, title: string) =>
    setNodes((ns) => ns.map((n) => (n.id === id ? { ...n, data: { ...n.data, title } } : n)));

  /* Code export compiles the graph fresh rather than reusing the last run's
     result: the export has to reflect what is on the canvas right now, and a
     stale success from before an edit would silently ship the wrong gains. A
     design that does not compile cannot be exported, and says why. */
  const onExportCode = (codegenTarget: CodegenTarget) => {
    try {
      const sys = compile(blocks, toSimEdges(), groups);
      const { entries, plans, warnings } =
        generateJava(sys, groups, designName, codegenTarget, programs, actions);
      const base = filenameFor(designName).replace(/\.json$/, '');
      const suffix = codegenTarget === 'cmd3' ? '-java-2027' : '-java';
      downloadBlob(`${base}${suffix}.zip`, makeZip(entries));
      setExportNote({
        text: `Exported ${plans.length} ${codegenTarget === 'cmd3' ? 'mechanism' : 'subsystem'}`
          + `${plans.length === 1 ? '' : 's'} (${entries.length} files,`
          + ` ${codegenTarget === 'cmd3' ? 'WPILib 2027 / commands v3' : 'classic WPILib'}).`,
        warnings,
      });
      setError(null);
      setErrorBlockId(null);
    } catch (e) {
      setError(e instanceof Error ? e.message : String(e));
      setErrorBlockId(e instanceof CompileError ? e.blockId ?? null : null);
      setExportNote(null);
    }
  };

  const onSave = () => {
    downloadJson(filenameFor(designName), serialize(nodes, edges, duration, designName, programs, actions));
  };

  const onLoadFile = async (file: File) => {
    try {
      const parsed = deserialize(await file.text());
      setNodes(parsed.nodes);
      setEdges(parsed.edges);
      setDuration(parsed.duration);
      setDesignName(parsed.name);
      setActions((parsed.actions as Action[]) ?? []);
      const loadedPrograms = (parsed.programs as Program[]) ?? [];
      setPrograms(loadedPrograms);
      /* Select the first program rather than leaving the file loaded with none
         active. A saved design that ships a program almost always means it to
         run -- leaving it deselected reproduced the same confusing symptom as
         the bug above, with the mechanism sitting still and no visible reason
         why, since "No program" is easy to miss in the top bar. */
      setActiveProgram(loadedPrograms[0]?.id ?? null);
      // Clear the id counter past everything in the file, or the next block
      // added would collide with one that was just loaded.
      bumpUid(highestIdSuffix(parsed.nodes));
      setSelected(null);
      setResult(null);
      setError(null);
      setErrorBlockId(null);
      setLoadError(null);
    } catch (e) {
      setLoadError(e instanceof Error ? e.message : 'Could not read that file.');
    }
  };

  /* The inspector floats over the right edge of the canvas. If the block that
     was just selected sits underneath it, slide the view left far enough to
     show the block, so opening the panel never hides what it is editing. */
  useEffect(() => {
    const rf = flow.current;
    const wrap = canvasRef.current;
    if (!rf || !wrap || !selected || view !== 'canvas') return;
    const node = rf.getNode(selected);
    if (!node || node.type === 'group') return;
    const vp = rf.getViewport();
    const right = (node.position.x + (node.measured?.width ?? 172)) * vp.zoom + vp.x;
    const limit = wrap.clientWidth - INSPECTOR_CLEARANCE;
    if (right > limit) rf.setViewport({ ...vp, x: vp.x - (right - limit) }, { duration: 200 });
  }, [selected, view]);

  const selectedGroup = selected ? groupNodes.find((g) => g.id === selected) ?? null : null;
  const selectedPlotter = selected ? plotterNodes.find((p) => p.id === selected) ?? null : null;
  const inspectorOpen = view === 'canvas' && !!(selectedBlock || selectedGroup || selectedPlotter);
  const clearSelection = () => {
    setNodes((ns) => ns.map((n) => (n.selected ? { ...n, selected: false } : n)));
    setSelected(null);
    setSelectedIds([]);
  };

  const elapsed = result ? (result.time[result.steps - 1] ?? 0) : 0;
  const runLabel = runMode === 'fixed' ? `Fixed · ${duration} s`
    : runMode === 'live' ? 'Real time' : 'Transition test';
  const focusedTitle = focusedPlotterId
    ? ((plotterNodes.find((p) => p.id === focusedPlotterId)?.data as Record<string, unknown>)?.title as string) || focusedPlotterId
    : null;

  const paletteRow = (
    label: string, shape: string, color: string, onClick: () => void, hint?: string,
  ) => (
    <button key={label} className="palette-item" onClick={onClick} title={hint}>
      <span className="glyph-box">
        <span className={`glyph ${shape}`} style={{ ['--h' as string]: color }} />
      </span>
      {label}
    </button>
  );
  const blockRow = (kind: Block['kind'], label: string, type: PortType, hint?: string) =>
    paletteRow(label, PORT_SHAPE[type], TYPE_COLOR[type], () => addBlock(kind), hint);

  return (
    <div className="shell">
      <header className="topbar">
        <div className="wordmark">Ano<span>dized</span></div>
        <input
          className="design-name"
          value={designName}
          onChange={(e) => setDesignName(e.target.value)}
          onFocus={(e) => e.target.select()}
          placeholder="Untitled design"
          aria-label="Design name"
          title="Names the file when you save"
        />
        <div className="tabs">
          <button className={`tab${view === 'canvas' ? ' on' : ''}`}
            onClick={() => setView('canvas')}>Design</button>
          <button className={`tab${view === 'graphs' ? ' on' : ''}`}
            onClick={() => setView('graphs')}>
            Graphs{plotterNodes.length > 1 && <span className="count">{plotterNodes.length}</span>}
          </button>
          <button className={`tab${view === 'motion' ? ' on' : ''}`}
            onClick={() => setView('motion')}>Motion</button>
          <button className={`tab${view === 'actions' ? ' on' : ''}`}
            onClick={() => setView('actions')}>
            Actions{actions.length + programs.length > 0
              && <span className="count">{actions.length + programs.length}</span>}
          </button>
        </div>
        <div className="spacer" />

        <div className="topbar-group">
          {programs.length > 0 && (
            <select
              value={activeProgram ?? ''}
              onChange={(e) => setActiveProgram(e.target.value || null)}
              style={{ width: 152 }}
              aria-label="Program to run"
              title="Program to run"
            >
              <option value="">No program</option>
              {programs.map((p) => (
                <option key={p.id} value={p.id}>{p.name}</option>
              ))}
            </select>
          )}
          <Menu label={runLabel} title="Run settings" wide quiet>
            {() => (
              <>
                <div className="field">
                  <label>Mode</label>
                  <select value={runMode}
                    onChange={(e) => {
                      setLiveRunning(false);
                      setRunMode(e.target.value as 'fixed' | 'live' | 'transition');
                    }}>
                    <option value="fixed">Fixed duration</option>
                    <option value="live">Real time</option>
                    <option value="transition">Transition test</option>
                  </select>
                  <div className="hint">
                    {runMode === 'fixed'
                      ? 'Solves the whole window at once and re-solves as you edit'
                      : runMode === 'live'
                        ? 'Advances against the clock with no end. Edits restart the run'
                        : 'Runs with no program attached. Flipping a trigger takes effect '
                          + 'on the next step, so the mechanism keeps its position, speed '
                          + 'and latches'}
                  </div>
                </div>
                {runMode === 'fixed' && (
                  <div className="field" style={{ marginBottom: 0 }}>
                    <label>Duration (s)</label>
                    <input type="number" value={duration} step={0.25} min={0.1}
                      onChange={(e) => setDuration(Math.max(0.1, parseFloat(e.target.value) || 0.1))} />
                  </div>
                )}
              </>
            )}
          </Menu>
          {runMode === 'fixed' ? (
            <button className="btn primary" onClick={run}
              title="The design re-solves on every edit. This runs it again now">
              Run
            </button>
          ) : (
            <>
              <span className="stat num">{elapsed.toFixed(1)} s</span>
              <button className="btn primary" onClick={() => setLiveRunning((v) => !v)}>
                {liveRunning ? 'Stop' : 'Start'}
              </button>
            </>
          )}
        </div>

        <div className="topbar-group">
          <Menu label="File" quiet>
            {(close) => (
              <>
                <button className="menu-item" role="menuitem"
                  onClick={() => { onSave(); close(); }}>Save design</button>
                <button className="menu-item" role="menuitem"
                  onClick={() => { fileRef.current?.click(); close(); }}>Open design</button>
                <div className="menu-sep" />
                <div className="menu-label">Export robot code</div>
                <button className="menu-item" role="menuitem"
                  onClick={() => { onExportCode('cmd3'); close(); }}>
                  WPILib 2027<span className="meta">commands v3</span>
                </button>
                <button className="menu-item" role="menuitem"
                  onClick={() => { onExportCode('classic'); close(); }}>
                  WPILib 2026<span className="meta">classic</span>
                </button>
              </>
            )}
          </Menu>
          <button className="btn quiet" onClick={() => setShowLibrary(true)}>Library</button>
        </div>
        <input
          ref={fileRef} type="file" accept="application/json,.json"
          style={{ display: 'none' }}
          onChange={(e) => {
            const f = e.target.files?.[0];
            if (f) onLoadFile(f);
            e.target.value = '';
          }}
        />
      </header>

      {loadError && (
        <div className="loadbar">
          {loadError}
          <button className="iconbtn" aria-label="Dismiss" onClick={() => setLoadError(null)}>×</button>
        </div>
      )}

      {exportNote && (
        <div className="loadbar ok">
          <span>{exportNote.text}</span>
          <button className="iconbtn" aria-label="Dismiss" onClick={() => setExportNote(null)}>×</button>
          {exportNote.warnings.length > 0 && (
            <ul className="loadbar-warnings">
              {exportNote.warnings.map((w) => <li key={w}>{w}</li>)}
            </ul>
          )}
        </div>
      )}

      {showLibrary && <Library onClose={() => setShowLibrary(false)} />}

      <div className="body">
        {view === 'canvas' && (
          <aside className="rail">
            <div className="layer-switch">
              <button className={layer === 'design' ? 'on' : ''}
                onClick={() => setLayer('design')}>Mechanism</button>
              <button className={layer === 'programming' ? 'on' : ''}
                onClick={() => setLayer('programming')}>Programming</button>
            </div>

            {layer === 'design' ? (
              <>
                <h2 className="railhead">Drive</h2>
                {blockRow('battery', 'Battery', 'electrical')}
                {blockRow('motor', 'Motor', 'rotational')}
                {blockRow('gear', 'Gear', 'rotational')}
                {blockRow('solid', 'Solid', 'linear', 'A flywheel, elevator or arm')}
                {blockRow('joint', 'Joint', 'mount', 'Mounts one solid on another')}

                <h2 className="railhead">Control</h2>
                {blockRow('pid', 'PID', 'control')}
                {blockRow('bangbang', 'Bang-bang', 'control')}
                {blockRow('lqr', 'LQR', 'control')}
                {blockRow('voltage', 'Voltage', 'control', 'Open loop: a fixed voltage')}
              </>
            ) : (
              <>
                <h2 className="railhead">Sensors</h2>
                {blockRow('limitSwitch', 'Limit switch', 'sense',
                  'Wire a solid’s pentagon port into it. Arms and elevators only')}
                {blockRow('encoder', 'Encoder', 'sense',
                  'A position or velocity threshold on a solid. No extra hardware')}

                <h2 className="railhead">Logic</h2>
                {blockRow('if', 'If', 'boolean', 'And, or, not')}
                {blockRow('waitUntil', 'Wait until', 'boolean', 'Latches true once its input fires')}
                {blockRow('while', 'While', 'boolean', 'Holds a state only while its input is true')}
                {blockRow('trigger', 'Trigger', 'boolean', 'A switch you flip by hand in Motion')}
              </>
            )}

            {layer === 'design' && (
              <>
                <h2 className="railhead">Starters</h2>
                {paletteRow('Cascade elevator', PORT_SHAPE.linear, TYPE_COLOR.linear,
                  () => addStarter('cascade'),
                  'A wired three-stage elevator with a controller')}
                {paletteRow('Arm with wrist', PORT_SHAPE.rotational, TYPE_COLOR.rotational,
                  () => addStarter('wristArm'),
                  'A wired arm carrying a powered wrist on a joint')}
              </>
            )}

            <h2 className="railhead">Organise</h2>
            {paletteRow('Mechanism box', 'frame', 'var(--ink-3)', addGroup,
              'Groups one motor chain and names it')}
            {blockRow('state', 'States', 'signal', 'Named target presets for a mechanism box')}
            {paletteRow('Plotter', PORT_SHAPE.signal, TYPE_COLOR.signal, addPlotter,
              'Wire hex ports into it to chart them')}
          </aside>
        )}

        {view === 'canvas' ? (
          <div className="canvas-wrap" ref={canvasRef}>
            <ReactFlow
              nodes={nodesForCanvas} edges={edges}
              onNodesChange={handleNodesChange} onEdgesChange={onEdgesChange}
              onConnect={onConnect} isValidConnection={isValidConnection}
              nodeTypes={nodeTypes}
              edgeTypes={edgeTypes}
              onSelectionChange={onSelectionChange}
              onInit={onFlowInit}
              fitView proOptions={PRO_OPTIONS}
              defaultEdgeOptions={DEFAULT_EDGE_OPTIONS}
              /* Drag on empty canvas draws a selection box; hold space or the
                 middle button to pan instead. Multi-select also works with
                 shift-click. */
              selectionOnDrag
              panOnDrag={PAN_ON_DRAG}
              selectionMode={SelectionMode.Partial}
              multiSelectionKeyCode="Shift"
              /* Our own keydown handler owns Delete/Backspace so it can ignore
                 keystrokes aimed at text fields; React Flow's built-in version
                 has no such guard. */
              deleteKeyCode={null}
            >
              <Background variant={BackgroundVariant.Dots} gap={24} size={1} color="#333b41" />
              <Controls showInteractive={false} />
            </ReactFlow>

            {inspectorOpen && (
              <aside className="inspector">
                <div className="inspector-head">
                  <span className="inspector-title">
                    {selectedBlock ? (KIND_LABEL[selectedBlock.kind] ?? selectedBlock.kind)
                      : selectedGroup ? 'Mechanism box' : 'Plotter'}
                  </span>
                  <span className="node-id">{selected}</span>
                  <div className="spacer" />
                  <button className="iconbtn" aria-label="Close inspector"
                    onClick={clearSelection}>×</button>
                </div>
                <div className="inspector-body">
                  {selectedGroup ? (
                    <>
                      <div className="field">
                        <label>Name</label>
                        <input
                          type="text"
                          value={((selectedGroup.data as Record<string, unknown>)?.label as string) ?? ''}
                          onChange={(ev) => renameGroup(selectedGroup.id, ev.target.value)}
                        />
                        <div className="hint">
                          Holds {groups.find((g) => g.id === selectedGroup.id)?.memberIds.length ?? 0} blocks.
                          A block belongs to the box its centre sits in, and a box
                          holds one motor chain
                        </div>
                      </div>
                      <div className="field">
                        <label>
                          <input
                            type="checkbox"
                            style={{ width: 'auto', marginRight: 8 }}
                            checked={((selectedGroup.data as Record<string, unknown>)?.moveContents) !== false}
                            onChange={(ev) => setNodes((ns) => ns.map((n) =>
                              (n.id === selectedGroup.id ? { ...n, data: { ...n.data, moveContents: ev.target.checked } } : n)))}
                          />
                          Move blocks with the box
                        </label>
                        <div className="hint">
                          Turn off to move or resize the box on its own
                        </div>
                      </div>
                      <button className="btn" style={{ width: '100%' }} onClick={removeSelected}>
                        Remove box
                      </button>
                    </>
                  ) : selectedPlotter ? (
                    <>
                      <div className="field">
                        <label>Name</label>
                        <input
                          type="text"
                          value={((selectedPlotter.data as Record<string, unknown>)?.title as string) ?? ''}
                          onChange={(ev) => renamePlotter(selectedPlotter.id, ev.target.value)}
                        />
                        <div className="hint">
                          The chart heading. Wire hex ports into the Y input to add series
                        </div>
                      </div>
                      <button className="btn" style={{ width: '100%' }} onClick={removeSelected}>
                        Remove plotter
                      </button>
                    </>
                  ) : (
                    <Inspector
                      block={selectedBlock} onChange={updateBlock} onDelete={removeSelected}
                      controlled={motorIsControlled}
                      sourceOptions={controllerSources}
                      sourceUnit={controllerUnit}
                      stateControllers={
                        selectedBlock?.kind === 'state'
                          ? (stateGroups.find((g) => g.blockId === selectedBlock.id)?.controllerIds ?? [])
                              .map((cid) => {
                                const grp = stateGroups.find((g) => g.blockId === selectedBlock.id)!;
                                const ctrlBlock = blockById.get(cid);
                                let unit = '';
                                if (ctrlBlock?.kind === 'voltage') unit = 'V';
                                else if (ctrlBlock?.kind === 'pid' || ctrlBlock?.kind === 'bangbang') {
                                  for (const b of blocks) {
                                    const ch = channelsFor(b).find((c) => c.key === ctrlBlock.source);
                                    if (ch) { unit = ch.unit; break; }
                                  }
                                }
                                return { id: cid, label: grp.controllerLabels[cid] ?? cid, unit };
                              })
                          : undefined
                      }
                    />
                  )}
                </div>
              </aside>
            )}
          </div>
        ) : view === 'actions' ? (
          <ActionsView programs={programs} actions={actions} groups={stateGroups}
            activeId={activeProgram} onChange={setPrograms}
            onChangeActions={setActions} onSelect={setActiveProgram} />
        ) : view === 'motion' ? (
          <div className="graphs-wrap">
            <MotionView
              live={runMode !== 'fixed' && liveRunning}
              triggers={compiledTriggers}
              triggerValues={triggerValues}
              onTrigger={(id, v) => setTriggerValues((prev) => ({ ...prev, [id]: v }))}
              mechs={motionMechs} time={result?.time ?? new Float64Array()}
              index={frame} onIndex={setFrame} />
          </div>
        ) : (
          <div className="graphs-wrap">
            <div className="graphs-inner">
              {plotterNodes.length === 0 && (
                <div className="empty-state">
                  No plotters yet. Add one from the Design tab and wire a hex port into it
                </div>
              )}
              {!result && plotterNodes.length > 0 && (
                <div className="empty-state">
                  Nothing to plot until the design compiles. The status bar says what is wrong
                </div>
              )}
              {result && plotterNodes.map((p) => {
                const s = seriesByPlotter.get(p.id) ?? [];
                const title = ((p.data as Record<string, unknown>).title as string) || p.id;
                return (
                  <section className="graphcard" key={p.id}>
                    <div className="graphcard-head">
                      <h3 className="graphcard-title">{title}</h3>
                      <div className="spacer" />
                      {s.map((x) => (
                        <span className="legend-item" key={x.key} style={{ padding: 0 }}>
                          <span className="swatch" style={{ background: x.color }} />
                          {x.label}
                        </span>
                      ))}
                    </div>
                    {s.length > 0
                      ? <Chart time={result.time} series={s} height={240} />
                      : <div className="empty" style={{ padding: '24px 0', textAlign: 'center' }}>
                          No series. Wire a hex port into this plotter’s Y input
                        </div>}
                  </section>
                );
              })}
            </div>
          </div>
        )}
      </div>

      {view === 'canvas' && (
        <section className={`results${dockOpen ? ' open' : ''}`}>
          <div className="results-head">
            <span className="results-title">{focusedTitle ?? 'Results'}</span>
            {result?.mechanisms.map((m) => (
              <span key={m.solidId} className="mechstat">
                <span className="mechstat-name">{m.solidId}</span>
                {m.timeToTarget !== undefined && (
                  <span className="stat" title="Time to reach the target">
                    settle <b>{m.timeToTarget === null ? '—' : `${m.timeToTarget.toFixed(3)} s`}</b>
                  </span>
                )}
                {m.overshoot !== null && (
                  <span className={`stat ${m.overshoot > 2 ? 'warn' : 'good'}`} title="Overshoot past the target">
                    over <b>{m.overshoot.toFixed(2)}</b>
                  </span>
                )}
                {m.steadyStateError !== null && (
                  <span className="stat" title="Steady-state error">
                    error <b>{m.steadyStateError.toFixed(2)}</b>
                  </span>
                )}
                <span className="stat">peak <b>{m.peakCurrent.toFixed(0)} A</b></span>
              </span>
            ))}
            <div className="spacer" />
            <button className="btn quiet" onClick={() => setDockOpen((v) => !v)}
              aria-expanded={dockOpen}>
              {dockOpen ? 'Hide chart' : 'Show chart'}
            </button>
          </div>

          {dockOpen && (
            <div className="results-body">
              <div className="chartbox">
                {result && series.length > 0
                  ? <Chart time={result.time} series={series} height={200} />
                  : <div className="empty" style={{ padding: '40px 0', textAlign: 'center' }}>
                      {result
                        ? 'Drag from a hex port to a plotter’s Y input to draw a trace'
                        : 'No traces until the design compiles'}
                    </div>}
              </div>

              <div className="legend">
                {plotterNodes.length === 0 && (
                  <div className="empty">No plotters. Add one from the palette</div>
                )}
                {plotterNodes.length > 0 && focusedEdges.length === 0 && (
                  <div className="empty">Drag from any block’s hex port to this plotter</div>
                )}
                {focusedEdges.map((e) => {
                  const src = blockById.get(e.source);
                  if (!src) return null;
                  const chans = channelsFor(src);
                  const key = (e.data as { channel?: string } | undefined)?.channel ?? chans[0].key;
                  const s = series.find((x) => x.key === key);
                  return (
                    <div key={e.id} className="channel-row">
                      <span className="swatch" style={{ background: s?.color ?? 'var(--ink-3)' }} />
                      <select
                        value={key}
                        aria-label="Series channel"
                        onChange={(ev) => setEdges((eds) => eds.map((x) =>
                          x.id === e.id ? { ...x, data: { channel: ev.target.value } } : x))}
                      >
                        {chans.map((c) => (
                          <option key={c.key} value={c.key}>{src.id} · {c.label}</option>
                        ))}
                      </select>
                      <button className="iconbtn" aria-label="Remove series"
                        onClick={() => setEdges((eds) => eds.filter((x) => x.id !== e.id))}>×</button>
                    </div>
                  );
                })}
                {droppedSeries > 0 && (
                  <div className="hint" style={{ color: 'var(--danger)' }}>
                    {droppedSeries} series hidden. A chart holds two unit scales
                  </div>
                )}
              </div>
            </div>
          )}
        </section>
      )}

      <footer className="statusbar">
        <div className={`status ${error ? 'err' : compiled ? 'ok' : ''}`}>
          <span className="status-dot" />
          {error ? <span>{error}</span> : compiled ? (
            compiled.mechanisms.length === 1 ? (
              <span className="stat">
                ratio <b>{compiled.mechanisms[0].ratio.toFixed(1)}:1</b>
                <span className="sep"> / </span>
                efficiency <b>{compiled.mechanisms[0].efficiency.toFixed(3)}</b>
                <span className="sep"> / </span>
                inertia <b>{compiled.mechanisms[0].inertiaSolid.toFixed(4)}</b> kg·m²
              </span>
            ) : (
              <span className="stat">
                <b>{compiled.mechanisms.length}</b> mechanisms on one bus
              </span>
            )
          ) : <span>Not solved yet</span>}
        </div>
        <div className="spacer" />
        {result && !error && (
          <>
            <span className="stat">peak <b>{result.peakCurrent.toFixed(0)} A</b></span>
            <span className={`stat ${result.minBusVoltage < 6.3 ? 'warn' : 'good'}`}
              title="Lowest bus voltage in the run. The roboRIO browns out at 6.3 V">
              min bus <b>{result.minBusVoltage.toFixed(2)} V</b>
            </span>
            <span className="stat" title="Solver timestep">step <b>{(result.dt * 1000).toFixed(3)} ms</b></span>
          </>
        )}
      </footer>
    </div>
  );
}
