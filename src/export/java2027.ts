/**
 * 2027 code export -- a WPILib commands v3 robot project.
 *
 * The layout, naming and control flow follow the team's reference project
 * (github.com/ShayanHasNo/2027-wpilib). What the generator emits, and why each
 * file exists, is documented in docs/code-export.md -- keep that file in step
 * with this one. Only the decisions that are invisible in the templates are
 * explained here.
 *
 * This target shares the PLAN with the classic generator (which mechanisms
 * exist, their goals and units) but none of its templates: the reference
 * project routes every motor request through an outputs object applied once
 * per loop, which is a different IO contract from classic's direct setters.
 */

import {
  System, Mechanism, MechanismGroup, ResolvedStateGroup, ConditionNode, TransitionRule,
} from '../sim/compile';
import { UNITS } from '../sim/units';
import { stageCount } from '../sim/blocks';
import { MOTORS } from '../sim/motors';
import type { Action, Program, ActionStep } from '../ActionsView';
import type { ZipEntry } from './zip';
import { condIdent, collectTriggers, collectLatches } from './conditions';
import {
  planSubsystems, type SubsystemPlan, type GeneratedExport,
  num, pascal, camel, toleranceFor, goalConstant,
} from './java';

const ROOT_PKG = 'first.robot';
const MECH_PKG = `${ROOT_PKG}.mechanisms`;
const NOMINAL_VOLTS = 12.0;

/* --- hardware mapping ------------------------------------------------------ */

type Vendor2027 = 'talonfx' | 'sparkmax' | 'sparkflex' | 'unknown';

function vendor2027(motorId: string): Vendor2027 {
  switch (motorId) {
    case 'krakenX60': case 'krakenX60Foc': case 'falcon500': return 'talonfx';
    case 'neo': case 'neo550': return 'sparkmax';
    case 'neoVortex': return 'sparkflex';
    // Brushed motors run on controllers this generator does not template.
    default: return 'unknown';
  }
}

const HARDWARE_SUFFIX: Record<Vendor2027, string | null> = {
  talonfx: 'TalonFX', sparkmax: 'SparkMax', sparkflex: 'SparkFlex', unknown: null,
};

const HARDWARE_LABEL: Record<Vendor2027, string> = {
  talonfx: 'TalonFX (Phoenix 6)', sparkmax: 'SPARK MAX (REVLib)',
  sparkflex: 'SPARK Flex (REVLib)', unknown: 'not generated',
};

/* --- the 2027 view of a mechanism ----------------------------------------- */

interface LimitSwitch {
  /** camelCase stem, e.g. "bottomLimit". */
  ident: string;
  label: string;
  threshold: number;
  direction: 'above' | 'below';
  unit: string;
  /** Name of the DIO channel constant in Schematic. */
  dioConst: string;
  blockId: string;
}

interface Plan27 extends SubsystemPlan {
  /** Field name on Robot, e.g. "elevator". */
  field: string;
  vendor: Vendor2027;
  /** Hardware IO class name, or null when no template exists for the motor. */
  hardwareClass: string | null;
  /** Schematic constant per motor on the shaft, leader first. */
  canConsts: string[];
  switches: LimitSwitch[];
  /** Display position units per rotor rotation. */
  posPerRotation: number;
  /** Display velocity units per rotor rotation-per-second. */
  velPerRps: number;
  /** Winding plus branch wiring resistance per motor, as the solver uses it. */
  simResistance: number;
  gains: Gains27;
}

interface Gains27 { kP: number; kI: number; kD: number; kG: number; kS: number; kV: number; }

const upperFirst = (s: string) => s[0].toUpperCase() + s.slice(1);

/** Volts across the motors that produce a given torque at the output, at stall. */
function voltsForOutputTorque(mech: Mechanism, torque: number): number {
  const spec = MOTORS[mech.motorBlock.motorId];
  if (!spec) return 0;
  const perMotor = torque / Math.max(1e-9, mech.ratio * mech.efficiency * mech.motorBlock.count);
  return (perMotor / spec.stallTorque) * spec.vNom;
}

/**
 * Gains in volts, in the mechanism's display units.
 *
 * kP/kI/kD are the simulated tune scaled from duty to volts. The feedforward
 * terms are NOT taken from the simulated kF: they are derived from the plant,
 * which the compiler already resolved. kG is the volts that hold the gravity
 * torque (including anything jointed onto this mechanism), kS the volts that
 * overcome the Coulomb friction, and kV the motor's back-EMF per unit of
 * mechanism speed. A hand-tuned constant kF approximates the same thing less
 * exactly, and is wrong for an arm, whose gravity load follows the cosine.
 */
function gains27(p: SubsystemPlan): Gains27 {
  const m = p.mech;
  const c = m.controller;
  let kP = 0, kI = 0, kD = 0;
  if (c?.kind === 'pid') {
    kP = c.kP * NOMINAL_VOLTS; kI = c.kI * NOMINAL_VOLTS; kD = c.kD * NOMINAL_VOLTS;
  } else if (c?.kind === 'lqr' && m.lqrGains) {
    kP = m.lqrGains.k1 * NOMINAL_VOLTS; kD = m.lqrGains.k2 * NOMINAL_VOLTS;
  } else if (c?.kind === 'bangbang') {
    // No linear equivalent exists; a proportional band the width of the
    // deadband saturates at the same error the bang-bang switched at.
    kP = (c.output * NOMINAL_VOLTS) / Math.max(1e-6, c.deadband);
  }
  const kG = p.archetype === 'flywheel' ? 0 : voltsForOutputTorque(m, m.nominalGravityTorque);
  const kS = m.friction > 0 ? voltsForOutputTorque(m, m.friction) : 0;
  // Volts of back-EMF per display velocity unit: rotor rad/s per unit, over Kv.
  const rotorRadPerSecPerUnit = m.ratio / Math.max(1e-12, m.velScale);
  const kV = rotorRadPerSecPerUnit / m.motor.Kv;
  return { kP, kI, kD, kG, kS, kV };
}

function plan27(sys: System, groups: MechanismGroup[]): Plan27[] {
  const base = planSubsystems(sys, groups);

  // Limit switches belong to the mechanism that reports the solid they watch.
  const switchNodes = new Map<string, Extract<ConditionNode, { kind: 'sensor' }>>();
  for (const node of sys.program.conditions) {
    if (node.kind === 'sensor' && node.physical) switchNodes.set(node.blockId, node);
  }

  return base.map((p) => {
    const m = p.mech;
    const N = p.className;
    const field = camel(N);
    const vendor = vendor2027(m.motorBlock.motorId);
    const suffix = HARDWARE_SUFFIX[vendor];

    const canConsts = Array.from({ length: m.motorBlock.count }, (_, i) =>
      m.motorBlock.count === 1 ? `${field}CanId` : `${field}Motor${i + 1}CanId`);

    const owned = new Set([m.solid.id, ...m.passiveChildren.map((c) => c.id)]);
    const seen = new Set<string>();
    const switches: LimitSwitch[] = [];
    for (const node of switchNodes.values()) {
      if (!owned.has(node.solidId)) continue;
      let ident = condIdent(node);
      while (seen.has(ident)) ident = `${ident}${switches.length + 1}`;
      seen.add(ident);
      switches.push({
        ident, label: node.label, threshold: node.threshold, direction: node.direction,
        unit: node.unit, dioConst: `${field}${upperFirst(ident)}DioChannel`, blockId: node.blockId,
      });
    }

    const perOutputRotation = m.linearDisplay ? 2 * Math.PI * (m.linearPerRad ?? 0) : 2 * Math.PI;
    const basePerRotorRotation = perOutputRotation / m.ratio;
    return {
      ...p, field, vendor,
      hardwareClass: suffix ? `${N}IO${suffix}` : null,
      canConsts, switches,
      posPerRotation: basePerRotorRotation / (UNITS[p.posUnit]?.toBase ?? 1),
      velPerRps: basePerRotorRotation / (UNITS[p.velUnit]?.toBase ?? 1),
      simResistance: m.motor.R + sys.battery.rBranch,
      gains: gains27(p),
    };
  });
}

const pkgOf = (p: Plan27) => `${MECH_PKG}.${p.pkg}`;
const ctrlUnit = (p: Plan27) =>
  p.mode === 'voltage' ? 'V' : p.mode === 'velocity' ? p.velUnit : p.posUnit;

/* --- Schematic ------------------------------------------------------------- */

function schematicFile(plans: Plan27[]): string {
  const usesTalon = plans.some((p) => p.vendor === 'talonfx');
  let can = 1;
  let dio = 0;
  const blocks = plans.map((p) => {
    const lines = p.canConsts.map((c) => `  public static final int ${c} = ${can++};`);
    for (const sw of p.switches) lines.push(`  public static final int ${sw.dioConst} = ${dio++};`);
    return `  // ${p.className}\n${lines.join('\n')}`;
  }).join('\n\n');

  return `package ${ROOT_PKG};

${usesTalon ? 'import com.ctre.phoenix6.CANBus;\n' : ''}import org.wpilib.hardware.bus.CANPort;

/** Every port and id on the robot, in one place. */
public final class Schematic {
  public static final CANPort canPort = CANPort.CAN_S0;
${usesTalon ? '  public static final CANBus canBus = CANBus.systemcore(canPort.value);\n' : ''}
  // TODO: replace this — these ids are numbered in export order so nothing
  // collides, not read from a real robot.
${blocks}

  private Schematic() {}
}
`;
}

/* --- per-mechanism constants ---------------------------------------------- */

function constantsFile(p: Plan27): string {
  const N = p.className;
  const m = p.mech;
  const g = p.gains;
  const unit = ctrlUnit(p);
  const closedLoop = p.mode !== 'voltage';

  const goals = p.goals.map((goal) =>
    `  /** "${goal.from}" */\n  public static final double ${goalConstant(p, goal.name)} = ${num(goal.value)};`,
  ).join('\n');

  const inverted = Array.from({ length: m.motorBlock.count }, () => 'false').join(', ');

  const gainsBlock = closedLoop ? `
  // Gains, in volts per ${unit} of error. Scaled from the simulated tune.
  public static final double KP = ${num(g.kP)};
  public static final double KI = ${num(g.kI)};
  public static final double KD = ${num(g.kD)};

  // Feedforward, derived from the simulated plant rather than from a tuned kF.
  /** Volts that overcome the ${num(m.friction, 3)} N·m of friction on the output. */
  public static final double KS = ${num(g.kS, 4)};
${p.mode === 'velocity' ? `  /** Volts of back-EMF per ${p.velUnit}. */
  public static final double KV = ${num(g.kV, 8)};
` : p.archetype === 'arm' ? `  /** Volts that hold the arm level; scaled by cos(angle) in use. */
  public static final double KG = ${num(g.kG, 4)};
  public static final double RADIANS_PER_UNIT = ${num(UNITS[p.posUnit]?.toBase ?? 1, 8)};
` : p.archetype === 'elevator' ? `  /** Volts that hold the carriage against gravity. */
  public static final double KG = ${num(g.kG, 4)};
` : ''}
  /** How close counts as there, in ${unit}. */
  public static final double TOLERANCE = ${num(toleranceFor(p))};
${p.mode !== 'position' ? '' : m.thetaMin !== null && m.thetaMax !== null ? `
  // The hard stops from the design. Setpoints are clamped inside them.
  public static final boolean SOFT_LIMITS_ENABLED = true;
  public static final double MIN_POSITION = ${num(m.thetaMin * m.posScale)};
  public static final double MAX_POSITION = ${num(m.thetaMax * m.posScale)};
` : `
  // TODO: replace this — the design has no hard stops, so the real range of
  // travel is unknown. Setpoints are clamped to it once enabled.
  public static final boolean SOFT_LIMITS_ENABLED = false;
  public static final double MIN_POSITION = 0.0;
  public static final double MAX_POSITION = 0.0;
`}` : '';

  const gravityComment = p.archetype === 'arm'
    ? 'Gravity torque on the output with the arm level, N·m'
    : 'Gravity torque on the output, N·m';

  return `package ${pkgOf(p)};

public final class ${N}Constants {
  // TODO: replace this — confirm each motor's direction on the real mechanism.
  public static final boolean[] MOTOR_INVERTED = {${inverted}};
  public static final int CURRENT_LIMIT_AMPS = ${Math.round(m.motorBlock.currentLimit)};
  public static final double MAX_VOLTAGE = ${num(NOMINAL_VOLTS, 1)};

  /** ${p.posUnit} per rotor rotation: ${num(m.ratio, 4)}:1${m.linearDisplay ? ` onto a ${num(m.radius ?? 0, 5)} m drum${stageCount(m.solid) > 1 ? `, ${stageCount(m.solid)}-stage ${m.solid.rigging ?? 'cascade'}` : ''}` : ''}. */
  public static final double POSITION_PER_MOTOR_ROTATION = ${num(p.posPerRotation, 8)};
  /** ${p.velUnit} per rotor rotation per second. */
  public static final double VELOCITY_PER_MOTOR_RPS = ${num(p.velPerRps, 8)};
${gainsBlock}
  // Goals, in ${unit}.
${goals}

  // The plant Anodized simulated. Only ${N}IOSim reads these.
  public static final int SIM_MOTOR_COUNT = ${m.motorBlock.count};
  public static final double SIM_MOTOR_KT = ${num(m.motor.Kt, 8)};
  public static final double SIM_MOTOR_KV = ${num(m.motor.Kv, 6)};
  public static final double SIM_MOTOR_RESISTANCE = ${num(p.simResistance, 8)};
  public static final double SIM_GEARING = ${num(m.ratio, 6)};
  public static final double SIM_EFFICIENCY = ${num(m.efficiency, 6)};
  /** Inertia at the output shaft, rotors included, kg·m². */
  public static final double SIM_INERTIA = ${num(m.jEffOutput, 8)};
  public static final double SIM_FRICTION_TORQUE = ${num(m.friction, 6)};
  /** ${gravityComment}. */
  public static final double SIM_GRAVITY_TORQUE = ${num(p.archetype === 'flywheel' ? 0 : m.nominalGravityTorque, 6)};
  public static final double SIM_POSITION_PER_RADIAN = ${num(m.posScale, 8)};
  public static final double SIM_VELOCITY_PER_RAD_PER_SEC = ${num(m.velScale, 8)};
  public static final double SIM_START_POSITION = ${num(m.theta0 * m.posScale)};

  private ${N}Constants() {}
}
`;
}

/* --- IO interface ---------------------------------------------------------- */

function ioFile(p: Plan27): string {
  const N = p.className;
  const switches = p.switches.map((sw) => `    public boolean ${sw.ident}Pressed = false;`).join('\n');

  return `package ${pkgOf(p)};

import org.littletonrobotics.junction.AutoLog;
import org.littletonrobotics.junction.AutoLogOutput;

public interface ${N}IO {
  @AutoLog
  public static class ${N}IOInputs {
    public boolean connected = true;

    public double position${p.posSuffix} = 0.0;
    public double velocity${p.velSuffix} = 0.0;

    public double appliedVolts = 0.0;
    public double currentAmps = 0.0;
    public double temperatureCelsius = 0.0;
${switches ? `\n${switches}\n` : ''}  }

  public default void updateInputs(${N}IOInputs inputs) {}

  public static enum ${N}IOOutputMode {
    VOLTAGE,
    STOP
  }

  public static class ${N}IOOutputs {
    @AutoLogOutput(key = "${N}/Output Mode")
    public ${N}IOOutputMode mode = ${N}IOOutputMode.STOP;

    @AutoLogOutput(key = "${N}/Target Voltage")
    public double targetVolts = 0.0;
  }

  public default void applyOutputs(${N}IOOutputs outputs) {}

  public default void resetPosition(double position${p.posSuffix}) {}
}
`;
}

/* --- the mechanism --------------------------------------------------------- */

function mechanismFile(p: Plan27): string {
  const N = p.className;
  const closedLoop = p.mode !== 'voltage';
  const velocityMode = p.mode === 'velocity';
  const unit = ctrlUnit(p);
  const first = p.goals[0].name;
  const measured = velocityMode ? `inputs.velocity${p.velSuffix}` : `inputs.position${p.posSuffix}`;

  const goalEnum = p.goals
    .map((g) => `    ${g.name}(${goalConstant(p, g.name)})`).join(',\n');

  const switchGetters = p.switches.map((sw) => `
  public boolean is${upperFirst(sw.ident)}Pressed() {
    return inputs.${sw.ident}Pressed;
  }`).join('\n');

  const header = `package ${pkgOf(p)};

import static ${pkgOf(p)}.${N}Constants.*;

import ${pkgOf(p)}.${N}IO.${N}IOOutputMode;
import ${pkgOf(p)}.${N}IO.${N}IOOutputs;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.command3.Scheduler;
${closedLoop ? 'import org.wpilib.math.controller.PIDController;\n' : ''}
public class ${N} implements Mechanism {
  public enum Goal {
${goalEnum};

    /** Target in ${unit}. */
    public final double value;

    Goal(double value) {
      this.value = value;
    }
  }

  private final ${N}IO io;
  private final ${N}IOInputsAutoLogged inputs = new ${N}IOInputsAutoLogged();
  private final ${N}IOOutputs outputs = new ${N}IOOutputs();
`;

  const sharedTail = `
  public double getPosition${p.posSuffix}() {
    return inputs.position${p.posSuffix};
  }

  public double getVelocity${p.velSuffix}() {
    return inputs.velocity${p.velSuffix};
  }

  public boolean isConnected() {
    return inputs.connected;
  }
${switchGetters}${switchGetters ? '\n' : ''}}
`;

  if (!closedLoop) {
    return `${header}
  private Goal goal = Goal.${first};

  public ${N}(${N}IO io) {
    this.io = io;
    Scheduler.getDefault().addPeriodic(this::updateInputs);
  }

  private void updateInputs() {
    io.updateInputs(inputs);
    Logger.processInputs("${N}", inputs);
  }

  public void applyOutputs() {
    Logger.recordOutput("${N}/Goal", goal);
    io.applyOutputs(outputs);
  }

  private void runVoltage(double volts) {
    outputs.mode = ${N}IOOutputMode.VOLTAGE;
    outputs.targetVolts = Math.clamp(volts, -MAX_VOLTAGE, MAX_VOLTAGE);
  }

  private void stopOutput() {
    outputs.mode = ${N}IOOutputMode.STOP;
    outputs.targetVolts = 0.0;
  }

  @Override
  public Command idle() {
    return run(coroutine -> {
          stopOutput();
          coroutine.park();
        })
        .named("${N}.Idle");
  }

  public Command goTo(Goal target) {
    return run(coroutine -> {
          goal = target;
          runVoltage(target.value);
          coroutine.park();
        })
        .whenCanceled(this::stopOutput)
        .named("${N}.GoTo[" + target + "]");
  }

  public Command runVolts(double volts) {
    return run(coroutine -> {
          runVoltage(volts);
          coroutine.park();
        })
        .whenCanceled(this::stopOutput)
        .named("${N}.RunVolts");
  }

  public Command stop() {
    return run(coroutine -> {
          stopOutput();
          coroutine.park();
        })
        .named("${N}.Stop");
  }

  /** Open loop, so a goal is reached as soon as it is being driven. */
  public boolean atGoal(Goal target) {
    return goal == target && outputs.mode == ${N}IOOutputMode.VOLTAGE;
  }

  public Goal getGoal() {
    return goal;
  }
${sharedTail}`;
  }

  const feedforward = velocityMode
    ? 'KS * Math.signum(setpoint) + KV * setpoint'
    : p.archetype === 'arm'
      ? `KG * Math.cos(inputs.position${p.posSuffix} * RADIANS_PER_UNIT) + staticFeedforward()`
      : p.archetype === 'elevator'
        ? 'KG + staticFeedforward()'
        : 'staticFeedforward()';

  const staticHelper = velocityMode ? '' : `
  /** Friction compensation toward the setpoint, dropped once inside tolerance. */
  private double staticFeedforward() {
    double error = setpoint - ${measured};
    return Math.abs(error) <= TOLERANCE ? 0.0 : KS * Math.signum(error);
  }
`;

  const clampSetpoint = p.mode === 'position'
    ? 'SOFT_LIMITS_ENABLED ? Math.clamp(target, MIN_POSITION, MAX_POSITION) : target'
    : 'target';

  const setpointName = velocityMode ? 'Velocity' : 'Position';

  return `${header}
  private final PIDController controller = new PIDController(KP, KI, KD);

  private Goal goal = Goal.${first};
  private boolean closedLoop = false;
  private double setpoint = Goal.${first}.value;

  public ${N}(${N}IO io) {
    this.io = io;
    Scheduler.getDefault().addPeriodic(this::updateInputs);
  }

  private void updateInputs() {
    io.updateInputs(inputs);
    Logger.processInputs("${N}", inputs);
  }

  public void applyOutputs() {
    if (closedLoop) {
      double feedback = controller.calculate(${measured}, setpoint);
      double feedforward = ${feedforward};
      outputs.mode = ${N}IOOutputMode.VOLTAGE;
      outputs.targetVolts = Math.clamp(feedback + feedforward, -MAX_VOLTAGE, MAX_VOLTAGE);

      Logger.recordOutput("${N}/Setpoint", setpoint);
      Logger.recordOutput("${N}/FeedbackVolts", feedback);
      Logger.recordOutput("${N}/FeedforwardVolts", feedforward);
    }
    Logger.recordOutput("${N}/Goal", goal);
    Logger.recordOutput("${N}/AtGoal", atGoal(goal));
    io.applyOutputs(outputs);
  }
${staticHelper}
  private void runSetpoint(double target) {
    if (!closedLoop) {
      controller.reset();
    }
    closedLoop = true;
    setpoint = ${clampSetpoint};
  }

  private void runVoltage(double volts) {
    closedLoop = false;
    outputs.mode = ${N}IOOutputMode.VOLTAGE;
    outputs.targetVolts = Math.clamp(volts, -MAX_VOLTAGE, MAX_VOLTAGE);
  }

  private void stopOutput() {
    closedLoop = false;
    outputs.mode = ${N}IOOutputMode.STOP;
    outputs.targetVolts = 0.0;
  }

  @Override
  public Command idle() {
    return ${p.mode === 'position' ? `goTo(Goal.${first})` : 'stop()'};
  }

  public Command goTo(Goal target) {
    return run(coroutine -> {
          goal = target;
          runSetpoint(target.value);
          coroutine.park();
        })
        .named("${N}.GoTo[" + target + "]");
  }

  public Command to${setpointName}(double ${camel(setpointName)}${velocityMode ? p.velSuffix : p.posSuffix}) {
    return run(coroutine -> {
          runSetpoint(${camel(setpointName)}${velocityMode ? p.velSuffix : p.posSuffix});
          coroutine.park();
        })
        .named("${N}.To${setpointName}");
  }

  public Command runVolts(double volts) {
    return run(coroutine -> {
          runVoltage(volts);
          coroutine.park();
        })
        .whenCanceled(this::stopOutput)
        .named("${N}.RunVolts");
  }

  public Command stop() {
    return run(coroutine -> {
          stopOutput();
          coroutine.park();
        })
        .named("${N}.Stop");
  }

  public Command resetPosition(double position${p.posSuffix}) {
    return run(coroutine -> io.resetPosition(position${p.posSuffix})).named("${N}.ResetPosition");
  }

  public boolean atGoal(Goal target) {
    return at${setpointName}(target.value);
  }

  public boolean at${setpointName}(double target) {
    return at${setpointName}(target, TOLERANCE);
  }

  public boolean at${setpointName}(double target, double tolerance) {
    return Math.abs(${measured} - target) <= tolerance;
  }

  public Goal getGoal() {
    return goal;
  }
${sharedTail}`;
}

/* --- sim IO ---------------------------------------------------------------- */

function simFile(p: Plan27): string {
  const N = p.className;
  const gravity = p.archetype === 'arm' ? 'SIM_GRAVITY_TORQUE * Math.cos(theta)'
    : p.archetype === 'elevator' ? 'SIM_GRAVITY_TORQUE' : '0.0';
  const switches = p.switches.map((sw) =>
    `    inputs.${sw.ident}Pressed = inputs.position${p.posSuffix} ${sw.direction === 'above' ? '>=' : '<='} ${num(sw.threshold, 4)};`,
  ).join('\n');

  return `package ${pkgOf(p)};

import static ${pkgOf(p)}.${N}Constants.*;

/** The plant Anodized simulated, stepped with the same motor model. */
public class ${N}IOSim implements ${N}IO {
  private static final double DT = 0.02;
  private static final int SUBSTEPS = 20;

  /** Output shaft angle and speed, in radians. */
  private double theta = SIM_START_POSITION / SIM_POSITION_PER_RADIAN;

  private double omega = 0.0;
  private double appliedVolts = 0.0;
  private double currentAmps = 0.0;

  @Override
  public void updateInputs(${N}IOInputs inputs) {
    for (int i = 0; i < SUBSTEPS; i++) {
      step(DT / SUBSTEPS);
    }

    inputs.connected = true;
    inputs.position${p.posSuffix} = theta * SIM_POSITION_PER_RADIAN;
    inputs.velocity${p.velSuffix} = omega * SIM_VELOCITY_PER_RAD_PER_SEC;
    inputs.appliedVolts = appliedVolts;
    inputs.currentAmps = currentAmps;
    inputs.temperatureCelsius = 25.0;
${switches ? `${switches}\n` : ''}  }

  private void step(double dt) {
    double limit = SIM_MOTOR_COUNT * (double) CURRENT_LIMIT_AMPS;
    double current =
        SIM_MOTOR_COUNT
            * (appliedVolts - omega * SIM_GEARING / SIM_MOTOR_KV)
            / SIM_MOTOR_RESISTANCE;
    current = Math.clamp(current, -limit, limit);
    currentAmps = current;

    double motorTorque = SIM_MOTOR_KT * current;
    double gravity = ${gravity};

    // Gearbox loss opposes motion: it eats motor torque while the motor drives
    // the load, and resists gravity while the load drives the motor.
    boolean driving = motorTorque * omega >= 0.0;
    double net =
        driving
            ? motorTorque * SIM_GEARING * SIM_EFFICIENCY - gravity
            : motorTorque * SIM_GEARING - gravity * SIM_EFFICIENCY;

    if (Math.abs(omega) > 1e-4) {
      net -= SIM_FRICTION_TORQUE * Math.signum(omega);
    } else if (Math.abs(net) <= SIM_FRICTION_TORQUE) {
      net = 0.0;
      omega = 0.0;
    } else {
      net -= SIM_FRICTION_TORQUE * Math.signum(net);
    }

    omega += net / SIM_INERTIA * dt;
    theta += omega * dt;
  }

  @Override
  public void applyOutputs(${N}IOOutputs outputs) {
    switch (outputs.mode) {
      case VOLTAGE -> appliedVolts = Math.clamp(outputs.targetVolts, -MAX_VOLTAGE, MAX_VOLTAGE);
      case STOP -> appliedVolts = 0.0;
    }
  }

  @Override
  public void resetPosition(double position${p.posSuffix}) {
    theta = position${p.posSuffix} / SIM_POSITION_PER_RADIAN;
  }
}
`;
}

/* --- hardware IO ----------------------------------------------------------- */

function switchFields(p: Plan27): { imports: string; fields: string; reads: string } {
  if (p.switches.length === 0) return { imports: '', fields: '', reads: '' };
  return {
    imports: 'import org.wpilib.hardware.discrete.DigitalInput;\n',
    fields: p.switches.map((sw) =>
      `  /** ${sw.label}: simulated tripping ${sw.direction} ${num(sw.threshold, 4)} ${sw.unit}, so mount it there. */\n`
      + `  private final DigitalInput ${sw.ident} = new DigitalInput(Schematic.${sw.dioConst});`,
    ).join('\n') + '\n',
    reads: p.switches.map((sw) => `    inputs.${sw.ident}Pressed = ${sw.ident}.get();`).join('\n') + '\n',
  };
}

function talonFile(p: Plan27): string {
  const N = p.className;
  const sw = switchFields(p);
  const ids = p.canConsts.map((c) => `Schematic.${c}`).join(', ');

  return `package ${pkgOf(p)};

import static ${pkgOf(p)}.${N}Constants.*;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import ${ROOT_PKG}.Schematic;
${sw.imports}import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.Current;
import org.wpilib.units.measure.Temperature;
import org.wpilib.units.measure.Voltage;

public class ${N}IOTalonFX implements ${N}IO {
  private static final int[] CAN_IDS = {${ids}};

  /** Every motor on the shaft. The first one is the one that is measured. */
  private final TalonFX[] motors = new TalonFX[CAN_IDS.length];
${sw.fields}
  private final StatusSignal<Angle> position;
  private final StatusSignal<AngularVelocity> velocity;
  private final StatusSignal<Voltage> appliedVolts;
  private final StatusSignal<Current> statorCurrent;
  private final StatusSignal<Temperature> temperature;

  public ${N}IOTalonFX() {
    for (int i = 0; i < CAN_IDS.length; i++) {
      motors[i] = new TalonFX(CAN_IDS[i], Schematic.canBus);

      var config = new TalonFXConfiguration();
      config.MotorOutput.NeutralMode = NeutralModeValue.Brake;
      config.MotorOutput.Inverted =
          MOTOR_INVERTED[i]
              ? InvertedValue.Clockwise_Positive
              : InvertedValue.CounterClockwise_Positive;
      config.CurrentLimits.StatorCurrentLimit = CURRENT_LIMIT_AMPS;
      config.CurrentLimits.StatorCurrentLimitEnable = true;
      motors[i].getConfigurator().apply(config);
    }

    position = motors[0].getPosition();
    velocity = motors[0].getVelocity();
    appliedVolts = motors[0].getMotorVoltage();
    statorCurrent = motors[0].getStatorCurrent();
    temperature = motors[0].getDeviceTemp();

    BaseStatusSignal.setUpdateFrequencyForAll(
        50.0, position, velocity, appliedVolts, statorCurrent, temperature);
    for (TalonFX motor : motors) {
      motor.optimizeBusUtilization();
    }
  }

  @Override
  public void updateInputs(${N}IOInputs inputs) {
    inputs.connected =
        BaseStatusSignal.refreshAll(position, velocity, appliedVolts, statorCurrent, temperature)
            .isOK();
    inputs.position${p.posSuffix} = position.getValueAsDouble() * POSITION_PER_MOTOR_ROTATION;
    inputs.velocity${p.velSuffix} = velocity.getValueAsDouble() * VELOCITY_PER_MOTOR_RPS;
    inputs.appliedVolts = appliedVolts.getValueAsDouble();
    inputs.currentAmps = statorCurrent.getValueAsDouble() * CAN_IDS.length;
    inputs.temperatureCelsius = temperature.getValueAsDouble();
${sw.reads}  }

  @Override
  public void applyOutputs(${N}IOOutputs outputs) {
    switch (outputs.mode) {
      case VOLTAGE -> {
        for (TalonFX motor : motors) {
          motor.setVoltage(outputs.targetVolts);
        }
      }
      case STOP -> {
        for (TalonFX motor : motors) {
          motor.stopMotor();
        }
      }
    }
  }

  @Override
  public void resetPosition(double position${p.posSuffix}) {
    motors[0].setPosition(position${p.posSuffix} / POSITION_PER_MOTOR_ROTATION);
  }
}
`;
}

function sparkFile(p: Plan27): string {
  const N = p.className;
  const sw = switchFields(p);
  const flex = p.vendor === 'sparkflex';
  const Spark = flex ? 'SparkFlex' : 'SparkMax';
  const ids = p.canConsts.map((c) => `Schematic.${c}`).join(', ');

  return `package ${pkgOf(p)};

import static ${pkgOf(p)}.${N}Constants.*;

import com.revrobotics.PersistMode;
import com.revrobotics.RelativeEncoder;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.${Spark};
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.${Spark}Config;
import ${ROOT_PKG}.Schematic;
${sw.imports}
public class ${N}IO${Spark} implements ${N}IO {
  private static final int[] CAN_IDS = {${ids}};

  /** Every motor on the shaft. The first one is the one that is measured. */
  private final ${Spark}[] motors = new ${Spark}[CAN_IDS.length];

  private final RelativeEncoder encoder;
${sw.fields}
  public ${N}IO${Spark}() {
    for (int i = 0; i < CAN_IDS.length; i++) {
      motors[i] = new ${Spark}(Schematic.canPort, CAN_IDS[i], MotorType.kBrushless);

      var config = new ${Spark}Config();
      config
          .inverted(MOTOR_INVERTED[i])
          .idleMode(IdleMode.kBrake)
          .voltageCompensation(MAX_VOLTAGE)
          .smartCurrentLimit(CURRENT_LIMIT_AMPS);
      motors[i].configure(config, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
    }

    encoder = motors[0].getEncoder();
  }

  @Override
  public void updateInputs(${N}IOInputs inputs) {
    var position = encoder.getPosition();
    var velocity = encoder.getVelocity();
    var appliedOutput = motors[0].getAppliedOutput();
    var busVoltage = motors[0].getBusVoltage();
    var current = motors[0].getOutputCurrent();
    var temperature = motors[0].getMotorTemperature();
    inputs.connected =
        position.isValid()
            && velocity.isValid()
            && appliedOutput.isValid()
            && busVoltage.isValid()
            && current.isValid();
    inputs.position${p.posSuffix} = position.get() * POSITION_PER_MOTOR_ROTATION;
    inputs.velocity${p.velSuffix} = velocity.get() / 60.0 * VELOCITY_PER_MOTOR_RPS;
    inputs.appliedVolts = appliedOutput.get() * busVoltage.get();
    inputs.currentAmps = current.get() * CAN_IDS.length;
    inputs.temperatureCelsius = temperature.get();
${sw.reads}  }

  @Override
  public void applyOutputs(${N}IOOutputs outputs) {
    switch (outputs.mode) {
      case VOLTAGE -> {
        for (${Spark} motor : motors) {
          motor.setVoltage(outputs.targetVolts);
        }
      }
      case STOP -> {
        for (${Spark} motor : motors) {
          motor.stopMotor();
        }
      }
    }
  }

  @Override
  public void resetPosition(double position${p.posSuffix}) {
    encoder.setPosition(position${p.posSuffix} / POSITION_PER_MOTOR_ROTATION);
  }
}
`;
}

/* --- state groups ----------------------------------------------------------
   A state block becomes a composite Mechanism, the same shape as the reference
   project's Intake: it owns no hardware, and each state is a command that
   forks its members' goTo commands and parks. Because every state command
   requires the composite, starting one cancels the previous one and its forks. */

const JAVA_RESERVED = new Set([
  'run', 'idle', 'stop', 'wait', 'notify', 'default', 'new', 'class', 'return', 'switch',
  'case', 'if', 'else', 'for', 'while', 'do', 'int', 'double', 'float', 'long', 'short',
  'byte', 'char', 'boolean', 'void', 'this', 'super', 'true', 'false', 'null', 'static',
  'final', 'public', 'private', 'protected', 'package', 'import', 'try', 'catch', 'throw',
  'break', 'continue', 'enum', 'interface', 'extends', 'implements', 'equals', 'toString',
  'hashCode', 'getClass', 'named', 'getName', 'setDefaultCommand', 'getDefaultCommand',
]);

/** Distinct, legal method names for a list of free-text labels. */
function methodNames(labels: string[], fallback: string, taken: Set<string> = new Set()): string[] {
  const used = new Set(taken);
  return labels.map((label, k) => {
    let name = camel(pascal(label, `${fallback}${k + 1}`));
    if (JAVA_RESERVED.has(name)) name = `${name}${upperFirst(fallback)}`;
    const stem = name;
    let n = 2;
    while (used.has(name)) name = `${stem}${n++}`;
    used.add(name);
    return name;
  });
}

interface GroupPlan {
  group: ResolvedStateGroup;
  className: string;
  pkg: string;
  field: string;
  members: Plan27[];
  /** One command method per state, in state order. */
  stateMethods: string[];
  rules: TransitionRule[];
}

function planGroups(sys: System, plans: Plan27[]): GroupPlan[] {
  const taken = new Set(plans.map((p) => p.className));
  return sys.stateGroups.map((group, i) => {
    const stem = pascal(group.label, `Superstructure${i + 1}`);
    let className = stem;
    let n = 2;
    while (taken.has(className)) className = taken.has(`${stem}States`) ? `${stem}${n++}` : `${stem}States`;
    taken.add(className);
    const members = plans.filter((p) => p.mech.controller
      && group.controllerIds.includes(p.mech.controller.id));
    return {
      group, className, pkg: className.toLowerCase(), field: camel(className), members,
      stateMethods: methodNames(group.states.map((s) => s.name), 'state'),
      rules: sys.program.rules.filter((r) => r.groupId === group.blockId),
    };
  });
}

/** A short human phrase for a condition, used in generated comments. */
function describeCond(node: ConditionNode): string {
  switch (node.kind) {
    case 'sensor':
      return `${node.label} (${node.signal} ${node.direction === 'above' ? '≥' : '≤'} ${num(node.threshold, 3)} ${node.unit})`;
    case 'trigger': return node.label;
    case 'and': return `${describeCond(node.a)} and ${describeCond(node.b)}`;
    case 'or': return `${describeCond(node.a)} or ${describeCond(node.b)}`;
    case 'not': return `not ${describeCond(node.a)}`;
    case 'latch': return `${node.label} has fired`;
  }
}

/** The plan that reports a solid, whether it drives it or carries it. */
const planForSolid = (plans: Plan27[], solidId: string) =>
  plans.find((p) => p.mech.solid.id === solidId)
    ?? plans.find((p) => p.mech.passiveChildren.some((c) => c.id === solidId));

/**
 * The Java expression for a condition, written against mechanism fields.
 * Parenthesised at every combinator so `&&` and `||` cannot regroup.
 */
function condExpr(node: ConditionNode, plans: Plan27[]): string {
  switch (node.kind) {
    case 'sensor': {
      const plan = planForSolid(plans, node.solidId);
      if (!plan) return `false /* ${node.solidId} is not in the export */`;
      if (node.physical) {
        const sw = plan.switches.find((s) => s.blockId === node.blockId);
        return sw ? `${plan.field}.is${upperFirst(sw.ident)}Pressed()` : 'false';
      }
      const getter = node.signal === 'velocity'
        ? `getVelocity${plan.velSuffix}()` : `getPosition${plan.posSuffix}()`;
      return `${plan.field}.${getter} ${node.direction === 'above' ? '>=' : '<='} ${num(node.threshold, 4)}`;
    }
    case 'trigger': return `${condIdent(node)}.getAsBoolean()`;
    case 'and': return `(${condExpr(node.a, plans)} && ${condExpr(node.b, plans)})`;
    case 'or': return `(${condExpr(node.a, plans)} || ${condExpr(node.b, plans)})`;
    case 'not': return `!(${condExpr(node.a, plans)})`;
    case 'latch': return condIdent(node);
  }
}

function uniqueByBlock<T extends { blockId: string }>(nodes: T[]): T[] {
  const seen = new Set<string>();
  return nodes.filter((n) => (seen.has(n.blockId) ? false : (seen.add(n.blockId), true)));
}

/**
 * Every mechanism a group's constructor needs, in plan order.
 *
 * A rule can read a mechanism that is not one of the group's members (an
 * intake beam break gating an elevator state), so this is the members plus
 * whatever the conditions mention.
 */
function groupDeps(g: GroupPlan, plans: Plan27[]): Plan27[] {
  const mentioned = new Set<Plan27>(g.members);
  const visit = (node: ConditionNode) => {
    if (node.kind === 'sensor') {
      const plan = planForSolid(plans, node.solidId);
      if (plan) mentioned.add(plan);
    } else if (node.kind === 'and' || node.kind === 'or') { visit(node.a); visit(node.b); }
    else if (node.kind === 'not' || node.kind === 'latch') visit(node.a);
  };
  g.rules.forEach((r) => visit(r.condition));
  return plans.filter((p) => mentioned.has(p));
}

function groupFile(g: GroupPlan, plans: Plan27[]): string {
  const N = g.className;
  const { members, group } = g;

  const deps = groupDeps(g, plans);

  const roots = g.rules.map((r) => r.condition);
  const triggers = uniqueByBlock(roots.flatMap((r) => collectTriggers(r)));
  const latches = uniqueByBlock(roots.flatMap((r) => collectLatches(r)));

  const stateCommands = group.states.map((st, k) => {
    const forks = members.map((p) =>
      `${p.field}.goTo(${p.className}.Goal.${p.goals[k]?.name ?? p.goals[0].name})`);
    const atAll = members.map((p) =>
      `${p.field}.atGoal(${p.className}.Goal.${p.goals[k]?.name ?? p.goals[0].name})`);
    const method = g.stateMethods[k];
    return `  /** "${st.name}" */
  public Command ${method}() {
    return run(coroutine -> {
${forks.length ? `          coroutine.fork(${forks.join(', ')});\n` : ''}          coroutine.park();
        })
        .named("${N}.${upperFirst(method)}");
  }

  public boolean at${upperFirst(method)}() {
    return ${atAll.join(' && ') || 'true'};
  }`;
  }).join('\n\n');

  const triggerFields = triggers.map((t) =>
    `  /** "${t.label}", a manual trigger in the simulator. Bound to a real input in teleop. */\n`
    + `  private BooleanSupplier ${condIdent(t)} = () -> ${t.kind === 'trigger' && t.initial};`,
  ).join('\n');
  const latchFields = latches.map((l) =>
    `  /** "${l.label}" latches: true from the first time its condition holds. */\n`
    + `  private boolean ${condIdent(l)} = false;`,
  ).join('\n');

  const binders = triggers.map((t) => `
  public void bind${upperFirst(condIdent(t))}(BooleanSupplier source) {
    ${condIdent(t)} = source;
  }`).join('\n');

  const latchBody = latches.map((l) =>
    l.kind === 'latch'
      ? `    ${condIdent(l)} = ${condIdent(l)} || ${condExpr(l.a, plans)};` : '',
  ).join('\n');

  const ruleLines = g.rules.map((rule) => {
    const idx = group.states.findIndex((st) => st.name === rule.stateName);
    if (idx < 0) return '';
    return `    // ${rule.hold ? 'While' : 'When'} ${describeCond(rule.condition)}\n`
      + `    new Trigger(() -> ${condExpr(rule.condition, plans)})\n`
      + `        .${rule.hold ? 'whileTrue' : 'onTrue'}(${g.stateMethods[idx]}());`;
  }).filter(Boolean).join('\n\n');

  const imports = [
    ...deps.map((p) => `import ${pkgOf(p)}.${p.className};`),
    ...(triggers.length ? ['import java.util.function.BooleanSupplier;'] : []),
    'import org.wpilib.command3.Command;',
    'import org.wpilib.command3.Mechanism;',
    ...(latches.length ? ['import org.wpilib.command3.Scheduler;'] : []),
    ...(ruleLines ? ['import org.wpilib.command3.Trigger;'] : []),
  ].join('\n');

  return `package ${MECH_PKG}.${g.pkg};

${imports}

/** The "${group.label}" states: ${members.map((p) => p.className).join(', ') || 'no mechanisms'} moved together. */
public class ${N} implements Mechanism {
${deps.map((p) => `  private final ${p.className} ${p.field};`).join('\n')}
${triggerFields ? `\n${triggerFields}\n` : ''}${latchFields ? `\n${latchFields}\n` : ''}
  public ${N}(${deps.map((p) => `${p.className} ${p.field}`).join(', ')}) {
${deps.map((p) => `    this.${p.field} = ${p.field};`).join('\n')}
${latches.length ? '\n    Scheduler.getDefault().addPeriodic(this::updateLatches);\n' : ''}${ruleLines ? `\n${ruleLines}\n` : ''}  }
${latches.length ? `
  private void updateLatches() {
${latchBody}
  }
` : ''}${binders ? `${binders}\n` : ''}
  /** The resting state: what runs when nothing else has asked for a state. */
  @Override
  public Command idle() {
    return ${g.stateMethods[0] ? `${g.stateMethods[0]}()` : 'run(coroutine -> coroutine.park()).named("' + N + '.Idle")'};
  }

${stateCommands}
}
`;
}

/* --- actions and programs --------------------------------------------------
   An action is a private helper taking the caller's coroutine, so its forks
   live as long as the program that called it -- the same reason the simulator
   expands actions inline rather than running them as separate things. */

interface AutosPlan {
  actionMethods: Map<string, string>;
  programMethods: { program: Program; method: string }[];
}

function planAutos(programs: Program[], actions: Action[]): AutosPlan {
  const actionNames = methodNames(actions.map((a) => a.name), 'action');
  const taken = new Set(actionNames);
  const programNames = methodNames(programs.map((p) => p.name), 'program', taken);
  return {
    actionMethods: new Map(actions.map((a, i) => [a.id, actionNames[i]])),
    programMethods: programs.map((program, i) => ({ program, method: programNames[i] })),
  };
}

function autosFile(
  autos: AutosPlan, actions: Action[], groups: GroupPlan[],
): string {
  const stepLine = (step: ActionStep, indent: string): string => {
    if (step.kind === 'wait') return `${indent}coroutine.wait(Seconds.of(${num(Math.max(0, step.seconds), 3)}));`;
    const g = groups.find((x) => x.group.blockId === step.groupId);
    const idx = g ? g.group.states.findIndex((s) => s.name === step.stateName) : -1;
    if (!g || idx < 0) return `${indent}// Skipped: "${step.stateName}" no longer exists in the design.`;
    return `${indent}coroutine.fork(${g.field}.${g.stateMethods[idx]}());`;
  };

  const actionMethods = actions.map((a) => {
    const method = autos.actionMethods.get(a.id)!;
    const body = a.steps.map((s) => stepLine(s, '    ')).join('\n') || '    // No steps.';
    return `  /** Action "${a.name}". */
  private void ${method}(Coroutine coroutine) {
${body}
  }`;
  }).join('\n\n');

  const programMethods = autos.programMethods.map(({ program, method }) => {
    const body = program.steps.map((s) => {
      if (s.kind !== 'action') return stepLine(s, '              ');
      const m = autos.actionMethods.get(s.actionId);
      return m ? `              ${m}(coroutine);` : '              // Skipped: a deleted action.';
    }).join('\n') || '              // No steps.';
    return `  /** Program "${program.name}". */
  public Command ${method}() {
    return Command.noRequirements(
            coroutine -> {
${body}
              coroutine.park();
            })
        .named("Autos.${upperFirst(method)}");
  }`;
  }).join('\n\n');

  const used = groups.filter((g) => g.stateMethods.length > 0);
  return `package ${ROOT_PKG}.commands.auto;

import static org.wpilib.units.Units.Seconds;

${used.map((g) => `import ${MECH_PKG}.${g.pkg}.${g.className};`).join('\n')}
import org.wpilib.command3.Command;
import org.wpilib.command3.Coroutine;

/**
 * The programs and actions from the Actions tab.
 *
 * Steps keep the simulator's timing: a state step starts a move and carries
 * straight on, and only a wait lets time pass. To wait for arrival instead of
 * a fixed time, use coroutine.waitUntil with the group's at...() method.
 */
public class Autos {
${used.map((g) => `  private final ${g.className} ${g.field};`).join('\n')}

  public Autos(${used.map((g) => `${g.className} ${g.field}`).join(', ')}) {
${used.map((g) => `    this.${g.field} = ${g.field};`).join('\n')}
  }
${programMethods ? `\n${programMethods}\n` : ''}${actionMethods ? `\n${actionMethods}\n` : ''}}
`;
}

/* --- robot shell ----------------------------------------------------------- */

function mainFile(): string {
  return `package first;

import org.wpilib.framework.RobotBase;

public final class Main {
  private Main() {}

  public static void main(String... args) {
    RobotBase.startRobot(first.robot.Robot::new);
  }
}
`;
}

function modeConstantsFile(): string {
  return `package ${ROOT_PKG};

import org.wpilib.framework.RobotBase;

public final class Constants {
  public static final Mode simMode = Mode.SIM;
  public static final Mode currentMode = RobotBase.isReal() ? Mode.REAL : simMode;

  public static enum Mode {
    REAL,
    SIM,
    REPLAY
  }

  private Constants() {}
}
`;
}

function robotFile(
  plans: Plan27[], groups: GroupPlan[], autos: AutosPlan, projectName: string,
): string {
  const hasAutos = autos.programMethods.length > 0;
  const autoGroups = groups.filter((g) => g.stateMethods.length > 0);

  const imports = [
    ...(hasAutos ? [`import ${ROOT_PKG}.commands.auto.Autos;`] : []),
    ...plans.flatMap((p) => [
      `import ${pkgOf(p)}.${p.className};`,
      `import ${pkgOf(p)}.${p.className}IO;`,
      `import ${pkgOf(p)}.${p.className}IOSim;`,
      ...(p.hardwareClass ? [`import ${pkgOf(p)}.${p.hardwareClass};`] : []),
    ]),
    ...groups.map((g) => `import ${MECH_PKG}.${g.pkg}.${g.className};`),
    ...(hasAutos ? [`import ${ROOT_PKG}.opmodes.auto.CommandOpMode;`] : []),
    'import java.io.File;',
    ...(hasAutos ? ['import java.util.function.Supplier;'] : []),
    'import org.littletonrobotics.junction.AutoLogOutputManager;',
    'import org.littletonrobotics.junction.LogFileUtil;',
    'import org.littletonrobotics.junction.Logger;',
    'import org.littletonrobotics.junction.networktables.NT4Publisher;',
    'import org.littletonrobotics.junction.wpilog.WPILOGReader;',
    'import org.littletonrobotics.junction.wpilog.WPILOGWriter;',
    ...(hasAutos ? ['import org.wpilib.command3.Command;'] : []),
    'import org.wpilib.command3.Scheduler;',
    'import org.wpilib.command3.button.CommandGamepad;',
    'import org.wpilib.framework.OpModeRobot;',
    ...(hasAutos ? ['import org.wpilib.hardware.hal.RobotMode;'] : []),
    'import org.wpilib.system.RobotController;',
  ].sort((a, b) => (a < b ? -1 : a > b ? 1 : 0)).join('\n');

  const fields = [
    ...plans.map((p) => `  public final ${p.className} ${p.field};`),
    ...groups.map((g) => `  public final ${g.className} ${g.field};`),
  ].join('\n');

  const build = (pick: (p: Plan27) => string) =>
    plans.map((p) => `        ${p.field} = new ${p.className}(${pick(p)});`).join('\n');

  const real = build((p) => (p.hardwareClass
    ? `new ${p.hardwareClass}()`
    : `new ${p.className}IO() {} /* TODO: replace this — no template for ${p.mech.motorBlock.motorId} */`));

  const groupArgs = (g: GroupPlan) => groupDeps(g, plans).map((p) => p.field).join(', ');

  const groupInit = groups
    .map((g) => `    ${g.field} = new ${g.className}(${groupArgs(g)});`).join('\n');

  const defaults = [
    ...plans.map((p) => `    ${p.field}.setDefaultCommand(${p.field}.idle());`),
    ...groups.map((g) => `    ${g.field}.setDefaultCommand(${g.field}.idle());`),
  ].join('\n');

  const opModes = hasAutos ? `
  private void registerCommandOpModes() {
    Autos autos = new Autos(${autoGroups.map((g) => g.field).join(', ')});

    String group = "Anodized programs";
${autos.programMethods.map(({ program, method }) =>
    `    addCommandOpMode(${JSON.stringify(program.name)}, group, autos::${method});`).join('\n')}
    publishOpModes();
  }

  private void addCommandOpMode(String name, String group, Supplier<Command> command) {
    addOpMode(RobotMode.AUTONOMOUS, name, group, () -> new CommandOpMode(command));
  }
` : '';

  return `package ${ROOT_PKG};

${imports}

public class Robot extends OpModeRobot {
${fields}
  public final CommandGamepad driverController = new CommandGamepad(0);
  public final CommandGamepad operatorController = new CommandGamepad(1);

  private final Scheduler scheduler = Scheduler.getDefault();

  public Robot() {
    startLogger();

    switch (Constants.currentMode) {
      case REAL -> {
${real}
      }
      case SIM -> {
${build((p) => `new ${p.className}IOSim()`)}
      }
      default -> {
${build((p) => `new ${p.className}IO() {}`)}
      }
    }
${groupInit ? `\n${groupInit}\n` : ''}
${defaults}
${hasAutos ? '\n    registerCommandOpModes();\n' : ''}
    AutoLogOutputManager.addObject(this);
  }
${opModes}
  private static void startLogger() {
    Logger.recordMetadata("ProjectName", ${JSON.stringify(projectName)});

    switch (Constants.currentMode) {
      case REAL -> {
        Logger.addDataReceiver(new WPILOGWriter(realLogDirectory()));
        Logger.addDataReceiver(new NT4Publisher());
      }
      case SIM -> Logger.addDataReceiver(new NT4Publisher());
      case REPLAY -> {
        String logPath = LogFileUtil.findReplayLog();
        Logger.setReplaySource(new WPILOGReader(logPath));
        Logger.addDataReceiver(new WPILOGWriter(LogFileUtil.addPathSuffix(logPath, "_sim")));
      }
    }

    Logger.AdvancedHooks.disableRobotBaseCheck();
    Logger.start();
  }

  private static String realLogDirectory() {
    File usb = new File("/u");
    if (usb.isDirectory() && usb.canWrite()) {
      return "/u/logs";
    }
    return "/home/systemcore/logs";
  }

  @Override
  public void robotPeriodic() {
    long periodicBeforeStart = RobotController.getMonotonicTime();
    Logger.AdvancedHooks.invokePeriodicBeforeUser();
    long userCodeStart = RobotController.getMonotonicTime();

    scheduler.run();

${plans.map((p) => `    ${p.field}.applyOutputs();`).join('\n')}

    long userCodeEnd = RobotController.getMonotonicTime();
    Logger.AdvancedHooks.invokePeriodicAfterUser(
        userCodeEnd - userCodeStart, userCodeStart - periodicBeforeStart);
  }
}
`;
}

/* --- opmodes --------------------------------------------------------------- */

function commandOpModeFile(): string {
  return `package ${ROOT_PKG}.opmodes.auto;

import java.util.function.Supplier;
import org.wpilib.command3.Command;
import org.wpilib.command3.Trigger;
import org.wpilib.driverstation.RobotState;
import org.wpilib.opmode.OpMode;

public class CommandOpMode implements OpMode {
  private final Trigger enabled = new Trigger(RobotState::isEnabled);

  public CommandOpMode(Supplier<Command> command) {
    enabled.onTrue(command.get());
  }
}
`;
}

function doNothingAutoFile(): string {
  return `package ${ROOT_PKG}.opmodes.auto;

import ${ROOT_PKG}.Robot;
import org.wpilib.opmode.Autonomous;
import org.wpilib.opmode.OpMode;

@Autonomous
public class DoNothingAuto implements OpMode {
  public DoNothingAuto(Robot robot) {}
}
`;
}

/** Gamepad buttons handed to manual triggers, in order, as a starting point. */
const BUTTONS = [
  'faceDown', 'faceLeft', 'faceUp', 'leftBumper', 'rightBumper', 'start', 'dpadUp', 'dpadRight',
];

function teleopFile(groups: GroupPlan[]): string {
  let b = 0;
  const lines: string[] = [];
  for (const g of groups) {
    const triggers = uniqueByBlock(g.rules.flatMap((r) => collectTriggers(r.condition)));
    for (const t of triggers) {
      const button = BUTTONS[b++ % BUTTONS.length];
      lines.push(`    // "${t.label}"\n    robot.${g.field}.bind${upperFirst(condIdent(t))}(driver.${button}());`);
    }
  }

  return `package ${ROOT_PKG}.opmodes.teleop;

import ${ROOT_PKG}.Robot;
${lines.length ? 'import org.wpilib.command3.button.CommandGamepad;\n' : ''}import org.wpilib.opmode.OpMode;
import org.wpilib.opmode.Teleop;

@Teleop
public class DefaultTeleop implements OpMode {
  public DefaultTeleop(Robot robot) {
${lines.length ? `    CommandGamepad driver = robot.driverController;

    // TODO: replace this — the buttons were handed out in order, not chosen.
${lines.join('\n')}` : '    // Bind driver controls here, e.g. robot.driverController.faceDown().onTrue(...).'}
  }
}
`;
}

/* --- documentation that ships in the zip ----------------------------------- */

function readmeFile(plans: Plan27[], groups: GroupPlan[], autos: AutosPlan, root: string): string {
  const rows = plans.map((p) =>
    `| \`${p.className}\` | ${p.mech.motorBlock.count}× ${MOTORS[p.mech.motorBlock.motorId]?.name ?? p.mech.motorBlock.motorId} | ${HARDWARE_LABEL[p.vendor]} | ${p.mode} | ${p.goals.map((g) => g.name).join(', ')} |`,
  ).join('\n');

  return `# ${root} — generated robot code

Exported from Anodized for WPILib 2027 (commands v3, Systemcore). It does not
compile against 2026 WPILib; re-export with the Classic target for that.

How the files fit together is in [STRUCTURE.md](STRUCTURE.md).

## Use it

1. Start from a 2027 robot project that already builds, with these vendor
   libraries installed: Commands v3, AdvantageKit${plans.some((p) => p.vendor === 'talonfx') ? ', Phoenix 6' : ''}${plans.some((p) => p.vendor === 'sparkmax' || p.vendor === 'sparkflex') ? ', REVLib' : ''}.
   The AdvantageKit \`akit-autolog\` annotation processor must be enabled in
   \`build.gradle\`.
2. Copy \`src/main/java/first\` into it and set the main class to \`first.Main\`.
3. Work through every \`TODO: replace this\`.
4. Run the simulator. Each mechanism's sim uses the plant you simulated in
   Anodized, so its response should match the traces you saw there.

## What was exported

| Mechanism | Motors | Hardware layer | Control | Goals |
| --- | --- | --- | --- | --- |
${rows}

${groups.length ? `State groups: ${groups.map((g) => `\`${g.className}\` (${g.group.states.length} states, ${g.rules.length} rules)`).join(', ')}.` : 'No state blocks, so no state groups.'}
${autos.programMethods.length ? `Programs: ${autos.programMethods.map((x) => `"${x.program.name}"`).join(', ')}, each registered as an autonomous opmode.` : 'No programs, so no autonomous routines beyond Do Nothing.'}

## What the simulator could not know

- **CAN ids and DIO channels** in \`Schematic.java\` are numbered in export
  order so nothing collides. They are not your robot's.
- **Motor direction** in each \`MOTOR_INVERTED\`. Positive must move the
  mechanism the way positive moved it in Anodized.
- **Travel limits.** The simulator has no hard stops. Set \`MIN_POSITION\` and
  \`MAX_POSITION\` and turn on \`SOFT_LIMITS_ENABLED\`.
- **Zero position.** Encoders read zero wherever the mechanism powers on. Call
  \`resetPosition\` from a homing routine or a known starting pose.
- **Buttons.** \`DefaultTeleop\` hands manual triggers to gamepad buttons in order.

## About the numbers

\`KP\`, \`KI\` and \`KD\` are the simulated tune converted from duty to volts.
\`KG\`, \`KS\` and \`KV\` are computed from the plant: gravity torque, friction and
motor back-EMF. They replace the constant \`kF\` typed into a PID block, which
approximated the same thing.

Treat all of them as a starting point. The model has no backlash, belt stretch
or sensor noise, and the loop here runs at 50 Hz in robot code.
`;
}

function structureFile(plans: Plan27[], groups: GroupPlan[], autos: AutosPlan): string {
  const ex = plans[0];
  const N = ex?.className ?? 'Elevator';
  const pkg = ex?.pkg ?? 'elevator';
  const hw = ex?.hardwareClass ?? `${N}IOTalonFX`;

  return `# How this project is structured

## Layout

\`\`\`
src/main/java/first/
  Main.java                         starts Robot
  robot/
    Robot.java                      builds everything, runs the loop
    Constants.java                  REAL / SIM / REPLAY switch
    Schematic.java                  every CAN id and DIO channel
    mechanisms/
      ${pkg}/
        ${N}.java${' '.repeat(Math.max(1, 26 - N.length))}goals, commands, control loop
        ${N}Constants.java${' '.repeat(Math.max(1, 17 - N.length))}gains, conversions, goals, sim plant
        ${N}IO.java${' '.repeat(Math.max(1, 24 - N.length))}inputs and outputs the hardware exchanges
        ${hw}.java${' '.repeat(Math.max(1, 26 - hw.length))}real motor controllers
        ${N}IOSim.java${' '.repeat(Math.max(1, 21 - N.length))}physics model
${groups.length ? `      ${groups[0].pkg}/
        ${groups[0].className}.java${' '.repeat(Math.max(1, 26 - groups[0].className.length))}named states across mechanisms
` : ''}${autos.programMethods.length ? `    commands/auto/
      Autos.java                    programs and actions
` : ''}    opmodes/
      auto/                         CommandOpMode, DoNothingAuto
      teleop/DefaultTeleop.java     driver bindings
\`\`\`

## One loop, in order

\`Robot.robotPeriodic\` does three things every 20 ms:

1. \`scheduler.run()\` — first each mechanism's \`updateInputs\` reads its
   hardware into a logged inputs object, then the running commands execute.
   Commands never touch hardware. They only write what they want into the
   mechanism's outputs object.
2. \`applyOutputs()\` on each mechanism — runs the control loop if one is active,
   then hands the outputs object to the IO layer, which is the only place a
   motor is commanded.
3. AdvantageKit records the inputs and outputs.

Because everything a mechanism knows arrives through its inputs object, a log
file can be replayed through the same code.

## The five files of a mechanism

**\`${N}IO\`** is the boundary. \`${N}IOInputs\` is what the hardware reports
(position, velocity, volts, current, temperature, any limit switches).
\`${N}IOOutputs\` is what the code requests: a mode (\`VOLTAGE\` or \`STOP\`) and a
target voltage.

**\`${hw}\`** and **\`${N}IOSim\`** implement that interface. \`Robot\` picks one
from \`Constants.currentMode\`. Neither runs a control loop. The sim integrates
the same motor, gearing, inertia, gravity and friction model Anodized used,
from the \`SIM_\` constants.

**\`${N}\`** is the mechanism. It holds a \`Goal\` enum, one value per state from
the state block, and hands out commands:

| Command | Does |
| --- | --- |
| \`goTo(Goal)\` | drives to a goal and holds it until interrupted |
| \`toPosition(x)\` / \`toVelocity(x)\` | the same for an arbitrary setpoint |
| \`runVolts(v)\` | open loop, stops when cancelled |
| \`stop()\` | cuts output |
| \`idle()\` | the default command: holds the first goal, or stops |

Commands park rather than finish, so a mechanism keeps holding position while
other things happen. To sequence, fork the command and wait on \`atGoal\`:

\`\`\`java
coroutine.fork(${ex?.field ?? 'elevator'}.goTo(${N}.Goal.${ex?.goals[0].name ?? 'STOW'}));
coroutine.waitUntil(() -> ${ex?.field ?? 'elevator'}.atGoal(${N}.Goal.${ex?.goals[0].name ?? 'STOW'}));
\`\`\`

The feedback loop (a PID plus feedforward, output in volts) lives in
\`applyOutputs\`, so the real robot and the sim run identical control code.

**\`${N}Constants\`** holds every number: gains, unit conversions, goal values,
limits and the sim plant.

## State groups

Each state block becomes a class that is itself a \`Mechanism\` but owns no
hardware. Every state is a command that forks the member mechanisms' \`goTo\`
commands and parks. Starting a new state cancels the old one, and its forks
with it. \`idle()\` is the first state.

Rules wired on the Programming layer are bound in the constructor:

| Drawn as | Becomes |
| --- | --- |
| a condition wired to a state | \`new Trigger(...).onTrue(state())\` |
| a While block | \`.whileTrue(state())\`, falling back to \`idle()\` when it ends |
| an encoder condition | a comparison on a mechanism getter |
| a limit switch | a \`DigitalInput\` read in the mechanism's IO, \`is...Pressed()\` |
| a Wait until block | a boolean that latches, updated every loop |
| a manual trigger | a \`BooleanSupplier\`, bound to a button in \`DefaultTeleop\` |

In sim, a limit switch trips at the position it was given in Anodized.

## Programs and actions

\`Autos\` has one public command per program and one private helper per action.
\`Robot\` registers each program as an autonomous opmode. A program parks after
its last step so the final state is held until the opmode ends.

## Where to change things

| To change | Edit |
| --- | --- |
| a CAN id or DIO channel | \`Schematic.java\` |
| a gain, goal value or limit | \`<Name>Constants.java\` |
| what a motor controller is told | \`<Name>IO<Hardware>.java\` |
| how a mechanism behaves | \`<Name>.java\` |
| when states change | the state group class |
| driver buttons | \`opmodes/teleop/DefaultTeleop.java\` |

Re-exporting from Anodized overwrites these files, so keep hand edits in
version control and merge.
`;
}

/* --- assembly -------------------------------------------------------------- */

export function generateCmd3(
  sys: System, groups: MechanismGroup[], designName: string,
  programs: Program[] = [], actions: Action[] = [],
): GeneratedExport {
  const plans = plan27(sys, groups);
  const groupPlans = planGroups(sys, plans);
  const autos = planAutos(programs, actions);
  const root = pascal(designName, 'Anodized');
  const java = `${root}/src/main/java/first`;
  const entries: ZipEntry[] = [];
  const warnings: string[] = [];

  entries.push({ path: `${root}/README.md`, text: readmeFile(plans, groupPlans, autos, root) });
  entries.push({ path: `${root}/STRUCTURE.md`, text: structureFile(plans, groupPlans, autos) });
  entries.push({ path: `${java}/Main.java`, text: mainFile() });
  entries.push({ path: `${java}/robot/Constants.java`, text: modeConstantsFile() });
  entries.push({ path: `${java}/robot/Schematic.java`, text: schematicFile(plans) });
  entries.push({ path: `${java}/robot/Robot.java`, text: robotFile(plans, groupPlans, autos, root) });

  for (const p of plans) {
    const dir = `${java}/robot/mechanisms/${p.pkg}`;
    const N = p.className;
    entries.push({ path: `${dir}/${N}.java`, text: mechanismFile(p) });
    entries.push({ path: `${dir}/${N}Constants.java`, text: constantsFile(p) });
    entries.push({ path: `${dir}/${N}IO.java`, text: ioFile(p) });
    entries.push({ path: `${dir}/${N}IOSim.java`, text: simFile(p) });
    if (p.hardwareClass) {
      entries.push({
        path: `${dir}/${p.hardwareClass}.java`,
        text: p.vendor === 'talonfx' ? talonFile(p) : sparkFile(p),
      });
    } else {
      warnings.push(`${N} uses ${p.mech.motorBlock.motorId}, which has no hardware template — Robot.java leaves its real IO empty.`);
    }
    if (stageCount(p.mech.solid) > 1 && (p.mech.solid.rigging ?? 'cascade') === 'continuous') {
      warnings.push(`${N} is continuously rigged; its exported gravity feedforward and sim use the load at the bottom of travel.`);
    }
    if (p.mode === 'position' && p.mech.thetaMin !== null && p.mech.thetaMax !== null) {
      warnings.push(`${N} has hard stops in the design; they were exported as its soft limits.`);
    }
    if (p.mech.controller?.kind === 'bangbang') {
      warnings.push(`${N} was bang-bang in the simulator; it exported as a proportional loop that saturates at the same error.`);
    }
    const parent = plans.find((x) => x.mech.solid.id === p.mech.parentAngleSource);
    if (parent && !parent.mech.linearDisplay) {
      warnings.push(`${N} is jointed to a rotating parent; its gravity feedforward uses its own angle only.`);
    }
  }

  for (const g of groupPlans) {
    entries.push({
      path: `${java}/robot/mechanisms/${g.pkg}/${g.className}.java`,
      text: groupFile(g, plans),
    });
  }

  if (autos.programMethods.length > 0) {
    entries.push({
      path: `${java}/robot/commands/auto/Autos.java`,
      text: autosFile(autos, actions, groupPlans),
    });
  }
  entries.push({ path: `${java}/robot/opmodes/auto/CommandOpMode.java`, text: commandOpModeFile() });
  entries.push({ path: `${java}/robot/opmodes/auto/DoNothingAuto.java`, text: doNothingAutoFile() });
  entries.push({ path: `${java}/robot/opmodes/teleop/DefaultTeleop.java`, text: teleopFile(groupPlans) });

  warnings.push('CAN ids, DIO channels, motor direction and travel limits are placeholders — search for "TODO: replace this".');
  return { entries, plans, warnings };
}
