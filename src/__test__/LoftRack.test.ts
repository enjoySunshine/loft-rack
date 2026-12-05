/*
 * Loft-rack threshold one-way platform acceptance test.
 *
 * The scene is the canonical "loft rack" layout from the task statement:
 *  - gravity (0, -10) (downward acceleration 10, no horizontal field),
 *  - a static table centred at (0, 5), half extents (2, 0.2), so its top
 *    edge is at y = 5.2, friction 0.6,
 *  - two dynamic boxes with half extents (0.3, 0.3), density 1 (mass
 *    0.36), friction 0.6: the lower cargo at (0, 3) with vy = 12, and the
 *    upper cargo at (1.2, 6.2) at rest.
 *
 * The table is a threshold one-way platform: while a box centre is below
 * y = 5.2 the table does not block it; once the centre reaches y = 5.2 or
 * higher the table supports it like a normal surface.
 *
 * Every numeric checkpoint below is the reference trajectory produced by
 * the engine; the ledger (Serializer) round-trip must reproduce the same
 * run, and the serialized ledger must validate against the project's Ajv
 * schema.
 */

import Ajv from "ajv";
import { describe, expect, it } from "vitest";

import { World } from "../dynamics/World";
import type { Body } from "../dynamics/Body";
import type { Fixture } from "../dynamics/Fixture";
import { BoxShape } from "../collision/shape/BoxShape";
import { Serializer } from "../serializer";

import schema from "../serializer/schema.json";

// Register the polygon-polygon narrow-phase contact callbacks for the Box/Box scene.
import "../collision/shape/CollidePolygon";

const GRAVITY_Y = -10;
const TABLE_Y = 5;
const TABLE_HALF_W = 2;
const TABLE_HALF_H = 0.2;
const TABLE_TOP_Y = TABLE_Y + TABLE_HALF_H; // 5.2 — the gate threshold
const BOX_HALF = 0.3;
const BOX_DENSITY = 1;
const FRICTION = 0.6;
const LOWER_START = { x: 0, y: 3 };
const LOWER_INITIAL_VY = 12;
const UPPER_START = { x: 1.2, y: 6.2 };

const DT_60 = 1 / 60;
const DT_30 = 1 / 30;

// Reference checkpoints from the task statement (1/60 s per beat).
const ORACLE_60 = {
  step1Lower: { y: 3.197222222222222, vy: 11.83333333333333 },
  step30Lower: { y: 7.709423028272902, vy: 7.000000000000012 },
  step30Upper: { x: 1.2000000206234984, y: 5.514901987018747 },
  step60Lower: { y: 9.917756361606241, vy: 2.000000000000009 },
  step60Upper: { x: 1.200000025099685, y: 5.514998390306675, vy: 0 },
  step120Lower: { y: 6.834423028272917, vy: -7.999999999999996 },
  step160Lower: { x: -1.85900266014551e-7, y: 5.514977886457045, vy: 0 },
};

// Reference checkpoints for the 1/30 s step size.
const ORACLE_30 = {
  step1Lower: { y: 3.388888888888889, vy: 11.66666666666667 },
  step80LowerRest: { x: 9.771262859758324e-8, y: 5.514976556182998, vy: 0 },
};

// The ordinary (solid, always-colliding) tabletop baseline from the statement.
const BASELINE_60_STEP30_LOWER = { y: 3.782633342571856, vy: -3.666666666666664 };

type GateMode = "native" | "listener" | "solid";

interface Scene {
  world: World;
  table: Body;
  tableFixture: Fixture;
  lower: Body;
  lowerFixture: Fixture;
  upper: Body;
  upperFixture: Fixture;
}

interface Sample {
  step: number;
  lx: number;
  ly: number;
  lvy: number;
  lSleep: boolean;
  ux: number;
  uy: number;
  uvy: number;
  uSleep: boolean;
}

function createScene(mode: GateMode = "native", threshold: number | null = TABLE_TOP_Y): Scene {
  const world = new World({ gravity: { x: 0, y: GRAVITY_Y }, allowSleep: true });

  const table = world.createBody({ type: "static", position: { x: 0, y: TABLE_Y } });
  const tableFixture = table.createFixture({
    shape: new BoxShape(TABLE_HALF_W, TABLE_HALF_H),
    friction: FRICTION,
    density: 0,
    // The built-in threshold one-way gate. In "listener" mode the table is a
    // plain fixture and the rule is installed as a pre-solve callback below.
    ...(mode === "native" && threshold !== null ? { oneWayThreshold: threshold } : {}),
  });

  const lower = world.createBody({ type: "dynamic", position: { x: LOWER_START.x, y: LOWER_START.y } });
  const lowerFixture = lower.createFixture({
    shape: new BoxShape(BOX_HALF, BOX_HALF),
    density: BOX_DENSITY,
    friction: FRICTION,
  });
  lower.setLinearVelocity({ x: 0, y: LOWER_INITIAL_VY });

  const upper = world.createBody({ type: "dynamic", position: { x: UPPER_START.x, y: UPPER_START.y } });
  const upperFixture = upper.createFixture({
    shape: new BoxShape(BOX_HALF, BOX_HALF),
    density: BOX_DENSITY,
    friction: FRICTION,
  });

  const scene: Scene = { world, table, tableFixture, lower, lowerFixture, upper, upperFixture };

  if (mode === "listener") {
    installCenterThresholdRule(scene);
  }

  return scene;
}

/**
 * Install the task's threshold rule through the public pre-solve extension
 * point — the same mechanism as the engine's OneSidedPlatform example.
 */
function installCenterThresholdRule(scene: Scene, threshold: number = TABLE_TOP_Y): void {
  const { world, tableFixture, lower, lowerFixture, upper, upperFixture } = scene;
  world.on("pre-solve", (contact) => {
    const fixtureA = contact.getFixtureA();
    const fixtureB = contact.getFixtureB();

    let tableContact = false;
    if (fixtureA === tableFixture || fixtureB === tableFixture) {
      tableContact = true;
    }

    let box: Body | null = null;
    if (fixtureA === lowerFixture || fixtureB === lowerFixture) {
      box = lower;
    } else if (fixtureA === upperFixture || fixtureB === upperFixture) {
      box = upper;
    }

    if (tableContact && box !== null && box.getPosition().y < threshold) {
      contact.setEnabled(false);
    }
  });
}

function sample(scene: Scene, step: number): Sample {
  const lp = scene.lower.getPosition();
  const lv = scene.lower.getLinearVelocity();
  const up = scene.upper.getPosition();
  const uv = scene.upper.getLinearVelocity();
  return {
    step,
    lx: lp.x,
    ly: lp.y,
    lvy: lv.y,
    lSleep: scene.lower.isAwake() === false,
    ux: up.x,
    uy: up.y,
    uvy: uv.y,
    uSleep: scene.upper.isAwake() === false,
  };
}

function runTo(scene: Scene, dt: number, steps: number, checkpoints: ReadonlySet<number>): Sample[] {
  const samples: Sample[] = [];
  for (let step = 1; step <= steps; step += 1) {
    scene.world.step(dt);
    if (checkpoints.has(step)) {
      samples.push(sample(scene, step));
    }
  }
  return samples;
}

function sampleAt(samples: Sample[], step: number): Sample {
  const found = samples.find((s) => s.step === step);
  if (!found) {
    throw new Error(`missing checkpoint at step ${step}`);
  }
  return found;
}

function expectClose(actual: number, expected: number, digits = 12): void {
  expect(actual).toBeCloseTo(expected, digits);
}

/** Walk a deserialized world and recover the canonical scene handles. */
function collectScene(world: World): Scene {
  let table: Body | null = null;
  let tableFixture: Fixture | null = null;
  let lower: Body | null = null;
  let lowerFixture: Fixture | null = null;
  let upper: Body | null = null;
  let upperFixture: Fixture | null = null;

  for (let body = world.getBodyList(); body !== null; body = body.getNext()) {
    const fixture = body.getFixtureList();
    if (body.getType() === "static") {
      table = body;
      tableFixture = fixture;
    } else {
      const p = body.getPosition();
      if (Math.abs(p.x - LOWER_START.x) < 1e-9 && Math.abs(p.y - LOWER_START.y) < 1e-9) {
        lower = body;
        lowerFixture = fixture;
      } else if (Math.abs(p.x - UPPER_START.x) < 1e-9 && Math.abs(p.y - UPPER_START.y) < 1e-9) {
        upper = body;
        upperFixture = fixture;
      }
    }
  }

  if (!table || !tableFixture || !lower || !lowerFixture || !upper || !upperFixture) {
    throw new Error("could not reconstruct the loft-rack scene from the ledger");
  }

  return { world, table, tableFixture, lower, lowerFixture, upper, upperFixture };
}

function assertNoUserData(scene: Scene): void {
  for (const body of [scene.table, scene.lower, scene.upper]) {
    expect(body.getUserData()).toBeFalsy();
    const fixture = body.getFixtureList() as Fixture;
    expect(fixture.getUserData()).toBeFalsy();
  }
}

describe("loft-rack threshold one-way table (dt = 1/60)", () => {
  it("matches every reference checkpoint in one shared two-box run (native gate)", () => {
    const scene = createScene("native");

    expect(scene.lower.getMass()).toBeCloseTo(0.36, 12);
    expect(scene.upper.getMass()).toBeCloseTo(0.36, 12);
    assertNoUserData(scene);

    const samples = runTo(scene, DT_60, 160, new Set([1, 30, 60, 120, 160]));

    const s1 = sampleAt(samples, 1);
    expectClose(s1.ly, ORACLE_60.step1Lower.y);
    expectClose(s1.lvy, ORACLE_60.step1Lower.vy, 12);

    const s30 = sampleAt(samples, 30);
    expectClose(s30.ly, ORACLE_60.step30Lower.y, 12);
    expectClose(s30.lvy, ORACLE_60.step30Lower.vy, 12);
    expectClose(s30.uy, ORACLE_60.step30Upper.y, 12);

    const s60 = sampleAt(samples, 60);
    expectClose(s60.ly, ORACLE_60.step60Lower.y, 12);
    expectClose(s60.lvy, ORACLE_60.step60Lower.vy, 12);
    // The upper cargo is already above the table and settles at step 60.
    expectClose(s60.ux, ORACLE_60.step60Upper.x, 12);
    expectClose(s60.uy, ORACLE_60.step60Upper.y, 12);
    expect(s60.uvy).toBe(0);
    expect(s60.uSleep).toBe(true);

    const s120 = sampleAt(samples, 120);
    expectClose(s120.ly, ORACLE_60.step120Lower.y, 12);
    expectClose(s120.lvy, ORACLE_60.step120Lower.vy, 12);

    const s160 = sampleAt(samples, 160);
    expectClose(s160.lx, ORACLE_60.step160Lower.x, 10);
    expectClose(s160.ly, ORACLE_60.step160Lower.y, 12);
    expect(s160.lvy).toBe(0);
    expect(s160.lSleep).toBe(true);
    // The upper box stays asleep at its resting height for the whole run.
    expect(s160.ux).toBe(s60.ux);
    expect(s160.uy).toBe(s60.uy);
    expect(s160.uSleep).toBe(true);
  });

  it("keeps the rising box moving upward until its centre reaches y = 5.2", () => {
    const scene = createScene("native");
    const ys: number[] = [];
    const vys: number[] = [];
    let crossingStep = -1;

    for (let step = 1; step <= 40; step += 1) {
      scene.world.step(DT_60);
      const p = scene.lower.getPosition();
      const v = scene.lower.getLinearVelocity();
      ys.push(p.y);
      vys.push(v.y);
      if (crossingStep === -1 && p.y >= TABLE_TOP_Y) {
        crossingStep = step;
      }
    }

    expect(crossingStep).toBeGreaterThan(0);
    // Every beat before the centre reaches the threshold gains height.
    for (let i = 1; i < crossingStep; i += 1) {
      expect(ys[i]).toBeGreaterThan(ys[i - 1]);
    }
    // The box is still rising on the crossing beat.
    expect(vys[crossingStep - 1]).toBeGreaterThan(0);
  });

  it("produces the identical trajectory when the rule is installed as a pre-solve listener", () => {
    const native = createScene("native");
    const listener = createScene("listener");

    const checkpoints = new Set([1, 2, 5, 10, 15, 17, 18, 20, 30, 60, 120, 159, 160]);
    const a = runTo(native, DT_60, 160, checkpoints);
    const b = runTo(listener, DT_60, 160, checkpoints);

    expect(a.length).toBe(b.length);
    for (let i = 0; i < a.length; i += 1) {
      expect(b[i]).toEqual(a[i]);
    }

    const s160 = sampleAt(b, 160);
    expectClose(s160.ly, ORACLE_60.step160Lower.y, 12);
    expectClose(s160.uy, ORACLE_60.step60Upper.y, 12);
  });

  it("the ordinary solid table (no gate) knocks the rising box back as described", () => {
    const scene = createScene("solid");
    runTo(scene, DT_60, 30, new Set([30]));
    const s30 = sample(scene, 30);
    expectClose(s30.ly, BASELINE_60_STEP30_LOWER.y, 12);
    expectClose(s30.lvy, BASELINE_60_STEP30_LOWER.vy, 12);
    expectClose(s30.uy, ORACLE_60.step30Upper.y, 12);
    expect(s30.uSleep).toBe(false);
  });
});

describe("loft-rack threshold one-way table (dt = 1/30)", () => {
  it("matches the first beat and the step-80 resting state", () => {
    const scene = createScene("native");
    const samples = runTo(scene, DT_30, 80, new Set([1, 30, 60, 80]));

    const s1 = sampleAt(samples, 1);
    expectClose(s1.ly, ORACLE_30.step1Lower.y);
    expectClose(s1.lvy, ORACLE_30.step1Lower.vy, 12);

    const s80 = sampleAt(samples, 80);
    expectClose(s80.lx, ORACLE_30.step80LowerRest.x, 10);
    expectClose(s80.ly, ORACLE_30.step80LowerRest.y, 12);
    expect(s80.lvy).toBe(0);
    expect(s80.lSleep).toBe(true);

    // The upper cargo settles on the same surface at this step size too.
    expectClose(s80.uy, ORACLE_30.step80LowerRest.y, 12);
    expect(s80.uSleep).toBe(true);
  });

  it("listener mode agrees with the native gate at dt = 1/30", () => {
    const native = createScene("native");
    const listener = createScene("listener");
    const checkpoints = new Set([1, 10, 20, 30, 50, 60, 79, 80]);
    const a = runTo(native, DT_30, 80, checkpoints);
    const b = runTo(listener, DT_30, 80, checkpoints);
    for (let i = 0; i < a.length; i += 1) {
      expect(b[i]).toEqual(a[i]);
    }
  });
});

describe("loft-rack ledger round-trip", () => {
  const ajv = new Ajv();
  const validate = ajv.compile(schema as object);

  it("the ledger with the gated table validates against the project schema and keeps no userData", () => {
    const scene = createScene("native");
    assertNoUserData(scene);

    const ledger = Serializer.toJson(scene.world);
    const valid = validate(ledger);
    if (!valid) {
      throw new Error(`schema validation failed: ${JSON.stringify(validate.errors)}`);
    }
    expect(valid).toBe(true);

    const text = JSON.stringify(ledger);
    expect(text).toContain('"oneWayThreshold":5.2');
    // No user data was placed on the table or either cargo.
    expect(text).not.toContain("userData");

    const restored = Serializer.fromJson(ledger);
    const back = collectScene(restored);
    expect(back.tableFixture.getOneWayThreshold()).toBeCloseTo(TABLE_TOP_Y, 12);
    assertNoUserData(back);
    expect(back.lower.getMass()).toBeCloseTo(0.36, 12);
    expect(back.upper.getMass()).toBeCloseTo(0.36, 12);
  });

  it("the 1/60 run after ledger reload coincides with the run without a ledger (native gate)", () => {
    const direct = createScene("native");
    const directSamples = runTo(direct, DT_60, 160, new Set([1, 30, 60, 120, 160]));

    // Write the ledger before any push, then load it back.
    const ledger = Serializer.toJson(createScene("native").world);
    const restoredWorld = Serializer.fromJson(ledger);
    const restored = collectScene(restoredWorld);
    expect(restored.tableFixture.getOneWayThreshold()).toBe(5.2);

    const restoredSamples = runTo(restored, DT_60, 160, new Set([1, 30, 60, 120, 160]));

    expect(restoredSamples).toEqual(directSamples);

    const s160 = sampleAt(restoredSamples, 160);
    expectClose(s160.lx, ORACLE_60.step160Lower.x, 10);
    expectClose(s160.ly, ORACLE_60.step160Lower.y, 12);
    expect(s160.lSleep).toBe(true);
    expectClose(s160.uy, ORACLE_60.step60Upper.y, 12);
    expect(s160.uSleep).toBe(true);
  });

  it("the listener-rule run also survives a ledger round-trip when the rule is re-registered", () => {
    const direct = createScene("listener");
    const directSamples = runTo(direct, DT_60, 160, new Set([30, 60, 160]));

    // Plain table + cargo ledger (the rule itself is engine callback code).
    const ledgerWorld = createScene("solid").world;
    const ledger = Serializer.toJson(ledgerWorld);
    expect(validate(ledger)).toBe(true);

    const restoredWorld = Serializer.fromJson(ledger);
    const restored = collectScene(restoredWorld);
    installCenterThresholdRule(restored);

    const restoredSamples = runTo(restored, DT_60, 160, new Set([30, 60, 160]));
    expect(restoredSamples).toEqual(directSamples);
  });

  it("the 1/30 step-80 result coincides after the ledger round-trip", () => {
    const direct = createScene("native");
    const directSamples = runTo(direct, DT_30, 80, new Set([1, 80]));

    const ledger = Serializer.toJson(createScene("native").world);
    const restored = collectScene(Serializer.fromJson(ledger));
    const restoredSamples = runTo(restored, DT_30, 80, new Set([1, 80]));

    expect(restoredSamples).toEqual(directSamples);
    const s80 = sampleAt(restoredSamples, 80);
    expectClose(s80.ly, ORACLE_30.step80LowerRest.y, 12);
    expect(s80.lSleep).toBe(true);
  });
});

describe("loft-rack threshold API surface", () => {
  it("accepts the canonical option, aliases, setters and the oneWay boolean", () => {
    const world = new World({ gravity: { x: 0, y: GRAVITY_Y } });
    const body = world.createBody({ type: "static", position: { x: 0, y: TABLE_Y } });

    const canonical = body.createFixture({ shape: new BoxShape(2, 0.2), oneWayThreshold: 5.2 });
    expect(canonical.getOneWayThreshold()).toBe(5.2);
    expect(canonical.oneWayThreshold).toBe(5.2);
    expect(canonical.isOneWay()).toBe(true);

    const aliasY = body.createFixture({ shape: new BoxShape(1, 0.2), thresholdY: 4.0 });
    expect(aliasY.getThresholdY()).toBe(4);
    expect(aliasY.getOneWayY()).toBe(4);
    aliasY.setPassThroughY(4.5);
    expect(aliasY.getPassThroughY()).toBe(4.5);
    expect(aliasY.oneWayThreshold).toBe(4.5);

    const boolGate = body.createFixture({ shape: new BoxShape(2, 0.2), oneWay: true });
    // The table top geometry at centre y = 5 with half-height 0.2 is exactly 5.2.
    expect(boolGate.getOneWayThreshold()).toBeCloseTo(TABLE_TOP_Y, 14);
    boolGate.setOneWay(false);
    expect(boolGate.isOneWay()).toBe(false);
    expect(boolGate.getOneWayThreshold()).toBeNull();
    boolGate.setOneWayThreshold(null);
    expect(boolGate.getOneWayThreshold()).toBeNull();
  });
});
