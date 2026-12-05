/*
 * Loft-rack acceptance grade script.
 *
 * Runs the canonical scene from the task statement against the built core
 * bundle (dist/planck.js):
 *   - gravity (0, -10),
 *   - static table at (0, 5), half extents (2, 0.2), top edge y = 5.2,
 *     friction 0.6, carrying the threshold one-way gate at y = 5.2,
 *   - two dynamic 0.3 x 0.3 boxes, density 1 (mass 0.36), friction 0.6:
 *     lower at (0, 3) with vy = 12, upper at (1.2, 6.2) at rest.
 *
 * Checks every reference checkpoint for dt = 1/60 (steps 1/30/60/120/160)
 * and dt = 1/30 (steps 1/80), verifies that the ledger produced before the
 * push validates against the project Ajv schema, that it carries no user
 * data and mass 0.36 after reload, and that the reloaded run reproduces the
 * run without the ledger exactly. Also checks the equivalent public
 * pre-solve-listener rule.
 *
 * Usage: node script/grade.js   (exit code 0 = all checks passed)
 */

"use strict";

const path = require("path");
const Ajv = require("ajv");

const planck = require(path.join(__dirname, "..", "dist", "planck.js"));
const schema = require(path.join(__dirname, "..", "src", "serializer", "schema.json"));

const { World, Box, Serializer } = planck;

const THRESHOLD_Y = 5.2;
const DT_60 = 1 / 60;
const DT_30 = 1 / 30;

const ORACLE_60 = {
  step1Lower: { y: 3.197222222222222, vy: 11.83333333333333 },
  step30Lower: { y: 7.709423028272902, vy: 7.000000000000012 },
  step30Upper: { x: 1.2000000206234984, y: 5.514901987018747 },
  step60Lower: { y: 9.917756361606241, vy: 2.000000000000009 },
  step60Upper: { x: 1.200000025099685, y: 5.514998390306675 },
  step120Lower: { y: 6.834423028272917, vy: -7.999999999999996 },
  step160Lower: { x: -1.85900266014551e-7, y: 5.514977886457045 },
};

const ORACLE_30 = {
  step1Lower: { y: 3.388888888888889, vy: 11.66666666666667 },
  step80Lower: { x: 9.771262859758324e-8, y: 5.514976556182998 },
};

let failures = 0;
let checks = 0;

function check(condition, label, detail) {
  checks += 1;
  if (condition) {
    console.log(`  ok   ${label}`);
  } else {
    failures += 1;
    console.error(`  FAIL ${label}${detail !== undefined ? ` :: ${detail}` : ""}`);
  }
}

function closeTo(actual, expected, digits = 12) {
  return Math.abs(actual - expected) < 0.5 * Math.pow(10, -digits) + Number.EPSILON;
}

function checkClose(actual, expected, label, digits = 12) {
  check(closeTo(actual, expected, digits), label, `actual=${actual} expected=${expected}`);
}

/** Build the canonical scene. mode: "native" (fixture gate) | "listener" (pre-solve rule). */
function buildScene(mode) {
  const world = new World({ gravity: { x: 0, y: -10 }, allowSleep: true });

  const table = world.createBody({ type: "static", position: { x: 0, y: 5 } });
  const tableFixture = table.createFixture({
    shape: new Box(2, 0.2),
    friction: 0.6,
    density: 0,
    ...(mode === "native" ? { oneWayThreshold: THRESHOLD_Y } : {}),
  });

  const lower = world.createBody({ type: "dynamic", position: { x: 0, y: 3 } });
  const lowerFixture = lower.createFixture({ shape: new Box(0.3, 0.3), density: 1, friction: 0.6 });
  lower.setLinearVelocity({ x: 0, y: 12 });

  const upper = world.createBody({ type: "dynamic", position: { x: 1.2, y: 6.2 } });
  const upperFixture = upper.createFixture({ shape: new Box(0.3, 0.3), density: 1, friction: 0.6 });

  if (mode === "listener") {
    world.on("pre-solve", (contact) => {
      const fixtureA = contact.getFixtureA();
      const fixtureB = contact.getFixtureB();
      let tableContact = false;
      if (fixtureA === tableFixture || fixtureB === tableFixture) {
        tableContact = true;
      }
      let box = null;
      if (fixtureA === lowerFixture || fixtureB === lowerFixture) {
        box = lower;
      } else if (fixtureA === upperFixture || fixtureB === upperFixture) {
        box = upper;
      }
      if (tableContact && box !== null && box.getPosition().y < THRESHOLD_Y) {
        contact.setEnabled(false);
      }
    });
  }

  return { world, table, tableFixture, lower, lowerFixture, upper, upperFixture };
}

function snapshot(scene) {
  const lp = scene.lower.getPosition();
  const lv = scene.lower.getLinearVelocity();
  const up = scene.upper.getPosition();
  const uv = scene.upper.getLinearVelocity();
  return {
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

function runCheckpoints(scene, dt, steps, checkpoints) {
  const result = {};
  for (let step = 1; step <= steps; step += 1) {
    scene.world.step(dt);
    if (checkpoints.has(step)) {
      result[step] = snapshot(scene);
    }
  }
  return result;
}

function collectScene(world) {
  let tableFixture = null;
  let lower = null;
  let upper = null;
  for (let body = world.getBodyList(); body !== null; body = body.getNext()) {
    if (body.getType() === "static") {
      tableFixture = body.getFixtureList();
    } else {
      const p = body.getPosition();
      if (Math.abs(p.x) < 1e-9 && Math.abs(p.y - 3) < 1e-9) {
        lower = body;
      } else if (Math.abs(p.x - 1.2) < 1e-9 && Math.abs(p.y - 6.2) < 1e-9) {
        upper = body;
      }
    }
  }
  return { world, tableFixture, lower, upper };
}

function checkNoUserData(scene, label) {
  for (const body of [scene.table, scene.lower, scene.upper].filter(Boolean)) {
    check(!body.getUserData(), `${label}: body has no userData`);
    const fixture = body.getFixtureList();
    check(!fixture || !fixture.getUserData(), `${label}: fixture has no userData`);
  }
}

function main() {
  const ajv = new Ajv();
  const validate = ajv.compile(schema);

  console.log("== dt = 1/60, native threshold gate, both boxes in one run ==");
  const scene60 = buildScene("native");
  checkClose(scene60.lower.getMass(), 0.36, "lower mass is 0.36");
  checkClose(scene60.upper.getMass(), 0.36, "upper mass is 0.36");
  checkNoUserData(scene60, "before ledger");

  const r60 = runCheckpoints(scene60, DT_60, 160, new Set([1, 30, 60, 120, 160]));

  checkClose(r60[1].ly, ORACLE_60.step1Lower.y, "step 1 lower y");
  checkClose(r60[1].lvy, ORACLE_60.step1Lower.vy, "step 1 lower vy");
  checkClose(r60[30].ly, ORACLE_60.step30Lower.y, "step 30 lower y");
  checkClose(r60[30].lvy, ORACLE_60.step30Lower.vy, "step 30 lower vy");
  checkClose(r60[30].uy, ORACLE_60.step30Upper.y, "step 30 upper y");
  checkClose(r60[30].ux, ORACLE_60.step30Upper.x, "step 30 upper x");
  checkClose(r60[60].ly, ORACLE_60.step60Lower.y, "step 60 lower y");
  checkClose(r60[60].lvy, ORACLE_60.step60Lower.vy, "step 60 lower vy");
  checkClose(r60[60].ux, ORACLE_60.step60Upper.x, "step 60 upper x");
  checkClose(r60[60].uy, ORACLE_60.step60Upper.y, "step 60 upper y");
  check(r60[60].uvy === 0 && r60[60].uSleep, "upper asleep at step 60 at the resting height");
  checkClose(r60[120].ly, ORACLE_60.step120Lower.y, "step 120 lower y");
  checkClose(r60[120].lvy, ORACLE_60.step120Lower.vy, "step 120 lower vy");
  checkClose(r60[160].lx, ORACLE_60.step160Lower.x, "step 160 lower x", 9);
  checkClose(r60[160].ly, ORACLE_60.step160Lower.y, "step 160 lower y");
  check(r60[160].lvy === 0 && r60[160].lSleep, "lower asleep at step 160 at y 5.514977886457045");
  check(r60[160].uy === r60[60].uy && r60[160].uSleep, "upper stays asleep at 5.514998390306675");

  console.log("== dt = 1/30 ==");
  const scene30 = buildScene("native");
  const r30 = runCheckpoints(scene30, DT_30, 80, new Set([1, 80]));
  checkClose(r30[1].ly, ORACLE_30.step1Lower.y, "dt 1/30 step 1 lower y");
  checkClose(r30[1].lvy, ORACLE_30.step1Lower.vy, "dt 1/30 step 1 lower vy");
  checkClose(r30[80].lx, ORACLE_30.step80Lower.x, "dt 1/30 step 80 lower x", 9);
  checkClose(r30[80].ly, ORACLE_30.step80Lower.y, "dt 1/30 step 80 lower y");
  check(r30[80].lvy === 0 && r30[80].lSleep, "lower asleep at dt 1/30 step 80");

  console.log("== ledger before the push: schema, user data, reload equivalence ==");
  const direct = buildScene("native");
  const directR = runCheckpoints(direct, DT_60, 160, new Set([1, 30, 60, 120, 160]));

  const ledgerScene = buildScene("native");
  const ledger = Serializer.toJson(ledgerScene.world);
  const valid = validate(ledger);
  check(valid === true, "ledger validates against src/serializer/schema.json", JSON.stringify(validate.errors));
  const ledgerText = JSON.stringify(ledger);
  check(ledgerText.includes('"oneWayThreshold":5.2'), "ledger records the table threshold 5.2");
  check(!ledgerText.includes("userData"), "ledger contains no userData");

  const restored = collectScene(Serializer.fromJson(ledger));
  checkClose(restored.tableFixture.getOneWayThreshold(), THRESHOLD_Y, "threshold survives reload");
  checkClose(restored.lower.getMass(), 0.36, "reloaded lower mass 0.36");
  checkClose(restored.upper.getMass(), 0.36, "reloaded upper mass 0.36");
  checkNoUserData(restored, "after reload");

  const restoredR = runCheckpoints(restored, DT_60, 160, new Set([1, 30, 60, 120, 160]));
  let identical = true;
  for (const step of [1, 30, 60, 120, 160]) {
    if (JSON.stringify(restoredR[step]) !== JSON.stringify(directR[step])) {
      identical = false;
      console.error(`  mismatch at step ${step}:`, restoredR[step], directR[step]);
    }
  }
  check(identical, "reloaded run coincides with the run without a ledger at steps 1/30/60/120/160");

  const ledger30 = Serializer.toJson(buildScene("native").world);
  const restored30 = collectScene(Serializer.fromJson(ledger30));
  const r30b = runCheckpoints(restored30, DT_30, 80, new Set([1, 80]));
  checkClose(r30b[80].ly, ORACLE_30.step80Lower.y, "reloaded dt 1/30 step 80 y");
  check(r30b[80].lSleep, "reloaded dt 1/30 lower asleep at step 80");

  console.log("== public pre-solve listener rule (equivalent behaviour) ==");
  const listenerScene = buildScene("listener");
  const lr = runCheckpoints(listenerScene, DT_60, 160, new Set([30, 160]));
  checkClose(lr[30].ly, ORACLE_60.step30Lower.y, "listener step 30 lower y");
  checkClose(lr[160].ly, ORACLE_60.step160Lower.y, "listener step 160 lower y");
  check(lr[160].lSleep, "listener run also sleeps at step 160");

  console.log(`\n${checks - failures}/${checks} checks passed`);
  if (failures > 0) {
    console.error(`LOFT-RACK GRADE FAILED: ${failures} failure(s)`);
    process.exit(1);
  }
  console.log("LOFT-RACK GRADE PASSED");
}

main();
