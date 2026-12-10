import assert from 'node:assert/strict';
import { test } from 'node:test';

import Box3D from '../dist/box3d.mjs';

// World.save, World.restore and World.getBody.

const b3 = await Box3D();

const DT = 1 / 60;
const SUBSTEPS = 4;

test('save and restore: the restored world replays the original bit for bit, twice', () => {
  const world = new b3.World({ gravity: { x: 0, y: -10, z: 0 } });
  world.createBody({ type: 'static', position: { x: 0, y: -0.5, z: 0 } }).createBox({ halfExtents: { x: 10, y: 0.5, z: 10 } });
  const bodies = [];
  for (let i = 0; i < 6; i++) {
    const b = world.createBody({ type: 'dynamic', position: { x: 0.3 * i, y: 1 + 1.1 * i, z: 0.1 * i } });
    b.createBox({ halfExtents: { x: 0.5, y: 0.5, z: 0.5 } });
    bodies.push(b);
  }
  for (let i = 0; i < 30; i++) world.step(DT, SUBSTEPS);
  const state = () => bodies.flatMap(b => { const p = b.getPosition(), q = b.getRotation(); return [p.x, p.y, p.z, q.x, q.y, q.z, q.w]; });
  const saved = world.save();
  assert.ok(saved instanceof Uint8Array && saved.length > 0);
  const ids = bodies.map(b => [b.getIndex(), b.getGeneration()]);
  const run = () => { const out = []; for (let i = 0; i < 60; i++) { world.step(DT, SUBSTEPS); out.push(state()); } return out; };
  const first = run();
  for (let k = 0; k < 2; k++) {
    assert.equal(world.restore(saved), true);
    for (let i = 0; i < bodies.length; i++) bodies[i] = world.getBody(ids[i][0], ids[i][1]);
    assert.ok(bodies.every(b => b.isValid()));
    assert.deepEqual(run(), first);
  }
  assert.equal(world.restore(new Uint8Array([1, 2, 3])), false);
  assert.ok(world.isValid());
  world.destroy();
});

// Shapes and joints by id: after a restore the old wrappers name a world that is gone.
test('getShape and getJoint: the handles by id work after a restore, the joint of its own type', () => {
  const world = new b3.World({ gravity: { x: 0, y: -10, z: 0 } });
  const ground = world.createBody({ type: 'static', position: { x: 0, y: -0.5, z: 0 } });
  ground.createBox({ halfExtents: { x: 10, y: 0.5, z: 10 } });
  const a = world.createBody({ type: 'dynamic', position: { x: 0, y: 2, z: 0 } }), b = world.createBody({ type: 'dynamic', position: { x: 1.5, y: 2, z: 0 } });
  const shape = a.createSphere({ radius: 0.5 });
  b.createSphere({ radius: 0.5 });
  const hinge = world.createRevoluteJoint(a, b, { enableLimit: true, lowerAngle: -0.5, upperAngle: 0.5 });
  const lock = world.createMotionLockJoint(ground, b, { lockAngularXY: true });
  for (let i = 0; i < 10; i++) world.step(DT, SUBSTEPS);
  const ids = { shape: [shape.getIndex(), shape.getGeneration()], hinge: [hinge.getIndex(), hinge.getGeneration()], lock: [lock.getIndex(), lock.getGeneration()] };
  const saved = world.save();
  assert.equal(world.restore(saved), true);
  assert.throws(() => shape.getFriction());
  const s = world.getShape(...ids.shape);
  assert.deepEqual([s.getIndex(), s.getGeneration()], ids.shape);
  s.setUserData(7);
  s.setFriction(0.25);
  assert.equal(s.getUserData(), 7);
  assert.ok(Math.abs(s.getFriction() - 0.25) < 1e-7);
  const h = world.getJoint(...ids.hinge);
  assert.equal(h.getType(), 'revolute');
  assert.deepEqual([h.getIndex(), h.getGeneration()], ids.hinge);
  h.setLimits(-0.25, 0.25);
  world.step(DT, SUBSTEPS);
  assert.equal(typeof h.getConstraintForce().x, 'number');
  const l = world.getJoint(...ids.lock);
  assert.equal(l.getType(), 'motionLock');
  assert.equal(l.isAngularLockEnabled(), true);
  l.destroy(false);
  assert.equal(l.isValid(), false);
  assert.equal(world.getJoint(...ids.lock), null);
  assert.equal(world.getJoint(ids.hinge[0], ids.hinge[1] + 1), null);
  for (const x of [shape, hinge, lock, s, h, l, a, b, ground]) x.delete();
  world.destroy();
});

// checkIds at flatIn: 3 words a record (kind 0 body, 1 shape, 2 joint; index; generation).
const check = (world, records) => {
  const at = b3.flatIn(3 * records.length) >> 2;
  b3.HEAPU32.set(records.flat(), at);
  return world.checkIds(records.length);
};

test('checkIds: every id of a restored world checked in one call, the first that names nothing returned', () => {
  const world = new b3.World({ gravity: { x: 0, y: -10, z: 0 } });
  const ground = world.createBody({ type: 'static', position: { x: 0, y: -0.5, z: 0 } });
  ground.createBox({ halfExtents: { x: 10, y: 0.5, z: 10 } });
  const a = world.createBody({ type: 'dynamic', position: { x: 0, y: 2, z: 0 } }), b = world.createBody({ type: 'dynamic', position: { x: 1.5, y: 2, z: 0 } });
  const shape = a.createSphere({ radius: 0.5 });
  const hinge = world.createRevoluteJoint(a, b, { enableLimit: true, lowerAngle: -0.5, upperAngle: 0.5 });
  const lock = world.createMotionLockJoint(ground, b, { lockAngularXY: true });
  world.step(DT, SUBSTEPS);
  const good = [[0, a.getIndex(), a.getGeneration()], [0, ground.getIndex(), ground.getGeneration()], [1, shape.getIndex(), shape.getGeneration()], [2, hinge.getIndex(), hinge.getGeneration()], [2, lock.getIndex(), lock.getGeneration()]];
  const saved = world.save();
  assert.equal(world.restore(saved), true);
  assert.equal(check(world, good), good.length);
  assert.equal(check(world, []), 0);
  // An old generation, an index past the arrays, a generation past 16 bits, a kind that is not one, an id of another kind's slot.
  for (const [k, bad] of [[2, [1, shape.getIndex(), shape.getGeneration() + 1]], [1, [0, 9999, 0]], [3, [2, hinge.getIndex(), hinge.getGeneration() + 0x10000]], [0, [3, a.getIndex(), a.getGeneration()]], [4, [2, 9999, lock.getGeneration()]]]) {
    const records = good.map(r => [...r]);
    records[k] = bad;
    assert.equal(check(world, records), k);
  }
  assert.equal(world.checkIds(-1), -1);
  assert.equal(world.checkIds(0x7fffffff), -1);
  // A body destroyed after the restore: its id no longer checks.
  const gone = world.getBody(a.getIndex(), a.getGeneration());
  gone.destroy();
  gone.delete();
  assert.equal(check(world, good), 0);
  for (const x of [shape, hinge, lock, a, b, ground]) x.delete();
  world.destroy();
});

// 12 words an event at flatOut: kind, body A's index and generation (or UINT32_MAX and a destroyed shape's index), body B's.
const events = world => {
  const n = world.readContacts(), at = b3.flatOut() >> 2, u = b3.HEAPU32, rows = [];
  for (let i = 0; i < n; i++) rows.push([u[at + 12 * i], u[at + 12 * i + 1], u[at + 12 * i + 2], u[at + 12 * i + 3], u[at + 12 * i + 4]].join(' '));
  return rows;
};
// readTouches at flatOut: contact count, n x (shape A, shape B, body A index, gen, body B index, gen), visitor count, visitors (index, gen).
const touches = body => {
  const n = body.readTouches(), at = b3.flatOut() >> 2, u = b3.HEAPU32, contacts = [], visitors = [];
  for (let i = 0; i < n; i++) contacts.push(Array.from(u.subarray(at + 1 + 6 * i, at + 7 + 6 * i)));
  const v = at + 1 + 6 * n;
  for (let k = 0; k < u[v]; k++) visitors.push([u[v + 1 + 2 * k], u[v + 2 + 2 * k]]);
  return { contacts, visitors };
};
// The rows of `live` that `replay` lacks, in order.
const lost = (live, replay) => { const left = [...replay]; return live.filter(r => { const i = left.indexOf(r); if (i < 0) return true; left.splice(i, 1); return false; }); };

// Box3D writes the end of a touch that a change between steps ends at that change, into the buffer the next step
// reports; the snapshot does not hold that buffer. So a restore loses those ends, and readTouches, read before the
// change, names exactly them. A visitor destroyed inside a sensor is the step's to report: that leave survives.
test('ends across a restore: the ends a change between steps makes are lost, and readTouches names them', () => {
  const scene = sensor => {
    const world = new b3.World({ gravity: { x: 0, y: -10, z: 0 } });
    world.createBody({ type: 'static', position: { x: 0, y: -0.5, z: 0 } }).createBox({ halfExtents: { x: 10, y: 0.5, z: 10 } });
    const base = world.createBody({ type: 'static', position: { x: 0, y: 0.5, z: 0 } });
    const baseShape = sensor ? base.createBox({ halfExtents: { x: 1, y: 1, z: 1 }, isSensor: true, enableSensorEvents: true }) : base.createBox({ halfExtents: { x: 1, y: 0.5, z: 1 }, enableContactEvents: true });
    const box = world.createBody({ type: 'dynamic', position: { x: 0.2, y: sensor ? 3 : 1.5, z: 0 } });
    const boxShape = box.createBox({ halfExtents: { x: 0.5, y: 0.5, z: 0.5 }, enableContactEvents: true, enableSensorEvents: true });
    let began = false;
    for (let t = 0; t < 120 && !began; t++) { world.step(DT, SUBSTEPS); began = events(world).some(r => r.startsWith(sensor ? '4 ' : '1 ')); }
    assert.ok(began);
    world.step(DT, SUBSTEPS);
    return { world, base, box, baseShape, boxShape };
  };
  const through = (world, change) => {
    change();
    const saved = world.save();
    world.step(DT, SUBSTEPS);
    const live = events(world);
    assert.equal(world.restore(saved), true);
    world.step(DT, SUBSTEPS);
    return { live, replay: events(world) };
  };
  const id = b => `${b.getIndex()} ${b.getGeneration()}`;
  const ended = (c, gone) => `2 ${gone?.has(c[0]) ? `4294967295 ${c[0]}` : `${c[2]} ${c[3]}`} ${gone?.has(c[1]) ? `4294967295 ${c[1]}` : `${c[4]} ${c[5]}`}`;
  // A touching body destroyed: its end is lost.
  {
    const { world, box, boxShape } = scene(false), shapeIndex = boxShape.getIndex();
    const t = touches(box);
    assert.equal(t.contacts.length, 1);
    const r = through(world, () => box.destroy());
    assert.deepEqual(lost(r.live, r.replay), t.contacts.map(c => ended(c, new Set([shapeIndex]))));
    world.destroy();
  }
  // A filter set, a type changed, a joint that does not collide: each ends the touch at once, and the end is lost.
  for (const change of ['filter', 'type', 'joint']) {
    const { world, base, box, boxShape } = scene(false);
    const t = touches(box), between = t.contacts.filter(c => [`${c[2]} ${c[3]}`, `${c[4]} ${c[5]}`].includes(id(base)));
    const r = through(world, () => {
      if (change === 'filter') boxShape.setFilter({ categoryBits: 2, maskBits: 0xffff });
      else if (change === 'type') box.setType('kinematic');
      else world.createWeldJoint(base, box, {}).delete();
    });
    assert.equal(between.length, 1);
    assert.deepEqual(lost(r.live, r.replay), (change === 'joint' ? between : t.contacts).map(c => ended(c)), change);
    world.destroy();
  }
  // A sensor destroyed with a visitor inside: the leave is lost; readTouches named the visitor.
  {
    const { world, base, box, baseShape } = scene(true), sensorIndex = baseShape.getIndex();
    const t = touches(base);
    assert.deepEqual(t.visitors, [[box.getIndex(), box.getGeneration()]]);
    const r = through(world, () => base.destroy());
    assert.deepEqual(lost(r.live, r.replay), [`5 4294967295 ${sensorIndex} ${id(box)}`]);
    world.destroy();
  }
  // A visitor destroyed inside a sensor: the step reports the leave, live and after the restore.
  {
    const { world, box } = scene(true);
    const r = through(world, () => box.destroy());
    assert.ok(r.live.some(row => row.startsWith('5 ')));
    assert.deepEqual(r.replay, r.live);
    world.destroy();
  }
});

// The rollback use: a save each tick changes nothing, and a restore each tick, then ticks predicted with other inputs and
// thrown away, gives every tick of a straight run (joints, a static mesh, sleep, a body made and destroyed).
test('rollback: a save has no side effect; a restore every tick equals a straight run', () => {
  const scene = () => {
    const w = new b3.World({ gravity: { x: 0, y: -10, z: 0 }, enableSleep: true });
    w.createBody({ type: 'static', position: { x: 0, y: -0.5, z: 0 } }).createBox({ halfExtents: { x: 50, y: 0.5, z: 50 } });
    const vertices = [], indices = [], N = 8;
    for (let i = 0; i <= N; i++) for (let j = 0; j <= N; j++) vertices.push(i - N / 2, 0.3 * Math.sin(i) * Math.cos(j), j - N / 2);
    for (let i = 0; i < N; i++) for (let j = 0; j < N; j++) { const a = i * (N + 1) + j; indices.push(a, a + 1, a + N + 1, a + 1, a + N + 2, a + N + 1); }
    w.createBody({ type: 'static', position: { x: 20, y: 0, z: 0 } }).createMesh({ vertices, indices });
    const ids = [];
    for (let i = 0; i < 24; i++) {
      const b = w.createBody({ type: 'dynamic', position: { x: (i % 6) * 1.1 - 3, y: 0.5 + Math.floor(i / 6) * 1.01, z: 0 } });
      b.createBox({ halfExtents: { x: 0.5, y: 0.5, z: 0.5 } });
      ids.push([b.getIndex(), b.getGeneration()]);
    }
    const p = w.createBody({ type: 'dynamic', position: { x: 20, y: 3, z: 0 } }); p.createSphere({ radius: 0.5 });
    const q = w.createBody({ type: 'dynamic', position: { x: 21.5, y: 3, z: 0 } }); q.createSphere({ radius: 0.5 });
    w.createRevoluteJoint(p, q, {});
    ids.push([p.getIndex(), p.getGeneration()], [q.getIndex(), q.getGeneration()]);
    return { w, ids, extra: {} };
  };
  const state = ({ w, ids }) => ids.flatMap(([i, g]) => {
    const b = w.getBody(i, g), p = b.getPosition(), r = b.getRotation(), v = b.getLinearVelocity(), a = b.getAngularVelocity(), out = [p.x, p.y, p.z, r.x, r.y, r.z, r.w, v.x, v.y, v.z, a.x, a.y, a.z, b.isAwake() ? 1 : 0];
    b.delete();
    return out;
  }).concat(events(w).length);
  // The inputs of tick t (`k` other than 0: a wrong guess): a push, a body made at 60 and destroyed at 120.
  const drive = ({ w, ids, extra }, t, k = 0) => {
    const [i, g] = ids[(t + k) % ids.length], b = w.getBody(i, g);
    b.applyLinearImpulseToCenter({ x: 0.8, y: 2.5 + k, z: 0.3 }, true);
    b.delete();
    if (t === 60) { const e = w.createBody({ type: 'dynamic', position: { x: 0, y: 8, z: 0 } }); e.createSphere({ radius: 0.6 }); extra.id = [e.getIndex(), e.getGeneration()]; e.delete(); }
    if (t === 120 && extra.id) { const e = w.getBody(...extra.id); e.destroy(); e.delete(); extra.id = undefined; }
  };
  const TICKS = 240;
  const straight = (saveEach) => { const s = scene(), out = []; for (let t = 0; t < TICKS; t++) { if (saveEach) s.w.save(); drive(s, t); s.w.step(DT, SUBSTEPS); out.push(state(s)); } s.w.destroy(); return out; };
  const plain = straight(false);
  assert.deepEqual(straight(true), plain);
  for (const ahead of [1, 4]) {
    const s = scene(), out = [];
    for (let t = 0; t < TICKS; t++) {
      const saved = s.w.save(), extra = { ...s.extra };
      for (let k = 1; k <= ahead; k++) { drive(s, t + k - 1, k); s.w.step(DT, SUBSTEPS); }
      assert.equal(s.w.restore(saved), true);
      s.extra = extra;
      drive(s, t);
      s.w.step(DT, SUBSTEPS);
      out.push(state(s));
    }
    assert.deepEqual(out, plain, `${ahead} ahead`);
    s.w.destroy();
  }
});
