// The WebAssembly package, in Node.
//   node test_wasm.mjs PACKAGE EXAMPLES
import assert from 'node:assert/strict';
import { readFileSync } from 'node:fs';
import { join, resolve } from 'node:path';
import { pathToFileURL } from 'node:url';

const folder = resolve(process.argv[2]);
const { CsgGraph } = await import(pathToFileURL(join(folder, 'CsgGraph.mjs')).href);
const csg = await CsgGraph.load(readFileSync(join(folder, 'csggraph.wasm')));

/** The volume the triangles enclose: wrong if one is missing or turned. */
function Volume({ positions: p, indices }) {
  let v = 0;
  for (let i = 0; i < indices.length; i += 3) {
    const [a, b, c] = [0, 1, 2].map((k) => 3 * indices[i + k]);
    v += p[a] * (p[b + 1] * p[c + 2] - p[b + 2] * p[c + 1]) + p[a + 1] * (p[b + 2] * p[c] - p[b] * p[c + 2]) + p[a + 2] * (p[b] * p[c + 1] - p[b + 1] * p[c]);
  }
  return v / 6;
}
const near = (a, b, part) => assert(Math.abs(a - b) <= part * Math.abs(b), `${a} is not ${b}`);
const cylinder = { type: 'MakeCylinder', radius: 10, height: 20, faceTags: { Lateral: 'round' } };

{ // a primitive, and what a mesh holds
  const { mesh, messages } = csg.evaluate({ operation: cylinder }, { linear: 0.01, angular: 0.05 });
  assert.deepEqual(messages, []);
  near(Volume(mesh), Math.PI * 100 * 20, 0.002);
  assert.equal(mesh.normals.length, mesh.positions.length);
  assert.equal(mesh.faces.length, 2 * mesh.faceTags.length);
  assert.equal(mesh.faceTags.filter((tags) => tags.includes('round')).length, 1);
  assert.equal(mesh.edges.length, 2);
}
{ // a boolean, a fillet, a library: the same part as the picture's
  const graph = readFileSync(join(resolve(process.argv[3]), 'bearing_bracket.geom.json'), 'utf8');
  const { mesh, messages } = csg.evaluate(graph);
  assert.deepEqual(messages, []);
  assert(mesh.faceTags.some((tags) => tags.includes('bore')));
  near(mesh.max[2], 52, 1e-3);
  // (a turned outline's own bounds are wider than it is)
  near(csg.evaluate({ operation: { type: 'Revolve', profile: [[5, 0], [57, 0], [57, 9], [5, 9]] } }).mesh.max[0], 57, 0.1);
  assert.deepEqual(csg.evaluate(graph).mesh.positions, mesh.positions);
}
{ // what is wrong is said, and the module goes on
  const missing = csg.evaluate({ operation: { type: 'MakeCylinder', radius: 1 } });
  assert.equal(missing.mesh, null);
  assert(missing.messages.length > 0);
  assert.equal(csg.evaluate('{').mesh, null);
  const fillet = csg.evaluate({ operation: { type: 'Fillet', radius: 50, allEdges: true, shape: cylinder } });   // (OpenCASCADE throws)
  assert(fillet.messages.length > 0);
  assert(csg.evaluate({ operation: cylinder }).mesh);
}
{ // a graph holds values only: a formula left in it is named, with its place
  const { mesh, messages } = csg.evaluate({ operation: { type: 'MakeSphere', radius: '=R * 2' } });
  assert.equal(mesh, null);
  assert.equal(messages.length, 1);
  assert.match(messages[0], /\/operation\/radius: '=R \* 2' is a formula/);
  assert.equal(csg.resolve, undefined);
}
assert.equal(csg.pieces({ operation: cylinder }).pieces[0].kind, 'cylinder');
assert.equal(csg.operations().operations.find((o) => o.name === 'Fillet').properties.find((p) => p.name === 'shape').kind, 'shape');
assert(JSON.stringify(csg.schema()).includes('MakeCylinder'));
console.log('ok');
