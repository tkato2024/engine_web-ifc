const { test } = require("@jest/globals");
const assert = require("node:assert/strict");
const fs = require("node:fs");
const path = require("node:path");
const { IfcAPI, LogLevel } = require(process.env.WEB_IFC_API || "../../dist/web-ifc-api-node.js");

// A swept disk along an IfcCompositeCurve whose only IfcCurveSegment trims an IfcLine with an
// IfcVector of magnitude 2 along X. A parameter length of 3 spans 3 * 2 = 6 m; a length measure of 3 spans 3 m.
const fixture = fs.readFileSync(path.join(__dirname, "fixtures", "curve-segment-line", "composite-vector-magnitude.ifc"), "utf8");
const cases = [
  ["parameter value", fixture, 6],
  ["length measure", fixture.replaceAll("IFCPARAMETERVALUE", "IFCLENGTHMEASURE"), 3],
];

async function extentX(text) {
  const api = new IfcAPI();
  await api.Init();
  api.SetLogLevel(LogLevel.LOG_LEVEL_OFF);
  const model = api.OpenModel(new TextEncoder().encode(text));
  try {
    const mesh = api.GetFlatMesh(model, 23);
    let min = Infinity, max = -Infinity;
    for (let k = 0; k < mesh.geometries.size(); k++) {
      const placed = mesh.geometries.get(k);
      const t = placed.flatTransformation;
      const g = api.GetGeometry(model, placed.geometryExpressID);
      const v = api.GetVertexArray(g.GetVertexData(), g.GetVertexDataSize());
      for (let i = 0; i < v.length; i += 6) {
        const x = t[0] * v[i] + t[4] * v[i + 1] + t[8] * v[i + 2] + t[12];
        min = Math.min(min, x);
        max = Math.max(max, x);
      }
      g.delete();
    }
    assert.ok(min <= max, "geometry must be present");
    return max - min;
  } finally {
    api.CloseModel(model);
  }
}

for (const [label, text, expected] of cases) {
  test(`composite curve segment on IfcLine: ${label}`, async () => {
    const actual = await extentX(text);
    assert.ok(Math.abs(actual - expected) < 1e-6, `length ${actual}, expected ${expected}`);
  });
}
