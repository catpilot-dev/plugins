// node --test infra/installer/worker.test.mjs
import { test } from "node:test";
import assert from "node:assert/strict";
import { readFileSync } from "node:fs";

const src = readFileSync(new URL("./worker.js", import.meta.url), "utf8");
const worker = (await import("data:text/javascript," + encodeURIComponent(src))).default;

const TEMPLATE = "\x7fELF" + "https://github.com/commaai/openpilot.git?".padEnd(105) + "release3?".padEnd(73);
const env = { ASSETS: { fetch: async (url) => new Response(url.endsWith("/stable") ? "release-v1.0\n" : TEMPLATE) } };
globalThis.fetch = async () => new Response("{}");

const get = (path, { agnos, type } = {}) => worker.fetch(new Request(`https://install.catpilot.dev${path}`, {
  headers: { ...(agnos && { "user-agent": `AGNOSSetup-${agnos}` }), ...(type && { "x-openpilot-device-type": type }) },
}), env);

test("comma three on 12.8 gets the installer; its setup sends no device type", async () => {
  const r = await get("/v1.0", { agnos: "12.8" });
  assert.equal(r.status, 200);
  assert.match(await r.text(), /catpilot-dev\/catpilot\.git\? .*release-v1\.0\? /);
});

test("AGNOS 12.x other than 12.8 is refused without a device type", async () => {
  for (const agnos of ["12.6", "12.4", "12.80"]) {
    const r = await get("/v1.0", { agnos });
    assert.equal(r.status, 409, agnos);
    assert.match(await r.text(), new RegExp(`12\\.8.*${agnos.replace(".", "\\.")}`));
  }
});

test("a declared comma three needs 12.8 whatever it runs", async () => {
  assert.equal((await get("/", { agnos: "20.8", type: "tici" })).status, 409);
  assert.equal((await get("/", { agnos: "12.8", type: "tici" })).status, 200);
});

test("comma 3X and four are not affected", async () => {
  assert.equal((await get("/", { agnos: "20.8", type: "tizi" })).status, 200);
  assert.equal((await get("/", { agnos: "12.6", type: "tizi" })).status, 200);
  assert.equal((await get("/", { agnos: "20.8" })).status, 200);
  assert.equal((await get("/")).status, 200);
});

test("dev is a branch for developers, not an install", async () => {
  const r = await get("/dev", { agnos: "12.8" });
  assert.equal(r.status, 409);
  assert.match(await r.text(), /Use install\.catpilot\.dev or a version such as \/v1\.0/);
});
