// Minimal static server for the HUD browser tests: serves the WASM build
// directory (index.html, tactics_app.js/.wasm) with the right MIME types.
// No dependencies. Usage: node serve.mjs [dir] [port]; TBGWAF_WEB_DIR and
// TBGWAF_WEB_PORT override.
import { createServer } from "node:http";
import { readFile } from "node:fs/promises";
import { extname, join, normalize } from "node:path";

const dir = process.argv[2] || process.env.TBGWAF_WEB_DIR || "build-web";
const port = Number(process.argv[3] || process.env.TBGWAF_WEB_PORT || 8931);

const types = {
  ".html": "text/html; charset=utf-8",
  ".js": "text/javascript; charset=utf-8",
  ".mjs": "text/javascript; charset=utf-8",
  ".wasm": "application/wasm",
  ".css": "text/css; charset=utf-8",
  ".png": "image/png",
  ".json": "application/json",
};

createServer(async (req, res) => {
  try {
    const path = new URL(req.url, "http://localhost").pathname;
    const rel = normalize(path).replace(/^([/\\])+/, "");
    if (rel.startsWith("..")) throw new Error("outside root");
    const file = join(dir, rel === "" ? "index.html" : rel);
    const body = await readFile(file);
    res.writeHead(200, { "Content-Type": types[extname(file)] || "application/octet-stream" });
    res.end(body);
  } catch {
    res.writeHead(404);
    res.end("not found");
  }
}).listen(port, () => console.log(`serving ${dir} on http://localhost:${port}`));
