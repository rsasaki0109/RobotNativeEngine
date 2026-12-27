// For the simulators' tests: Python estimators of this directory, run for real over a WebSocket.
import { spawn, spawnSync } from "node:child_process";
import { dirname } from "node:path";
import { fileURLToPath } from "node:url";

const options = { cwd: dirname(fileURLToPath(import.meta.url)), env: { ...process.env, PYTHONDONTWRITEBYTECODE: "1" } };

/** Runs Python code beside rne_bridge.py: { status, stdout, stderr }. */
export const python = (code) => spawnSync("python3", ["-c", code], options);
export const haveNumpy = python("import numpy").status === 0;

/** Arguments for an estimator whose frame(self, f) has the body `body`. */
export const serveCode = (body) => ["-c", `import rne_bridge
class E:
    def __init__(self, start): self.start = start
    def frame(self, f):
        ${body.trim().split("\n").join("\n        ")}
rne_bridge.serve(E, name="test", port=0)`];

/** Runs python3 with `args` (a script here with --port 0, or serveCode), for the length of `fn(url)`. */
export async function withEstimator(args, fn) {
  const child = spawn("python3", args, { ...options, stdio: ["ignore", "pipe", "pipe"] });
  let log = "";
  try {
    const url = await new Promise((resolve, reject) => {
      const read = (d) => {
        log += d;
        const m = /ws:\/\/[\d.]+:\d+/.exec(log);
        if (m) resolve(m[0]);
      };
      child.stdout.on("data", read);
      child.stderr.on("data", read);
      child.on("error", reject);
      child.on("exit", (code) => reject(new Error(`python3 exited with ${code}: ${log}`)));
    });
    return await fn(url);
  } finally {
    child.kill();
  }
}
