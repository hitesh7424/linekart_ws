import { execFile } from "node:child_process";
import { existsSync } from "node:fs";
import { basename, dirname, resolve } from "node:path";
import { fileURLToPath } from "node:url";
import { promisify } from "node:util";

const run = promisify(execFile);

const model = fileURLToPath(new URL("../src/robots/robo_diff/robo_diff_description/urdf/robo.urdf.xacro", import.meta.url));

// Expand the source workspace model, without requiring an installed ROS package.
export function descriptionPlugin(file = model) {
  const id = "\0virtual:robo";
  const rosXacro = `/opt/ros/${process.env.ROS_DISTRO || "lyrical"}/bin/xacro`;
  const command = process.env.XACRO_EXECUTABLE
    ? resolve(process.env.XACRO_EXECUTABLE)
    : existsSync(rosXacro) ? rosXacro : "xacro";
  const expand = async (...args) => (await run(command, [...args, basename(file)], {
    cwd: dirname(file), encoding: "utf8", timeout: 10000,
  })).stdout;
  return {
    name: "robo-description",
    resolveId(name) {
      if (name === "virtual:robo") return id;
    },
    async load(name) {
      if (name !== id) return;
      this.addWatchFile(file);
      const urdf = await expand();
      for (const dep of (await expand("--deps")).trim().split(/\s+/).filter(Boolean)) {
        this.addWatchFile(resolve(dirname(file), dep));
      }
      return `export const urdf = ${JSON.stringify(urdf)};`;
    },
  };
}
