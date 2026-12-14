import { execFileSync } from "node:child_process";
import { existsSync, readFileSync } from "node:fs";
import { basename, dirname, resolve } from "node:path";
import { fileURLToPath } from "node:url";
import { load } from "js-yaml";

const controllerConfig = fileURLToPath(
  new URL("../src/linekart/configs/line_follower.yaml", import.meta.url),
);
const factory = fileURLToPath(
  new URL("../src/linekart/linekart/control/factory.py", import.meta.url),
);
const model = fileURLToPath(
  new URL("../src/linekart/urdf/linekart.urdf.xacro", import.meta.url),
);

// Only expand the workspace model. Browser requests cannot supply a path or arguments.
export function descriptionPlugin(file = model, config = controllerConfig) {
  const id = "\0virtual:linecart";
  const rosXacro = `/opt/ros/${process.env.ROS_DISTRO || "lyrical"}/bin/xacro`;
  const command = process.env.XACRO_EXECUTABLE
    ? resolve(process.env.XACRO_EXECUTABLE)
    : existsSync(rosXacro) ? rosXacro : "xacro";
  const expand = (...args) =>
    execFileSync(command, [...args, basename(file)], {
      cwd: dirname(file),
      encoding: "utf8",
      timeout: 10000,
      maxBuffer: 16 * 1024 * 1024,
    });
  return {
    name: "linecart-description",
    resolveId(name) {
      if (name === "virtual:linecart") return id;
      if (name === "virtual:factory") return "\0virtual:factory";
    },
    load(name) {
      if (name === "\0virtual:factory") {
        this.addWatchFile(factory);
        const graph = execFileSync("python3", [factory], { encoding: "utf8", timeout: 10000 });
        return `export default ${graph}`;
      }
      if (name !== id) return;
      this.addWatchFile(file);
      this.addWatchFile(config);
      const parameters = load(readFileSync(config, "utf8")).line_follower.ros__parameters;
      const source = readFileSync(file, "utf8");
      let urdf = source;
      try {
        // The browser simulation needs the front camera even when Gazebo omits it.
        const camera = source.includes('name="enable_depth_camera"') ? ["enable_depth_camera:=true"] : [];
        urdf = expand(...camera);
        if (source.includes(":include")) {
          for (const dep of expand("--deps", ...camera)
            .trim()
            .split(/\s+/)
            .filter(Boolean)) {
            this.addWatchFile(resolve(dirname(file), dep));
          }
        }
      } catch (error) {
        // A plain URDF is also usable on development machines without ROS.
        if (error.code !== "ENOENT" || /xacro:|\$[({]/.test(source))
          throw error;
      }
      return `export const parameters = ${JSON.stringify(parameters)}; export const source = ${JSON.stringify(source)}; export const urdf = ${JSON.stringify(urdf)}`;
    },
  };
}
