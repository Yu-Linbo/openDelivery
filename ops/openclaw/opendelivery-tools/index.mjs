import { createConnection } from "node:net";

const id = { type: "string", pattern: "^[A-Za-z0-9][A-Za-z0-9_-]{0,63}$" };
const turn = { type: "string", pattern: "^[a-f0-9]{32}$", description: "Current OpenDelivery turn ID" };
const object = (properties, required) => ({ type: "object", properties, required, additionalProperties: false });
const definitions = {
  od_read: {
    label: "Read OpenDelivery state",
    description: "Use jobs for recent and upcoming tasks in this conversation (20 per page, optional offset), robots for live selection, points for catalog IDs (optional floor_id, query and offset), robot_detail for a task. raw=true only for explicit raw data requests.",
    parameters: object({
      turn,
      resource: { type: "string", enum: ["jobs", "robots", "points", "robot_status", "robot_pose", "floors", "locations", "ros_nodes", "ros_threads", "robot_detail", "waypoints", "map_points", "status_templates"] },
      robot_id: id, floor_id: id, query: { type: "string", maxLength: 120 },
      offset: { type: "integer", minimum: 0 }, raw: { type: "boolean" },
    }, ["turn", "resource"]),
  },
  od_submit: {
    label: "Stage an OpenDelivery task",
    description: "Stage ONE authorized operation per turn. create_delivery takes ordered stops (one for simple navigation), pickup_and_return takes one stop. Set start_first=true for an existing offline robot. create_sim requires explicit creation. Never submit for explanations or negated requests.",
    parameters: object({
      turn, robot_id: id,
      operation: { type: "string", enum: ["cancel_scheduled", "reschedule", "create_delivery", "pickup_and_return", "startup_sim", "create_sim", "stop_task", "shutdown_sim"] },
      stops: { type: "array", minItems: 1, maxItems: 8, items: object({
        floor_id: id, point: { type: "string", minLength: 1, maxLength: 120 },
      }, ["floor_id", "point"]) },
      run_at: { type: "string", description: "Only for a requested one-time future delivery. ISO 8601 timestamp with timezone, e.g. +08:00." },
      job_id: { type: "string", pattern: "^[a-f0-9]{32}$", description: "Required for cancel_scheduled and reschedule. Use exact job_id from jobs." },
      start_first: { type: "boolean" },
      language: { type: "string", description: "Request language (BCP-47)" },
      status_text: { type: "object", additionalProperties: { type: "string" }, description: "Translated status_templates for languages other than zh/en" },
    }, ["turn", "operation", "robot_id", "language"]),
  },
};

// Only a live local turn can accept a call. The model never supplies a URL,
// session key, credentials, or a filesystem path.
function callBridge(session, name, { turn, ...args }) {
  if (!session || typeof turn !== "string" || !/^[a-f0-9]{32}$/.test(turn)) {
    throw new Error("Missing OpenDelivery turn or session");
  }
  return new Promise((resolve, reject) => {
    const socket = createConnection({ path: `/tmp/od-${turn}/tool.sock` });
    let data = "";
    socket.setEncoding("utf8");
    socket.setTimeout(30000, () => socket.destroy(new Error("OpenDelivery timeout")));
    socket.on("error", () => reject(new Error("OpenDelivery turn unavailable")));
    socket.on("connect", () => socket.write(JSON.stringify({ session, name, args }) + "\n"));
    socket.on("data", chunk => { data += chunk; });
    socket.on("end", () => {
      try { resolve(JSON.parse(data)); }
      catch { reject(new Error("Invalid OpenDelivery response")); }
    });
  });
}

export default {
  id: "opendelivery-tools",
  register(api) {
    for (const [name, definition] of Object.entries(definitions)) {
      api.registerTool(ctx => ({
        name, ...definition, catalogMode: "direct-only",
        async execute(_callId, args) {
          const details = await callBridge(ctx.sessionKey, name, args);
          return { content: [{ type: "text", text: JSON.stringify(details) }], details };
        },
      }), { name, optional: true });
    }
  },
};
