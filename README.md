# mcp-plugin-circuit-sim

1-click Cloudflare Workers MCP plugin & interactive **Low-Voltage DC Breadboard Simulator** powered by an iterative damped Newton-Raphson Modified Nodal Analysis (MNA) solver (`1e-6 V` tolerance).

[![Deploy to Cloudflare](https://deploy.workers.cloudflare.com/button)](https://deploy.workers.cloudflare.com/?url=https://github.com/mdesenfants/mcp-plugin-circuit-sim)

## Why It Exists (LLM Guardrail)

LLMs routinely guess breadboard safety—missing flyback diodes, ignoring floating gates, or overlooking MOSFET thermal traps. This plugin offloads netlist solving and safety checks to an exact MNA engine on Cloudflare Edge.

## Supported Models & Safety Diagnostics

- **Components:** N-channel MOSFETs (`AO3400`, `2N7000`), `3.3V` & `5V` SPDT relays with pull-in/drop-out hysteresis, flyback diodes (`1N4148`, `1N5819`), potentiometers, LEDs, switches, and a `3.3V` GPIO logic rail (`20 Ω` output impedance, `40 mA` limit).
- **Automated Diagnostics:** `missing_flyback`, `reversed_flyback`, `floating_gate`, `mosfet_overheat`, `coil_brownout`, `resistor_overheat`, `led_overcurrent`, and `gpio_overcurrent`.

## MCP Tool Example

- `circuit_simulate` — `{"rails":{"vcc_v":5,"gpio_high":true},"components":[{"id":"q1","type":"nmos","model":"AO3400","g":"gpio","d":"n_coil","s":"gnd"},{"id":"k1","type":"relay_spdt","rated_v":5,"coil_p":"vcc","coil_n":"n_coil","com":"vcc","nc":"n_nc","no":"n_no"}]}`

## Quickstart (2 Minutes)

1. Deploy [mcp-core](https://github.com/mdesenfants/mcp-core) first (or run this plugin completely standalone).
2. Click **Deploy to Cloudflare** above.
3. Optional: fill in `CORE_ROUTER_URL` and `PLUGIN_REGISTER_TOKEN` from your `mcp-core` setup so this plugin auto-registers on first request (or trigger `POST /register`).
4. Open `https://<your-worker>.workers.dev/circuit/sim` (or `https://<your-core>.workers.dev/circuit/sim`).

## Endpoints

| Endpoint | Purpose |
| :--- | :--- |
| `GET /circuit/sim` | Interactive HTML5 breadboard UI with built-in presets and `#spec=` share links |
| `POST /circuit/simulate` | JSON netlist MNA solver API |
| `POST /mcp` | Standalone MCP JSON-RPC 2.0 endpoint exposing `circuit_simulate` |
| `GET /.well-known/mcp-plugin.json` | Auto-discovery manifest with `version`, `deployed_at`, and `schema_hash` |
| `POST /register` | Explicitly register this plugin with `CORE_ROUTER_URL` using `PLUGIN_REGISTER_TOKEN` |
